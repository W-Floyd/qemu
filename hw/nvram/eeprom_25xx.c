/*
 * 25xx-series SPI serial EEPROM (M95xxx, 25LCxxx and their kind).
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * The instruction set those parts share (e.g. ST M95256 datasheet, Table 4):
 *   06 WREN, 04 WRDI    set or reset the write enable latch (WEL);
 *   05 RDSR             the status register, repeated while selected:
 *                       bit 0 WIP (always 0: a write completes at once
 *                       here), bit 1 WEL, bits 2-3 BP1:BP0, bit 7 SRWD;
 *   01 WRSR             BP1:BP0 and SRWD from the next byte, with WEL;
 *   03 READ             an address of "address-bytes" bytes, then data
 *                       for as long as chip select stays low, wrapping at
 *                       the end of the array;
 *   02 WRITE            with WEL: an address, then data into the page,
 *                       wrapping within it ("page-size").
 * A write instruction ends, and resets WEL, when chip select goes high.
 * Block protection (BP) is kept and reported, not enforced. Bytes that do
 * not belong to an instruction read as 0xff, the line pulled high.
 *
 * Properties: "size" (bytes, a power of two), "page-size", "address-bytes"
 * (1-3), "drive" (contents, read at realize and written back after each
 * write instruction; its size must be "size"). Without a drive the array
 * starts blank (0xff); with a read-only one it starts from the drive. Either
 * way writes then last as long as the machine, and in its snapshots: a
 * writable raw drive, which cannot take snapshots, would stop savevm.
 *
 * "contents" is the whole array as hex, read and written while the machine
 * runs (qom-get, qom-set): a programmer's view of the part. A write goes to
 * the drive as a write instruction does; firmware that cached what it read
 * sees it once it reads again.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "hw/ssi/ssi.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_EEPROM_25XX "eeprom-25xx"
OBJECT_DECLARE_SIMPLE_TYPE(EEPROM25xxState, EEPROM_25XX)

#define INS_WRSR    0x01
#define INS_WRITE   0x02
#define INS_READ    0x03
#define INS_WRDI    0x04
#define INS_RDSR    0x05
#define INS_WREN    0x06

#define SR_WEL      0x02
#define SR_WMASK    0x8c        /* SRWD, BP1, BP0 */

struct EEPROM25xxState {
    SSIPeripheral parent_obj;

    uint32_t size;
    uint32_t page_size;
    uint8_t addr_bytes;
    BlockBackend *blk;

    uint8_t *mem;
    uint32_t pos;       /* bytes of the instruction so far */
    uint32_t addr;
    uint8_t ins;
    uint8_t sr;         /* SRWD, BP1, BP0 and WEL; WIP is never set */
    bool wrote;         /* the array changed in this instruction */
    VMChangeStateEntry *post_load;
};

static void ee25_sync(EEPROM25xxState *s)
{
    if (s->blk && blk_is_writable(s->blk) &&
        blk_pwrite(s->blk, 0, s->size, s->mem, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: writing the drive failed\n",
                      TYPE_EEPROM_25XX);
    }
}

static uint32_t ee25_transfer(SSIPeripheral *dev, uint32_t val)
{
    EEPROM25xxState *s = EEPROM_25XX(dev);
    uint8_t b = val, out = 0xff;
    uint32_t n = s->pos++;

    if (n == 0) {
        s->ins = b;
        s->addr = 0;
        trace_eeprom_25xx_instruction(b, s->sr);
        switch (b) {
        case INS_WREN:
            s->sr |= SR_WEL;
            break;
        case INS_WRDI:
            s->sr &= ~SR_WEL;
            break;
        }
        return out;
    }
    switch (s->ins) {
    case INS_RDSR:
        out = s->sr;
        break;
    case INS_WRSR:
        if (n == 1 && (s->sr & SR_WEL)) {
            s->sr = (s->sr & ~SR_WMASK) | (b & SR_WMASK);
        }
        break;
    case INS_READ:
    case INS_WRITE:
        if (n <= s->addr_bytes) {
            s->addr = (s->addr << 8 | b) & (s->size - 1);
            if (n == s->addr_bytes) {
                trace_eeprom_25xx_address(s->ins, s->addr);
            }
            break;
        }
        if (s->ins == INS_READ) {
            out = s->mem[s->addr];
            s->addr = (s->addr + 1) & (s->size - 1);
        } else if (s->sr & SR_WEL) {
            uint32_t page = s->addr & ~(s->page_size - 1);

            s->mem[s->addr] = b;
            s->wrote = true;
            s->addr = page | ((s->addr + 1) & (s->page_size - 1));
        }
        break;
    }
    return out;
}

/* @level is the line's; chip select is active low */
static int ee25_set_cs(SSIPeripheral *dev, bool level)
{
    EEPROM25xxState *s = EEPROM_25XX(dev);

    if (!level || s->pos == 0) {
        return 0;
    }
    if ((s->ins == INS_WRITE || s->ins == INS_WRSR) && (s->sr & SR_WEL)) {
        s->sr &= ~SR_WEL;
        if (s->wrote) {
            trace_eeprom_25xx_written(s->addr);
            ee25_sync(s);
        }
    }
    s->pos = 0;
    s->wrote = false;
    return 0;
}

static void ee25_realize(SSIPeripheral *dev, Error **errp)
{
    EEPROM25xxState *s = EEPROM_25XX(dev);

    if (!is_power_of_2(s->size) || !is_power_of_2(s->page_size) ||
        s->page_size > s->size) {
        error_setg(errp, "%s: size and page-size are powers of two, the page"
                   " the smaller", TYPE_EEPROM_25XX);
        return;
    }
    if (s->addr_bytes < 1 || s->addr_bytes > 3) {
        error_setg(errp, "%s: address-bytes is 1 to 3", TYPE_EEPROM_25XX);
        return;
    }
    s->mem = g_malloc(s->size);
    memset(s->mem, 0xff, s->size);
    if (s->blk) {
        int64_t len = blk_getlength(s->blk);

        if (len != s->size) {
            error_setg(errp, "%s: the drive holds %" PRId64 " bytes, not %u",
                       TYPE_EEPROM_25XX, len, s->size);
            return;
        }
        if (blk_set_perm(s->blk, BLK_PERM_CONSISTENT_READ |
                         (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0),
                         BLK_PERM_ALL, errp) < 0) {
            return;
        }
        if (blk_pread(s->blk, 0, s->size, s->mem, 0) < 0) {
            error_setg(errp, "%s: reading the drive failed", TYPE_EEPROM_25XX);
            return;
        }
    }
}

static char *ee25_get_contents(Object *obj, Error **errp)
{
    EEPROM25xxState *s = EEPROM_25XX(obj);

    if (!s->mem) {
        error_setg(errp, "%s: not realized", TYPE_EEPROM_25XX);
        return NULL;
    }
    return g_string_free(qemu_hexdump_line(NULL, s->mem, s->size, 0, 0),
                         false);
}

static void ee25_set_contents(Object *obj, const char *value, Error **errp)
{
    EEPROM25xxState *s = EEPROM_25XX(obj);
    size_t len = strlen(value);
    uint32_t i;

    if (!s->mem) {
        error_setg(errp, "%s: not realized", TYPE_EEPROM_25XX);
        return;
    }
    if (len != 2 * s->size) {
        error_setg(errp, "%s: contents are %u bytes as hex, not %zu digits",
                   TYPE_EEPROM_25XX, s->size, len);
        return;
    }
    for (i = 0; i < 2 * s->size; i++) {
        if (!g_ascii_isxdigit(value[i])) {
            error_setg(errp, "%s: contents are hex", TYPE_EEPROM_25XX);
            return;
        }
    }
    for (i = 0; i < s->size; i++) {
        s->mem[i] = g_ascii_xdigit_value(value[2 * i]) << 4 |
                    g_ascii_xdigit_value(value[2 * i + 1]);
    }
    trace_eeprom_25xx_contents_set();
    ee25_sync(s);
}

static void ee25_post_load_sync(void *opaque, bool running, RunState state)
{
    EEPROM25xxState *s = opaque;

    qemu_del_vm_change_state_handler(s->post_load);
    s->post_load = NULL;
    ee25_sync(s);
}

/*
 * The array is the loaded machine's: the drive follows it, once the VM
 * runs. loadvm drains the block layer, so a write from here never completes.
 */
static int ee25_post_load(void *opaque, int version_id)
{
    EEPROM25xxState *s = opaque;

    if (!s->post_load) {
        s->post_load = qemu_add_vm_change_state_handler(ee25_post_load_sync, s);
    }
    return 0;
}

static const VMStateDescription ee25_vmstate = {
    .name = TYPE_EEPROM_25XX,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ee25_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, EEPROM25xxState),
        VMSTATE_UINT32_EQUAL(size, EEPROM25xxState),
        VMSTATE_VBUFFER_UINT32(mem, EEPROM25xxState, 1, NULL, size),
        VMSTATE_UINT32(pos, EEPROM25xxState),
        VMSTATE_UINT32(addr, EEPROM25xxState),
        VMSTATE_UINT8(ins, EEPROM25xxState),
        VMSTATE_UINT8(sr, EEPROM25xxState),
        VMSTATE_BOOL(wrote, EEPROM25xxState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ee25_properties[] = {
    DEFINE_PROP_UINT32("size", EEPROM25xxState, size, 32 * KiB),
    DEFINE_PROP_UINT32("page-size", EEPROM25xxState, page_size, 64),
    DEFINE_PROP_UINT8("address-bytes", EEPROM25xxState, addr_bytes, 2),
    DEFINE_PROP_DRIVE("drive", EEPROM25xxState, blk),
};

static void ee25_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(oc);

    k->realize = ee25_realize;
    k->transfer = ee25_transfer;
    k->set_cs = ee25_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    dc->vmsd = &ee25_vmstate;
    dc->desc = "25xx-series SPI serial EEPROM";
    device_class_set_props(dc, ee25_properties);
    object_class_property_add_str(oc, "contents", ee25_get_contents,
                                  ee25_set_contents);
}

static const TypeInfo ee25_info = {
    .name          = TYPE_EEPROM_25XX,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(EEPROM25xxState),
    .class_init    = ee25_class_init,
};

static void ee25_register(void)
{
    type_register_static(&ee25_info);
}

type_init(ee25_register)
