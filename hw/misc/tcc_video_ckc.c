/*
 * Telechips video clock controller (TCC803x, 0x15280000)
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * Two PLLs, at +0x10 and +0x20, each holding the P/M/S word with its enable
 * in bit 31 and reporting lock in bit 23; +0x14/+0x24 and +0x18/+0x28 are
 * their control words, +0x1c and +0x2c are reserved, and the remaining
 * registers are clock-source selectors three bits wide. Firmware writes a
 * PLL word and then polls it, so lock is reported as soon as the word is
 * enabled, running, and carries a usable divider.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/misc/tcc_video_ckc.h"
#include "migration/vmstate.h"

#define PLL_EN      (1u << 31)
#define PLL_RUN     (1u << 26)
#define PLL_LOCKED  (1u << 23)

static bool tcc_video_ckc_reserved(hwaddr off)
{
    return off == 0x1c || off == 0x2c;
}

static bool tcc_video_ckc_pll(hwaddr off)
{
    return off == 0x10 || off == 0x20;
}

static MemTxResult tcc_video_ckc_read(void *opaque, hwaddr off, uint64_t *val,
                                      unsigned size, MemTxAttrs attrs)
{
    TccVideoCkcState *s = opaque;

    if (tcc_video_ckc_reserved(off)) {
        return MEMTX_DECODE_ERROR;
    }
    *val = s->regs[off / 4];
    return MEMTX_OK;
}

static MemTxResult tcc_video_ckc_write(void *opaque, hwaddr off, uint64_t val,
                                       unsigned size, MemTxAttrs attrs)
{
    TccVideoCkcState *s = opaque;
    uint32_t v = val;

    if (tcc_video_ckc_reserved(off)) {
        return MEMTX_DECODE_ERROR;
    }
    if (off <= 0xc || off >= 0x34) {
        v &= 7;
    } else if (tcc_video_ckc_pll(off)) {
        v &= ~PLL_LOCKED;
        if ((v & PLL_EN) && (v & PLL_RUN) && (v & 63) &&
            ((v >> 6) & 1023) >= 64 && ((v >> 16) & 7) <= 6) {
            v |= PLL_LOCKED;
        }
    }
    s->regs[off / 4] = v;
    return MEMTX_OK;
}

static const MemoryRegionOps tcc_video_ckc_ops = {
    .read_with_attrs = tcc_video_ckc_read,
    .write_with_attrs = tcc_video_ckc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_video_ckc_reset(DeviceState *dev)
{
    TccVideoCkcState *s = TCC_VIDEO_CKC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x10 / 4] = s->regs[0x20 / 4] = 0x05017c86;
    s->regs[0x14 / 4] = s->regs[0x24 / 4] = 0xfc0;
    s->regs[0x18 / 4] = s->regs[0x28 / 4] = 0x8800;
    s->regs[0x30 / 4] = 0x81818181;
}

static void tcc_video_ckc_init(Object *obj)
{
    TccVideoCkcState *s = TCC_VIDEO_CKC(obj);

    memory_region_init_io(&s->mmio, obj, &tcc_video_ckc_ops, s,
                          TYPE_TCC_VIDEO_CKC, TCC_VIDEO_CKC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_tcc_video_ckc = {
    .name = TYPE_TCC_VIDEO_CKC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, TccVideoCkcState, TCC_VIDEO_CKC_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_video_ckc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Telechips video clock controller (e200 fork)";
    dc->vmsd = &vmstate_tcc_video_ckc;
    device_class_set_legacy_reset(dc, tcc_video_ckc_reset);
}

static const TypeInfo tcc_video_ckc_info = {
    .name          = TYPE_TCC_VIDEO_CKC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccVideoCkcState),
    .instance_init = tcc_video_ckc_init,
    .class_init    = tcc_video_ckc_class_init,
};

static void tcc_video_ckc_register_types(void)
{
    type_register_static(&tcc_video_ckc_info);
}

type_init(tcc_video_ckc_register_types)
