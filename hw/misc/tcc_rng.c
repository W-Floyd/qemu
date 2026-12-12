/*
 * Telechips random number generator
 *
 * Identified from its only user in the mask ROM: the hardened digest compare
 * takes a word from it to randomise its delay. One start yields a batch of
 * TCC_RNG_DATA_WORDS words, which the ROM consumes one at a time before
 * starting another round.
 *
 * The bits named here are the ones the ROM drives; everything else is stored
 * and read back. Entropy comes from the guest-random source, so a run is
 * reproducible under -seed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/guest-random.h"
#include "hw/core/sysbus.h"
#include "hw/misc/tcc_rng.h"
#include "migration/vmstate.h"

#define REG_CTRL    0x100
#define REG_STATUS  0x104
#define REG_ISTAT   0x108
#define REG_MODE    0x10c
#define REG_RESULT  0x110
#define REG_DATA0   0x114
#define REG_CMD     0x12c
#define REG_CFG     0x130
#define REG_IMASK   0x138
#define REG_ENABLE  0x140

#define CMD_START       (1u << 0)
#define STATUS_READY    (1u << 0)
#define ENABLE_ON       (1u << 0)

static void tcc_rng_generate(TccRngState *s)
{
    if (!(s->enable & ENABLE_ON)) {
        qemu_log_mask(LOG_GUEST_ERROR, "tcc-rng: started while disabled\n");
    }

    qemu_guest_getrandom_nofail(s->data, sizeof(s->data));
    s->status |= STATUS_READY;
}

static uint64_t tcc_rng_read(void *opaque, hwaddr offset, unsigned size)
{
    TccRngState *s = opaque;

    switch (offset) {
    case REG_CTRL:
        return s->ctrl;
    case REG_STATUS:
    case REG_ISTAT:
        return s->status;
    case REG_RESULT:
        /* A second view of the status word that fills the data registers as
         * a side effect of being read. The ROM never uses it, but the kernel
         * driver polls it instead of issuing a start command, and spins for
         * ever if it does not come back ready. */
        tcc_rng_generate(s);
        return s->status;
    case REG_MODE:
        return s->mode;
    case REG_DATA0 ... REG_DATA0 + TCC_RNG_DATA_WORDS * 4 - 1:
        return s->data[(offset - REG_DATA0) / 4];
    case REG_CMD:
        return 0;
    case REG_CFG:
        return s->cfg;
    case REG_IMASK:
        return s->imask;
    case REG_ENABLE:
        return s->enable;
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-rng: read of unknown register %#"
                      HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void tcc_rng_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    TccRngState *s = opaque;

    switch (offset) {
    case REG_CTRL:
        s->ctrl = value;
        break;
    case REG_STATUS:
    case REG_ISTAT:
        s->status &= ~value;
        break;
    case REG_MODE:
        s->mode = value;
        break;
    case REG_CMD:
        if (value & CMD_START) {
            tcc_rng_generate(s);
        }
        break;
    case REG_CFG:
        s->cfg = value;
        break;
    case REG_IMASK:
        s->imask = value;
        break;
    case REG_ENABLE:
        s->enable = value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-rng: write %#" PRIx64 " to unknown "
                      "register %#" HWADDR_PRIx "\n", value, offset);
        break;
    }
}

static const MemoryRegionOps tcc_rng_ops = {
    .read = tcc_rng_read,
    .write = tcc_rng_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void tcc_rng_reset(DeviceState *dev)
{
    TccRngState *s = TCC_RNG(dev);

    s->enable = 0;
    s->ctrl = 0;
    s->cfg = 0;
    s->mode = 0;
    s->imask = 0;
    s->status = 0;
    memset(s->data, 0, sizeof(s->data));
}

static void tcc_rng_init(Object *obj)
{
    TccRngState *s = TCC_RNG(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_rng_ops, s, TYPE_TCC_RNG,
                          TCC_RNG_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_tcc_rng = {
    .name = TYPE_TCC_RNG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(enable, TccRngState),
        VMSTATE_UINT32(ctrl, TccRngState),
        VMSTATE_UINT32(cfg, TccRngState),
        VMSTATE_UINT32(mode, TccRngState),
        VMSTATE_UINT32(imask, TccRngState),
        VMSTATE_UINT32(status, TccRngState),
        VMSTATE_UINT32_ARRAY(data, TccRngState, TCC_RNG_DATA_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_rng_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, tcc_rng_reset);
    dc->vmsd = &vmstate_tcc_rng;
}

static const TypeInfo tcc_rng_info = {
    .name = TYPE_TCC_RNG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccRngState),
    .instance_init = tcc_rng_init,
    .class_init = tcc_rng_class_init,
};

static void tcc_rng_register_types(void)
{
    type_register_static(&tcc_rng_info);
}

type_init(tcc_rng_register_types)
