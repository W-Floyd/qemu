/*
 * Telechips clock controller (CKC)
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * Register offsets of the main CKC: CLKCTRL 0x000-0x03c, PLLPMS 0x040-0x05c,
 * PLLCON 0x060, PLLMON 0x080, CLKDIVC 0x0a0, SWRESET 0x0b0, PCLKCTRL from
 * 0x0d0. Every register stores what software writes. A PLL whose PLLPMS
 * has EN (bit 31) set reports LOCKST (bit 23) at once, and a CLKCTRL
 * change completes at once: CLKCHG (bit 31) and DIVSTS (bit 29) read 0.
 * Output frequencies are not computed; no clock tree is exported.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/misc/tcc_ckc.h"
#include "migration/vmstate.h"
#include "qemu/log.h"

#define A_CLKCTRL       0x000
#define A_CLKCTRL_END   0x040
#define A_PLLPMS        0x040
#define A_PLLPMS_END    0x060

#define PLL_EN          (1u << 31)
#define PLL_LOCKST      (1u << 23)
#define A_PLLMON        0x080
#define A_PLLMON_END    0x0a0

#define PLLMON_EN       (1u << 31)
#define PLLMON_LOCKED   (1u << 30)
#define CLKCTRL_CLKCHG  (1u << 31)
#define CLKCTRL_DIVSTS  (1u << 29)

static uint64_t tcc_ckc_read(void *opaque, hwaddr addr, unsigned size)
{
    TccCkcState *s = opaque;
    uint32_t v = s->regs[addr / 4];

    if (addr >= A_PLLPMS && addr < A_PLLPMS_END) {
        return (v & PLL_EN) ? v | PLL_LOCKST : v & ~PLL_LOCKST;
    }
    if (addr >= A_PLLMON && addr < A_PLLMON_END) {
        /* The monitor reports the PLL locked as soon as it is started. */
        return (v & PLLMON_EN) ? v | PLLMON_LOCKED : v & ~PLLMON_LOCKED;
    }
    if (addr >= A_CLKCTRL && addr < A_CLKCTRL_END) {
        return v & ~(CLKCTRL_CLKCHG | CLKCTRL_DIVSTS);
    }
    return v;
}

static void tcc_ckc_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    TccCkcState *s = opaque;

    s->regs[addr / 4] = val;
}

static const MemoryRegionOps tcc_ckc_ops = {
    .read = tcc_ckc_read,
    .write = tcc_ckc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_ckc_reset(DeviceState *dev)
{
    TccCkcState *s = TCC_CKC(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void tcc_ckc_init(Object *obj)
{
    TccCkcState *s = TCC_CKC(obj);

    memory_region_init_io(&s->mmio, obj, &tcc_ckc_ops, s, TYPE_TCC_CKC,
                          TCC_CKC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_tcc_ckc = {
    .name = TYPE_TCC_CKC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, TccCkcState, TCC_CKC_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_ckc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Telechips clock controller (e200 fork)";
    dc->vmsd = &vmstate_tcc_ckc;
    device_class_set_legacy_reset(dc, tcc_ckc_reset);
}

static const TypeInfo tcc_ckc_info = {
    .name          = TYPE_TCC_CKC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccCkcState),
    .instance_init = tcc_ckc_init,
    .class_init    = tcc_ckc_class_init,
};

static void tcc_ckc_register_types(void)
{
    type_register_static(&tcc_ckc_info);
}

type_init(tcc_ckc_register_types)
