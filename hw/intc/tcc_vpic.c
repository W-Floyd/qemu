/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TCC803x interrupt polarity (the device tree's "telechips,vpic" at
 * 0x141000e0): six POL words, one bit per GIC SPI, 1 inverting the line so
 * the GIC, which only takes active-high level or rising edge, can see an
 * active-low or falling source. The vendor gic_set_type() sets the bit for
 * IRQ_TYPE_LEVEL_LOW and IRQ_TYPE_EDGE_FALLING.
 *
 * Only the 16 external-interrupt lines (SPI 0-15, from the pinctrl's EINT
 * selectors) pass through here: those sources are pin levels. Every other
 * model drives the GIC with the already-inverted, active-high level. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_TCC_VPIC "tcc-vpic"
OBJECT_DECLARE_SIMPLE_TYPE(TccVpic, TCC_VPIC)

#define TCC_VPIC_WORDS 6
#define TCC_VPIC_EINTS 16

struct TccVpic {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t pol[TCC_VPIC_WORDS];
    uint16_t in_level;
    qemu_irq out[TCC_VPIC_EINTS];
};

static void tcc_vpic_update(TccVpic *s)
{
    uint16_t level = s->in_level ^ (uint16_t)s->pol[0];

    for (unsigned n = 0; n < TCC_VPIC_EINTS; n++) {
        qemu_set_irq(s->out[n], (level >> n) & 1);
    }
}

static uint64_t tcc_vpic_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((TccVpic *)opaque)->pol[offset / 4];
}

static void tcc_vpic_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    TccVpic *s = opaque;

    s->pol[offset / 4] = value;
    tcc_vpic_update(s);
}

static const MemoryRegionOps tcc_vpic_ops = {
    .read = tcc_vpic_read,
    .write = tcc_vpic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_vpic_in(void *opaque, int n, int level)
{
    TccVpic *s = opaque;

    s->in_level = (s->in_level & ~(1u << n)) | ((level ? 1u : 0) << n);
    trace_tcc_vpic_set(n, level);
    tcc_vpic_update(s);
}

static void tcc_vpic_reset(DeviceState *dev)
{
    TccVpic *s = TCC_VPIC(dev);

    memset(s->pol, 0, sizeof(s->pol));
    tcc_vpic_update(s);
}

static const VMStateDescription tcc_vpic_vmstate = {
    .name = TYPE_TCC_VPIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(pol, TccVpic, TCC_VPIC_WORDS),
        VMSTATE_UINT16(in_level, TccVpic),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_vpic_init(Object *obj)
{
    TccVpic *s = TCC_VPIC(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_vpic_ops, s, "tcc.vpic",
                          TCC_VPIC_WORDS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_in(DEVICE(obj), tcc_vpic_in, TCC_VPIC_EINTS);
    qdev_init_gpio_out(DEVICE(obj), s->out, TCC_VPIC_EINTS);
}

static void tcc_vpic_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_vpic_reset);
    dc->vmsd = &tcc_vpic_vmstate;
    dc->desc = "TCC803x interrupt polarity";
}

static const TypeInfo tcc_vpic_type = {
    .name = TYPE_TCC_VPIC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccVpic),
    .instance_init = tcc_vpic_init,
    .class_init = tcc_vpic_class_init,
};

static void tcc_vpic_register(void)
{
    type_register_static(&tcc_vpic_type);
}
type_init(tcc_vpic_register)
