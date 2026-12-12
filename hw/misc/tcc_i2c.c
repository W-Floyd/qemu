/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence; its register
 * knowledge is kept intact. */
/* Eight I2C masters at 0x16300000 + n * 0x10000, no slaves on any bus, so
 * every transfer completes synchronously and NACKs. Per the vendor i2c.c
 * CMD[7:4] self-clears on completion; SR bit 7 is RXACK, bit 1 TIP and
 * bit 0 the pending interrupt. Four GIC lines are shared, bus n driving
 * line n % 4, raised while the control register's interrupt enable (bit 6)
 * and SR bit 0 are both set.
 *
 * i2c-tcc.c reads TR1 at +0x24 even though the device tree gives resource 0
 * a size of 0x1c; page rounding makes that land inside the mapping, so TR1
 * gets its own four-byte window and +0x1c..+0x23 stay holes. One shared
 * port-configuration window at 0x163c0000 serves all eight masters;
 * I2C_IRQ_STS at +0x10 is outside it and also stays a hole. The zero reset
 * is a profile, not a silicon reset-state claim. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qom/object.h"

#define TYPE_TCC_I2C "tcc-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(TccI2C, TCC_I2C)

#define TCC_I2C_BUSES 8
#define TCC_I2C_WORDS 7   /* 0x1c bytes of controller registers per bus */
#define TCC_I2C_IRQS  4

typedef struct TccI2CWindow {
    MemoryRegion regs;
    TccI2C *owner;
    unsigned bus;
} TccI2CWindow;

struct TccI2C {
    SysBusDevice parent_obj;
    TccI2CWindow controllers[TCC_I2C_BUSES];
    MemoryRegion tr1[TCC_I2C_BUSES];
    MemoryRegion port_cfg;
    uint32_t words[TCC_I2C_BUSES * TCC_I2C_WORDS];
    uint32_t tr1_words[TCC_I2C_BUSES];
    uint32_t port_words[4];
    qemu_irq irq[TCC_I2C_IRQS];
};

static uint64_t storage_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((uint32_t *)opaque)[offset / 4];
}

static void storage_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    ((uint32_t *)opaque)[offset / 4] = value;
}

static const MemoryRegionOps storage_ops = {
    .read = storage_read,
    .write = storage_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_i2c_update_irq(TccI2C *s)
{
    for (unsigned group = 0; group < TCC_I2C_IRQS; group++) {
        bool level = false;

        for (unsigned bus = group; bus < TCC_I2C_BUSES; bus += TCC_I2C_IRQS) {
            const uint32_t *words = &s->words[bus * TCC_I2C_WORDS];
            level |= (words[1] & (1u << 6)) && (words[5] & 1u);
        }
        qemu_set_irq(s->irq[group], level);
    }
}

static uint64_t controller_read(void *opaque, hwaddr offset, unsigned size)
{
    TccI2CWindow *w = opaque;

    return w->owner->words[w->bus * TCC_I2C_WORDS + offset / 4];
}

static void controller_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    TccI2CWindow *w = opaque;
    TccI2C *s = w->owner;
    uint32_t *words = &s->words[w->bus * TCC_I2C_WORDS];

    if (offset == 0x0c) {
        /* No bus activity is claimed as an ACK: the transfer bits retire at
         * once and the status register reports RXACK with the interrupt
         * pending, which is what a transfer onto an empty bus looks like. */
        words[3] = value & 8;
        if (value & 1) {
            words[5] &= ~1u;
        }
        if (value & 0xf0) {
            words[5] = 0x81;
        }
        if (value & 0x20) {
            words[4] = 0xff;
        }
    } else {
        words[offset / 4] = value;
    }
    tcc_i2c_update_irq(s);
}

static const MemoryRegionOps controller_ops = {
    .read = controller_read,
    .write = controller_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_i2c_reset(DeviceState *dev)
{
    TccI2C *s = TCC_I2C(dev);

    memset(s->words, 0, sizeof(s->words));
    memset(s->tr1_words, 0, sizeof(s->tr1_words));
    memset(s->port_words, 0, sizeof(s->port_words));
    tcc_i2c_update_irq(s);
}

static int tcc_i2c_post_load(void *opaque, int version)
{
    tcc_i2c_update_irq(opaque);
    return 0;
}

static const VMStateDescription tcc_i2c_vmstate = {
    .name = TYPE_TCC_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = tcc_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(words, TccI2C, TCC_I2C_BUSES * TCC_I2C_WORDS),
        VMSTATE_UINT32_ARRAY(tr1_words, TccI2C, TCC_I2C_BUSES),
        VMSTATE_UINT32_ARRAY(port_words, TccI2C, 4),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_i2c_init(Object *obj)
{
    TccI2C *s = TCC_I2C(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    for (unsigned i = 0; i < TCC_I2C_BUSES; i++) {
        TccI2CWindow *w = &s->controllers[i];

        w->owner = s;
        w->bus = i;
        memory_region_init_io(&w->regs, obj, &controller_ops, w,
                              "tcc.i2c-controller", 0x1c);
        sysbus_init_mmio(sbd, &w->regs);
        memory_region_init_io(&s->tr1[i], obj, &storage_ops, &s->tr1_words[i],
                              "tcc.i2c-tr1", 4);
        sysbus_init_mmio(sbd, &s->tr1[i]);
    }
    memory_region_init_io(&s->port_cfg, obj, &storage_ops, s->port_words,
                          "tcc.i2c-port-cfg", 0x10);
    sysbus_init_mmio(sbd, &s->port_cfg);
    for (unsigned i = 0; i < TCC_I2C_IRQS; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
}

static void tcc_i2c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_i2c_reset);
    dc->vmsd = &tcc_i2c_vmstate;
    dc->desc = "TCC803x I2C masters, no slaves attached";
}

static const TypeInfo tcc_i2c_type = {
    .name = TYPE_TCC_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccI2C),
    .instance_init = tcc_i2c_init,
    .class_init = tcc_i2c_class_init,
};

static void tcc_i2c_register(void)
{
    type_register_static(&tcc_i2c_type);
}
type_init(tcc_i2c_register)
