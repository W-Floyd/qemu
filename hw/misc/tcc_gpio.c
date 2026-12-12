/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence; its register
 * knowledge is kept intact. */
/* GPIO/pinctrl: the main bank window plus the GPSD2, GPH, GPK and GPMA
 * banks and PMGPIO, all read/write storage. Per pinctrl-tcc803x.c a bank
 * holds DATA=0x00, OE=0x04, DATA_OR=0x08, DATA_BIC=0x0c, DRIVE=0x14,
 * PULL_EN=0x1c, PULL_SEL=0x20, INPUT_EN=0x24, TYPE=0x28, SLEW=0x2c and
 * FUNC=0x30 (+4 per eight pins); PMGPIO instead has INPUT_EN=0x0c,
 * PULL_EN=0x10, PULL_SEL=0x14, DRIVE=0x18. DATA_OR and DATA_BIC are
 * separate storage here, not aliases of DATA, and DATA reads return what
 * was stored even where INPUT_EN is set: silicon would show pin levels.
 * The zero reset is a profile, not a silicon reset-state claim.
 *
 * GPIO A drives the named outputs "gpa" 0-31 with DATA & OE, updated on
 * writes to its DATA and OE words: GPA22 is the head unit's request line
 * to the vehicle microcontroller. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qom/object.h"

#define TYPE_TCC_GPIO "tcc-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(TccGpio, TCC_GPIO)

struct TccGpio {
    SysBusDevice parent_obj;
    MemoryRegion gpio_regs, pmgpio_regs, bank_regs;
    uint32_t gpio_words[0x300 / 4];
    uint32_t pmgpio_words[0x100 / 4];
    /* GPSD2=+0x600, GPH=+0x640, GPK=+0x680, GPMA=+0x6c0: one 0x40 stride
     * each, contiguous, so a single window covers all four. */
    uint32_t bank_words[0x100 / 4];
    qemu_irq gpa[32];
    uint32_t gpa_level;
};

static uint64_t gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((uint32_t *)opaque)[offset / 4];
}

static void gpio_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    ((uint32_t *)opaque)[offset / 4] = value;
}

static void gpa_update(TccGpio *s)
{
    uint32_t level = s->gpio_words[0] & s->gpio_words[1];
    uint32_t changed = level ^ s->gpa_level;

    s->gpa_level = level;
    for (unsigned i = 0; i < 32; i++) {
        if (changed & (1u << i)) {
            qemu_set_irq(s->gpa[i], (level >> i) & 1);
        }
    }
}

static void main_gpio_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    TccGpio *s = opaque;

    s->gpio_words[offset / 4] = value;
    if (offset == 0x00 || offset == 0x04) {
        gpa_update(s);
    }
}

static uint64_t main_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((TccGpio *)opaque)->gpio_words[offset / 4];
}

static const MemoryRegionOps main_gpio_ops = {
    .read = main_gpio_read,
    .write = main_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_gpio_reset(DeviceState *dev)
{
    TccGpio *s = TCC_GPIO(dev);

    memset(s->gpio_words, 0, sizeof(s->gpio_words));
    memset(s->pmgpio_words, 0, sizeof(s->pmgpio_words));
    memset(s->bank_words, 0, sizeof(s->bank_words));
    gpa_update(s);
}

static const VMStateDescription tcc_gpio_vmstate = {
    .name = TYPE_TCC_GPIO,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(gpio_words, TccGpio, 0x300 / 4),
        VMSTATE_UINT32_ARRAY(pmgpio_words, TccGpio, 0x100 / 4),
        VMSTATE_UINT32_ARRAY(bank_words, TccGpio, 0x100 / 4),
        VMSTATE_UINT32_V(gpa_level, TccGpio, 2),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_gpio_init(Object *obj)
{
    TccGpio *s = TCC_GPIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->gpio_regs, obj, &main_gpio_ops, s,
                          "tcc.gpio", 0x300);
    sysbus_init_mmio(sbd, &s->gpio_regs);
    memory_region_init_io(&s->pmgpio_regs, obj, &gpio_ops, s->pmgpio_words,
                          "tcc.pmgpio", 0x100);
    sysbus_init_mmio(sbd, &s->pmgpio_regs);
    memory_region_init_io(&s->bank_regs, obj, &gpio_ops, s->bank_words,
                          "tcc.gpio-banks", 0x100);
    sysbus_init_mmio(sbd, &s->bank_regs);
    qdev_init_gpio_out_named(DEVICE(obj), s->gpa, "gpa", 32);
}

static void tcc_gpio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_gpio_reset);
    dc->vmsd = &tcc_gpio_vmstate;
    dc->desc = "TCC803x GPIO/pinctrl storage";
}

static const TypeInfo tcc_gpio_type = {
    .name = TYPE_TCC_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccGpio),
    .instance_init = tcc_gpio_init,
    .class_init = tcc_gpio_class_init,
};

static void tcc_gpio_register(void)
{
    type_register_static(&tcc_gpio_type);
}
type_init(tcc_gpio_register)
