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
 * to the vehicle microcontroller.
 *
 * Board wiring of the main banks (A, B, C, ... at 0x40 apart; GPSD0 and
 * GPSD1 are the ninth and tenth, "i" and "j"), for pins not driven as
 * outputs: "pins-high" lists inputs that read 1 ("b24,b16"), "pin-follows"
 * inputs that read another pin's driven level ("b13=b11"), and the named
 * inputs "pin" (bank * 32 + bit) let a device drive one. Every other DATA
 * bit reads back what was stored.
 *
 * EINTSEL (+0x280, four words) gives each of the 16 external interrupts a
 * source pin, one byte each, numbered as in pinctrl-tcc803x.c's extintr[]
 * (the 3.18 kernel writes 190, GPSD1[9], so all eight bits count).
 * The named outputs "eint" carry the source pin's level; polarity is the
 * interrupt controller's business. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "qapi/error.h"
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
    qemu_irq eint[16];
    uint16_t eint_level;

#define TCC_GPIO_BANKS      (0x300 / 0x40)
#define TCC_GPIO_FOLLOWS    8
    char *pins_high_str;
    char *pin_follows_str;
    /* Input pins something outside drives, and their levels */
    uint32_t ext_mask[TCC_GPIO_BANKS];
    uint32_t ext_level[TCC_GPIO_BANKS];
    struct { uint8_t dst, src; } follows[TCC_GPIO_FOLLOWS];
    unsigned n_follows;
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

#define TCC_EINTSEL 0x280

static void eint_update(TccGpio *s);

static void main_gpio_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    TccGpio *s = opaque;

    s->gpio_words[offset / 4] = value;
    if (offset == 0x00 || offset == 0x04) {
        gpa_update(s);
    }
    eint_update(s);
}

static void bank_gpio_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    TccGpio *s = opaque;

    s->bank_words[offset / 4] = value;
    eint_update(s);
}

static uint64_t bank_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((TccGpio *)opaque)->bank_words[offset / 4];
}

/* A pin as bank * 32 + bit */
static bool tcc_gpio_parse_pin(const char *str, uint8_t *pin)
{
    char bank = g_ascii_tolower(str[0]);
    char *end;
    unsigned long bit;

    if (bank < 'a' || bank >= 'a' + TCC_GPIO_BANKS) {
        return false;
    }
    bit = strtoul(str + 1, &end, 10);
    if (end == str + 1 || *end || bit > 31) {
        return false;
    }
    *pin = (bank - 'a') * 32 + bit;
    return true;
}

static uint64_t main_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    TccGpio *s = opaque;
    uint32_t v = s->gpio_words[offset / 4];
    unsigned bank = offset / 0x40;
    uint32_t oe;

    if (offset % 0x40) {
        return v;
    }
    oe = s->gpio_words[bank * 0x10 + 1];
    v = (v & ~(s->ext_mask[bank] & ~oe)) | (s->ext_level[bank] & ~oe);
    for (unsigned i = 0; i < s->n_follows; i++) {
        unsigned db = s->follows[i].dst / 32, sb = s->follows[i].src / 32;
        uint32_t dbit = 1u << (s->follows[i].dst % 32);
        uint32_t sbit = 1u << (s->follows[i].src % 32);

        if (db == bank && !(oe & dbit)) {
            bool level = s->gpio_words[sb * 0x10] & s->gpio_words[sb * 0x10 + 1]
                         & sbit;
            v = (v & ~dbit) | (level ? dbit : 0);
        }
    }
    return v;
}

/* EINTSEL source numbers, from pinctrl-tcc803x.c: runs of consecutive pins
 * of one bank, by bank offset from the pinctrl base. 165 is the RTC. */
static const struct { uint8_t first, count; uint16_t bank; } eint_src[] = {
    {   1, 32, 0x000 }, {  33, 29, 0x040 }, {  62, 30, 0x080 },
    {  92, 20, 0x100 }, { 112, 11, 0x180 }, { 123, 12, 0x640 },
    { 135, 30, 0x6c0 }, { 166, 15, 0x200 }, { 181, 11, 0x240 },
    { 192, 10, 0x600 },
};

static bool eint_source_level(TccGpio *s, unsigned sel)
{
    for (unsigned i = 0; i < ARRAY_SIZE(eint_src); i++) {
        unsigned bit = sel - eint_src[i].first;
        uint16_t bank = eint_src[i].bank;

        if (sel < eint_src[i].first || bit >= eint_src[i].count) {
            continue;
        }
        if (bank < 0x300) {
            return (main_gpio_read(s, bank, 4) >> bit) & 1;
        }
        return (s->bank_words[(bank - 0x600) / 4] >> bit) & 1;
    }
    return false;
}

static void eint_update(TccGpio *s)
{
    const uint8_t *sel = (const uint8_t *)&s->gpio_words[TCC_EINTSEL / 4];

    for (unsigned n = 0; n < 16; n++) {
        bool level = eint_source_level(s, sel[n]);

        if (level != ((s->eint_level >> n) & 1)) {
            s->eint_level ^= 1u << n;
            qemu_set_irq(s->eint[n], level);
        }
    }
}

static void tcc_gpio_pin_in(void *opaque, int pin, int level)
{
    TccGpio *s = opaque;
    uint32_t bit = 1u << (pin % 32);

    s->ext_mask[pin / 32] |= bit;
    s->ext_level[pin / 32] = (s->ext_level[pin / 32] & ~bit) |
                             (level ? bit : 0);
    eint_update(s);
}

static const MemoryRegionOps main_gpio_ops = {
    .read = main_gpio_read,
    .write = main_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps bank_gpio_ops = {
    .read = bank_gpio_read,
    .write = bank_gpio_write,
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
    eint_update(s);
}

static const VMStateDescription tcc_gpio_vmstate = {
    .name = TYPE_TCC_GPIO,
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(gpio_words, TccGpio, 0x300 / 4),
        VMSTATE_UINT32_ARRAY(pmgpio_words, TccGpio, 0x100 / 4),
        VMSTATE_UINT32_ARRAY(bank_words, TccGpio, 0x100 / 4),
        VMSTATE_UINT32_V(gpa_level, TccGpio, 2),
        VMSTATE_UINT16_V(eint_level, TccGpio, 3),
        VMSTATE_UINT32_ARRAY_V(ext_mask, TccGpio, TCC_GPIO_BANKS, 3),
        VMSTATE_UINT32_ARRAY_V(ext_level, TccGpio, TCC_GPIO_BANKS, 3),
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
    memory_region_init_io(&s->bank_regs, obj, &bank_gpio_ops, s,
                          "tcc.gpio-banks", 0x100);
    sysbus_init_mmio(sbd, &s->bank_regs);
    qdev_init_gpio_out_named(DEVICE(obj), s->gpa, "gpa", 32);
    qdev_init_gpio_out_named(DEVICE(obj), s->eint, "eint", 16);
    qdev_init_gpio_in_named(DEVICE(obj), tcc_gpio_pin_in, "pin",
                            TCC_GPIO_BANKS * 32);
}

static void tcc_gpio_realize(DeviceState *dev, Error **errp)
{
    TccGpio *s = TCC_GPIO(dev);
    g_auto(GStrv) high = g_strsplit(s->pins_high_str ?: "", ",", -1);
    g_auto(GStrv) follows = g_strsplit(s->pin_follows_str ?: "", ",", -1);
    uint8_t pin, src;

    for (char **p = high; *p; p++) {
        if (!**p) {
            continue;
        }
        if (!tcc_gpio_parse_pin(*p, &pin)) {
            error_setg(errp, "tcc-gpio: pins-high: bad pin '%s'", *p);
            return;
        }
        s->ext_mask[pin / 32] |= 1u << (pin % 32);
        s->ext_level[pin / 32] |= 1u << (pin % 32);
    }
    for (char **p = follows; *p; p++) {
        g_auto(GStrv) pair = NULL;

        if (!**p) {
            continue;
        }
        pair = g_strsplit(*p, "=", 2);
        if (!pair[1] || !tcc_gpio_parse_pin(pair[0], &pin) ||
            !tcc_gpio_parse_pin(pair[1], &src) ||
            s->n_follows == TCC_GPIO_FOLLOWS) {
            error_setg(errp, "tcc-gpio: pin-follows: bad entry '%s'", *p);
            return;
        }
        s->follows[s->n_follows].dst = pin;
        s->follows[s->n_follows++].src = src;
    }
}

static const Property tcc_gpio_properties[] = {
    DEFINE_PROP_STRING("pins-high", TccGpio, pins_high_str),
    DEFINE_PROP_STRING("pin-follows", TccGpio, pin_follows_str),
};

static void tcc_gpio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = tcc_gpio_realize;
    device_class_set_props(dc, tcc_gpio_properties);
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
