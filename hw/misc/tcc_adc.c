/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence; its register
 * knowledge is kept intact. */
/* ADC: two storage windows with synchronous completion for AIN0..6.
 * The vendor platform/tcc803x/adc.c and the kernel's tcc_adc.c both select
 * a channel in SMP_CMD[9:0] at +0x00, poll DONE at bit 31 of the same word,
 * then read DATA0[11:0] at +0x80. Only one-hot AIN0..6 requests complete;
 * anything else is left pending, and every other word is plain storage.
 * There is no analogue timing, DMA or interrupt engine here, and the reset
 * values are a post-boot profile rather than silicon reset state. The
 * per-channel samples are board straps, so they are properties. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "qom/object.h"

#define TYPE_TCC_ADC "tcc-adc"
OBJECT_DECLARE_SIMPLE_TYPE(TccAdc, TCC_ADC)

struct TccAdc {
    SysBusDevice parent_obj;
    MemoryRegion adc_regs, clock_regs;
    uint32_t adc_words[0xac / 4];
    uint32_t clock_words[1];
    uint32_t board_adc[4];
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

static uint64_t adc_read(void *opaque, hwaddr offset, unsigned size)
{
    return storage_read(((TccAdc *)opaque)->adc_words, offset, size);
}

static void adc_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    TccAdc *s = opaque;
    uint32_t channels = value & 0x3ff;

    if (offset == 0 && channels) {
        /* A fresh request must not inherit DONE from the last conversion.
         * Completing at once is a functional profile, not silicon latency;
         * DATA0 stays writable storage between requests. */
        value &= ~0x80000000u;
        if (is_power_of_2(channels) && channels <= 64) {
            uint32_t sample = s->board_adc[0];

            if (channels >= 4 && channels <= 32) {
                sample = s->board_adc[ctz32(channels) - 2];
            }
            s->adc_words[0x80 / 4] =
                (s->adc_words[0x80 / 4] & ~0xfffu) | (sample & 0xfff);
            value |= 0x80000000u;
        }
    }
    s->adc_words[offset / 4] = value;
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read,
    .write = adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps storage_ops = {
    .read = storage_read,
    .write = storage_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_adc_reset(DeviceState *dev)
{
    TccAdc *s = TCC_ADC(dev);

    memset(s->adc_words, 0, sizeof(s->adc_words));
    s->adc_words[0] = 0x80100001;
    s->adc_words[0x80 / 4] = 0x000003b6;
    s->clock_words[0] = 0xe5000000;
}

static const VMStateDescription tcc_adc_vmstate = {
    .name = TYPE_TCC_ADC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(adc_words, TccAdc, 0xac / 4),
        VMSTATE_UINT32_ARRAY(clock_words, TccAdc, 1),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_adc_init(Object *obj)
{
    TccAdc *s = TCC_ADC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->adc_regs, obj, &adc_ops, s, "tcc.adc", 0xac);
    sysbus_init_mmio(sbd, &s->adc_regs);
    memory_region_init_io(&s->clock_regs, obj, &storage_ops, s->clock_words,
                          "tcc.adc-clock", 4);
    sysbus_init_mmio(sbd, &s->clock_regs);
}

/* AIN0/6 share one strap word; AIN2..5 are the four board channels. */
static const Property tcc_adc_properties[] = {
    DEFINE_PROP_UINT32("board-adc-main", TccAdc, board_adc[0], 0xba9),
    DEFINE_PROP_UINT32("board-adc-hw", TccAdc, board_adc[1], 0xba7),
    DEFINE_PROP_UINT32("board-adc-lcd", TccAdc, board_adc[2], 0xb05),
    DEFINE_PROP_UINT32("board-adc-bt", TccAdc, board_adc[3], 0x176),
};

static void tcc_adc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_adc_reset);
    dc->vmsd = &tcc_adc_vmstate;
    device_class_set_props(dc, tcc_adc_properties);
    dc->desc = "TCC803x ADC, synchronous AIN0..6 completion";
}

static const TypeInfo tcc_adc_type = {
    .name = TYPE_TCC_ADC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccAdc),
    .instance_init = tcc_adc_init,
    .class_init = tcc_adc_class_init,
};

static void tcc_adc_register(void)
{
    type_register_static(&tcc_adc_type);
}
type_init(tcc_adc_register)
