/*
 * Telechips TCC803x Cortex-M4 subsystem configuration
 *
 * Three words at 0x19100010: the mailbox interrupt mask (+0x0), the M4's
 * bus-clock enables (+0x4) and its reset (+0x8), where bit 1 (POR) and bit 2
 * (SYS) hold the core in reset while either is set (TCC803x
 * structures_cm4.h). The reset leaves it asserted; the secure monitor
 * releases the M4 onto the HSM image and LK later resets it onto the
 * early-camera image. "reset" follows that state.
 *
 * Ported from a model published under the same licence.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_TCC_CM4_CONFIG "tcc-cm4-config"
OBJECT_DECLARE_SIMPLE_TYPE(TccCm4ConfigState, TCC_CM4_CONFIG)

#define A_IRQ_MASK  0x0
#define A_HCLK      0x4
#define A_RESET     0x8
#define RESET_HELD  0x6     /* POR | SYS */

struct TccCm4ConfigState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t words[3];
    qemu_irq reset;
};

static uint64_t tcc_cm4_config_read(void *opaque, hwaddr off, unsigned size)
{
    TccCm4ConfigState *s = opaque;

    return s->words[off / 4];
}

static void tcc_cm4_config_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size)
{
    TccCm4ConfigState *s = opaque;

    s->words[off / 4] = val;
    if (off == A_RESET) {
        qemu_set_irq(s->reset, (val & RESET_HELD) != 0);
    }
}

static const MemoryRegionOps tcc_cm4_config_ops = {
    .read = tcc_cm4_config_read,
    .write = tcc_cm4_config_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_cm4_config_reset(DeviceState *dev)
{
    TccCm4ConfigState *s = TCC_CM4_CONFIG(dev);

    memset(s->words, 0, sizeof(s->words));
    s->words[A_RESET / 4] = 0xffffffff;
    qemu_set_irq(s->reset, 1);
}

static const VMStateDescription tcc_cm4_config_vmstate = {
    .name = TYPE_TCC_CM4_CONFIG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(words, TccCm4ConfigState, 3),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_cm4_config_init(Object *obj)
{
    TccCm4ConfigState *s = TCC_CM4_CONFIG(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_cm4_config_ops, s,
                          TYPE_TCC_CM4_CONFIG, sizeof(s->words));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->reset, "reset", 1);
}

static void tcc_cm4_config_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_cm4_config_reset);
    dc->vmsd = &tcc_cm4_config_vmstate;
    dc->desc = "TCC803x Cortex-M4 configuration and reset";
}

static const TypeInfo tcc_cm4_config_info = {
    .name = TYPE_TCC_CM4_CONFIG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccCm4ConfigState),
    .instance_init = tcc_cm4_config_init,
    .class_init = tcc_cm4_config_class_init,
};

static void tcc_cm4_config_register(void)
{
    type_register_static(&tcc_cm4_config_info);
}
type_init(tcc_cm4_config_register)
