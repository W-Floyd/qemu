/*
 * Board switch monitor on SPI, as an MPC5607B body/head-unit controller
 * reads it. The part is not identified; this is the contract its firmware
 * relies on. Every 32-bit frame, whatever the command shifted in, shifts
 * out the input word: switch inputs in bits 24..1 and odd parity over the
 * frame in bit 0, most significant byte first, one byte per SPI transfer
 * while chip select stays asserted. Deasserting chip select starts the next
 * frame. The first reply byte is at most 1, which the firmware checks.
 *
 * "inputs" is the switch word (bits 24..1; bit 0 and bits 31..25 are
 * ignored). It can be changed while the machine runs (qom-set).
 *
 * e200 fork only. Written with AI assistance; under
 * docs/devel/code-provenance.rst it must never be submitted to upstream QEMU.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_SPI_SWITCH_MONITOR "spi-switch-monitor"
OBJECT_DECLARE_SIMPLE_TYPE(SpiSwitchMonitor, SPI_SWITCH_MONITOR)

#define SWMON_INPUT_MASK 0x01fffffeu

struct SpiSwitchMonitor {
    SSIPeripheral parent_obj;
    uint32_t inputs;
    uint32_t frame;     /* the word being shifted out */
    uint8_t pos;        /* bytes of it already sent */
};

static uint32_t swmon_word(uint32_t inputs)
{
    uint32_t w = inputs & SWMON_INPUT_MASK;

    return w | (~ctpop32(w) & 1);
}

static uint32_t swmon_transfer(SSIPeripheral *dev, uint32_t val)
{
    SpiSwitchMonitor *s = SPI_SWITCH_MONITOR(dev);
    uint32_t b;

    if (s->pos == 0) {
        s->frame = swmon_word(s->inputs);
    }
    b = s->pos < 4 ? (s->frame >> (24 - 8 * s->pos)) & 0xff : 0;
    s->pos++;
    return b;
}

/* @level is the line's; chip select is active low */
static int swmon_set_cs(SSIPeripheral *dev, bool level)
{
    if (level) {
        SPI_SWITCH_MONITOR(dev)->pos = 0;
    }
    return 0;
}

static void swmon_get_inputs(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SPI_SWITCH_MONITOR(obj)->inputs, errp);
}

static void swmon_set_inputs(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    uint32_t value;

    if (visit_type_uint32(v, name, &value, errp)) {
        SPI_SWITCH_MONITOR(obj)->inputs = value & SWMON_INPUT_MASK;
    }
}

static void swmon_realize(SSIPeripheral *dev, Error **errp)
{
}

static const VMStateDescription swmon_vmstate = {
    .name = TYPE_SPI_SWITCH_MONITOR,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, SpiSwitchMonitor),
        VMSTATE_UINT32(inputs, SpiSwitchMonitor),
        VMSTATE_UINT32(frame, SpiSwitchMonitor),
        VMSTATE_UINT8(pos, SpiSwitchMonitor),
        VMSTATE_END_OF_LIST()
    },
};

static void swmon_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(oc);

    k->realize = swmon_realize;
    k->transfer = swmon_transfer;
    k->set_cs = swmon_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    dc->vmsd = &swmon_vmstate;
    dc->desc = "Board switch monitor on SPI";
    object_class_property_add(oc, "inputs", "uint32", NULL, swmon_get_inputs,
                              swmon_set_inputs, NULL, NULL);
}

static const TypeInfo swmon_info = {
    .name          = TYPE_SPI_SWITCH_MONITOR,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(SpiSwitchMonitor),
    .class_init    = swmon_class_init,
};

static void swmon_register(void)
{
    type_register_static(&swmon_info);
}
type_init(swmon_register)
