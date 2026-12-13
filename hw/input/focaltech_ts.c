/* SPDX-License-Identifier: GPL-2.0-or-later */
/* FocalTech touch controller (FT-series, I2C), fed from the host pointer as
 * one finger.
 *
 * 8-bit register addresses that auto-increment. The report the Linux
 * focaltech_touch driver reads in one burst from register 0:
 *   0x00 device mode (0 = working), 0x01 gesture, 0x02 point count (low
 *   nibble), then 6 bytes per point from 0x03: event << 6 | x[11:8], x[7:0],
 *   id << 4 | y[11:8], y[7:0], weight, area << 4.
 * Events are 0 down, 1 up, 2 contact; an id above 9 ends the list. The
 * chip-id pair (0xa3, 0x9f) must match the driver's table. 0x91 counts scan
 * frames (100 Hz here): the driver's ESD check resets the chip when it
 * stalls. Everything else is storage.
 *
 * "int" is the active-low interrupt line: idle high, low from a new report
 * until the host reads it or the next scan frame, so a slow host still sees
 * the line whether it takes it as a level or an edge. Reset is not
 * modelled. */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "ui/input.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_FOCALTECH_TS "focaltech-ts"
OBJECT_DECLARE_SIMPLE_TYPE(FocaltechTsState, FOCALTECH_TS)

#define FTS_REG_POINTS      0x02
#define FTS_REG_POINT0      0x03
#define FTS_POINT_LEN       6
#define FTS_MAX_POINTS      10
#define FTS_REG_FLOW_CNT    0x91
#define FTS_FRAME_NS        (10 * SCALE_MS)
#define FTS_REG_CHIP_ID2    0x9f
#define FTS_REG_CHIP_ID     0xa3
#define FTS_EVENT_DOWN      0
#define FTS_EVENT_UP        1
#define FTS_EVENT_CONTACT   2

struct FocaltechTsState {
    I2CSlave parent_obj;
    uint8_t regs[256];
    uint8_t addr;
    bool addr_set;
    qemu_irq irq;
    QEMUTimer *pulse;
    QemuInputHandlerState *input;

    /* Pointer state from the host, latched by sync */
    int x, y;
    bool pressed, was_pressed;

    uint8_t chip_id, chip_id2;
    uint16_t width, height;
};

static void fts_report(FocaltechTsState *s)
{
    uint8_t *p = &s->regs[FTS_REG_POINT0];
    uint8_t event;

    if (!s->pressed && !s->was_pressed) {
        return;
    }
    event = !s->pressed ? FTS_EVENT_UP :
            s->was_pressed ? FTS_EVENT_CONTACT : FTS_EVENT_DOWN;
    s->was_pressed = s->pressed;
    trace_focaltech_ts_report(event, s->x, s->y);

    memset(p, 0xff, FTS_POINT_LEN * FTS_MAX_POINTS);
    s->regs[0] = 0;
    s->regs[1] = 0;
    s->regs[FTS_REG_POINTS] = s->pressed;
    p[0] = event << 6 | (s->x >> 8 & 0x0f);
    p[1] = s->x;
    p[2] = 0 << 4 | (s->y >> 8 & 0x0f);
    p[3] = s->y;
    p[4] = s->pressed ? 0x3f : 0;
    p[5] = s->pressed ? 0x10 : 0;

    qemu_irq_lower(s->irq);
    timer_mod(s->pulse, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FTS_FRAME_NS);
}

static void fts_pulse_end(void *opaque)
{
    qemu_irq_raise(((FocaltechTsState *)opaque)->irq);
}

static void fts_input_event(DeviceState *dev, QemuConsole *src,
                            QemuInputEvent *evt)
{
    FocaltechTsState *s = FOCALTECH_TS(dev);

    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        if (evt->abs.axis == INPUT_AXIS_X) {
            s->x = qemu_input_scale_axis(evt->abs.value, INPUT_EVENT_ABS_MIN,
                                         INPUT_EVENT_ABS_MAX, 0,
                                         s->width - 1);
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->y = qemu_input_scale_axis(evt->abs.value, INPUT_EVENT_ABS_MIN,
                                         INPUT_EVENT_ABS_MAX, 0,
                                         s->height - 1);
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.button == INPUT_BUTTON_LEFT) {
            s->pressed = evt->btn.down;
        }
        break;
    default:
        break;
    }
}

static void fts_input_sync(DeviceState *dev)
{
    fts_report(FOCALTECH_TS(dev));
}

static const QemuInputHandler fts_input_handler = {
    .name  = "FocalTech touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = fts_input_event,
    .sync  = fts_input_sync,
};

static int fts_event(I2CSlave *i2c, enum i2c_event event)
{
    FocaltechTsState *s = FOCALTECH_TS(i2c);

    if (event == I2C_START_SEND) {
        s->addr_set = false;
    }
    return 0;
}

static int fts_send(I2CSlave *i2c, uint8_t data)
{
    FocaltechTsState *s = FOCALTECH_TS(i2c);

    if (!s->addr_set) {
        s->addr = data;
        s->addr_set = true;
    } else {
        s->regs[s->addr++] = data;
    }
    return 0;
}

static uint8_t fts_recv(I2CSlave *i2c)
{
    FocaltechTsState *s = FOCALTECH_TS(i2c);

    if (s->addr == FTS_REG_FLOW_CNT) {
        s->regs[s->addr] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) /
                           FTS_FRAME_NS;
    }
    if (s->addr == FTS_REG_POINTS && timer_pending(s->pulse)) {
        timer_del(s->pulse);
        qemu_irq_raise(s->irq);
    }
    trace_focaltech_ts_read(s->addr, s->regs[s->addr]);
    return s->regs[s->addr++];
}

static void fts_reset(DeviceState *dev)
{
    FocaltechTsState *s = FOCALTECH_TS(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(&s->regs[FTS_REG_POINT0], 0xff, FTS_POINT_LEN * FTS_MAX_POINTS);
    s->regs[FTS_REG_CHIP_ID] = s->chip_id;
    s->regs[FTS_REG_CHIP_ID2] = s->chip_id2;
    s->addr = 0;
    s->addr_set = false;
    s->was_pressed = false;
    timer_del(s->pulse);
    qemu_irq_raise(s->irq);
}

static void fts_realize(DeviceState *dev, Error **errp)
{
    FocaltechTsState *s = FOCALTECH_TS(dev);

    s->pulse = timer_new_ns(QEMU_CLOCK_VIRTUAL, fts_pulse_end, s);
    s->input = qemu_input_handler_register(dev, &fts_input_handler);
    qemu_input_handler_activate(s->input);
}

static void fts_init(Object *obj)
{
    qdev_init_gpio_out_named(DEVICE(obj), &FOCALTECH_TS(obj)->irq, "int", 1);
}

static const VMStateDescription fts_vmstate = {
    .name = TYPE_FOCALTECH_TS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, FocaltechTsState),
        VMSTATE_UINT8_ARRAY(regs, FocaltechTsState, 256),
        VMSTATE_UINT8(addr, FocaltechTsState),
        VMSTATE_BOOL(addr_set, FocaltechTsState),
        VMSTATE_TIMER_PTR(pulse, FocaltechTsState),
        VMSTATE_INT32(x, FocaltechTsState),
        VMSTATE_INT32(y, FocaltechTsState),
        VMSTATE_BOOL(pressed, FocaltechTsState),
        VMSTATE_BOOL(was_pressed, FocaltechTsState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property fts_properties[] = {
    DEFINE_PROP_UINT8("chip-id", FocaltechTsState, chip_id, 0x72),
    DEFINE_PROP_UINT8("chip-id2", FocaltechTsState, chip_id2, 0x51),
    DEFINE_PROP_UINT16("width", FocaltechTsState, width, 1920),
    DEFINE_PROP_UINT16("height", FocaltechTsState, height, 720),
};

static void fts_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    dc->realize = fts_realize;
    device_class_set_legacy_reset(dc, fts_reset);
    dc->vmsd = &fts_vmstate;
    device_class_set_props(dc, fts_properties);
    dc->desc = "FocalTech touch controller";
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    sc->event = fts_event;
    sc->send = fts_send;
    sc->recv = fts_recv;
}

static const TypeInfo fts_type = {
    .name = TYPE_FOCALTECH_TS,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(FocaltechTsState),
    .instance_init = fts_init,
    .class_init = fts_class_init,
};

static void fts_register(void)
{
    type_register_static(&fts_type);
}
type_init(fts_register)
