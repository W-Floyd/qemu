/*
 * I2C slave with a 16-bit (or 8-bit) register address and 8-bit registers
 *
 * The register layout of serdes parts such as Maxim's GMSL2 serializers and
 * deserializers ("addr-bytes" 1 for parts with an 8-bit register address):
 * a write sends the register address big-endian, then data
 * bytes stored from there on with auto-increment; a read returns bytes from
 * the current address on. There is no behaviour beyond storage: "regs"
 * seeds registers ("0x01c9=0xe1,0x0022=0x00") with the values the real part
 * reports, and "trace" logs every access under -d unimp, tagged with "name",
 * to learn what a driver expects.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_I2C_REGFILE16 "i2c-regfile16"
OBJECT_DECLARE_SIMPLE_TYPE(I2CRegfile16State, I2C_REGFILE16)

struct I2CRegfile16State {
    I2CSlave parent_obj;
    uint8_t regs[65536];
    uint8_t seed[65536];
    uint16_t addr;
    uint8_t addr_bytes;     /* address bytes received in this write */
    char *name;
    char *regs_str;
    bool trace;
    uint8_t addr_len;
};

static int i2c_regfile16_event(I2CSlave *i2c, enum i2c_event event)
{
    I2CRegfile16State *s = I2C_REGFILE16(i2c);

    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
        if (s->addr_len == 1) {
            s->addr = 0;
        }
    }
    return 0;
}

static int i2c_regfile16_send(I2CSlave *i2c, uint8_t data)
{
    I2CRegfile16State *s = I2C_REGFILE16(i2c);

    if (s->addr_bytes < s->addr_len) {
        s->addr = (s->addr << 8) | data;
        s->addr_bytes++;
        return 0;
    }
    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "%s: W 0x%04x = 0x%02x\n",
                      s->name, s->addr, data);
    }
    s->regs[s->addr++] = data;
    if (s->addr_len == 1) {
        s->addr &= 0xff;
    }
    return 0;
}

static uint8_t i2c_regfile16_recv(I2CSlave *i2c)
{
    I2CRegfile16State *s = I2C_REGFILE16(i2c);
    uint8_t v = s->regs[s->addr];

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "%s: R 0x%04x = 0x%02x\n",
                      s->name, s->addr, v);
    }
    s->addr++;
    if (s->addr_len == 1) {
        s->addr &= 0xff;
    }
    return v;
}

static void i2c_regfile16_reset(DeviceState *dev)
{
    I2CRegfile16State *s = I2C_REGFILE16(dev);

    memcpy(s->regs, s->seed, sizeof(s->regs));
    s->addr = 0;
    s->addr_bytes = 0;
}

static void i2c_regfile16_realize(DeviceState *dev, Error **errp)
{
    I2CRegfile16State *s = I2C_REGFILE16(dev);
    g_auto(GStrv) items = g_strsplit(s->regs_str ?: "", ",", -1);

    if (s->addr_len != 1 && s->addr_len != 2) {
        error_setg(errp, "i2c-regfile16: addr-bytes must be 1 or 2");
        return;
    }
    if (!s->name) {
        s->name = g_strdup(TYPE_I2C_REGFILE16);
    }
    for (char **p = items; *p; p++) {
        unsigned long reg, val;
        char *end;

        if (!**p) {
            continue;
        }
        reg = strtoul(*p, &end, 0);
        if (*end != '=' || reg > 0xffff) {
            error_setg(errp, "i2c-regfile16: bad entry '%s'", *p);
            return;
        }
        val = strtoul(end + 1, &end, 0);
        if (*end || val > 0xff) {
            error_setg(errp, "i2c-regfile16: bad entry '%s'", *p);
            return;
        }
        s->seed[reg] = val;
    }
}

static const VMStateDescription i2c_regfile16_vmstate = {
    .name = TYPE_I2C_REGFILE16,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, I2CRegfile16State),
        VMSTATE_UINT8_ARRAY(regs, I2CRegfile16State, 65536),
        VMSTATE_UINT16(addr, I2CRegfile16State),
        VMSTATE_UINT8(addr_bytes, I2CRegfile16State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property i2c_regfile16_properties[] = {
    DEFINE_PROP_STRING("name", I2CRegfile16State, name),
    DEFINE_PROP_STRING("regs", I2CRegfile16State, regs_str),
    DEFINE_PROP_BOOL("trace", I2CRegfile16State, trace, false),
    DEFINE_PROP_UINT8("addr-bytes", I2CRegfile16State, addr_len, 2),
};

static void i2c_regfile16_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    dc->realize = i2c_regfile16_realize;
    device_class_set_legacy_reset(dc, i2c_regfile16_reset);
    dc->vmsd = &i2c_regfile16_vmstate;
    device_class_set_props(dc, i2c_regfile16_properties);
    dc->desc = "I2C slave with 16-bit register addressing";
    sc->event = i2c_regfile16_event;
    sc->send = i2c_regfile16_send;
    sc->recv = i2c_regfile16_recv;
}

static const TypeInfo i2c_regfile16_info = {
    .name = TYPE_I2C_REGFILE16,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(I2CRegfile16State),
    .class_init = i2c_regfile16_class_init,
};

static void i2c_regfile16_register(void)
{
    type_register_static(&i2c_regfile16_info);
}
type_init(i2c_regfile16_register)
