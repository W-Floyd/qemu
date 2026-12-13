/*
 * CAN host endpoint: a character device carrying frames as text
 * e200 fork only. Written with AI assistance; under
 * docs/devel/code-provenance.rst it must never be submitted to upstream QEMU.
 *
 * can-host-socketcan needs Linux. This joins a can-bus to a chardev (a Unix
 * socket, say) instead, one classical frame per line in the can-utils
 * compact form, as can-host-candump writes it: 3 hex digits for a standard
 * identifier or 8 for an extended one, '#', then up to 8 data bytes in hex.
 * Every frame on the bus is written out; a line read in is sent on the bus.
 * A line that does not parse is dropped with a warning, as are remote, error
 * and CAN FD frames, which this form does not carry here.
 *
 *   -object can-bus,id=canbus0
 *   -chardev socket,id=can0,path=/tmp/can0.sock,server=on,wait=off
 *   -object can-host-chardev,id=canhost0,canbus=canbus0,chardev=can0
 *
 * Copyright (c) 2026 the e200 fork authors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "chardev/char-fe.h"
#include "chardev/char.h"
#include "net/can_emu.h"
#include "net/can_host.h"

#define TYPE_CAN_HOST_CHARDEV "can-host-chardev"
OBJECT_DECLARE_SIMPLE_TYPE(CanHostChardev, CAN_HOST_CHARDEV)

/* "1FFFFFFF#" plus 16 hex digits */
#define CAN_LINE_MAX 32

struct CanHostChardev {
    CanHostState parent;
    char *chardev_id;
    CharFrontend chr;
    char line[CAN_LINE_MAX + 1];
    size_t len;
    bool overlong;
};

static bool can_chardev_parse(const char *s, qemu_can_frame *f)
{
    const char *hash = strchr(s, '#');
    size_t idlen, datalen;
    uint64_t id;

    if (!hash) {
        return false;
    }
    idlen = hash - s;
    datalen = strlen(hash + 1);
    if ((idlen != 3 && idlen != 8) || datalen % 2 || datalen > 16) {
        return false;
    }
    memset(f, 0, sizeof(*f));
    {
        g_autofree char *ids = g_strndup(s, idlen);

        if (qemu_strtou64(ids, NULL, 16, &id) < 0 ||
            id > (idlen == 3 ? QEMU_CAN_SFF_MASK : QEMU_CAN_EFF_MASK)) {
            return false;
        }
    }
    f->can_id = id | (idlen == 8 ? QEMU_CAN_EFF_FLAG : 0);
    f->can_dlc = datalen / 2;
    for (size_t i = 0; i < f->can_dlc; i++) {
        char byte[3] = { hash[1 + 2 * i], hash[2 + 2 * i], 0 };
        uint64_t b;

        if (!g_ascii_isxdigit(byte[0]) || !g_ascii_isxdigit(byte[1]) ||
            qemu_strtou64(byte, NULL, 16, &b) < 0) {
            return false;
        }
        f->data[i] = b;
    }
    return true;
}

static void can_chardev_line(CanHostChardev *c)
{
    CanHostState *ch = CAN_HOST(c);
    qemu_can_frame f;

    c->line[c->len] = 0;
    if (c->len == 0) {
        return;
    }
    if (!can_chardev_parse(c->line, &f)) {
        warn_report("can-host-chardev: dropped line '%s'", c->line);
        return;
    }
    if (ch->bus) {
        can_bus_client_send(&ch->bus_client, &f, 1);
    }
}

static int can_chardev_can_read(void *opaque)
{
    return CAN_LINE_MAX;
}

static void can_chardev_read(void *opaque, const uint8_t *buf, int size)
{
    CanHostChardev *c = opaque;

    for (int i = 0; i < size; i++) {
        char ch = buf[i];

        if (ch == '\n' || ch == '\r') {
            if (!c->overlong) {
                can_chardev_line(c);
            }
            c->len = 0;
            c->overlong = false;
        } else if (c->len < CAN_LINE_MAX) {
            c->line[c->len++] = ch;
        } else {
            c->overlong = true;
        }
    }
}

static bool can_chardev_can_receive(CanBusClientState *client)
{
    return true;
}

static ssize_t can_chardev_receive(CanBusClientState *client,
                                   const qemu_can_frame *frames,
                                   size_t frames_cnt)
{
    CanHostState *ch = container_of(client, CanHostState, bus_client);
    CanHostChardev *c = CAN_HOST_CHARDEV(ch);

    for (size_t n = 0; n < frames_cnt; n++) {
        const qemu_can_frame *f = &frames[n];
        GString *s;

        if (f->flags & QEMU_CAN_FRMF_TYPE_FD ||
            f->can_id & (QEMU_CAN_ERR_FLAG | QEMU_CAN_RTR_FLAG)) {
            continue;
        }
        s = g_string_new(NULL);
        if (f->can_id & QEMU_CAN_EFF_FLAG) {
            g_string_append_printf(s, "%08X#", f->can_id & QEMU_CAN_EFF_MASK);
        } else {
            g_string_append_printf(s, "%03X#", f->can_id & QEMU_CAN_SFF_MASK);
        }
        for (int i = 0; i < MIN(f->can_dlc, 8); i++) {
            g_string_append_printf(s, "%02X", f->data[i]);
        }
        g_string_append_c(s, '\n');
        qemu_chr_fe_write(&c->chr, (const uint8_t *)s->str, s->len);
        g_string_free(s, true);
    }
    return frames_cnt;
}

static CanBusClientInfo can_chardev_bus_client_info = {
    .can_receive = can_chardev_can_receive,
    .receive = can_chardev_receive,
};

static void can_chardev_connect(CanHostState *ch, Error **errp)
{
    CanHostChardev *c = CAN_HOST_CHARDEV(ch);
    Chardev *chr;

    if (!c->chardev_id) {
        error_setg(errp, "'chardev' property not set");
        return;
    }
    chr = qemu_chr_find(c->chardev_id);
    if (!chr) {
        error_setg(errp, "chardev '%s' not found", c->chardev_id);
        return;
    }
    if (!qemu_chr_fe_init(&c->chr, chr, errp)) {
        return;
    }
    qemu_chr_fe_set_handlers(&c->chr, can_chardev_can_read, can_chardev_read,
                             NULL, NULL, c, NULL, true);
    ch->bus_client.info = &can_chardev_bus_client_info;
}

static void can_chardev_disconnect(CanHostState *ch)
{
    qemu_chr_fe_deinit(&CAN_HOST_CHARDEV(ch)->chr, false);
}

static char *can_chardev_get_chardev(Object *obj, Error **errp)
{
    return g_strdup(CAN_HOST_CHARDEV(obj)->chardev_id);
}

static void can_chardev_set_chardev(Object *obj, const char *value,
                                    Error **errp)
{
    CanHostChardev *c = CAN_HOST_CHARDEV(obj);

    g_free(c->chardev_id);
    c->chardev_id = g_strdup(value);
}

static void can_chardev_finalize(Object *obj)
{
    g_free(CAN_HOST_CHARDEV(obj)->chardev_id);
}

static void can_chardev_class_init(ObjectClass *klass, const void *data)
{
    CanHostClass *chc = CAN_HOST_CLASS(klass);

    object_class_property_add_str(klass, "chardev", can_chardev_get_chardev,
                                  can_chardev_set_chardev);
    chc->connect = can_chardev_connect;
    chc->disconnect = can_chardev_disconnect;
}

static const TypeInfo can_chardev_info = {
    .parent = TYPE_CAN_HOST,
    .name = TYPE_CAN_HOST_CHARDEV,
    .instance_size = sizeof(CanHostChardev),
    .class_init = can_chardev_class_init,
    .instance_finalize = can_chardev_finalize,
};

static void can_chardev_register_types(void)
{
    type_register_static(&can_chardev_info);
}
type_init(can_chardev_register_types);
