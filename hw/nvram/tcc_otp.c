/*
 * Telechips OTP controller
 *
 * The register layout is taken from the mask ROM's read helper: it writes a
 * byte address to ADDR, writes TCC_OTP_CMD_READ to CMD, waits for CMD to read
 * back TCC_OTP_STATUS_DONE, and then takes up to eight words from DATA0..DATA7. The
 * ROM reads each word several times and votes on the result, so reads must be
 * stable. Only the read command is known; anything else is unimplemented.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/nvram/tcc_otp.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/error-report.h"

#define REG_ERROR0  0x04
#define REG_ERROR1  0x08
#define REG_ADDR    0x10
#define REG_CMD     0x14
#define REG_DATA0   0x20

#define TCC_OTP_CMD_READ      0xf1
#define TCC_OTP_STATUS_DONE   0x10000

static void tcc_otp_read_fuses(TccOtpState *s)
{
    uint32_t base = s->addr & ~3u;

    for (int i = 0; i < TCC_OTP_DATA_WORDS; i++) {
        uint32_t off = base + i * 4;

        if (off + 4 <= s->size) {
            s->data[i] = ldl_le_p(s->fuses + off);
        } else {
            s->data[i] = 0;
        }
    }
}

static uint64_t tcc_otp_read(void *opaque, hwaddr offset, unsigned size)
{
    TccOtpState *s = opaque;

    switch (offset) {
    case REG_ERROR0:
    case REG_ERROR1:
        /* Error flags for the last operation; this model never fails one. */
        return 0;
    case REG_ADDR:
        return s->addr;
    case REG_CMD:
        return s->status;
    case REG_DATA0 ... REG_DATA0 + TCC_OTP_DATA_WORDS * 4 - 1:
        return s->data[(offset - REG_DATA0) / 4];
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-otp: read of unknown register %#" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
}

static void tcc_otp_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    TccOtpState *s = opaque;

    switch (offset) {
    case REG_ADDR:
        s->addr = value;
        break;
    case REG_CMD:
        if (value == TCC_OTP_CMD_READ) {
            tcc_otp_read_fuses(s);
            s->status = TCC_OTP_STATUS_DONE;
        } else {
            qemu_log_mask(LOG_UNIMP, "tcc-otp: command %#" PRIx64 "\n", value);
            s->status = TCC_OTP_STATUS_DONE;
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-otp: write %#" PRIx64 " to unknown register %#"
                      HWADDR_PRIx "\n", value, offset);
        break;
    }
}

static const MemoryRegionOps tcc_otp_ops = {
    .read = tcc_otp_read,
    .write = tcc_otp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void tcc_otp_reset(DeviceState *dev)
{
    TccOtpState *s = TCC_OTP(dev);

    s->addr = 0;
    s->status = 0;
    memset(s->data, 0, sizeof(s->data));
}

static void tcc_otp_realize(DeviceState *dev, Error **errp)
{
    TccOtpState *s = TCC_OTP(dev);

    if (s->size == 0) {
        error_setg(errp, "tcc-otp: size must not be zero");
        return;
    }

    s->fuses = g_malloc0(s->size);

    if (s->file) {
        gchar *contents;
        gsize len;
        GError *gerr = NULL;

        if (!g_file_get_contents(s->file, &contents, &len, &gerr)) {
            error_setg(errp, "tcc-otp: cannot read %s: %s", s->file,
                       gerr->message);
            g_error_free(gerr);
            return;
        }
        memcpy(s->fuses, contents, MIN(len, s->size));
        g_free(contents);
    }
}

static void tcc_otp_init(Object *obj)
{
    TccOtpState *s = TCC_OTP(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_otp_ops, s, TYPE_TCC_OTP,
                          TCC_OTP_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_tcc_otp = {
    .name = TYPE_TCC_OTP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(addr, TccOtpState),
        VMSTATE_UINT32(status, TccOtpState),
        VMSTATE_UINT32_ARRAY(data, TccOtpState, TCC_OTP_DATA_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tcc_otp_properties[] = {
    DEFINE_PROP_STRING("file", TccOtpState, file),
    DEFINE_PROP_UINT32("size", TccOtpState, size, 0x10000),
};

static void tcc_otp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = tcc_otp_realize;
    device_class_set_legacy_reset(dc, tcc_otp_reset);
    dc->vmsd = &vmstate_tcc_otp;
    device_class_set_props(dc, tcc_otp_properties);
}

static const TypeInfo tcc_otp_info = {
    .name = TYPE_TCC_OTP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccOtpState),
    .instance_init = tcc_otp_init,
    .class_init = tcc_otp_class_init,
};

static void tcc_otp_register_types(void)
{
    type_register_static(&tcc_otp_info);
}

type_init(tcc_otp_register_types)
