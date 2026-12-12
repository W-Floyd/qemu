/*
 * Telechips digest engine
 *
 * A 128-bit integrity digest over a range of memory: AES-128 CBC-MAC with an
 * all-zero key and a zero IV, the final cipher block byte-swapped within each
 * 32-bit result word. The mask ROM drives it over a boot image's header and
 * compares the result with the digest stored in that header.
 *
 * The register use is taken from the ROM's one driver function: source address,
 * length, an enable bit, a start bit, a done bit, and four result words. Key
 * loading is not modelled because nothing loads a key: the digest carries no
 * secret and only detects corruption.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/misc/tcc_digest.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "crypto/aes.h"

#define REG_CTRL    0x000
#define REG_SRC     0x004
#define REG_LEN     0x00c
#define REG_STATUS  0x010
#define REG_CFG     0x100
#define REG_RESULT0 0x110

#define CTRL_START      (1u << 0)
#define STATUS_DONE     (1u << 29)
#define CFG_ENABLE      (1u << 31)
#define LEN_MASK        0x00ffffffu

#define TCC_DIGEST_BLOCK 16

static void tcc_digest_run(TccDigestState *s)
{
    uint32_t len = s->len & LEN_MASK;
    uint8_t mac[TCC_DIGEST_BLOCK] = { 0 };
    uint8_t zero_key[TCC_DIGEST_BLOCK] = { 0 };
    g_autofree uint8_t *buf = NULL;
    AES_KEY key;

    if (len % TCC_DIGEST_BLOCK) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "tcc-digest: length %u is not a multiple of the block size\n",
                      len);
        len -= len % TCC_DIGEST_BLOCK;
    }

    AES_set_encrypt_key(zero_key, 128, &key);

    buf = g_malloc(len ? len : 1);
    if (len && address_space_read(&address_space_memory, s->src,
                                  MEMTXATTRS_UNSPECIFIED, buf, len) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "tcc-digest: cannot read %u bytes at %#x\n",
                      len, s->src);
        memset(buf, 0, len);
    }

    for (uint32_t off = 0; off < len; off += TCC_DIGEST_BLOCK) {
        uint8_t blk[TCC_DIGEST_BLOCK];

        for (int i = 0; i < TCC_DIGEST_BLOCK; i++) {
            blk[i] = mac[i] ^ buf[off + i];
        }
        AES_encrypt(blk, mac, &key);
    }

    /*
     * The result registers hold each 4-byte group of the final block with its
     * bytes reversed, so a little-endian store puts the block back in order.
     */
    for (int i = 0; i < TCC_DIGEST_RESULT_WORDS; i++) {
        s->result[i] = ldl_be_p(mac + i * 4);
    }

    s->status |= STATUS_DONE;
}

static uint64_t tcc_digest_read(void *opaque, hwaddr offset, unsigned size)
{
    TccDigestState *s = opaque;

    switch (offset) {
    case REG_CTRL:
        return s->ctrl;
    case REG_SRC:
        return s->src;
    case REG_LEN:
        return s->len;
    case REG_STATUS:
        return s->status;
    case REG_CFG:
        return s->cfg;
    case REG_RESULT0 ... REG_RESULT0 + TCC_DIGEST_RESULT_WORDS * 4 - 1:
        return s->result[(offset - REG_RESULT0) / 4];
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-digest: read of unknown register %#"
                      HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void tcc_digest_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    TccDigestState *s = opaque;

    switch (offset) {
    case REG_CTRL:
        s->ctrl = value & ~CTRL_START;
        if (value & CTRL_START) {
            if (!(s->cfg & CFG_ENABLE)) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "tcc-digest: started while disabled\n");
            }
            tcc_digest_run(s);
        }
        break;
    case REG_SRC:
        s->src = value;
        break;
    case REG_LEN:
        s->len = value;
        break;
    case REG_STATUS:
        s->status &= ~value;
        break;
    case REG_CFG:
        s->cfg = value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "tcc-digest: write %#" PRIx64 " to unknown "
                      "register %#" HWADDR_PRIx "\n", value, offset);
        break;
    }
}

static const MemoryRegionOps tcc_digest_ops = {
    .read = tcc_digest_read,
    .write = tcc_digest_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void tcc_digest_reset(DeviceState *dev)
{
    TccDigestState *s = TCC_DIGEST(dev);

    s->ctrl = 0;
    s->src = 0;
    s->len = 0;
    s->status = 0;
    s->cfg = 0;
    memset(s->result, 0, sizeof(s->result));
}

static void tcc_digest_init(Object *obj)
{
    TccDigestState *s = TCC_DIGEST(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_digest_ops, s, TYPE_TCC_DIGEST,
                          TCC_DIGEST_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_tcc_digest = {
    .name = TYPE_TCC_DIGEST,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, TccDigestState),
        VMSTATE_UINT32(src, TccDigestState),
        VMSTATE_UINT32(len, TccDigestState),
        VMSTATE_UINT32(status, TccDigestState),
        VMSTATE_UINT32(cfg, TccDigestState),
        VMSTATE_UINT32_ARRAY(result, TccDigestState, TCC_DIGEST_RESULT_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_digest_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, tcc_digest_reset);
    dc->vmsd = &vmstate_tcc_digest;
}

static const TypeInfo tcc_digest_info = {
    .name = TYPE_TCC_DIGEST,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccDigestState),
    .instance_init = tcc_digest_init,
    .class_init = tcc_digest_class_init,
};

static void tcc_digest_register_types(void)
{
    type_register_static(&tcc_digest_info);
}

type_init(tcc_digest_register_types)
