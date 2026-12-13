/*
 * Telechips TCC803x Cortex-M4 local AES engine
 *
 * Register interface inferred from the M4 firmware's driver routines. Two
 * regions: the block engine (0x280 bytes) and a key-load front end (0x120).
 *
 * Engine: CTRL_ENC (0x00) and CTRL_DEC (0x04) start a single-block AES-256
 * ECB operation on channel CTRL[6:4] when bit 0 is written; the key is the
 * two 128-bit groups at 0x10 and 0x20 taken as one 256-bit key, the input is
 * the channel's block at 0x110 + 16 * channel and the output lands at
 * 0x200 + 16 * channel (words in reverse order, each big-endian). STATUS
 * (0x08) latches done per channel, encrypt in [7:0] and decrypt in [23:16],
 * write-one-to-clear; IRQ_EN (0x50) enables them, mirrored.
 *
 * Key front end: writing bit 0 of word 0 expands the key held at 0x100
 * (16, 24 or 32 bytes from bits [21:20]); bit 1 selects decryption. Word 2
 * then reports which schedule was loaded. Data DMA is not modelled.
 *
 * The two key groups standing for one AES-256 key, and the key-source
 * semantics, are inferred rather than measured. Results are computed, never
 * substituted.
 *
 * Ported from a model published under the same licence.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "crypto/aes.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_TCC_CM4_AES "tcc-cm4-aes"
OBJECT_DECLARE_SIMPLE_TYPE(TccCm4AesState, TCC_CM4_AES)

#define AES_SIZE    0x280
#define KEY_SIZE    0x120

struct TccCm4AesState {
    SysBusDevice parent_obj;
    MemoryRegion regs, key_regs;
    uint32_t words[AES_SIZE / 4];
    uint32_t key_words[KEY_SIZE / 4];
    qemu_irq irq;
};

static void tcc_cm4_aes_irq(TccCm4AesState *s)
{
    uint32_t pending = s->words[0x08 / 4];
    uint32_t enabled = s->words[0x50 / 4];

    qemu_set_irq(s->irq, (pending & ((enabled << 16) | (enabled >> 16)) &
                          0x00ff00ff) != 0);
}

static void tcc_cm4_aes_run(TccCm4AesState *s, bool decrypt, uint32_t ctrl)
{
    uint8_t key[32], in[16], out[16];
    unsigned ch = (ctrl >> 4) & 7;
    AES_KEY sched;

    for (unsigned g = 0; g < 2; g++) {
        for (unsigned i = 0; i < 4; i++) {
            stl_be_p(key + g * 16 + i * 4,
                     s->words[(0x10 + g * 16) / 4 + 3 - i]);
        }
    }
    for (unsigned i = 0; i < 4; i++) {
        stl_be_p(in + i * 4, s->words[(0x110 + ch * 16) / 4 + 3 - i]);
    }
    if (decrypt) {
        AES_set_decrypt_key(key, 256, &sched);
        AES_decrypt(in, out, &sched);
    } else {
        AES_set_encrypt_key(key, 256, &sched);
        AES_encrypt(in, out, &sched);
    }
    for (unsigned i = 0; i < 4; i++) {
        s->words[(0x200 + ch * 16) / 4 + 3 - i] = ldl_be_p(out + i * 4);
    }
    s->words[0x08 / 4] |= 1u << (ch + (decrypt ? 16 : 0));
    tcc_cm4_aes_irq(s);
}

static bool tcc_cm4_aes_valid(hwaddr off)
{
    return off <= 0x2c || (off >= 0x50 && off <= 0x8c) ||
           (off >= 0x110 && off <= 0x19c) || (off >= 0x200 && off <= 0x27c);
}

static MemTxResult tcc_cm4_aes_read(void *opaque, hwaddr off, uint64_t *val,
                                    unsigned size, MemTxAttrs attrs)
{
    TccCm4AesState *s = opaque;

    if (!tcc_cm4_aes_valid(off)) {
        return MEMTX_DECODE_ERROR;
    }
    *val = s->words[off / 4];
    return MEMTX_OK;
}

static MemTxResult tcc_cm4_aes_write(void *opaque, hwaddr off, uint64_t val,
                                     unsigned size, MemTxAttrs attrs)
{
    TccCm4AesState *s = opaque;

    if (!tcc_cm4_aes_valid(off)) {
        return MEMTX_DECODE_ERROR;
    }
    if (off >= 0x200) {
        return MEMTX_OK;            /* output blocks are read-only */
    }
    if (off == 0x08) {
        s->words[0x08 / 4] &= ~val;
        tcc_cm4_aes_irq(s);
        return MEMTX_OK;
    }
    s->words[off / 4] = val;
    if ((off == 0x00 || off == 0x04) && (val & 1)) {
        tcc_cm4_aes_run(s, off == 0x04, val);
        s->words[off / 4] &= ~1u;
    }
    if (off == 0x50) {
        tcc_cm4_aes_irq(s);
    }
    return MEMTX_OK;
}

static MemTxResult tcc_cm4_key_read(void *opaque, hwaddr off, uint64_t *val,
                                    unsigned size, MemTxAttrs attrs)
{
    TccCm4AesState *s = opaque;

    *val = s->key_words[off / 4];
    return MEMTX_OK;
}

static MemTxResult tcc_cm4_key_write(void *opaque, hwaddr off, uint64_t val,
                                     unsigned size, MemTxAttrs attrs)
{
    TccCm4AesState *s = opaque;
    unsigned bytes;
    uint8_t key[32];
    AES_KEY sched;
    int r;

    if (off == 0 && (val & 0x80000000)) {
        return MEMTX_ERROR;
    }
    s->key_words[off / 4] = val;
    if (off != 0 || !(val & 1)) {
        return MEMTX_OK;
    }
    bytes = (((val >> 20) & 3) + 1) * 8;
    if (bytes != 16 && bytes != 24 && bytes != 32) {
        return MEMTX_ERROR;
    }
    for (unsigned i = 0; i < bytes / 4; i++) {
        stl_be_p(key + i * 4, s->key_words[0x100 / 4 + bytes / 4 - 1 - i]);
    }
    r = val & 2 ? AES_set_decrypt_key(key, bytes * 8, &sched)
                : AES_set_encrypt_key(key, bytes * 8, &sched);
    if (r) {
        return MEMTX_ERROR;
    }
    s->key_words[0x08 / 4] |= val & 2 ? 1 : 2;
    s->key_words[0] &= ~1u;
    return MEMTX_OK;
}

static const MemoryRegionOps tcc_cm4_aes_ops = {
    .read_with_attrs = tcc_cm4_aes_read,
    .write_with_attrs = tcc_cm4_aes_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps tcc_cm4_key_ops = {
    .read_with_attrs = tcc_cm4_key_read,
    .write_with_attrs = tcc_cm4_key_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_cm4_aes_reset(DeviceState *dev)
{
    TccCm4AesState *s = TCC_CM4_AES(dev);

    memset(s->words, 0, sizeof(s->words));
    memset(s->key_words, 0, sizeof(s->key_words));
    tcc_cm4_aes_irq(s);
}

static const VMStateDescription tcc_cm4_aes_vmstate = {
    .name = TYPE_TCC_CM4_AES,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(words, TccCm4AesState, AES_SIZE / 4),
        VMSTATE_UINT32_ARRAY(key_words, TccCm4AesState, KEY_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_cm4_aes_init(Object *obj)
{
    TccCm4AesState *s = TCC_CM4_AES(obj);

    memory_region_init_io(&s->regs, obj, &tcc_cm4_aes_ops, s,
                          TYPE_TCC_CM4_AES, AES_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->regs);
    memory_region_init_io(&s->key_regs, obj, &tcc_cm4_key_ops, s,
                          TYPE_TCC_CM4_AES "-key", KEY_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->key_regs);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void tcc_cm4_aes_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, tcc_cm4_aes_reset);
    dc->vmsd = &tcc_cm4_aes_vmstate;
    dc->desc = "TCC803x Cortex-M4 local AES engine";
}

static const TypeInfo tcc_cm4_aes_info = {
    .name = TYPE_TCC_CM4_AES,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccCm4AesState),
    .instance_init = tcc_cm4_aes_init,
    .class_init = tcc_cm4_aes_class_init,
};

static void tcc_cm4_aes_register(void)
{
    type_register_static(&tcc_cm4_aes_info);
}
type_init(tcc_cm4_aes_register)
