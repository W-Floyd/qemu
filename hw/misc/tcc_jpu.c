/*
 * Telechips TCC803x JPEG unit (JPU), a Chips&Media JPEG codec
 *
 * Register offsets and the decode protocol come from Telechips' libjpu.a
 * (jpuapi.o, jpuapifunc.o): PIC_START, the W1C status word, the frame and
 * stride words, and the BBC/GBU bitstream words. The library parses the
 * headers in software and loads the tables into the unit; this model
 * instead parses the whole frame it finds at the bitstream base, which
 * yields the same samples without the table-port formats.
 * Ported from a model published under the same licence.
 *
 * Only baseline and extended-sequential 8-bit Huffman decode is modelled,
 * completing synchronously. Encoding, rotation, scaling, packed output and
 * streaming refill (BBC empty) are not.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"
#include <math.h>

#define TYPE_TCC_JPU "tcc-jpu"
OBJECT_DECLARE_SIMPLE_TYPE(TccJpuState, TCC_JPU)

#define JPU_MMIO_SIZE   0x1000

#define REG_PIC_START   0x000
#define REG_PIC_STATUS  0x004
#define REG_PIC_ERRMB   0x008
#define REG_ROT_INFO    0x01c
#define REG_SCL_INFO    0x020
#define REG_DPB_CONFIG  0x030
#define REG_DPB_BASE0   0x034   /* Y, then Cb (or CbCr) and Cr at +4, +8 */
#define REG_DPB_YSTRIDE 0x064
#define REG_DPB_CSTRIDE 0x068
#define REG_GBU_TT_CNT  0x118
#define REG_BBC_END     0x208
#define REG_BBC_RD_PTR  0x210
#define REG_BBC_BUSY    0x224
#define REG_BBC_BASE    0x230

#define START_DEC       (1u << 0)
#define START_RESET     (1u << 1)
#define START_STOP      (1u << 2)

#define STATUS_DONE     (1u << 0)
#define STATUS_ERROR    (1u << 1)
#define STATUS_STOP     (1u << 8)

/*
 * libjpu's bitstream buffer size. LK's write pointer wraps to the buffer
 * start, leaving the end word one page past the base; the real BBC keeps
 * streaming regardless, so never read less than this.
 */
#define JPU_MIN_STREAM      0x100000
#define JPU_MAX_STREAM      0x1000000
#define JPU_MAX_DIM         8192

struct TccJpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t regs[JPU_MMIO_SIZE / 4];
    uint32_t status;
};

typedef struct JpuHuff {
    bool present;
    uint8_t vals[256];
    int32_t mincode[17], maxcode[17], valptr[17];
} JpuHuff;

typedef struct JpuComp {
    uint8_t id, h, v, tq;
    uint8_t td, ta;
    int pred;
    unsigned pw, ph;            /* MCU-aligned plane size */
    uint8_t *plane;
} JpuComp;

typedef struct JpuDec {
    const uint8_t *buf, *p, *end;
    uint32_t acc;
    int nbits;
    bool marker;

    uint16_t q[4][64];
    JpuHuff dc[4], ac[4];
    JpuComp comp[4];
    unsigned ncomp, width, height, hmax, vmax, mcux, mcuy, restart;
} JpuDec;

static const uint8_t jpu_zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

static void jpu_fill(JpuDec *d)
{
    while (d->nbits <= 24) {
        unsigned b = 0;
        if (!d->marker && d->p < d->end) {
            b = *d->p;
            if (b == 0xff) {
                if (d->p + 1 < d->end && d->p[1] == 0) {
                    d->p += 2;
                } else {
                    /* A marker ends the segment; pad with zeros. */
                    d->marker = true;
                    b = 0;
                }
            } else {
                d->p++;
            }
        }
        d->acc |= b << (24 - d->nbits);
        d->nbits += 8;
    }
}

static unsigned jpu_bits(JpuDec *d, unsigned n)
{
    unsigned v;

    if (!n) {
        return 0;
    }
    jpu_fill(d);
    v = d->acc >> (32 - n);
    d->acc <<= n;
    d->nbits -= n;
    return v;
}

static int jpu_huff(JpuDec *d, const JpuHuff *h)
{
    int code = 0;

    for (unsigned l = 1; l <= 16; l++) {
        code = (code << 1) | jpu_bits(d, 1);
        if (code <= h->maxcode[l]) {
            return h->vals[h->valptr[l] + code - h->mincode[l]];
        }
    }
    return -1;
}

static int jpu_extend(unsigned v, unsigned s)
{
    return v < (1u << (s - 1)) ? (int)v - (1 << s) + 1 : (int)v;
}

static void jpu_idct(const float in[64], uint8_t *out, unsigned stride)
{
    static float c[8][8];
    static bool init;
    float tmp[64];

    if (!init) {
        for (unsigned x = 0; x < 8; x++) {
            for (unsigned u = 0; u < 8; u++) {
                c[x][u] = (u ? 1.0f : (float)M_SQRT1_2) *
                          cosf((2 * x + 1) * u * (float)M_PI / 16) / 2;
            }
        }
        init = true;
    }
    for (unsigned v = 0; v < 8; v++) {
        for (unsigned x = 0; x < 8; x++) {
            float s = 0;
            for (unsigned u = 0; u < 8; u++) {
                s += c[x][u] * in[v * 8 + u];
            }
            tmp[v * 8 + x] = s;
        }
    }
    for (unsigned x = 0; x < 8; x++) {
        for (unsigned y = 0; y < 8; y++) {
            float s = 128.5f;
            for (unsigned v = 0; v < 8; v++) {
                s += c[y][v] * tmp[v * 8 + x];
            }
            out[y * stride + x] = s < 0 ? 0 : s > 255 ? 255 : (uint8_t)s;
        }
    }
}

static bool jpu_block(JpuDec *d, JpuComp *c, unsigned bx, unsigned by)
{
    const uint16_t *q = d->q[c->tq];
    float coef[64] = { 0 };
    int t = jpu_huff(d, &d->dc[c->td]);

    if (t < 0 || t > 11) {
        return false;
    }
    c->pred += t ? jpu_extend(jpu_bits(d, t), t) : 0;
    coef[0] = c->pred * q[0];
    for (unsigned k = 1; k < 64;) {
        int rs = jpu_huff(d, &d->ac[c->ta]);
        if (rs < 0) {
            return false;
        }
        if (!(rs & 15)) {
            if (rs != 0xf0) {
                break;
            }
            k += 16;
            continue;
        }
        k += rs >> 4;
        if (k > 63) {
            return false;
        }
        coef[jpu_zigzag[k]] = jpu_extend(jpu_bits(d, rs & 15), rs & 15) * q[k];
        k++;
    }
    jpu_idct(coef, c->plane + by * 8 * c->pw + bx * 8, c->pw);
    return true;
}

static bool jpu_restart(JpuDec *d, JpuComp **sc, unsigned ns)
{
    /* Read-ahead stops at a marker, so the RST is the next unread byte. */
    d->acc = 0;
    d->nbits = 0;
    if (d->p + 1 >= d->end || d->p[0] != 0xff ||
        d->p[1] < 0xd0 || d->p[1] > 0xd7) {
        return false;
    }
    d->p += 2;
    d->marker = false;
    for (unsigned i = 0; i < ns; i++) {
        sc[i]->pred = 0;
    }
    return true;
}

static bool jpu_scan(JpuDec *d, JpuComp **sc, unsigned ns)
{
    unsigned units, done = 0;
    unsigned bw = 0, bh = 0;

    if (ns == 1) {
        /* A single-component scan walks the component's own blocks. */
        bw = DIV_ROUND_UP(DIV_ROUND_UP(d->width * sc[0]->h, d->hmax), 8);
        bh = DIV_ROUND_UP(DIV_ROUND_UP(d->height * sc[0]->v, d->vmax), 8);
        units = bw * bh;
    } else {
        units = d->mcux * d->mcuy;
    }
    for (unsigned i = 0; i < ns; i++) {
        sc[i]->pred = 0;
    }
    for (unsigned u = 0; u < units; u++) {
        if (d->restart && done == d->restart) {
            if (!jpu_restart(d, sc, ns)) {
                return false;
            }
            done = 0;
        }
        if (ns == 1) {
            if (!jpu_block(d, sc[0], u % bw, u / bw)) {
                return false;
            }
        } else {
            unsigned mx = u % d->mcux, my = u / d->mcux;
            for (unsigned i = 0; i < ns; i++) {
                JpuComp *c = sc[i];
                for (unsigned y = 0; y < c->v; y++) {
                    for (unsigned x = 0; x < c->h; x++) {
                        if (!jpu_block(d, c, mx * c->h + x, my * c->v + y)) {
                            return false;
                        }
                    }
                }
            }
        }
        done++;
    }
    /* Resume header parsing at the marker that ends the segment. */
    d->acc = 0;
    d->nbits = 0;
    d->marker = false;
    while (d->p + 1 < d->end &&
           !(d->p[0] == 0xff && d->p[1] && d->p[1] != 0xff &&
             (d->p[1] < 0xd0 || d->p[1] > 0xd7))) {
        d->p++;
    }
    return true;
}

static bool jpu_sof(JpuDec *d, const uint8_t *s, unsigned len)
{
    if (d->ncomp || len < 6 || s[0] != 8) {
        return false;
    }
    d->height = s[1] << 8 | s[2];
    d->width = s[3] << 8 | s[4];
    d->ncomp = s[5];
    if (!d->width || !d->height || d->width > JPU_MAX_DIM ||
        d->height > JPU_MAX_DIM || !d->ncomp || d->ncomp > 4 ||
        len < 6 + 3 * d->ncomp) {
        return false;
    }
    d->hmax = d->vmax = 1;
    for (unsigned i = 0; i < d->ncomp; i++) {
        JpuComp *c = &d->comp[i];
        c->id = s[6 + 3 * i];
        c->h = s[7 + 3 * i] >> 4;
        c->v = s[7 + 3 * i] & 15;
        c->tq = s[8 + 3 * i];
        if (c->h < 1 || c->h > 4 || c->v < 1 || c->v > 4 || c->tq > 3) {
            return false;
        }
        d->hmax = MAX(d->hmax, c->h);
        d->vmax = MAX(d->vmax, c->v);
    }
    d->mcux = DIV_ROUND_UP(d->width, 8 * d->hmax);
    d->mcuy = DIV_ROUND_UP(d->height, 8 * d->vmax);
    for (unsigned i = 0; i < d->ncomp; i++) {
        JpuComp *c = &d->comp[i];
        c->pw = d->mcux * c->h * 8;
        c->ph = d->mcuy * c->v * 8;
        c->plane = g_malloc0(c->pw * c->ph);
    }
    return true;
}

static bool jpu_dht(JpuDec *d, const uint8_t *s, unsigned len)
{
    while (len >= 17) {
        unsigned tc = s[0] >> 4, th = s[0] & 15, n = 0, code = 0;
        JpuHuff *h;

        if (tc > 1 || th > 3) {
            return false;
        }
        h = tc ? &d->ac[th] : &d->dc[th];
        for (unsigned l = 1; l <= 16; l++) {
            n += s[l];
        }
        if (n > 256 || len < 17 + n) {
            return false;
        }
        memcpy(h->vals, s + 17, n);
        n = 0;
        for (unsigned l = 1; l <= 16; l++) {
            h->valptr[l] = n;
            h->mincode[l] = code;
            code += s[l];
            n += s[l];
            h->maxcode[l] = s[l] ? (int32_t)code - 1 : -1;
            code <<= 1;
        }
        h->present = true;
        s += 17 + n;
        len -= 17 + n;
    }
    return len == 0;
}

static bool jpu_dqt(JpuDec *d, const uint8_t *s, unsigned len)
{
    while (len) {
        unsigned pq = s[0] >> 4, tq = s[0] & 15, n = pq ? 129 : 65;

        if (pq > 1 || tq > 3 || len < n) {
            return false;
        }
        for (unsigned k = 0; k < 64; k++) {
            d->q[tq][k] = pq ? s[1 + 2 * k] << 8 | s[2 + 2 * k] : s[1 + k];
        }
        s += n;
        len -= n;
    }
    return true;
}

static bool jpu_sos(JpuDec *d, const uint8_t *s, unsigned len)
{
    JpuComp *sc[4];
    unsigned ns = len ? s[0] : 0;

    if (!d->ncomp || !ns || ns > 4 || len < 1 + 2 * ns + 3) {
        return false;
    }
    for (unsigned i = 0; i < ns; i++) {
        sc[i] = NULL;
        for (unsigned j = 0; j < d->ncomp; j++) {
            if (d->comp[j].id == s[1 + 2 * i]) {
                sc[i] = &d->comp[j];
            }
        }
        if (!sc[i]) {
            return false;
        }
        sc[i]->td = s[2 + 2 * i] >> 4;
        sc[i]->ta = s[2 + 2 * i] & 15;
        if (sc[i]->td > 3 || sc[i]->ta > 3 ||
            !d->dc[sc[i]->td].present || !d->ac[sc[i]->ta].present) {
            return false;
        }
    }
    /* Ss, Se and Ah/Al are fixed for sequential DCT. */
    if (s[1 + 2 * ns] != 0 || s[2 + 2 * ns] != 63 || s[3 + 2 * ns] != 0) {
        return false;
    }
    return jpu_scan(d, sc, ns);
}

/* Decode one frame from SOI to EOI. Returns the bytes consumed, or 0. */
static size_t jpu_parse(JpuDec *d)
{
    const uint8_t *soi = NULL;

    for (const uint8_t *p = d->buf; p + 1 < d->end; p++) {
        if (p[0] == 0xff && p[1] == 0xd8) {
            soi = p;
            break;
        }
    }
    if (!soi) {
        return 0;
    }
    d->p = soi + 2;
    for (;;) {
        unsigned m, len;

        while (d->p < d->end && *d->p == 0xff) {
            d->p++;
        }
        if (d->p >= d->end || d->p[-1] != 0xff) {
            return 0;
        }
        m = *d->p++;
        if (m == 0xd9) {
            return d->p - d->buf;
        }
        if (d->p + 2 > d->end) {
            return 0;
        }
        len = d->p[0] << 8 | d->p[1];
        if (len < 2 || d->p + len > d->end) {
            return 0;
        }
        const uint8_t *s = d->p + 2;
        d->p += len;
        len -= 2;
        switch (m) {
        case 0xc0:
        case 0xc1:
            if (!jpu_sof(d, s, len)) {
                return 0;
            }
            break;
        case 0xc4:
            if (!jpu_dht(d, s, len)) {
                return 0;
            }
            break;
        case 0xdb:
            if (!jpu_dqt(d, s, len)) {
                return 0;
            }
            break;
        case 0xdd:
            if (len < 2) {
                return 0;
            }
            d->restart = s[0] << 8 | s[1];
            break;
        case 0xda:
            if (!jpu_sos(d, s, len)) {
                return 0;
            }
            break;
        case 0xc2 ... 0xc3:
        case 0xc5 ... 0xc7:
        case 0xc9 ... 0xcb:
        case 0xcd ... 0xcf:
            qemu_log_mask(LOG_UNIMP, "tcc-jpu: SOF%u frame\n", m - 0xc0);
            return 0;
        default:
            break;
        }
    }
}

static bool jpu_write_plane(hwaddr dst, unsigned stride, const uint8_t *src,
                            unsigned w, unsigned h)
{
    for (unsigned y = 0; y < h; y++) {
        if (dma_memory_write(&address_space_memory, dst + (hwaddr)y * stride,
                             src + y * w, w,
                             MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
    }
    return true;
}

/*
 * The unit writes the MCU-aligned picture at each component's own sampling,
 * Y to DPB base 0 and Cb, Cr to bases 1 and 2. DPB_CONFIG[1:0] = 2 or 3
 * interleaves CbCr or CrCb into base 1 instead.
 */
static bool jpu_output(TccJpuState *s, JpuDec *d)
{
    uint32_t cfg = s->regs[REG_DPB_CONFIG / 4];
    unsigned ys = s->regs[REG_DPB_YSTRIDE / 4];
    unsigned cs = s->regs[REG_DPB_CSTRIDE / 4];
    JpuComp *y = &d->comp[0], *cb = &d->comp[1], *cr = &d->comp[2];

    if (ys < y->pw || !jpu_write_plane(s->regs[REG_DPB_BASE0 / 4], ys,
                                       y->plane, y->pw, y->ph)) {
        return false;
    }
    if (d->ncomp == 1) {
        return true;
    }
    if (d->ncomp != 3 || cb->pw != cr->pw || cb->ph != cr->ph) {
        return false;
    }
    if ((cfg & 3) >= 2) {
        g_autofree uint8_t *row = g_malloc(cb->pw * 2);
        bool crcb = (cfg & 3) == 3;

        if (cs < cb->pw * 2) {
            return false;
        }
        for (unsigned r = 0; r < cb->ph; r++) {
            for (unsigned x = 0; x < cb->pw; x++) {
                row[2 * x + crcb] = cb->plane[r * cb->pw + x];
                row[2 * x + !crcb] = cr->plane[r * cr->pw + x];
            }
            if (!jpu_write_plane(s->regs[REG_DPB_BASE0 / 4 + 1] +
                                 (hwaddr)r * cs, 0, row, cb->pw * 2, 1)) {
                return false;
            }
        }
        return true;
    }
    return cs >= cb->pw &&
           jpu_write_plane(s->regs[REG_DPB_BASE0 / 4 + 1], cs,
                           cb->plane, cb->pw, cb->ph) &&
           jpu_write_plane(s->regs[REG_DPB_BASE0 / 4 + 2], cs,
                           cr->plane, cr->pw, cr->ph);
}

static bool jpu_decode(TccJpuState *s)
{
    uint32_t base = s->regs[REG_BBC_BASE / 4];
    uint32_t end = s->regs[REG_BBC_END / 4];
    size_t size = MIN(MAX(end > base ? end - base : 0, JPU_MIN_STREAM),
                      JPU_MAX_STREAM);
    g_autofree uint8_t *buf = g_malloc(size);
    JpuDec *d;
    size_t used;
    bool ok;

    if (s->regs[REG_ROT_INFO / 4] || s->regs[REG_SCL_INFO / 4] ||
        (s->regs[REG_DPB_CONFIG / 4] & ~3u)) {
        qemu_log_mask(LOG_UNIMP, "tcc-jpu: rotation, scaling or packed "
                      "output (rot 0x%x scl 0x%x dpb 0x%x)\n",
                      s->regs[REG_ROT_INFO / 4], s->regs[REG_SCL_INFO / 4],
                      s->regs[REG_DPB_CONFIG / 4]);
        return false;
    }
    if (dma_memory_read(&address_space_memory, base, buf, size,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "tcc-jpu: bitstream 0x%x+0x%zx "
                      "unreadable\n", base, size);
        return false;
    }
    d = g_new0(JpuDec, 1);
    d->buf = buf;
    d->end = buf + size;
    used = jpu_parse(d);
    ok = used && d->ncomp && jpu_output(s, d);
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "tcc-jpu: decode of 0x%x+0x%zx "
                      "failed\n", base, size);
    } else {
        s->regs[REG_GBU_TT_CNT / 4] = used * 8;
        s->regs[REG_BBC_RD_PTR / 4] = base + used;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(d->comp); i++) {
        g_free(d->comp[i].plane);
    }
    g_free(d);
    return ok;
}

static void tcc_jpu_update_irq(TccJpuState *s)
{
    qemu_set_irq(s->irq, !!(s->status & (STATUS_DONE | STATUS_ERROR)));
}

static uint64_t tcc_jpu_read(void *opaque, hwaddr offset, unsigned size)
{
    TccJpuState *s = opaque;

    switch (offset) {
    case REG_PIC_START:
    case REG_BBC_BUSY:
        /* Every command completes before the write returns. */
        return 0;
    case REG_PIC_STATUS:
        return s->status;
    default:
        return s->regs[offset / 4];
    }
}

static void tcc_jpu_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    TccJpuState *s = opaque;

    switch (offset) {
    case REG_PIC_START:
        if (value & START_RESET) {
            s->status = 0;
        }
        if (value & START_DEC) {
            s->regs[REG_PIC_ERRMB / 4] = 0;
            s->status |= jpu_decode(s) ? STATUS_DONE : STATUS_ERROR;
        }
        if (value & START_STOP) {
            s->status |= STATUS_STOP;
        }
        break;
    case REG_PIC_STATUS:
        s->status &= ~value;
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
    tcc_jpu_update_irq(s);
}

static const MemoryRegionOps tcc_jpu_ops = {
    .read = tcc_jpu_read,
    .write = tcc_jpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void tcc_jpu_reset(DeviceState *dev)
{
    TccJpuState *s = TCC_JPU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->status = 0;
    tcc_jpu_update_irq(s);
}

static int tcc_jpu_post_load(void *opaque, int version_id)
{
    tcc_jpu_update_irq(opaque);
    return 0;
}

static void tcc_jpu_init(Object *obj)
{
    TccJpuState *s = TCC_JPU(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_jpu_ops, s, TYPE_TCC_JPU,
                          JPU_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_tcc_jpu = {
    .name = TYPE_TCC_JPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = tcc_jpu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, TccJpuState, JPU_MMIO_SIZE / 4),
        VMSTATE_UINT32(status, TccJpuState),
        VMSTATE_END_OF_LIST()
    },
};

static void tcc_jpu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, tcc_jpu_reset);
    dc->vmsd = &vmstate_tcc_jpu;
}

static const TypeInfo tcc_jpu_info = {
    .name = TYPE_TCC_JPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccJpuState),
    .instance_init = tcc_jpu_init,
    .class_init = tcc_jpu_class_init,
};

static void tcc_jpu_register_types(void)
{
    type_register_static(&tcc_jpu_info);
}

type_init(tcc_jpu_register_types)
