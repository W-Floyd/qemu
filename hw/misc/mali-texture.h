/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Mesa v7.xml: bounded single-level 2D UNORM textures. Snapshot source RAM
 * through the ordered store overlay once per draw; no host pointers in guest
 * descriptors and no page walks, callbacks or allocations in the sample loop. */
#ifndef MALI_TEXTURE_H
#define MALI_TEXTURE_H
typedef struct GPUTexture {
    uint8_t *pixels;
    unsigned width, height, swizzle, order;
    bool nearest, unnormalized, r16f;
    unsigned wrap_s, wrap_t;
} GPUTexture;

static bool gpu_texture_load_index_mode(GPUExec *e, const uint8_t *draw,
                                        unsigned index, bool integer_fetch, GPUTexture *t)
{
    uint8_t tex[32], sampler[32], surface[16];
    uint64_t textures = gpu_u64(draw + 32), samplers = gpu_u64(draw + 40);
    if (index > 1) { e->unsupported_stage = "fragment-texture-index"; return false; }
    if (textures >= (1ULL << 33)) { return gpu_fault(e, textures, false, 0xe0); }
    if (samplers >= (1ULL << 33)) { return gpu_fault(e, samplers, false, 0xe0); }
    if (!gpu_memory(e, textures + index * 32, tex, 32, false) ||
        !gpu_memory(e, samplers + index * 32, sampler, 32, false)) { return false; }
    uint32_t format = gpu_u32(tex), layout = gpu_u32(tex + 8), s = gpu_u32(sampler);
    t->width = (gpu_u32(tex + 4) & 65535) + 1;
    t->height = (gpu_u32(tex + 4) >> 16) + 1;
    t->order = (format >> 10) & 4095;
    t->swizzle = layout & 4095;
    t->wrap_s = (s >> 16) & 15; t->wrap_t = (s >> 12) & 15;
    unsigned block = (layout >> 12) & 15;
    /* The stock driver's rectangle form uses dimension code 4, mirrors the
     * dimensions in word 7 and supplies pixel coordinates. Keep that observed
     * profile separate from the documented ordinary 2D descriptor. */
    bool rectangle = (format & 0x3ff) == 0x42;
    bool alpha = (format >> 22) == 26 && t->order == 229;
    /* Stock single-channel FP16 texture. This order and swizzle route the
     * stored component to red and alpha. */
    t->r16f = (format >> 22) == 199 && t->order == 16 && t->swizzle == 0x088;
    unsigned bytes_per_pixel = alpha ? 1 : t->r16f ? 2 : 4;
    t->unnormalized = !(s & (1u << 25));
    /* No sRGB, corner samples, coordinate renormalization, arrays, MSAA,
     * comparison, mipmaps, anisotropy or border/mirrored wraps. Equal min/mag filters
     * make implicit derivatives irrelevant for this single-level subset. */
    unsigned encoding = alpha ? 26u : t->r16f ? 199u : 187u;
    if ((format & ~0x003ffc00u) != ((rectangle ? 0x42u : 0x22u) | (encoding << 22))) {
        e->unsupported_stage = "fragment-texture-format"; return false;
    }
    if (!alpha && !t->r16f && t->order != 0 && t->order != 4 && t->order != 16 && t->order != 20) {
        e->unsupported_stage = "fragment-texture-order"; return false;
    }
    if ((layout & 0xffff0000u) || (block != 1 && block != 2) ||
        gpu_u32(tex + 12) || gpu_u32(tex + 24) ||
        gpu_u32(tex + 28) != (rectangle ? gpu_u32(tex + 4) : 0) ||
        (rectangle && !t->unnormalized) ||
        t->width > 4096 || t->height > 4096) {
        e->unsupported_stage = "fragment-texture-layout"; return false;
    }
    if ((s & ~((1u << 22) | (1u << 23) | (1u << 25) | (1u << 27) |
               (1u << 28) | (1u << 29) | (0xfffu << 8))) != 0x40000001u ||
        (t->wrap_s != 8 && t->wrap_s != 9) ||
        (t->wrap_t != 8 && t->wrap_t != 9) ||
        (t->unnormalized && (t->wrap_s != 9 || t->wrap_t != 9)) ||
        (((s >> 8) & 15) != 8 && ((s >> 8) & 15) != 9) ||
        (!integer_fetch &&
         !!(s & (1u << 27)) != !!(s & (1u << 28))) ||
        (gpu_u32(sampler + 4) & 0xe0001fffu) || gpu_u64(sampler + 8)) {
        e->unsupported_stage = "fragment-texture-sampler"; return false;
    }
    t->nearest = !!(s & (1u << 27));
    /* Repeat and clamp-to-edge never access the border color. */
    for (unsigned c = 0; c < 4; c++) {
        if (((t->swizzle >> (c * 3)) & 7) > 5) {
            e->unsupported_stage = "fragment-texture-swizzle"; return false;
        }
    }
    if (!gpu_memory(e, gpu_u64(tex + 16), surface, 16, false)) { return false; }
    uint64_t base = gpu_u64(surface);
    uint32_t stride = gpu_u32(surface + 8);
    unsigned rows = block == 2 ? t->height : (t->height + 15) / 16;
    size_t row_bytes = block == 2 ? t->width * bytes_per_pixel :
                       ((t->width + 15) / 16) * 256 * bytes_per_pixel;
    /* The stock rectangle descriptor also encodes tiled framebuffer reloads
     * with a unit row-stride word and the byte pitch in the following word. */
    if (integer_fetch && rectangle && block == 1 && stride == 1) {
        stride = gpu_u32(surface + 12);
    }
    /* A single-row surface never advances to a second row, so the stock
     * driver may leave its stride word zero as don't-care. Enforce stride
     * only when more than one row is read. */
    uint64_t extent = rows == 1 ? row_bytes :
        (uint64_t)(rows - 1) * stride + row_bytes;
    if ((int32_t)stride < 0 || (rows != 1 && stride < row_bytes) ||
        base >= (1ULL << 33) || extent > (1ULL << 33) - base) {
        e->unsupported_stage = "fragment-texture-bounds"; return false;
    }
    size_t size = (size_t)t->width * t->height * 4;
    t->pixels = malloc(size);
    uint8_t *row = malloc(row_bytes);
    if (!t->pixels || !row) { free(row); return false; }
    const uint8_t *u_order = gpu_u_order_table();
    bool ok = true;
    for (unsigned y = 0; y < rows && ok; y++) {
        if (!gpu_memory(e, base + (uint64_t)y * stride, row, row_bytes, false)) { ok = false; break; }
        if (block == 2 && bytes_per_pixel == 4) { memcpy(t->pixels + (size_t)y * row_bytes, row, row_bytes); continue; }
        unsigned tile_rows = block == 2 ? 1 : 16;
        for (unsigned dy = 0; dy < tile_rows && y * tile_rows + dy < t->height; dy++) {
            uint32_t *out = (uint32_t *)(t->pixels + (size_t)(y * tile_rows + dy) * t->width * 4);
            /* Linear: element x at x. Tiled: 16x16 tiles of 256 elements in U order. */
            const uint8_t *lane = u_order + dy * 16;
            for (unsigned x0 = 0; x0 < t->width; x0 += 16) {
                unsigned n = MIN(16u, t->width - x0);
                const uint8_t *src = row + (size_t)(block == 2 ? x0 : x0 * 16) * bytes_per_pixel;
                uint32_t *dst = out + x0;
                if (bytes_per_pixel == 4) {
                    for (unsigned i = 0; i < n; i++) { memcpy(&dst[i], src + (block == 2 ? i : lane[i]) * 4, 4); }
                } else if (alpha) {
                    for (unsigned i = 0; i < n; i++) {
                        dst[i] = cpu_to_le32((uint32_t)src[block == 2 ? i : lane[i]] << 24);
                    }
                } else {
                    for (unsigned i = 0; i < n; i++) {
                        const uint8_t *h = src + (block == 2 ? i : lane[i]) * 2;
                        dst[i] = cpu_to_le32(h[0] | (uint32_t)h[1] << 8);
                    }
                }
            }
        }
    }
    free(row); return ok;
}

static inline bool gpu_texture_load_index(GPUExec *e, const uint8_t *draw,
                                          unsigned index, GPUTexture *t)
{
    return gpu_texture_load_index_mode(e, draw, index, false, t);
}

static inline bool gpu_texture_load(GPUExec *e, const uint8_t *draw, GPUTexture *t)
{
    return gpu_texture_load_index(e, draw, 0, t);
}

static uint32_t gpu_texture_raw_texel(const GPUTexture *t, int x, int y)
{
    if (t->wrap_s == 8) { x %= (int)t->width; if (x < 0) { x += t->width; } }
    if (t->wrap_t == 8) { y %= (int)t->height; if (y < 0) { y += t->height; } }
    if (x < 0) { x = 0; } if (x >= (int)t->width) { x = t->width - 1; }
    if (y < 0) { y = 0; } if (y >= (int)t->height) { y = t->height - 1; }
    return gpu_u32(t->pixels + ((size_t)y * t->width + x) * 4);
}

static uint32_t gpu_texture_texel(const GPUTexture *t, int x, int y)
{
    uint32_t color = gpu_texture_raw_texel(t, x, y);
    if (t->order != 229) {
        if (t->order & 4) { color = (color & 0xff00ff00u) | ((color & 255) << 16) | ((color >> 16) & 255); }
        if (t->order & 16) { color |= 0xff000000u; }
    }
    return gpu_swizzle(color, t->swizzle << 16);
}

static bool gpu_texture_fetch(const GPUTexture *t, uint32_t x, uint32_t y,
                              uint32_t words[4])
{
    if (x >= t->width || y >= t->height) { return false; }
    if (t->r16f) {
        words[0] = words[3] = bi_half_to_float(gpu_texture_raw_texel(t, x, y));
        words[1] = words[2] = 0;
        return true;
    }
    uint32_t color = gpu_texture_texel(t, x, y);
    for (unsigned c = 0; c < 4; c++) {
        words[c] = bi_uint(((color >> (8 * c)) & 255) / 255.0f);
    }
    return true;
}

static float gpu_texture_coordinate(float value, unsigned wrap, unsigned size,
                                    bool unnormalized)
{
    /* Reduce before conversion, including huge finite negative coordinates. */
    if (unnormalized) { return fminf(fmaxf(value, 0), size); }
    if (wrap == 8) { value -= floorf(value); }
    else { value = fminf(fmaxf(value, 0), 1); }
    return value * size;
}

static bool gpu_texture_nearest(const GPUTexture *t, float u, float v, uint32_t *color)
{
    if (!isfinite(u) || !isfinite(v)) { return false; }
    u = gpu_texture_coordinate(u, t->wrap_s, t->width, t->unnormalized);
    v = gpu_texture_coordinate(v, t->wrap_t, t->height, t->unnormalized);
    *color = gpu_texture_texel(t, (int)u, (int)v);
    return true;
}

static float gpu_texture_r16f(const GPUTexture *t, float u, float v)
{
    if (t->nearest) { return bi_float(bi_half_to_float(gpu_texture_raw_texel(t, (int)u, (int)v))); }
    u -= 0.5f; v -= 0.5f;
    int x = (int)floorf(u), y = (int)floorf(v);
    float fx = u - x, fy = v - y;
    float a = bi_float(bi_half_to_float(gpu_texture_raw_texel(t, x, y)));
    float b = bi_float(bi_half_to_float(gpu_texture_raw_texel(t, x + 1, y)));
    float c = bi_float(bi_half_to_float(gpu_texture_raw_texel(t, x, y + 1)));
    float d = bi_float(bi_half_to_float(gpu_texture_raw_texel(t, x + 1, y + 1)));
    return (a + (b - a) * fx) * (1 - fy) + (c + (d - c) * fx) * fy;
}

static bool gpu_texture_sample_format(const GPUTexture *t, float u, float v,
                                      uint32_t *words, bool f32)
{
    if (!isfinite(u) || !isfinite(v)) { return false; }
    /* Clamp before integer conversion, including very large finite coords. */
    u = gpu_texture_coordinate(u, t->wrap_s, t->width, t->unnormalized);
    v = gpu_texture_coordinate(v, t->wrap_t, t->height, t->unnormalized);
    if (t->r16f) {
        uint32_t raw = bi_uint(gpu_texture_r16f(t, u, v));
        if (f32) {
            words[0] = words[3] = raw;
            words[1] = words[2] = 0;
        } else {
            words[0] = bi_float_to_half(raw);
            words[1] = words[0] << 16;
        }
        return true;
    }
    words[0] = words[1] = 0;
    if (t->nearest) {
        uint32_t color = gpu_texture_texel(t, (int)u, (int)v);
        for (unsigned c = 0; c < 4; c++) {
            uint32_t raw = bi_uint(((color >> (8 * c)) & 255) / 255.0f);
            if (f32) { words[c] = raw; }
            else { words[c / 2] |= (uint32_t)bi_float_to_half(raw) << ((c & 1) * 16); }
        }
        return true;
    }
    u -= 0.5f; v -= 0.5f;
    int x = (int)floorf(u), y = (int)floorf(v);
    float fx = u - x, fy = v - y;
    uint32_t colors[4] = {
        gpu_texture_texel(t, x, y), gpu_texture_texel(t, x + 1, y),
        gpu_texture_texel(t, x, y + 1), gpu_texture_texel(t, x + 1, y + 1),
    };
    for (unsigned c = 0; c < 4; c++) {
        float a = (colors[0] >> (c * 8)) & 255, b = (colors[1] >> (c * 8)) & 255;
        float d = (colors[2] >> (c * 8)) & 255, f = (colors[3] >> (c * 8)) & 255;
        float value = ((a + (b - a) * fx) * (1 - fy) + (d + (f - d) * fx) * fy) / 255.0f;
        uint32_t raw; memcpy(&raw, &value, 4);
        if (f32) { words[c] = raw; }
        else { words[c / 2] |= (uint32_t)bi_float_to_half(raw) << ((c & 1) * 16); }
    }
    return true;
}
static inline bool gpu_texture_sample(const GPUTexture *t, float u, float v, uint32_t words[2])
{
    return gpu_texture_sample_format(t, u, v, words, false);
}
#endif
