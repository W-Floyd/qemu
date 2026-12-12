/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Mesa v7 Blend Equation: A + B*C, independently for RGB and alpha.
 * This subset operates on the renderer's RGBA8 UNORM tile image. */
#ifndef MALI_BLEND_H
#define MALI_BLEND_H
static bool gpu_blend_valid(const uint8_t *blend)
{
    uint32_t flags = gpu_u32(blend), equation = gpu_u32(blend + 4);
    unsigned mode = gpu_u32(blend + 8) & 3;
    /* No sRGB or blend shaders; one floating-point RGBA render target. */
    if ((flags & ~0xffff0b01u) || !(flags & 0x200) ||
        (mode != 1 && mode != 2) ||
        gpu_u32(blend + 8) != (mode | 0x18) ||
        (gpu_u32(blend + 12) & ~(1u << 24)) != (237u << 12) ||
        (equation & 0x0f004004u)) { return false; }
    for (unsigned shift = 0; shift <= 12; shift += 12) {
        unsigned f = (equation >> shift) & 4095;
        if (!(f & 3) || !((f >> 8) & 7)) { return false; }
    }
    /* Opaque mode has no destination dependency or partial write mask.
     * RGBA8 export already rounds to framebuffer precision (round-to-even). */
    return mode == 2 || ((flags & ~0x800u) == 0x200 && equation == 0xf0122122u);
}

static uint32_t gpu_blend_pixel(const uint8_t *blend, const uint32_t *words, uint32_t dst)
{
    bool f32 = (gpu_u32(blend + 12) >> 24) & 1;
    if ((gpu_u32(blend + 8) & 3) == 1) {
        uint32_t src;
        return gpu_export_color(words, f32, &src) ? src : dst;
    }
    double source[4];
    for (unsigned c = 0; c < 4; c++) {
        source[c] = f32 ? bi_float(words[c]) :
                    bi_float(bi_half_to_float(words[c / 2] >> ((c & 1) * 16)));
        if (!isfinite(source[c])) { return dst; }
        source[c] = fmin(fmax(source[c], 0), 1);
    }
    uint32_t equation = gpu_u32(blend + 4), out = dst;
    unsigned flags = gpu_u32(blend);
    if (flags & 0x100) { source[3] = 1; }
    for (unsigned c = 0; c < 4; c++) {
        if (!(equation & (1u << (28 + c)))) { continue; }
        unsigned f = (equation >> (c == 3 ? 12 : 0)) & 4095;
        double s = source[c];
        double d = ((dst >> (c * 8)) & 255) / 255.0;
        double a = (f & 3) == 1 ? 0 : (f & 3) == 2 ? s : d;
        unsigned bsel = (f >> 4) & 3, csel = (f >> 8) & 7;
        double b = bsel == 0 ? s - d : bsel == 1 ? s + d : bsel == 2 ? s : d;
        double factor = csel == 1 ? 0 : csel == 2 ? s : csel == 3 ? d :
                        csel == 4 ? 2 * s : csel == 5 ? source[3] :
                        csel == 6 ? (dst >> 24) / 255.0 : (flags >> 16) / 65535.0;
        if (f & 8) { a = -a; }
        if (f & 128) { b = -b; }
        if (f & 2048) { factor = 1 - factor; }
        double value = fmin(fmax(a + b * factor, 0), 1);
        uint32_t channel = (uint32_t)nearbyint(value * 255);
        out = (out & ~(255u << (c * 8))) | (channel << (c * 8));
    }
    return out;
}
#endif
