/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
GPU_METAL_SOURCE(
struct FragmentOp {
    uint op, bits, dst, src;
};

struct FragmentTexture {
    uint offset, width, height, order, swizzle, wrap_s, wrap_t, flags;
};

struct Fragment {
    FragmentTexture texture[2];
    uint op_count, flags, equation, opaque;
};

uint half_to_float(uint h)
{
    h &= 65535;
    uint sign = (h & 0x8000) << 16, exp = (h >> 10) & 31, mant = h & 1023;
    if (exp == 31) { return sign | 0x7f800000u | (mant << 13); }
    if (exp) { return sign | ((exp + 112) << 23) | (mant << 13); }
    if (!mant) { return sign; }
    uint shift = clz(mant) - 21;
    return sign | ((113 - shift) << 23) | (((mant << shift) & 1023) << 13);
}

uint float_to_half(uint u)
{
    uint sign = (u >> 16) & 0x8000, exp = (u >> 23) & 255, mant = u & 0x7fffff;
    if (exp == 255) { return sign | 0x7c00 | (mant ? 0x200 : 0); }
    if (exp > 142) { return sign | 0x7c00; }
    if (exp < 102) { return sign; }
    uint value = exp < 113 ? mant | 0x800000 : mant;
    uint shift = exp < 113 ? 126 - exp : 13;
    uint round = (1u << (shift - 1)) - 1 + ((value >> shift) & 1);
    uint rounded = (value + round) >> shift;
    return sign | (exp < 113 ? rounded : ((exp - 112) << 10) + rounded);
}

float modifier(uint value, bool absolute, bool negative)
{
    return as_type<float>((value & (absolute ? 0x7fffffffu : 0xffffffffu)) ^
                          (negative ? 0x80000000u : 0u));
}

float half_lane(uint value, uint swizzle, uint lane, bool absolute, bool negative)
{
    return modifier(half_to_float(value >> (16 * ((swizzle >> lane) & 1))),
                    absolute, negative);
}

float float_result(float value, uint clamp_mode, uint bits)
{
    if ((clamp_mode == 1 || clamp_mode == 3) && value < 0) { value = 0; }
    if (clamp_mode == 2 && value < -1) { value = -1; }
    if (clamp_mode >= 2 && value > 1) { value = 1; }
    if ((bits & (1u << 25)) && isnan(value)) { value = 0; }
    if ((bits & (1u << 24)) && isinf(value)) { value = copysign(0x1.fffffep127f, value); }
    return value;
}

uint half_alu(uint op, uint bits, uint3 src, thread bool &failed)
{
    bool fused = op == GPU_F_HFMA;
    bool fma_unit = bits & (1u << 23);
    uint packed = 0;
    for (uint lane = 0; lane < 2; lane++) {
        float x = half_lane(src.x, (bits >> 9) & 3, lane,
                            !fused && !fma_unit && (bits & (1u << 15)),
                            !fused && (bits & (1u << 7)));
        float y = half_lane(src.y, (bits >> 11) & 3, lane,
                            !fused && !fma_unit && (bits & (1u << 6)),
                            bits & (1u << (fused ? 17 : 8)));
        float z = fused ? half_lane(src.z, (bits >> 19) & 3, lane, false,
                                    bits & (1u << 18)) : y;
        // The product of two finite halves is exact in float. Recover the
        // sum residual only at a midpoint between adjacent half values.
        float product = fused ? x * y : x;
        float value = product + z;
        uint raw = as_type<uint>(value);
        uint exponent = (raw >> 23) & 255;
        uint shift = exponent < 113 ? 126 - exponent : 13;
        if (exponent < 255 && shift < 32 &&
            ((raw | 0x800000u) & ((1u << shift) - 1)) == (1u << (shift - 1))) {
            float large = abs(product) < abs(z) ? z : product;
            float small = abs(product) < abs(z) ? product : z;
            float residual = small - (value - large);
            // The CPU rounds the exact sum to binary64 before narrowing it.
            bool toward_zero = (residual > 0) != (value > 0);
            int power_boundary = !(raw & 0x7fffff) && toward_zero;
            if (abs(residual) > ldexp(1.0f, int(exponent) - 180 - power_boundary)) {
                raw += (residual > 0) == (value > 0) ? 1u : -1u;
                value = as_type<float>(raw);
            }
        }
        value = float_result(value, fused || fma_unit ? (bits >> 15) & 3 : 0, bits);
        failed |= isnan(value);
        uint h = float_to_half(as_type<uint>(value));
        if ((bits & (1u << 24)) && (h & 0x7fff) == 0x7c00) {
            h = (h & 0x8000) | 0x7bff;
        }
        packed |= h << (16 * lane);
    }
    return packed;
}

bool subnormal(uint raw)
{
    return (raw & 0x7f800000u) == 0 && (raw & 0x7fffffu);
}

uint scalar_alu(uint op, uint bits, uint4 src, thread bool &failed)
{
    if (op == GPU_F_S16_TO_S32) {
        uint h = (src.x >> (bits & 16)) & 65535;
        return (h ^ 0x8000u) - 0x8000u;
    }
    if (op == GPU_F_MKVEC) {
        return ((src.x >> (bits & 64 ? 16 : 0)) & 65535) |
               ((src.y >> (bits & 128 ? 16 : 0)) << 16);
    }
    if (op == GPU_F_SHADDXL) {
        uint lane = (bits >> 9) & 3;
        uint index = lane == 2 ? src.y : (src.y >> (lane * 16)) & 65535;
        return src.x + (index << ((bits >> 6) & 7));
    }
    if (op == GPU_F_CSEL) {
        failed |= subnormal(src.x) || subnormal(src.y);
        float a = as_type<float>(src.x), b = as_type<float>(src.y);
        uint cmp = (bits >> 12) & 3;
        return (cmp == 0 ? a == b : cmp == 1 ? a > b : a >= b) ? src.z : src.w;
    }
    if (op == GPU_F_FRCP) {
        uint raw = as_type<uint>(modifier(src.x, bits & 16, bits & 8));
        uint sign = raw & 0x80000000u;
        uint mant = raw & 0x7fffffu;
        int exponent = int((raw >> 23) & 255);
        if (exponent == 255) {
            failed |= mant && !(bits & (1u << 25));
            return mant ? 0 : sign;
        }
        if (!exponent && mant) {
            uint shift = clz(mant) - 8;
            mant <<= shift;
            exponent = 1 - int(shift);
        }
        uint result = 0x7f800000u;
        if (exponent >= -1 && (raw & 0x7fffffffu)) {
            mant |= 0x800000u;
            int result_exp = 253 - exponent;
            ulong numerator = 1ul << (47 - max(0, 1 - result_exp));
            uint quotient = uint(numerator / mant);
            uint rem = uint(numerator - ulong(quotient) * mant);
            quotient += 2 * rem > mant || (2 * rem == mant && (quotient & 1));
            result = (uint(max(0, result_exp - 1)) << 23) + quotient;
        }
        if (result == 0x7f800000u && (bits & (1u << 24))) { result--; }
        return sign | result;
    }
    bool fma_unit = bits & (1u << 23);
    if (fma_unit && (op == GPU_F_FMA || op == GPU_F_FADD)) {
        const uint w0[8] = {0,0,0,1,1,2,1,2}, w1[8] = {0,1,2,1,2,2,0,0};
        uint mode = (bits >> 9) & 7;
        if (w0[mode]) { src.x = half_to_float(src.x >> (16 * (w0[mode] - 1))); }
        if (w1[mode]) { src.y = half_to_float(src.y >> (16 * (w1[mode] - 1))); }
    }
    failed |= subnormal(src.x) || subnormal(src.y);
    float value;
    if (op == GPU_F_FMA) {
        failed |= subnormal(src.z);
        value = fma(modifier(src.x, bits & (1u << 12), false),
                    modifier(src.y, bits & (1u << 19), bits & (1u << 17)),
                    modifier(src.z, bits & (1u << 20), bits & (1u << 18)));
        // An underflow flushed by hardware can appear as either signed zero.
        failed |= value == 0 && (src.x & 0x7fffffffu) && (src.y & 0x7fffffffu) &&
                  ((src.x >> 23) & 255) + ((src.y >> 23) & 255) < 175;
    } else {
        float a = modifier(src.x, bits & (1u << (fma_unit ? 12 : 15)), bits & 128);
        float b = modifier(src.y, bits & 64, bits & 256);
        value = op == GPU_F_FMAX ? fmax(a, b) : a + b;
        failed |= op == GPU_F_FADD && value == 0 && a != -b;
        failed |= op == GPU_F_FMAX && (isnan(a) || isnan(b) ||
                   (a == 0 && b == 0 && as_type<uint>(a) != as_type<uint>(b)));
    }
    value = float_result(value, (bits >> (fma_unit ? 15 : 11)) & 3, bits);
    // A NaN payload can be observed by a later integer or packed operation.
    failed |= isnan(value) || subnormal(as_type<uint>(value));
    return as_type<uint>(value);
}

uint divide_255(float value)
{
    // Integer significand division supplies the CPU's correctly rounded float.
    uint bits = as_type<uint>(value);
    if (!(bits & 0x7fffffffu)) { return 0; }
    uint significand = (bits & 0x7fffff) | 0x800000;
    uint shift = significand >= (255u << 16) ? 7 : 8;
    uint quotient = ((significand << shift) + 127) / 255;
    return (bits & 0x7f800000u) - ((shift + 1) << 23) + quotient;
}

float coordinate(float value, uint wrap, uint size, bool unnormalized)
{
    if (unnormalized) { return clamp(value, 0.0f, float(size)); }
    return (wrap == 8 ? value - floor(value) : clamp(value, 0.0f, 1.0f)) * size;
}

int wrap_texel(int x, uint wrap, int size)
{
    if (wrap == 8) {
        x %= size;
        if (x < 0) { x += size; }
    }
    return clamp(x, 0, size - 1);
}

uint read_texel(const device uint *pixels, constant FragmentTexture &t, int x, int y)
{
    uint index = wrap_texel(y, t.wrap_t, t.height) * t.width + wrap_texel(x, t.wrap_s, t.width);
    return texel(pixels[t.offset + index], t.order, t.swizzle);
}

uint4 sample_texture(const device uint *pixels, constant FragmentTexture &t,
                     float2 uv, bool f32, thread bool &failed)
{
    if (!all(isfinite(uv)) || subnormal(as_type<uint>(uv.x)) || subnormal(as_type<uint>(uv.y))) {
        failed = true;
        return uint4(0);
    }
    float u = coordinate(uv.x, t.wrap_s, t.width, t.flags & 2);
    float v = coordinate(uv.y, t.wrap_t, t.height, t.flags & 2);
    uint4 words;
    if (t.flags & 1) {
        uint color = read_texel(pixels, t, int(u), int(v));
        for (uint c = 0; c < 4; c++) { words[c] = divide_255(float((color >> (8 * c)) & 255)); }
    } else {
        u -= 0.5f;
        v -= 0.5f;
        int x = int(floor(u)), y = int(floor(v));
        float fx = u - x, fy = v - y;
        uint4 colors = uint4(read_texel(pixels, t, x, y), read_texel(pixels, t, x + 1, y),
                            read_texel(pixels, t, x, y + 1), read_texel(pixels, t, x + 1, y + 1));
        for (uint c = 0; c < 4; c++) {
            float4 ch = float4((colors >> (8 * c)) & 255);
            // Match the scalar arm64 Clang evaluation order.
            float top = fma(ch.y - ch.x, fx, ch.x);
            float bottom = fma(ch.w - ch.z, fx, ch.z);
            float value = fma(top, 1.0f - fy, bottom * fy);
            if (value < 0 || subnormal(as_type<uint>(value))) {
                failed = true;
                value = 0;
            }
            words[c] = divide_255(value);
        }
    }
    if (f32) { return words; }
    return uint4(float_to_half(words.x) | (float_to_half(words.y) << 16),
                 float_to_half(words.z) | (float_to_half(words.w) << 16), 0, 0);
}

uint fragment_color(uint4 words, bool f32, uint dst, constant Fragment &state,
                    thread bool &failed)
{
    if (!f32) {
        words = uint4(half_to_float(words.x), half_to_float(words.x >> 16),
                      half_to_float(words.y), half_to_float(words.y >> 16));
    }
    if (!all(isfinite(as_type<float4>(words)))) {
        failed = true;
        return dst;
    }
    float4 src = clamp(as_type<float4>(words), 0.0f, 1.0f);
    if (state.opaque) {
        uint4 rgba = uint4(rint(src * 255.0f));
        return rgba.x | (rgba.y << 8) | (rgba.z << 16) | (rgba.w << 24);
    }

    if (state.flags & 0x100) {
        src.w = 1;
        words.w = 0x3f800000u;
    }
    float4 dest = float4((uint4(dst) >> uint4(0, 8, 16, 24)) & 255) * (1.0f / 255.0f);
    uint out = dst;
    for (uint c = 0; c < 4; c++) {
        if (!(state.equation & (1u << (28 + c)))) { continue; }
        uint f = (state.equation >> (c == 3 ? 12 : 0)) & 4095;
        float s = src[c], d = dest[c];
        float a = (f & 3) == 1 ? 0 : (f & 3) == 2 ? s : d;
        uint bsel = (f >> 4) & 3, csel = (f >> 8) & 7;
        float b = bsel == 0 ? s - d : bsel == 1 ? s + d : bsel == 2 ? s : d;
        float factor = csel == 1 ? 0 : csel == 2 ? s : csel == 3 ? d :
                       csel == 4 ? 2 * s : csel == 5 ? src.w :
                       csel == 6 ? dest.w : (state.flags >> 16) * (1.0f / 65535.0f);
        if (f & 8) { a = -a; }
        if (f & 128) { b = -b; }
        if (f & 2048) { factor = 1 - factor; }
        float value = clamp(fma(b, factor, a), 0.0f, 1.0f) * 255.0f;
        // Each operand is bounded by 2, and fewer than ten FP32 roundings
        // precede the scale. Use binary64 inside the rounding error bound.
        uint channel = abs(value - floor(value) - 0.5f) <= 0x1p-11f ?
                       blend_exact(words, dst, c, f, state.flags) : uint(rint(value));
        out = (out & ~(255u << (c * 8))) | (channel << (c * 8));
    }
    return out;
}

uint fragment_value(uint index, thread const uint *regs, constant uint *constants)
{
    return index & 128 ? constants[index & 127] : regs[index];
}

uint run_fragment(const device uint *textures, constant Fragment &state,
                  constant FragmentOp *ops, constant uint *constants,
                  float4 uv, uint2 pos, uint color, thread bool &failed)
{
    uint regs[GPU_FRAGMENT_REGISTERS];
    for (uint i = 0; i < state.op_count && !failed; i++) {
        constant FragmentOp &t = ops[i];
        uint4 src;
        for (uint k = 0; k < 4; k++) {
            src[k] = fragment_value((t.src >> (8 * k)) & 255, regs, constants);
        }
        uint4 result;
        uint n = 1;
        if (t.op == GPU_F_HADD || t.op == GPU_F_HFMA) {
            result.x = half_alu(t.op, t.bits, src.xyz, failed);
        } else if (t.op == GPU_F_VARYING) {
            failed |= (src.x >> 16) != 0;
            uint2 raw = as_type<uint2>(uv.xy);
            n = t.bits ? 1 : 2;
            result.xy = t.bits ? uint2(float_to_half(raw.x) | (float_to_half(raw.y) << 16), 0) : raw;
        } else if (t.op == GPU_F_SAMPLE || t.op == GPU_F_PRELOAD) {
            bool preload = t.op == GPU_F_PRELOAD;
            uint index = preload ? t.bits & 1 : 0;
            bool f32 = t.bits & (preload ? 2 : 1);
            float2 coord = preload ? (index ? uv.zw : uv.xy) : as_type<float2>(src.xy);
            result = sample_texture(textures, state.texture[index], coord, f32, failed);
            n = f32 ? 4 : 2;
        } else if (t.op == GPU_F_FETCH) {
            constant FragmentTexture &texture = state.texture[0];
            if (src.x >= texture.width || src.y >= texture.height || src.w ||
                (src.z != 0xf4186800u && src.z != 0xf418600cu)) {
                failed = true;
                return color;
            }
            uint rgba = read_texel(textures, texture, src.x, src.y);
            for (uint c = 0; c < 4; c++) { result[c] = divide_255(float((rgba >> (8 * c)) & 255)); }
            n = 4;
        } else if (t.op == GPU_F_POSITION) {
            result.x = pos.x | (pos.y << 16);
        } else if (t.op == GPU_F_ATEST) {
            failed |= src.x != 0xffffffffu;
            continue;
        } else if (t.op == GPU_F_EXPORT) {
            color = fragment_color(src, t.bits, color, state, failed);
            continue;
        } else {
            result.x = scalar_alu(t.op, t.bits, src, failed);
        }
        for (uint k = 0; k < n; k++) { regs[t.dst + k] = result[k]; }
    }
    return color;
}

float2 read_varying(const device uint *varyings, uint offset, uint2 pos,
                    uint2 corner, uint width)
{
    // The high bit tags separable axes. Other inputs are packed UV pairs for
    // covered samples, evaluated with the host's binary64 barycentrics.
    if (offset == 0xffffffffu) { return float2(0); }
    uint2 local = pos - corner;
    if (offset & 0x80000000u) {
        offset &= 0x7fffffffu;
        return as_type<float2>(uint2(varyings[offset + local.x],
                                    varyings[offset + width + local.y]));
    }
    uint i = offset + 2 * (local.y * width + local.x);
    return as_type<float2>(uint2(varyings[i], varyings[i + 1]));
}

kernel void shade_pixels(device uint *image [[buffer(0)]],
                         constant Draw &draw [[buffer(1)]],
                         const device uint *texture [[buffer(2)]],
                         const device uint *varyings [[buffer(3)]],
                         constant uchar *tiles [[buffer(4)]],
                         constant Fragment &state [[buffer(5)]],
                         device atomic_uint *stats [[buffer(6)]],
                         constant FragmentOp *ops [[buffer(7)]],
                         constant uint *constants [[buffer(8)]],
                         const device Triangle *triangles [[buffer(9)]],
                         uint2 pos [[thread_position_in_grid]])
{
    bool failed = false;
    uint hits = 0;
    uint2 xy = pos + uint2(draw.x, draw.y);
    uint2 tile = xy / 16;
    if (pos.x < draw.width && pos.y < draw.height &&
        (!draw.tile_map || (tiles[tile.y * 32 + tile.x / 8] & (1 << (tile.x % 8))))) {
        uint index = pos.y * draw.width + pos.x;
        uint color = state.opaque ? 0 : image[index];
        if (!draw.count) {
            color = run_fragment(texture, state, ops, constants, float4(0), xy, color, failed);
            hits = 1;
        }
        for (uint i = 0; i < draw.count && !failed; i++) {
            const device Triangle &t = triangles[i];
            if (pos.x < t.minx || pos.x > t.maxx || pos.y < t.miny || pos.y > t.maxy) { continue; }
            bool covered = true;
            for (uint a = 0; a < 3; a++) {
                covered &= t.edge[a] + t.dx[a] * pos.x + t.dy[a] * pos.y >= 0;
            }
            if (!covered) { continue; }
            uint2 corner = uint2(t.minx, t.miny);
            uint width = t.maxx - t.minx + 1;
            float2 uv = read_varying(varyings, t.varying[0], pos, corner, width);
            float2 uv2 = read_varying(varyings, t.varying[1], pos, corner, width);
            color = run_fragment(texture, state, ops, constants, float4(uv, uv2), xy, color, failed);
            hits++;
        }
        if (hits && !failed) { image[index] = color; }
    }
    uint total = simd_sum(hits);
    bool any_failed = simd_any(failed);
    if (simd_is_first()) {
        if (total) { atomic_fetch_add_explicit(stats, total, memory_order_relaxed); }
        if (any_failed) { atomic_store_explicit(stats + 1, 1u, memory_order_relaxed); }
    }
}
)
