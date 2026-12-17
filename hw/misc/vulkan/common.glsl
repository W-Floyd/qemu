/* Shared GLSL helpers for the Vulkan backend shaders. */
const uint MODE_SOLID = 0u;
const uint MODE_CONSTANT_BLEND = 1u;
const uint MODE_TEXTURE = 2u;
const uint MODE_PREMULTIPLIED = 3u;
const uint MODE_RELOAD = 4u;

uint clz32(uint v)
{
    return v == 0u ? 32u : 31u - uint(findMSB(int(v)));
}

uint clz64(uint64_t v)
{
    uint hi = uint(v >> 32u);
    uint lo = uint(v);
    return hi != 0u ? clz32(hi) : 32u + clz32(lo);
}

/* texel() with the frag16 channel order and format swizzle. */
uint texel_swizzle(uint color, uint order, uint swizzle)
{
    if (order != 229u) {
        if ((order & 4u) != 0u) {
            color = (color & 0xff00ff00u) | ((color & 255u) << 16u) |
                    ((color >> 16u) & 255u);
        }
        if ((order & 16u) != 0u) {
            color |= 0xff000000u;
        }
    }
    if (swizzle == 0x688u) {
        return color;
    }
    uint out_color = 0u;
    for (uint c = 0u; c < 4u; c++) {
        uint s = (swizzle >> (c * 3u)) & 7u;
        uint v = s < 4u ? (color >> (s * 8u)) & 255u : s == 5u ? 255u : 0u;
        out_color |= v << (c * 8u);
    }
    return out_color;
}

#define GPU_F_INVALID 0
#define GPU_F_HADD 1
#define GPU_F_HFMA 2
#define GPU_F_FMA 3
#define GPU_F_FADD 4
#define GPU_F_FMAX 5
#define GPU_F_FRCP 6
#define GPU_F_CSEL 7
#define GPU_F_MKVEC 8
#define GPU_F_SHADDXL 9
#define GPU_F_S16_TO_S32 10
#define GPU_F_VARYING 11
#define GPU_F_SAMPLE 12
#define GPU_F_FETCH 13
#define GPU_F_PRELOAD 14
#define GPU_F_POSITION 15
#define GPU_F_ATEST 16
#define GPU_F_EXPORT 17

#define GPU_FRAGMENT_REGISTERS 32

struct BlendFloat { uint64_t mantissa; int exponent; bool negative; };
struct BlendWide { uint64_t hi, lo; };

BlendFloat blend_float(uint bits)
{
    if ((bits & 0x80000000u) != 0u) { return BlendFloat(0ul, 0, false); }
    if (bits >= 0x3f800000u) { return BlendFloat(uint64_t(1) << 52u, 0, false); }
    uint exp = bits >> 23u;
    uint fraction = bits & 0x7fffffu;
    if (exp != 0u) {
        return BlendFloat(uint64_t(fraction | 0x800000u) << 29u, int(exp) - 127, false);
    }
    if (fraction == 0u) { return BlendFloat(0ul, 0, false); }
    uint shift = clz32(fraction) - 8u;
    return BlendFloat(uint64_t(fraction) << (29u + shift), -126 - int(shift), false);
}

BlendFloat blend_unorm(uint n, uint d)
{
    if (n == 0u) { return BlendFloat(0ul, 0, false); }
    int exp = int(clz32(d)) - int(clz32(n));
    if ((n << uint(-exp)) < d) { exp--; }
    uint shift = uint(20 - exp);
    uint64_t high = (uint64_t(n) << 32u) / uint64_t(d);
    uint64_t rest = ((uint64_t(n) << 32u) - high * uint64_t(d)) << shift;
    uint64_t mantissa = (high << shift) +
                        (rest + uint64_t(d) / 2ul) / uint64_t(d);
    return BlendFloat(mantissa, exp, false);
}

BlendWide blend_align(BlendWide a, uint shift)
{
    if (shift == 0u) { return a; }
    if (shift < 64u) {
        return BlendWide(a.hi >> shift,
                         (a.hi << (64u - shift)) | (a.lo >> shift) |
                         ((a.lo << (64u - shift)) != 0ul ? 1ul : 0ul));
    }
    if (shift == 64u) {
        return BlendWide(0ul, a.hi | (a.lo != 0ul ? 1ul : 0ul));
    }
    if (shift < 128u) {
        return BlendWide(0ul, (a.hi >> (shift - 64u)) |
                              ((((a.hi << (128u - shift)) != 0ul) || (a.lo != 0ul))
                                   ? 1ul : 0ul));
    }
    return BlendWide(0ul, ((a.hi != 0ul) || (a.lo != 0ul)) ? 1ul : 0ul);
}

BlendFloat blend_pack(BlendWide value, int exp, bool neg)
{
    if ((value.hi | value.lo) == 0ul) { return BlendFloat(0ul, 0, false); }
    int lead = value.hi != 0ul ? 127 - int(clz64(value.hi)) : 63 - int(clz64(value.lo));
    int shift = lead - 54;
    uint64_t rounded = shift > 0 ? blend_align(value, uint(shift)).lo
                                 : value.lo << uint(-shift);
    uint64_t mantissa = rounded >> 2u;
    if ((rounded & 3ul) > 2ul || ((rounded & 3ul) == 2ul && (mantissa & 1ul) != 0ul)) {
        mantissa += 1ul;
    }
    exp += lead - 126;
    if ((mantissa >> 53u) != 0ul) { mantissa >>= 1u; exp++; }
    return BlendFloat(mantissa, exp, neg);
}

BlendFloat blend_sum(BlendWide a, int ae, bool an, BlendWide b, int be, bool bn)
{
    if ((a.hi | a.lo) == 0ul) { return blend_pack(b, be, bn); }
    if ((b.hi | b.lo) == 0ul) { return blend_pack(a, ae, an); }
    int exp = max(ae, be);
    a = blend_align(a, uint(exp - ae));
    b = blend_align(b, uint(exp - be));
    if (an == bn) {
        uint64_t lo = a.lo + b.lo;
        return blend_pack(BlendWide(a.hi + b.hi + (lo < a.lo ? 1ul : 0ul), lo), exp, an);
    }
    if (a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo)) {
        BlendWide temp = a;
        a = b;
        b = temp;
        an = bn;
    }
    return blend_pack(BlendWide(a.hi - b.hi - (a.lo < b.lo ? 1ul : 0ul), a.lo - b.lo),
                      exp, an);
}

BlendFloat blend_add(BlendFloat a, BlendFloat b)
{
    return blend_sum(BlendWide(a.mantissa << 10u, 0ul), a.exponent, a.negative,
                     BlendWide(b.mantissa << 10u, 0ul), b.exponent, b.negative);
}

BlendFloat blend_fma(BlendFloat a, BlendFloat b, BlendFloat c)
{
    if (a.mantissa == 0ul || b.mantissa == 0ul) { return c; }
    uint64_t al = uint64_t(uint(a.mantissa));
    uint64_t bl = uint64_t(uint(b.mantissa));
    uint64_t ah = a.mantissa >> 32u;
    uint64_t bh = b.mantissa >> 32u;
    uint64_t cross = al * bh + bl * ah;
    uint64_t low = al * bl;
    uint64_t lo = low + (cross << 32u);
    uint64_t hi = ah * bh + (cross >> 32u) + (lo < low ? 1ul : 0ul);
    uint shift = clz64(hi) - 1u;
    return blend_sum(BlendWide((hi << shift) | (lo >> (64u - shift)), lo << shift),
                     a.exponent + b.exponent + 22 - int(shift),
                     a.negative != b.negative,
                     BlendWide(c.mantissa << 10u, 0ul), c.exponent, c.negative);
}

uint blend_exact(uvec4 words, uint dst, uint c, uint f, uint flags)
{
    BlendFloat zero = BlendFloat(0ul, 0, false);
    BlendFloat one = BlendFloat(uint64_t(1) << 52u, 0, false);
    BlendFloat s = blend_float(words[c]);
    BlendFloat d = blend_unorm((dst >> (8u * c)) & 255u, 255u);
    BlendFloat a;
    if ((f & 3u) == 1u) { a = zero; }
    else if ((f & 3u) == 2u) { a = s; }
    else { a = d; }
    uint bsel = (f >> 4u) & 3u;
    uint csel = (f >> 8u) & 7u;
    BlendFloat minus_d = d;
    minus_d.negative = true;
    BlendFloat b;
    if (bsel == 0u) { b = blend_add(s, minus_d); }
    else if (bsel == 1u) { b = blend_add(s, d); }
    else if (bsel == 2u) { b = s; }
    else { b = d; }
    BlendFloat twice_s = s;
    twice_s.exponent++;
    BlendFloat factor;
    if (csel == 1u) { factor = zero; }
    else if (csel == 2u) { factor = s; }
    else if (csel == 3u) { factor = d; }
    else if (csel == 4u) { factor = twice_s; }
    else if (csel == 5u) { factor = blend_float(words.w); }
    else if (csel == 6u) { factor = blend_unorm(dst >> 24u, 255u); }
    else { factor = blend_unorm(flags >> 16u, 65535u); }
    if ((f & 8u) != 0u) { a.negative = !a.negative; }
    if ((f & 128u) != 0u) { b.negative = !b.negative; }
    if ((f & 2048u) != 0u) {
        factor.negative = !factor.negative;
        factor = blend_add(one, factor);
    }
    BlendFloat value = blend_fma(b, factor, a);
    if (value.negative || value.mantissa == 0ul) { return 0u; }
    if (value.exponent >= 0) { return 255u; }
    value = blend_fma(value, BlendFloat(uint64_t(255) << 45u, 7, false), zero);
    if (value.exponent < -1) { return 0u; }
    uint shift = uint(52 - value.exponent);
    uint64_t integer = value.mantissa >> shift;
    uint64_t fraction = value.mantissa & ((uint64_t(1) << shift) - 1ul);
    uint64_t midpoint = uint64_t(1) << (shift - 1u);
    return uint(integer + ((fraction > midpoint ||
                            (fraction == midpoint && (integer & 1ul) != 0ul)) ? 1ul : 0ul));
}

uint half_to_float(uint h)
{
    h &= 65535u;
    uint sign = (h & 0x8000u) << 16u;
    uint exp = (h >> 10u) & 31u;
    uint mant = h & 1023u;
    if (exp == 31u) { return sign | 0x7f800000u | (mant << 13u); }
    if (exp != 0u) { return sign | ((exp + 112u) << 23u) | (mant << 13u); }
    if (mant == 0u) { return sign; }
    uint shift = clz32(mant) - 21u;
    return sign | ((113u - shift) << 23u) | (((mant << shift) & 1023u) << 13u);
}

uint float_to_half(uint u)
{
    uint sign = (u >> 16u) & 0x8000u;
    uint exp = (u >> 23u) & 255u;
    uint mant = u & 0x7fffffu;
    if (exp == 255u) { return sign | 0x7c00u | (mant != 0u ? 0x200u : 0u); }
    if (exp > 142u) { return sign | 0x7c00u; }
    if (exp < 102u) { return sign; }
    uint value = exp < 113u ? mant | 0x800000u : mant;
    uint shift = exp < 113u ? 126u - exp : 13u;
    uint round = (1u << (shift - 1u)) - 1u + ((value >> shift) & 1u);
    uint rounded = (value + round) >> shift;
    return sign | (exp < 113u ? rounded : ((exp - 112u) << 10u) + rounded);
}

float modifier(uint value, bool absolute, bool negative)
{
    return uintBitsToFloat((value & (absolute ? 0x7fffffffu : 0xffffffffu)) ^
                           (negative ? 0x80000000u : 0u));
}

float half_lane(uint value, uint swizzle, uint lane, bool absolute, bool negative)
{
    return modifier(half_to_float(value >> (16u * ((swizzle >> lane) & 1u))),
                    absolute, negative);
}

bool isfinite_f(float v) { return !isinf(v) && !isnan(v); }
bool isfinite_v(vec4 v) { return all(not(isinf(v))) && all(not(isnan(v))); }

float float_result(float value, uint clamp_mode, uint bits)
{
    if ((clamp_mode == 1u || clamp_mode == 3u) && value < 0.0) { value = 0.0; }
    if (clamp_mode == 2u && value < -1.0) { value = -1.0; }
    if (clamp_mode >= 2u && value > 1.0) { value = 1.0; }
    if ((bits & (1u << 25u)) != 0u && isnan(value)) { value = 0.0; }
    if ((bits & (1u << 24u)) != 0u && isinf(value)) {
        value = uintBitsToFloat(0x7f7fffffu | (floatBitsToUint(value) & 0x80000000u));
    }
    return value;
}

uint half_alu(uint op, uint bits, uvec3 src, inout bool failed)
{
    bool fused = op == GPU_F_HFMA;
    bool fma_unit = (bits & (1u << 23u)) != 0u;
    uint packed = 0u;
    for (uint lane = 0u; lane < 2u; lane++) {
        float x = half_lane(src.x, (bits >> 9u) & 3u, lane,
                            !fused && !fma_unit && ((bits & (1u << 15u)) != 0u),
                            !fused && ((bits & (1u << 7u)) != 0u));
        float y = half_lane(src.y, (bits >> 11u) & 3u, lane,
                            !fused && !fma_unit && ((bits & (1u << 6u)) != 0u),
                            (bits & (1u << (fused ? 17u : 8u))) != 0u);
        float z = fused ? half_lane(src.z, (bits >> 19u) & 3u, lane, false,
                                    (bits & (1u << 18u)) != 0u) : y;
        precise float product = fused ? x * y : x;
        precise float value = product + z;
        uint raw = floatBitsToUint(value);
        uint exponent = (raw >> 23u) & 255u;
        uint shift = exponent < 113u ? 126u - exponent : 13u;
        if (exponent < 255u && shift < 32u &&
            ((raw | 0x800000u) & ((1u << shift) - 1u)) == (1u << (shift - 1u))) {
            float large = abs(product) < abs(z) ? z : product;
            float small = abs(product) < abs(z) ? product : z;
            precise float residual = small - (value - large);
            bool toward_zero = (residual > 0.0) != (value > 0.0);
            int power_boundary = (((raw & 0x7fffffu) == 0u) && toward_zero) ? 1 : 0;
            if (abs(residual) > ldexp(1.0, int(exponent) - 180 - power_boundary)) {
                raw += ((residual > 0.0) == (value > 0.0)) ? 1u : 0xffffffffu;
                value = uintBitsToFloat(raw);
            }
        }
        value = float_result(value, (fused || fma_unit) ? ((bits >> 15u) & 3u) : 0u, bits);
        failed = failed || isnan(value);
        uint h = float_to_half(floatBitsToUint(value));
        if ((bits & (1u << 24u)) != 0u && (h & 0x7fffu) == 0x7c00u) {
            h = (h & 0x8000u) | 0x7bffu;
        }
        packed |= h << (16u * lane);
    }
    return packed;
}

bool subnormal(uint raw)
{
    return (raw & 0x7f800000u) == 0u && (raw & 0x7fffffu) != 0u;
}
