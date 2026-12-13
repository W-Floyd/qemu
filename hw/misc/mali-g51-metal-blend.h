/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
GPU_METAL_SOURCE(
// Metal lacks binary64 ALU. Near an RGBA8 rounding boundary, evaluate the
// CPU's binary64 blend operations in integer arithmetic. The blend domain
// needs finite normal binary64 values and zero only.
struct BlendFloat {
    ulong mantissa;
    int exponent;
    bool negative;
};

struct BlendWide {
    ulong hi, lo;
};

BlendFloat blend_float(uint bits)
{
    if (bits & 0x80000000u) { return {0, 0, false}; }
    if (bits >= 0x3f800000u) { return {1ul << 52, 0, false}; }
    uint exp = bits >> 23;
    uint fraction = bits & 0x7fffff;
    if (exp) { return {ulong(fraction | 0x800000) << 29, int(exp) - 127, false}; }
    if (!fraction) { return {0, 0, false}; }
    uint shift = clz(fraction) - 8;
    return {ulong(fraction) << (29 + shift), -126 - int(shift), false};
}

BlendFloat blend_unorm(uint n, uint d)
{
    if (!n) { return {0, 0, false}; }
    int exp = int(clz(d)) - int(clz(n));
    if ((n << -exp) < d) { exp--; }
    uint shift = 20 - exp;
    ulong high = (ulong(n) << 32) / d;
    ulong rest = ((ulong(n) << 32) - high * d) << shift;
    ulong mantissa = (high << shift) + (rest + d / 2) / d;
    return {mantissa, exp, false};
}

BlendWide blend_align(BlendWide a, uint shift)
{
    if (shift == 0) { return a; }
    if (shift < 64) {
        return {a.hi >> shift, (a.hi << (64 - shift)) | (a.lo >> shift) |
                               ((a.lo << (64 - shift)) != 0)};
    }
    if (shift == 64) { return {0, a.hi | (a.lo != 0)}; }
    if (shift < 128) {
        return {0, (a.hi >> (shift - 64)) | ((a.hi << (128 - shift)) != 0 || a.lo != 0)};
    }
    return {0, a.hi != 0 || a.lo != 0};
}

BlendFloat blend_pack(BlendWide value, int exp, bool neg)
{
    if (!(value.hi | value.lo)) { return {0, 0, false}; }
    int lead = value.hi ? 127 - int(clz(value.hi)) : 63 - int(clz(value.lo));
    int shift = lead - 54;
    ulong rounded = shift > 0 ? blend_align(value, shift).lo : value.lo << -shift;
    ulong mantissa = rounded >> 2;
    mantissa += (rounded & 3) > 2 || ((rounded & 3) == 2 && (mantissa & 1));
    exp += lead - 126;
    if (mantissa >> 53) { mantissa >>= 1; exp++; }
    return {mantissa, exp, neg};
}

BlendFloat blend_sum(BlendWide a, int ae, bool an, BlendWide b, int be, bool bn)
{
    if (!(a.hi | a.lo)) { return blend_pack(b, be, bn); }
    if (!(b.hi | b.lo)) { return blend_pack(a, ae, an); }
    int exp = max(ae, be);
    a = blend_align(a, exp - ae);
    b = blend_align(b, exp - be);
    if (an == bn) {
        ulong lo = a.lo + b.lo;
        return blend_pack({a.hi + b.hi + (lo < a.lo), lo}, exp, an);
    }
    if (a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo)) {
        BlendWide temp = a;
        a = b;
        b = temp;
        an = bn;
    }
    return blend_pack({a.hi - b.hi - (a.lo < b.lo), a.lo - b.lo}, exp, an);
}

BlendFloat blend_add(BlendFloat a, BlendFloat b)
{
    return blend_sum({a.mantissa << 10, 0}, a.exponent, a.negative,
                     {b.mantissa << 10, 0}, b.exponent, b.negative);
}

BlendFloat blend_fma(BlendFloat a, BlendFloat b, BlendFloat c)
{
    if (!a.mantissa || !b.mantissa) { return c; }
    ulong al = uint(a.mantissa), bl = uint(b.mantissa);
    ulong ah = a.mantissa >> 32, bh = b.mantissa >> 32;
    ulong cross = al * bh + bl * ah, low = al * bl;
    ulong lo = low + (cross << 32);
    ulong hi = ah * bh + (cross >> 32) + (lo < low);
    uint shift = clz(hi) - 1;
    return blend_sum({(hi << shift) | (lo >> (64 - shift)), lo << shift},
                    a.exponent + b.exponent + 22 - int(shift), a.negative != b.negative,
                    {c.mantissa << 10, 0}, c.exponent, c.negative);
}

uint blend_exact(uint4 words, uint dst, uint c, uint f, uint flags)
{
    const BlendFloat zero = {0, 0, false}, one = {1ul << 52, 0, false};
    BlendFloat s = blend_float(words[c]);
    BlendFloat d = blend_unorm((dst >> (8 * c)) & 255, 255);
    BlendFloat a = (f & 3) == 1 ? zero : (f & 3) == 2 ? s : d;
    uint bsel = (f >> 4) & 3, csel = (f >> 8) & 7;
    BlendFloat minus_d = d;
    minus_d.negative = true;
    BlendFloat b = bsel == 0 ? blend_add(s, minus_d) :
                   bsel == 1 ? blend_add(s, d) : bsel == 2 ? s : d;
    BlendFloat twice_s = s;
    twice_s.exponent++;
    BlendFloat factor = csel == 1 ? zero : csel == 2 ? s : csel == 3 ? d :
                        csel == 4 ? twice_s : csel == 5 ? blend_float(words.w) :
                        csel == 6 ? blend_unorm(dst >> 24, 255) : blend_unorm(flags >> 16, 65535);
    if (f & 8) { a.negative = !a.negative; }
    if (f & 128) { b.negative = !b.negative; }
    if (f & 2048) {
        factor.negative = !factor.negative;
        factor = blend_add(one, factor);
    }
    BlendFloat value = blend_fma(b, factor, a);
    if (value.negative || !value.mantissa) { return 0; }
    if (value.exponent >= 0) { return 255; }
    value = blend_fma(value, {255ul << 45, 7, false}, zero);
    if (value.exponent < -1) { return 0; }
    uint shift = 52 - value.exponent;
    ulong integer = value.mantissa >> shift;
    ulong fraction = value.mantissa & ((1ul << shift) - 1);
    ulong midpoint = 1ul << (shift - 1);
    return uint(integer + (fraction > midpoint || (fraction == midpoint && (integer & 1))));
}
)
