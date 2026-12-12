/* SPDX-License-Identifier: GPL-2.0-or-later
 * Clause unpacking (MIT licensed upstream) adapted from Mesa mesa-24.3.0 disassemble.c.
 * Copyright (C) 2019 Connor Abbott <cwabbott0@gmail.com>
 * Copyright (C) 2019 Lyude Paul <thatslyude@gmail.com>
 * Copyright (C) 2019 Ryan Houdek <Sonicadvance1@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 * IN THE SOFTWARE.
 */
#ifndef MALI_BIFROST_H
#define MALI_BIFROST_H
#include <math.h>
#include <float.h>
#include <fenv.h>
#include <stdlib.h>

#define BI_MAX_CLAUSES 64
#define BI_MAX_QUADS 256

typedef struct BITuple {
    uint32_t fma_bits, add_bits;
    uint64_t reg_bits;
} BITuple;
typedef struct BIClause {
    BITuple instrs[8];
    uint64_t constants[6], header;
    unsigned count, size, constant_mask;
} BIClause;

static uint64_t bi_bits(uint32_t word, unsigned lo, unsigned high)
{
    return ((uint64_t)word >> lo) & ((1ULL << (high - lo)) - 1);
}

/* Only ordinary constants: PC-relative constant modifiers require branch
 * execution and are rejected. No guessed program length or zero terminator. */
static bool bi_constant_mod(unsigned m1, unsigned m2)
{
    return m1 == 0 || m1 >= 8;
}

static bool bi_decode_clause(GPUExec *e, uint64_t pc, BIClause *c)
{
    BITuple *instrs = c->instrs;
    struct { uint64_t raw[6]; } consts = {0};
    unsigned num_instrs = 0;
    unsigned stage = 0;
    uint64_t header_bits = 0;
    uint32_t storage[4], *words = storage;
    memset(c, 0, sizeof(*c));
   unsigned i;
   for (i = 0; i < 16; i++) {

      if (!gpu_memory(e, pc + i * 16, storage, 16, false)) { return false; }
      unsigned tag = bi_bits(words[0], 0, 8);
      /* Validate the packing grammar before combining split tuple fields.
       * A missing/out-of-order quad must not become a zero-filled opcode. */
      unsigned group = (tag >> 3) & 7, low = tag & 7;
      bool z = tag & 64;
      if (tag & 128) {
         /* Format 5 directly follows format 2 in five-to-eight-tuple
          * clauses. Format 10 follows the second split tuple in format 7. */
         if ((stage == 2 || stage == 3) && !z) { stage = 5; }
         else if (stage == 4 && z) { stage = 6; }
         else { return false; }
      } else if (group == 1 || group == 5) {
         if (stage || (group == 5 && z)) { return false; }
         stage = group == 1 ? 10 : 1;
      } else if (group == 4) {
         if (stage == 1 && !z) { stage = 2; }
         else if ((stage == 3 || stage == 5) && z) { stage = 4; }
         else { return false; }
      } else if (group == 0) {
         if (low == 3 && stage == 1) { stage = 10; }
         else if (low == 4 && stage == 2) { stage = 10; }
         else if ((low == 1 || low == 5) && stage == 2) {
            if (low == 1 && z) { return false; }
            stage = low == 1 ? 3 : 10;
         } else if ((low == 6 || low == 7) && stage == 4) { stage = 10; }
         else { return false; }
      } else if ((group == 2 && stage == 5) || (group == 3 && stage == 6)) {
         stage = 10;
      } else if (group < 6 || stage != 10) { return false; }

      // speculatively decode some things that are common between many formats,
      // so we can share some code
      BITuple main_instr = {};
      // 20 bits
      main_instr.add_bits = bi_bits(words[2], 2, 32 - 13);
      // 23 bits
      main_instr.fma_bits = bi_bits(words[1], 11, 32) | bi_bits(words[2], 0, 2)
                                                        << (32 - 11);
      // 35 bits
      main_instr.reg_bits = ((uint64_t)bi_bits(words[1], 0, 11)) << 24 |
                            (uint64_t)bi_bits(words[0], 8, 32);

      uint64_t const0 = bi_bits(words[0], 8, 32) << 4 | (uint64_t)words[1] << 28 |
                        bi_bits(words[2], 0, 4) << 60;
      uint64_t const1 = bi_bits(words[2], 4, 32) << 4 | (uint64_t)words[3] << 32;

      /* Z-bit */
      bool stop = tag & 0x40;


      if (tag & 0x80) {
         /* Format 5 or 10 */
         unsigned idx = stop ? 5 : 2;
         main_instr.add_bits |= ((tag >> 3) & 0x7) << 17;
         instrs[idx + 1] = main_instr;
         instrs[idx].add_bits = bi_bits(words[3], 0, 17) | ((tag & 0x7) << 17);
         instrs[idx].fma_bits |= bi_bits(words[2], 19, 32) << 10;
         consts.raw[0] = bi_bits(words[3], 17, 32) << 4;
      } else {
         bool done = false;
         switch ((tag >> 3) & 0x7) {
         case 0x0:
            switch (tag & 0x7) {
            case 0x3:
               /* Format 1 */
               main_instr.add_bits |= bi_bits(words[3], 29, 32) << 17;
               instrs[1] = main_instr;
               num_instrs = 2;
               done = stop;
               break;
            case 0x4:
               /* Format 3 */
               instrs[2].add_bits =
                  bi_bits(words[3], 0, 17) | bi_bits(words[3], 29, 32) << 17;
               instrs[2].fma_bits |= bi_bits(words[2], 19, 32) << 10;
               consts.raw[0] = const0;
               if (!bi_constant_mod(bi_bits(words[2], 4, 8), 0)) { return false; }
               num_instrs = 3;
               c->constant_mask |= 1;
               done = stop;
               break;
            case 0x1:
            case 0x5:
               /* Format 4 */
               instrs[2].add_bits =
                  bi_bits(words[3], 0, 17) | bi_bits(words[3], 29, 32) << 17;
               instrs[2].fma_bits |= bi_bits(words[2], 19, 32) << 10;
               main_instr.add_bits |= bi_bits(words[3], 26, 29) << 17;
               instrs[3] = main_instr;
               if ((tag & 0x7) == 0x5) {
                  num_instrs = 4;
                  done = stop;
               }
               break;
            case 0x6:
               /* Format 8 */
               instrs[5].add_bits =
                  bi_bits(words[3], 0, 17) | bi_bits(words[3], 29, 32) << 17;
               instrs[5].fma_bits |= bi_bits(words[2], 19, 32) << 10;
               consts.raw[0] = const0;
               if (!bi_constant_mod(bi_bits(words[2], 4, 8), 0)) { return false; }
               num_instrs = 6;
               c->constant_mask |= 1;
               done = stop;
               break;
            case 0x7:
               /* Format 9 */
               instrs[5].add_bits =
                  bi_bits(words[3], 0, 17) | bi_bits(words[3], 29, 32) << 17;
               instrs[5].fma_bits |= bi_bits(words[2], 19, 32) << 10;
               main_instr.add_bits |= bi_bits(words[3], 26, 29) << 17;
               instrs[6] = main_instr;
               num_instrs = 7;
               done = stop;
               break;
            default:
               return false;
            }
            break;
         case 0x2:
         case 0x3: {
            /* Format 6 or 11 */
            unsigned idx = ((tag >> 3) & 0x7) == 2 ? 4 : 7;
            main_instr.add_bits |= (tag & 0x7) << 17;
            instrs[idx] = main_instr;
            consts.raw[0] |=
               (bi_bits(words[2], 19, 32) | ((uint64_t)words[3] << 13)) << 19;
            c->constant_mask |= 1;
            num_instrs = idx + 1;
            done = stop;
            break;
         }
         case 0x4: {
            /* Format 2 */
            unsigned idx = stop ? 4 : 1;
            main_instr.add_bits |= (tag & 0x7) << 17;
            instrs[idx] = main_instr;
            instrs[idx + 1].fma_bits |= bi_bits(words[3], 22, 32);
            instrs[idx + 1].reg_bits =
               bi_bits(words[2], 19, 32) | (bi_bits(words[3], 0, 22) << (32 - 19));
            break;
         }
         case 0x1:
            /* Format 0 - followed by constants */
            num_instrs = 1;
            done = stop;
            /* fall through */
         case 0x5:
            /* Format 0 - followed by instructions */
            header_bits =
               bi_bits(words[2], 19, 32) | ((uint64_t)words[3] << (32 - 19));
            main_instr.add_bits |= (tag & 0x7) << 17;
            instrs[0] = main_instr;
            break;
         case 0x6:
         case 0x7: {
            /* Format 12 */
            unsigned pos = tag & 0xf;

            struct {
               unsigned const_idx;
               unsigned nr_tuples;
            } pos_table[0x10] = {{0, 1}, {0, 2}, {0, 4}, {1, 3},
                                 {1, 5}, {2, 4}, {0, 7}, {1, 6},
                                 {3, 5}, {1, 8}, {2, 7}, {3, 6},
                                 {3, 8}, {4, 7}, {5, 6}, {~0, ~0}};

            bool valid_count = pos_table[pos].nr_tuples == num_instrs;
            if (!valid_count) { return false; }

            unsigned const_idx = pos_table[pos].const_idx;
            if (const_idx >= 5) { return false; }
            if (c->constant_mask & (3u << const_idx)) { return false; }
            c->constant_mask |= 3u << const_idx;

            consts.raw[const_idx] = const0;
            consts.raw[const_idx + 1] = const1;

            /* Calculate M values from A, B and 4-bit
             * unsigned arithmetic. Mathematically it
             * should be (A - B) % 16 but we use this
             * alternate form to avoid sign issues */

            unsigned A1 = bi_bits(words[2], 0, 4);
            unsigned B1 = bi_bits(words[3], 28, 32);
            unsigned A2 = bi_bits(words[1], 0, 4);
            unsigned B2 = bi_bits(words[2], 28, 32);

            unsigned M1 = (16 + A1 - B1) & 0xF;
            unsigned M2 = (16 + A2 - B2) & 0xF;

            if (!bi_constant_mod(M1, M2)) { return false; }

            done = stop;
            break;
         }
         default:
            break;
         }

         if (done)
            break;
      }
   }

    if (i == 16 || !num_instrs || num_instrs > 8 || stage != 10) { return false; }
    c->count = num_instrs; c->size = (i + 1) * 16; c->header = header_bits;
    memcpy(c->constants, consts.raw, sizeof(c->constants));
    return true;
}

/* The execution subset below is GPL-2.0-or-later. Descriptor fields and
 * opcode masks follow Mesa's v7.xml, ISA.xml and bifrost.h, pinned in docs.
 * This is a scalar, straight-line reference backend, not a silicon simulator.
 */
typedef struct BIValue { uint32_t u; bool valid; } BIValue;
typedef struct BIRegs {
    unsigned fau, r[3], op2, op3;
    bool read[3], fma3;
} BIRegs;
typedef enum BIOp {
    BI_UNSUPPORTED, BI_HADD, BI_HFMA, BI_NOP, BI_MOV, BI_FMA, BI_FADD, BI_FMAX, BI_FRCP,
    BI_CSEL, BI_LD_ATTR, BI_LEA_ATTR, BI_ST_CVT, BI_MKVEC, BI_SHADDXL, BI_STORE,
    BI_LDEXP,
    BI_S16_TO_S32
} BIOp;
typedef struct BIStore {
    uint64_t va, pa[2];
    uint8_t data[16];
    unsigned size, first_size;
} BIStore;
#define BI_MAX_STORES 16384
#define BI_MAX_VERTICES 4096

typedef struct BIProgram {
    BIClause clauses[BI_MAX_CLAUSES];
    unsigned count, tuples;
    uint32_t uniforms[254];
    unsigned uniform_count;
    uint8_t draw[128], state[64];
    BIStore *stores;
    unsigned store_count;
} BIProgram;

static BIValue bi_value(uint32_t u) { return (BIValue){u, true}; }
static float bi_float(uint32_t u)
{
    float f; memcpy(&f, &u, 4); return f;
}
static uint32_t bi_uint(float f)
{
    uint32_t u; memcpy(&u, &f, 4); return u;
}

static bool bi_regs(uint64_t bits, bool first, BIRegs *r)
{
    /* Port 0/1 mirror encoding; port 2/3 control describes previous tuple
     * writeback. On the final tuple, wrap to the first register block. */
    static const uint8_t table[32][3] = {
        [1]={1,3,1}, [2]={1,4,1}, [3]={1,2,1},
        [4]={1,3,0}, [5]={1,4,0}, [6]={1,2,0},
        [7]={3,3,0}, [8]={3,4,0}, [9]={3,2,0},
        [10]={4,3,0}, [11]={4,4,0}, [12]={4,2,0},
        [13]={2,3,0}, [14]={2,4,0}, [15]={2,2,0},
        [16]={0,0,1}, [17]={0,2,1}, [18]={0,3,1}, [19]={0,4,1},
        [20]={1,0,0}, [21]={0,2,0}, [22]={0,3,0}, [23]={0,4,0},
        [24]={3,4,0}, [26]={4,3,0}, [27]={0,0,1}
    };
    unsigned r0 = (bits >> 20) & 31, r1 = (bits >> 25) & 63;
    unsigned ctrl = (bits >> 31) & 15, r3 = (bits >> 8) & 63;
    memset(r, 0, sizeof(*r));
    r->fau = bits & 255; r->r[2] = (bits >> 14) & 63;
    if (!ctrl) {
        ctrl = r1 >> 2;
        r->read[0] = !(r1 & 2);
        r->r[0] = r0 | ((r1 & 1) << 5);
    } else {
        r->read[0] = r->read[1] = true;
        r->r[0] = r0 <= r1 ? r0 : 63 - r0;
        r->r[1] = r0 <= r1 ? r1 : 63 - r1;
    }
    if (first) { ctrl = (ctrl & 7) | ((ctrl & 8) << 1); }
    else if (r->r[2] == r3) { ctrl += 16; }
    if (ctrl >= 32 || (!table[ctrl][0] && !table[ctrl][1] && !table[ctrl][2])) {
        return false;
    }
    r->op2 = table[ctrl][0]; r->op3 = table[ctrl][1];
    r->fma3 = table[ctrl][2]; r->read[2] = r->op2 == 1;
    /* Half-register writes and MIX modes are outside this subset. */
    return r->op2 < 3 && r->op3 < 3;
}

static BIOp bi_opcode(uint32_t b, bool fma)
{
    if (fma) {
        /* Packed FMA-unit ADD with ordinary (unmodified) source ordering. */
        if ((b & 0x7e0000) == 0x6c0000 && !(b & ((3u << 13) | (1u << 6))) &&
            (b & 7) <= ((b >> 3) & 7) && (b & 7) != 2 && ((b >> 3) & 7) != 2) {
            return BI_HADD;
        }
        if ((b & 0x600000) == 0x400000 && !(b & (3u << 13)) &&
            (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_HFMA; }
        if ((b & 0x7ffff8) == 0x701968) { return BI_MOV; }
        if ((b & 0x7fffe8) == 0x700cc0 && (b & 7) != 2) { return BI_S16_TO_S32; }
        if ((b & 0x7fff00) == 0x70f000 && (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_MKVEC; }
        if ((b & 0x7ff800) == 0x70e000 && ((b >> 9) & 3) < 3 &&
            (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_SHADDXL; }
        if (b == 0x701963) { return BI_NOP; }
        if ((b & 0x600000) == 0 && !(b & (3u << 13)) &&
            (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_FMA; }
        if ((b & 0x7e0000) == 0x2c0000 &&
            !(b & (3u << 13)) &&
            (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_FADD; }
        if ((b & 0x7fc000) == 0x2e0000 && ((b >> 12) & 3) < 3 &&
            (b & 7) != 2 && ((b >> 3) & 7) != 2) { return BI_CSEL; }
    } else {
        if ((b & 0xf0000) == 0xa0000 && !(b & (3u << 13))) { return BI_HADD; }
        if ((b & 0xfff00) == 0x75300) { return BI_MKVEC; }
        if (((b & 0xffe00) == 0x61200 || (b & 0xffe00) == 0x62e00) &&
            ((b >> 6) & 7) == 1) { return BI_STORE; }
        if (b == 0x3d964) { return BI_NOP; }
        if ((b & 0xffff8) == 0x3d968) { return BI_MOV; }
        if ((b & 0xfffe8) == 0x3ccc0) { return BI_S16_TO_S32; }
        if ((b & 0xfffe0) == 0x66000 && (b & 7) != 3) { return BI_FRCP; }
        if ((b & 0xfffc0) == 0x74c00) { return BI_LDEXP; }
        if ((b & 0xf0600) == 0 && !(b & (3u << 13))) { return BI_FMAX; }
        if ((b & 0xf0000) == 0x20000 && !(b & ((3u << 9) | (3u << 13)))) {
            return BI_FADD;
        }
        if ((b & 0xf0400) == 0x40000 && ((b >> 13) & 7) == 1) {
            return BI_LD_ATTR;
        }
        if ((b & 0xfc400) == 0xc0000 && ((b >> 11) & 7) == 1) {
            return BI_LEA_ATTR;
        }
        if ((b & 0xff800) == 0xc9800 && ((b >> 6) & 7) != 3) {
            return BI_ST_CVT;
        }
    }
    return BI_UNSUPPORTED;
}

static BIValue bi_source(unsigned src, const BIRegs *r, BIValue *regs,
                         BIValue t0, BIValue t1, BIValue current_fma,
                         const BIClause *c, const BIProgram *p, bool fma)
{
    static const int constant_index[8] = {-1, -1, 4, 5, 0, 1, 2, 3};
    if (src < 3) { return r->read[src] ? regs[r->r[src]] : (BIValue){0}; }
    if (src == 3) { return fma ? bi_value(0) : current_fma; }
    if (src == 6) { return t0; }
    if (src == 7) { return t1; }
    unsigned high = src == 5;
    if (r->fau & 128) {
        unsigned index = (r->fau & 127) * 2 + high;
        return index < p->uniform_count * 2 ? bi_value(p->uniforms[index]) : (BIValue){0};
    }
    if (!r->fau) { return bi_value(0); }
    if (r->fau < 32) { return (BIValue){0}; }
    unsigned index = constant_index[r->fau >> 4];
    if (!(c->constant_mask & (1u << index))) { return (BIValue){0}; }
    uint64_t value = c->constants[index] | (r->fau & 15);
    return bi_value(value >> (high * 32));
}

static float bi_modifier(BIValue v, bool abs, bool neg)
{
    uint32_t u = abs ? v.u & 0x7fffffff : v.u;
    if (neg) { u ^= 0x80000000; }
    return bi_float(u);
}

static BIValue bi_float_result(float f, unsigned clamp, uint64_t header)
{
    /* Clamp after rounding, then apply the clause's suppression modes. */
    if (clamp == 1 && f < 0) { f = 0; }
    if (clamp == 2 && f < -1) { f = -1; }
    if (clamp == 3 && f < 0) { f = 0; }
    if (clamp >= 2 && f > 1) { f = 1; }
    if ((header & (1u << 8)) && isnan(f)) { f = 0; }
    if ((header & (1u << 7)) && isinf(f)) { f = copysignf(FLT_MAX, f); }
    return bi_value(bi_uint(f));
}

static uint32_t bi_half_to_float(uint16_t h);
static uint16_t bi_float_to_half(uint32_t u);

/* ISA half swizzles: h00, h10, h01, h11. */
static float bi_half_lane(uint32_t u, unsigned swizzle, unsigned lane,
                          bool absolute, bool negative)
{
    unsigned index = lane ? (swizzle >> 1) : (swizzle & 1);
    uint16_t h = u >> (index * 16);
    if (absolute) { h &= 0x7fff; }
    if (negative) { h ^= 0x8000; }
    return bi_float(bi_half_to_float(h));
}

static bool bi_alu(BIOp op, uint32_t b, bool fma, BIValue s[4],
                   uint64_t header, BIValue *out)
{
    if (op == BI_S16_TO_S32) {
        if (!s[0].valid) { return false; }
        unsigned half = (s[0].u >> ((b & 16) ? 16 : 0)) & 65535;
        *out = bi_value((half ^ 0x8000u) - 0x8000u);
        return true;
    }
    if (op == BI_LDEXP) {
        if (!s[0].valid || !s[1].valid) { return false; }
        *out = bi_float_result(ldexpf(bi_float(s[0].u), (int32_t)s[1].u), 0, header);
        return true;
    }
    if (op == BI_HADD || op == BI_HFMA) {
        if (!s[0].valid || !s[1].valid ||
            (op == BI_HFMA && !s[2].valid)) { return false; }
        uint32_t packed = 0;
        for (unsigned lane = 0; lane < 2; lane++) {
            bool fused = op == BI_HFMA;
            float x = bi_half_lane(s[0].u, (b >> 9) & 3, lane,
                                   !fused && !fma && (b & (1u << 15)),
                                   !fused && (b & (1u << 7)));
            float y = bi_half_lane(s[1].u, (b >> 11) & 3, lane,
                                   !fused && !fma && (b & (1u << 6)),
                                   fused ? (b & (1u << 17)) : (b & (1u << 8)));
            float z = fused ? bi_half_lane(s[2].u, (b >> 19) & 3, lane,
                                           false, b & (1u << 18)) : 0;
            /* Half operands are exact in double; one final half rounding. */
            double exact = fused ? (double)x * y + z : (double)x + y;
            float value = (float)exact;
            /* Avoid double rounding when binary32 lands exactly on a half
             * midpoint but the exact sum lies to one side of that midpoint. */
            unsigned exponent = (bi_uint(value) >> 23) & 255;
            unsigned shift = exponent < 113 ? 126 - exponent : 13;
            uint32_t mantissa = (bi_uint(value) & 0x7fffff) | 0x800000;
            if (isfinite(value) && (double)value != exact && shift < 32 &&
                (mantissa & ((1u << shift) - 1)) == (1u << (shift - 1))) {
                value = nextafterf(value, exact > value ? INFINITY : -INFINITY);
            }
            BIValue result = bi_float_result(value, (fused || fma) ? (b >> 15) & 3 : 0, header);
            uint16_t half = bi_float_to_half(result.u);
            if ((header & (1u << 7)) && (half & 0x7fff) == 0x7c00) {
                half = (half & 0x8000) | 0x7bff;
            }
            packed |= (uint32_t)half << (lane * 16);
        }
        *out = bi_value(packed); return true;
    }
    if (op != BI_NOP && op != BI_MOV && op != BI_FMA && op != BI_FADD &&
        op != BI_FMAX && op != BI_FRCP && op != BI_CSEL &&
        op != BI_MKVEC && op != BI_SHADDXL) { return false; }
    float a, v, w, result;
    unsigned count = op == BI_FMA ? 3 : op == BI_CSEL ? 4 :
                     (op == BI_FRCP || op == BI_MOV) ? 1 : op == BI_NOP ? 0 : 2;
    for (unsigned i = 0; i < count; i++) { if (!s[i].valid) { return false; } }
    if (op == BI_NOP) { *out = (BIValue){0}; return true; }
    if (op == BI_MOV) { *out = s[0]; return true; }
    if (op == BI_MKVEC) {
        *out = bi_value(((s[0].u >> ((b & 64) ? 16 : 0)) & 65535) |
                        ((s[1].u >> ((b & 128) ? 16 : 0)) << 16));
        return true;
    }
    if (op == BI_SHADDXL) {
        unsigned lane = (b >> 9) & 3;
        uint32_t v = lane == 2 ? s[1].u : (s[1].u >> (lane * 16)) & 65535;
        /* The low-word address result uses unsigned modulo-2^32 arithmetic. */
        *out = bi_value(s[0].u + (v << ((b >> 6) & 7))); return true;
    }
    if (op == BI_CSEL) {
        a = bi_float(s[0].u); v = bi_float(s[1].u);
        unsigned cmp = (b >> 12) & 3;
        *out = s[(cmp == 0 ? a == v : cmp == 1 ? a > v : a >= v) ? 2 : 3];
        return true;
    }
    if (op == BI_FRCP) {
        a = bi_modifier(s[0], b & 16, b & 8);
        /* Correctly rounded reference reciprocal. Real FRCP is approximate;
         * this backend does not claim bit parity with silicon's estimate. */
        *out = bi_float_result(1.0f / a, 0, header); return true;
    }
    BIValue left = s[0], right = s[1];
    if (fma && (op == BI_FMA || op == BI_FADD)) {
        /* ISA FMA/FADD.f32 derived widen table: none, low half, high half.
         * Widen before applying floating-point abs/neg modifiers. */
        static const unsigned w0[8] = {0,0,0,1,1,2,1,2};
        static const unsigned w1[8] = {0,1,2,1,2,2,0,0};
        unsigned mode = (b >> 9) & 7;
        if (w0[mode]) { left.u = bi_half_to_float(left.u >> (16 * (w0[mode] - 1))); }
        if (w1[mode]) { right.u = bi_half_to_float(right.u >> (16 * (w1[mode] - 1))); }
    }
    if (op == BI_FMA) {
        a = bi_modifier(left, b & (1u << 12), false);
        v = bi_modifier(right, b & (1u << 19), b & (1u << 17));
        w = bi_modifier(s[2], b & (1u << 20), b & (1u << 18));
        result = fmaf(a, v, w);
    } else {
        a = bi_modifier(left, b & (1u << (fma ? 12 : 15)), b & 128);
        v = bi_modifier(right, b & 64, b & 256);
        result = op == BI_FMAX ? fmaxf(a, v) : a + v;
    }
    *out = bi_float_result(result, (b >> (fma ? 15 : 11)) & 3, header);
    return true;
}

/* v7 formats used by ordinary uninstanced vertex streams. */
static bool bi_format_is_half(unsigned code)
{
    return code >= 199 && code <= 223 && (code & 7) == 7;
}

static unsigned bi_format_size(uint32_t format)
{
    unsigned code = (format >> 12) & 255;
    if (format & 0xfff00000u ||
        ((format & 4095) != 0 && (format & 4095) != 16)) { return 0; }
    if (code == 167 || code == 175 || code == 183 || code == 191) {
        return (1 + (code - 167) / 8) * 4;
    }
    if (bi_format_is_half(code)) { return (1 + (code - 199) / 8) * 2; }
    if (code == 94) { return 16; } /* snap4: screen position */
    return 0;
}

static uint32_t bi_half_to_float(uint16_t h)
{
    unsigned sign = (h & 0x8000u) << 16, exp = (h >> 10) & 31, mant = h & 1023;
    if (exp == 31) { return sign | 0x7f800000u | (mant << 13); }
    if (exp) { return sign | ((exp + 112) << 23) | (mant << 13); }
    if (!mant) { return sign; }
    unsigned shift = 0;
    while (!(mant & 1024)) { mant <<= 1; shift++; }
    return sign | ((113 - shift) << 23) | ((mant & 1023) << 13);
}

/* Round-to-nearest-even, including subnormals and carry into exponent. */
static uint16_t bi_float_to_half(uint32_t u)
{
    unsigned sign = (u >> 16) & 0x8000, exp = (u >> 23) & 255, mant = u & 0x7fffff;
    if (exp == 255) { return sign | 0x7c00 | (mant ? 0x200 : 0); }
    if (exp > 142) { return sign | 0x7c00; }
    if (exp < 102) { return sign; }
    unsigned value, shift;
    if (exp < 113) { value = mant | 0x800000; shift = 126 - exp; }
    else { value = mant; shift = 13; }
    unsigned round = (1u << (shift - 1)) - 1 + ((value >> shift) & 1);
    unsigned rounded = (value + round) >> shift;
    return sign | (exp < 113 ? rounded : ((exp - 112) << 10) + rounded);
}

static bool bi_attribute(GPUExec *e, BIProgram *p, unsigned index,
                         uint32_t vertex, uint32_t instance, bool output,
                         uint64_t *address, uint32_t *format, unsigned *extent)
{
    uint8_t meta[8], buffer[16];
    unsigned count = gpu_u32(p->state + 12) >> (output ? 16 : 0) & 65535;
    if (index >= count || instance) { return false; }
    uint64_t metadata = gpu_u64(p->draw + (output ? 88 : 72));
    uint64_t buffers = gpu_u64(p->draw + (output ? 80 : 64));
    if (!metadata || !buffers ||
        !gpu_memory(e, metadata + index * 8, meta, 8, false)) { return false; }
    unsigned buffer_index = gpu_u32(meta) & 511;
    if (!gpu_memory(e, buffers + buffer_index * 16, buffer, 16, false)) { return false; }
    uint64_t encoded = gpu_u64(buffer), base = encoded & 0x00ffffffffffffc0ULL;
    uint32_t size = gpu_u32(buffer + 12), stride = gpu_u32(buffer + 8);
    /* Plain 1D buffers use the linear vertex index. The upper divisor byte
     * belongs to the divisor/modulus types, not the address; stock varying
     * buffers may leave it nonzero even for type 1D. Instancing and other
     * addressing types remain unsupported above/below. */
    if ((encoded & 0x3f) != 1) { return false; }
    int64_t offset = (int32_t)gpu_u32(meta + 4);
    uint64_t effective_vertex = vertex;
    if (gpu_u32(meta) & 512) { effective_vertex += gpu_u32(p->draw + 4); }
    if (stride && effective_vertex > (INT64_MAX - INT32_MAX) / stride) { return false; }
    int64_t byte_offset = (int64_t)(effective_vertex * stride) + offset;
    *format = gpu_u32(meta) >> 10;
    unsigned bytes = bi_format_size(*format);
    if (!bytes || byte_offset < 0 || (uint64_t)byte_offset > size ||
        bytes > size - (uint64_t)byte_offset) { return false; }
    *address = base + byte_offset; *extent = bytes;
    return *address < (1ULL << 33) && bytes <= (1ULL << 33) - *address;
}

static bool bi_load_attribute(GPUExec *e, BIProgram *p, unsigned index,
                              uint32_t vertex, uint32_t instance, BIValue *dest,
                              unsigned components)
{
    uint64_t address; uint32_t format; unsigned extent; uint8_t raw[16];
    if (!bi_attribute(e, p, index, vertex, instance, false, &address, &format, &extent) ||
        !gpu_memory(e, address, raw, extent, false)) { return false; }
    unsigned code = (format >> 12) & 255;
    if (code == 94) { return false; } /* position output format is not an input */
    for (unsigned i = 0; i < components; i++) {
        uint32_t u = i == 3 ? 0x3f800000 : 0;
        if (bi_format_is_half(code)) {
            if (i * 2 < extent) {
                u = bi_half_to_float(raw[i * 2] | (uint16_t)raw[i * 2 + 1] << 8);
            }
        } else if (i * 4 < extent) { u = gpu_u32(raw + i * 4); }
        if (i == 3 && (format & 16)) { u = 0x3f800000; }
        dest[i] = bi_value(u);
    }
    return true;
}

static float bi_round_even(float f)
{
    float lower = floorf(f), frac = f - lower;
    if (frac > 0.5f || (frac == 0.5f && fmodf(lower, 2.0f) != 0)) { lower += 1; }
    return lower;
}

static bool bi_store_converted(BIProgram *p, uint64_t address, uint32_t format,
                               BIValue *source, unsigned components)
{
    unsigned regfmt = format >> 24;
    format &= 0xffffff;
    unsigned extent = bi_format_size(format), code = (format >> 12) & 255;
    if (regfmt != 1 || !extent || p->store_count == BI_MAX_STORES) { return false; }
    bool half_format = bi_format_is_half(code);
    unsigned n = extent / (half_format ? 2 : 4);
    if (components != n || (format & 4095)) { return false; }
    BIStore *s = &p->stores[p->store_count];
    s->va = address; s->size = extent;
    for (unsigned i = 0; i < n; i++) {
        if (!source[i].valid) { return false; }
        uint32_t u = source[i].u;
        if (half_format) {
            uint16_t half = bi_float_to_half(u);
            s->data[i * 2] = half; s->data[i * 2 + 1] = half >> 8;
        } else {
            if (code == 94 && i < 2) {
                float f = bi_float(u);
                if (!isfinite(f) || fabsf(f) > 32768) { return false; }
                /* Explicit nearest-even rounding of the screen coordinates. */
                u = bi_uint(bi_round_even(f * 256.0f) * (1.0f / 256.0f));
            }
            gpu_put32(s->data + i * 4, u);
        }
    }
    p->store_count++;
    return true;
}

static bool bi_run_vertex(GPUExec *e, BIProgram *p, uint32_t vertex)
{
    BIValue regs[64] = {0}, t0 = {0}, t1 = {0};
    uint32_t preload = gpu_u32(p->state + 48);
    if (preload & (1u << 13)) { regs[61] = bi_value(vertex); }
    if (preload & (1u << 14)) { regs[62] = bi_value(0); }
    for (unsigned ci = 0; ci < p->count; ci++) {
        const BIClause *c = &p->clauses[ci];
        unsigned staging = (c->header >> 18) & 63;
        BIValue pending[4]; unsigned pending_count = 0;
        for (unsigned i = 0; i < c->count; i++) {
            BITuple t = c->instrs[i];
            BIOp fop = bi_opcode(t.fma_bits, true), aop = bi_opcode(t.add_bits, false);
            BIRegs r, next;
            if (!bi_regs(t.reg_bits, i == 0, &r) ||
                !bi_regs(c->instrs[(i + 1) % c->count].reg_bits,
                         i + 1 == c->count, &next)) { return false; }
            BIValue fs[4], as[4], f = {0}, a = {0};
            for (unsigned j = 0; j < 4; j++) {
                fs[j] = bi_source((t.fma_bits >> (j * 3)) & 7, &r, regs,
                                  t0, t1, f, c, p, true);
            }
            if (!bi_alu(fop, t.fma_bits, true, fs, c->header, &f)) { return false; }
            for (unsigned j = 0; j < 4; j++) {
                as[j] = bi_source((t.add_bits >> (j * 3)) & 7, &r, regs,
                                  t0, t1, f, c, p, false);
            }
            if (aop == BI_LD_ATTR || aop == BI_LEA_ATTR) {
                if (!as[0].valid || !as[1].valid || pending_count) { return false; }
                unsigned index = (t.add_bits >> 6) & 15;
                if (aop == BI_LD_ATTR) {
                    pending_count = 1 + ((t.add_bits >> 11) & 3);
                    if (staging + pending_count > 64 ||
                        !bi_load_attribute(e, p, index, as[0].u, as[1].u,
                                           pending, pending_count)) { return false; }
                } else {
                    uint64_t address; uint32_t format; unsigned extent;
                    pending_count = 3;
                    if (staging > 61 ||
                        !bi_attribute(e, p, index, as[0].u, as[1].u, true,
                                      &address, &format, &extent)) { return false; }
                    pending[0] = bi_value(address); pending[1] = bi_value(address >> 32);
                    pending[2] = bi_value(format | (1u << 24));
                }
            } else if (aop == BI_ST_CVT) {
                unsigned components = 1 + ((t.add_bits >> 9) & 3);
                if (!as[0].valid || !as[1].valid || !as[2].valid ||
                    staging + components > 64 ||
                    !bi_store_converted(p, as[0].u | (uint64_t)as[1].u << 32,
                                        as[2].u, regs + staging, components)) { return false; }
            } else if (aop == BI_STORE) {
                unsigned n = (t.add_bits & 0xffe00) == 0x61200 ? 4 : 2;
                if (!as[0].valid || !as[1].valid || staging + n > 64 ||
                    p->store_count == BI_MAX_STORES) { return false; }
                BIStore *store = &p->stores[p->store_count++];
                store->va = as[0].u | (uint64_t)as[1].u << 32; store->size = n * 4;
                for (unsigned k = 0; k < n; k++) {
                    if (!regs[staging + k].valid) { return false; }
                    gpu_put32(store->data + k * 4, regs[staging + k].u);
                }
            } else if (!bi_alu(aop, t.add_bits, false, as, c->header, &a)) { return false; }
            if (next.op2 == 2) {
                if (!f.valid) { return false; }
                regs[(c->instrs[(i + 1) % c->count].reg_bits >> 14) & 63] = f;
            }
            if (next.op3 == 2) {
                BIValue value = next.fma3 ? f : a;
                if (!value.valid) { return false; }
                regs[(c->instrs[(i + 1) % c->count].reg_bits >> 8) & 63] = value;
            }
            t0 = f; t1 = a;
        }
        for (unsigned i = 0; i < pending_count; i++) { regs[staging + i] = pending[i]; }
        /* The subset waits for its one message before the next clause. */
        t0.valid = t1.valid = false;
    }
    return true;
}

static bool bi_load_program(GPUExec *e, BIProgram *p, uint64_t pc, bool store_only)
{
    unsigned quads = 0;
    for (;;) {
        if (p->count == BI_MAX_CLAUSES) { return false; }
        BIClause *c = &p->clauses[p->count++];
        if (!bi_decode_clause(e, pc, c)) { return false; }
        quads += c->size / 16;
        if (quads > BI_MAX_QUADS) { return false; }
        unsigned flow = (c->header >> 11) & 7;
        unsigned message = (c->header >> 35) & 31;
        if ((c->header & (31u | (3u << 5) | (1u << 14) | (store_only ? 0 : (1u << 15)))) ||
            (flow != 0 && flow != 3) ||
            (message != 0 && message != 2 && message != 6)) { return false; }
        unsigned messages = 0;
        for (unsigned i = 0; i < c->count; i++) {
            BIOp f = bi_opcode(c->instrs[i].fma_bits, true);
            BIOp a = bi_opcode(c->instrs[i].add_bits, false);
            if (!f || !a || (store_only && (a == BI_LD_ATTR || a == BI_LEA_ATTR || a == BI_ST_CVT))) { return false; }
            unsigned expected = (a == BI_LD_ATTR || a == BI_LEA_ATTR) ? 2 :
                                (a == BI_ST_CVT || a == BI_STORE) ? 6 : 0;
            if (expected) {
                if (expected != message || ++messages > 1) { return false; }
            }
        }
        if (!!messages != !!message) { return false; }
        p->tuples += c->count;
        pc += c->size;
        if (!flow) { break; }
    }
    return true;
}

static bool bi_preflight_stores(GPUExec *e, BIProgram *p)
{
    for (unsigned i = 0; i < p->store_count; i++) {
        BIStore *s = &p->stores[i];
        if (!gpu_validate_write(e, s->va, s->size)) {
            return false;
        }
        s->first_size = s->size < 4096 - (s->va & 4095) ? s->size : 4096 - (s->va & 4095);
        if (!gpu_translate(e, s->va, true, &s->pa[0]) ||
            (s->first_size < s->size &&
             !gpu_translate(e, s->va + s->first_size, true, &s->pa[1]))) {
            return false;
        }
    }
    return true;
}

static bool bi_commit_stores(GPUExec *e, BIProgram *p)
{
    for (unsigned i = 0; i < p->store_count; i++) {
        BIStore *s = &p->stores[i];
        /* Commit the mappings just preflighted, including page crossings.
         * A legal output aliasing a page table cannot redirect a later store
         * after validation or make us reread changed shader inputs. */
        if (!e->io(e->opaque, s->pa[0], s->data, s->first_size, true)) {
            return gpu_bus_fault(e, s->va, s->pa[0], true, 0xd0);
        }
        if (s->first_size < s->size &&
            !e->io(e->opaque, s->pa[1], s->data + s->first_size,
                   s->size - s->first_size, true)) {
            return gpu_bus_fault(e, s->va + s->first_size, s->pa[1], true, 0xd0);
        }
        e->bytes_written += s->size;
    }
    return true;
}

static uint32_t gpu_shader_job(GPUExec *e, uint64_t head, bool compute)
{
    uint8_t job[192]; uint32_t result = 0x40;
    BIProgram *p = calloc(1, sizeof(*p));
    if (!p) { return 0x40; }
    fenv_t host_fp;
    if (feholdexcept(&host_fp)) { free(p); return 0x40; }
    if (fesetround(FE_TONEAREST)) { fesetenv(&host_fp); free(p); return 0x40; }
    if (!gpu_memory(e, head, job, sizeof(job), false)) { result = 0x42; goto done; }
    e->unsupported_stage = compute ? "compute-job-configuration" : "vertex-job-configuration";
    if (!(job[16] & 1) || (gpu_u32(job + 40) & ~(15u << 26)) ||
        gpu_u32(job + 44) || gpu_u64(job + 48) || gpu_u64(job + 56)) { goto done; }
    memcpy(p->draw, job + 64, 128);
    /* Vertex: one-dimensional, one instance. Compute: exactly one invocation,
     * no thread-ID preloads, TLS or workgroup memory. Both use the same ALU
     * and transactional store interpreter; compute cannot access attributes. */
    e->unsupported_stage = compute ? "compute-invocations" : "vertex-invocations";
    uint32_t inv = gpu_u32(job + 32), shifts = gpu_u32(job + 36);
    if ((compute ? (inv || shifts != (1u << 22)) :
                   ((shifts & 0x0fffffff) != (32u << 22) || inv >= BI_MAX_VERTICES)) ||
        gpu_u32(p->draw) != 2 || gpu_u32(p->draw + 8) || gpu_u32(p->draw + 12) ||
        (!compute && gpu_u64(p->draw + 16)) || gpu_u64(p->draw + 32) ||
        gpu_u64(p->draw + 40) || gpu_u64(p->draw + 96) ||
        gpu_u64(p->draw + 104) || gpu_u64(p->draw + 120)) { goto done; }
    if (!gpu_memory(e, gpu_u64(p->draw + 56), p->state, 64, false)) {
        result = 0x42; goto done;
    }
    e->unsupported_stage = compute ? "compute-renderer-state" : "vertex-renderer-state";
    uint64_t pc = gpu_u64(p->state);
    if (!pc || (pc & 15) || gpu_u32(p->state + 8) ||
        (gpu_u32(p->state + 16) & ~0x080020ffu) ||
        (gpu_u32(p->state + 48) & ~((127u << 15) | (1u << 13) | (1u << 14))) ||
        gpu_u64(p->state + 56)) { goto done; }
    if (compute) {
        uint8_t storage[32];
        if (gpu_u32(p->state + 12) || gpu_u32(p->state + 52) ||
            (gpu_u32(p->state + 48) & ((1u << 13) | (1u << 14)))) { goto done; }
        for (unsigned offset = 20; offset < 48; offset += 4) {
            if (gpu_u32(p->state + offset)) { goto done; }
        }
        if (!gpu_memory(e, gpu_u64(p->draw + 112), storage, sizeof(storage), false)) {
            result = 0x42; goto done;
        }
        if (gpu_u32(storage) || gpu_u32(storage + 4) != 31 ||
            gpu_u64(storage + 16) || gpu_u64(storage + 24)) { goto done; }
    }
    p->uniform_count = (gpu_u32(p->state + 48) >> 15) & 127;
    if (p->uniform_count && !gpu_memory(e, gpu_u64(p->draw + 48), p->uniforms,
                                       p->uniform_count * 8, false)) {
        result = 0x42; goto done;
    }
    e->unsupported_stage = compute ? "compute-program" : "vertex-program";
    if (!bi_load_program(e, p, pc, compute)) { goto done; }
    if ((uint64_t)p->tuples * (inv + 1) > 1048576) { goto done; }
    p->stores = calloc(BI_MAX_STORES, sizeof(*p->stores));
    if (!p->stores) { goto done; }
    /* Evaluate completely into a bounded journal. Unsupported opcodes, bad
     * inputs and late output faults cannot leave partial varying writes. */
    e->unsupported_stage = compute ? "compute-execution" : "vertex-execution";
    for (unsigned v = 0; v <= inv; v++) {
        if (!bi_run_vertex(e, p, v)) { goto done; }
    }
    e->unsupported_stage = compute ? "compute-writeback" : "vertex-writeback";
    if (!bi_preflight_stores(e, p) || !bi_commit_stores(e, p)) {
        result = 0x43; goto done;
    }
    if (!compute) { e->vertex_invocations += inv + 1; }
    e->shader_tuples += p->tuples * (inv + 1);
    result = 1;
done:
    if (result == 0x40 && e->fault_status) { result = 0x42; }
    free(p->stores); free(p);
    fesetenv(&host_fp);
    return result;
}

static uint32_t gpu_vertex(GPUExec *e, uint64_t head)
{
    return gpu_shader_job(e, head, false);
}

#endif
