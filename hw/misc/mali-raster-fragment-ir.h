/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_RASTER_FRAGMENT_IR_H
#define MALI_RASTER_FRAGMENT_IR_H

#define GPU_FRAGMENT_MAX_OPS (BI_MAX_QUADS * 6)

/* Positive values identify SSA results, negative values identify constants.
 * Zero is an unavailable source. The CPU probe validated instruction and
 * coverage routing. Value-dependent checks are retained in the IR. */
typedef struct GPUFragmentIR {
    struct {
        unsigned op, bits, dst, operands, results;
        int src[4];
    } ssa[GPU_FRAGMENT_MAX_OPS];
    GPUAccelFragmentOp ops[GPU_FRAGMENT_MAX_OPS];
    uint32_t constants[GPU_FRAGMENT_MAX_CONSTANTS];
    unsigned count, values, constant_count, uniform_words;
    bool failed;
} GPUFragmentIR;

static int gpu_ir_constant(GPUFragmentIR *ir, BIValue value)
{
    if (!value.valid) { return 0; }
    for (unsigned i = ir->uniform_words; i < ir->constant_count; i++) {
        if (ir->constants[i] == value.u) { return -(int)(i + 1); }
    }
    if (ir->constant_count == GPU_FRAGMENT_MAX_CONSTANTS) {
        ir->failed = true;
        return 0;
    }
    ir->constants[ir->constant_count++] = value.u;
    return -(int)ir->constant_count;
}

static int gpu_ir_emit(GPUFragmentIR *ir, unsigned op, unsigned bits,
                       const int *src, unsigned operands, unsigned results)
{
    if (ir->count == GPU_FRAGMENT_MAX_OPS) {
        ir->failed = true;
        return 0;
    }
    unsigned i = ir->count++;
    unsigned dst = ir->values + 1;
    ir->ssa[i].op = op;
    ir->ssa[i].bits = bits;
    ir->ssa[i].dst = dst;
    ir->ssa[i].operands = operands;
    ir->ssa[i].results = results;
    for (unsigned j = 0; j < operands; j++) {
        ir->failed |= !src[j];
        ir->ssa[i].src[j] = src[j];
    }
    ir->values += results;
    return dst;
}

static int gpu_ir_source(GPUFragmentIR *ir, unsigned src, const BIRegs *r,
                         const int regs[64], int t0, int t1, int f,
                         const BIClause *c, const BIProgram *p, bool fma)
{
    if (src < 3) { return r->read[src] ? regs[r->r[src]] : 0; }
    if (src == 3 && !fma) { return f; }
    if (src == 6) { return t0; }
    if (src == 7) { return t1; }
    if (ir->uniform_words && (src == 4 || src == 5) && (r->fau & 128)) {
        unsigned index = (r->fau & 127) * 2 + (src == 5);
        return index < ir->uniform_words ? -(int)(index + 1) : 0;
    }
    return gpu_ir_constant(ir, bi_source(src, r, NULL, (BIValue){0},
                                         (BIValue){0}, (BIValue){0}, c, p, fma));
}

static int gpu_ir_alu(GPUFragmentIR *ir, BIOp op, uint32_t bits, bool fma,
                      const int src[4], uint64_t header)
{
    static const unsigned mapping[] = {
        [BI_HADD]=GPU_F_HADD, [BI_HFMA]=GPU_F_HFMA, [BI_FMA]=GPU_F_FMA,
        [BI_FADD]=GPU_F_FADD, [BI_FMAX]=GPU_F_FMAX, [BI_FRCP]=GPU_F_FRCP,
        [BI_CSEL]=GPU_F_CSEL, [BI_MKVEC]=GPU_F_MKVEC, [BI_SHADDXL]=GPU_F_SHADDXL,
        [BI_S16_TO_S32]=GPU_F_S16_TO_S32,
    };
    if (op == BI_NOP) { return 0; }
    if (op == BI_MOV) { return src[0]; }
    unsigned n = op == BI_FMA || op == BI_HFMA ? 3 : op == BI_CSEL ? 4 :
                 op == BI_FRCP || op == BI_S16_TO_S32 ? 1 : 2;
    BIValue s[4] = {{0}}, result;
    bool constant = true;
    for (unsigned i = 0; i < n; i++) {
        bool literal = src[i] < -(int)ir->uniform_words;
        constant &= literal;
        if (literal) { s[i] = bi_value(ir->constants[-src[i] - 1]); }
    }
    if (constant && bi_alu(op, bits, fma, s, header, &result)) {
        return gpu_ir_constant(ir, result);
    }
    if (op >= sizeof(mapping) / sizeof(mapping[0]) || !mapping[op]) {
        ir->failed = true;
        return 0;
    }
    return gpu_ir_emit(ir, mapping[op], bits | ((header & 0x180) << 17) |
                        ((uint32_t)fma << 23), src, n, 1);
}

static bool gpu_ir_allocate(GPUFragmentIR *ir)
{
    uint16_t last_use[GPU_FRAGMENT_MAX_OPS * 4 + 1] = {0};
    uint8_t slot[GPU_FRAGMENT_MAX_OPS * 4 + 1];
    unsigned live[GPU_FRAGMENT_REGISTERS] = {0};
    if (ir->failed) { return false; }

    for (unsigned i = 0; i < ir->count; i++) {
        for (unsigned j = 0; j < ir->ssa[i].operands; j++) {
            int src = ir->ssa[i].src[j];
            if (src > 0) { last_use[src] = i + 1; }
        }
    }
    for (unsigned i = 0; i < ir->count; i++) {
        GPUAccelFragmentOp *out = &ir->ops[i];
        out->op = ir->ssa[i].op;
        out->bits = ir->ssa[i].bits;
        out->src = 0;
        for (unsigned j = 0; j < 4; j++) {
            int src = j < ir->ssa[i].operands ? ir->ssa[i].src[j] : -(int)ir->uniform_words - 1;
            unsigned index = src > 0 ? slot[src] : 127 - src;
            out->src |= index << (j * 8);
        }
        unsigned n = ir->ssa[i].results;
        unsigned space = 0;
        for (unsigned s = 0; n && s < GPU_FRAGMENT_REGISTERS; s++) {
            space = live[s] <= i + 1 ? space + 1 : 0;
            if (space == n) {
                out->dst = s + 1 - n;
                for (unsigned j = 0; j < n; j++) {
                    unsigned id = ir->ssa[i].dst + j;
                    slot[id] = out->dst + j;
                    live[slot[id]] = last_use[id];
                }
                break;
            }
        }
        if (n && space != n) { return false; }
    }
    return true;
}

static bool gpu_fragment_lower(GPUFragmentIR *ir, const GPUFragmentProgram *program,
                                const GPUDraw *d)
{
    int regs[64] = {0};
    gpu_ir_constant(ir, bi_value(0)); /* Default for unused operand fields. */
    unsigned preload = gpu_u32(d->state + 60);
    if (d->textured && d->count) {
        for (unsigned m = 0; m < 2; m++) {
            unsigned descriptor = (preload >> (m * 16)) & 65535;
            if (m && !descriptor) { break; }
            bool f32 = descriptor && !(descriptor & (1u << 9));
            unsigned n = f32 ? 4 : 2;
            /* The reference samples texture 0 even for explicit TEXS. */
            int result = gpu_ir_emit(ir, GPU_F_PRELOAD, m | (f32 << 1), NULL, 0, n);
            if (descriptor) {
                for (unsigned k = 0; k < n; k++) { regs[m * 4 + k] = result + k; }
            }
        }
    }
    unsigned state = gpu_u32(d->state + 48);
    if (state & (1u << 11)) { regs[59] = gpu_ir_emit(ir, GPU_F_POSITION, 0, NULL, 0, 1); }
    if (state & (1u << 7)) { regs[60] = gpu_ir_constant(ir, bi_value(0xffffffff)); }
    if (state & (1u << 13)) { regs[61] = gpu_ir_constant(ir, bi_value(0xffff)); }

    /* Keep the reference's direct export shortcut, including its FP16
     * interpretation of the preloaded sampler result. */
    if (d->count && program->direct_texture_export) {
        if (preload && !(preload & (1u << 9))) { return false; }
        int sample = preload ? regs[0] : 1;
        int src[2] = {sample, sample + 1};
        gpu_ir_emit(ir, GPU_F_EXPORT, 0, src, 2, 0);
        return gpu_ir_allocate(ir);
    }

    for (unsigned ci = 0; ci < program->count && !ir->failed; ci++) {
        const BIClause *c = &program->clauses[ci];
        unsigned staging = (c->header >> 18) & 63, loaded = 0;
        int pending = 0, t0 = 0, t1 = 0;
        for (unsigned i = 0; i < c->count; i++) {
            const BITuple *t = &c->instrs[i];
            const GPUFragmentTuple *decoded = &program->decoded[ci][i];
            int src[4];
            for (unsigned k = 0; k < 4; k++) {
                src[k] = gpu_ir_source(ir, (t->fma_bits >> (k * 3)) & 7, &decoded->regs,
                                       regs, t0, t1, 0, c, &program->p, true);
            }
            int f = gpu_ir_alu(ir, decoded->fma, t->fma_bits, true, src, c->header);
            for (unsigned k = 0; k < 4; k++) {
                src[k] = gpu_ir_source(ir, (t->add_bits >> (k * 3)) & 7, &decoded->regs,
                                       regs, t0, t1, f, c, &program->p, false);
            }
            unsigned bits = t->add_bits;
            int a = 0;
            if ((bits & 0x7c000) == 0x50000) {
                loaded = bits & (1u << 19) ? 1 : 2;
                pending = gpu_ir_emit(ir, GPU_F_VARYING, loaded == 1, src,
                                       ((bits >> 10) & 15) == 2, loaded);
            } else if ((bits & 0xffc00) == 0xd7000) {
                src[3] = regs[staging];
                loaded = 4;
                pending = gpu_ir_emit(ir, GPU_F_FETCH, 0, src, 4, loaded);
            } else if ((bits & 0xfc000) == 0xd8000 || (bits & 0xfc000) == 0x58000) {
                bool f32 = (bits & 0xfc000) == 0x58000;
                loaded = f32 ? 4 : 2;
                pending = gpu_ir_emit(ir, GPU_F_SAMPLE, f32, src, 2, loaded);
            } else if ((bits & 0xfff00) == 0xc8f00) {
                gpu_ir_emit(ir, GPU_F_ATEST, 0, src, 1, 0);
                loaded = 1;
                pending = a = gpu_ir_constant(ir, bi_value(0xffffffff));
            } else if ((bits & 0xffe00) == 0xca800) {
                gpu_ir_emit(ir, GPU_F_ATEST, 0, src, 1, 0);
                unsigned n = program->export_format ? 4 : 2;
                gpu_ir_emit(ir, GPU_F_EXPORT, program->export_format, regs + staging, n, 0);
                a = gpu_ir_constant(ir, bi_value(0));
            } else {
                a = gpu_ir_alu(ir, decoded->add, bits, false, src, c->header);
            }
            const BITuple *next = &c->instrs[(i + 1) % c->count];
            if (decoded->next.op2 == 2) { regs[(next->reg_bits >> 14) & 63] = f; }
            if (decoded->next.op3 == 2) { regs[(next->reg_bits >> 8) & 63] = decoded->next.fma3 ? f : a; }
            t0 = f;
            t1 = a;
        }
        for (unsigned k = 0; k < loaded; k++) {
            regs[staging + k] = pending > 0 ? pending + k : pending;
        }
    }
    return gpu_ir_allocate(ir);
}
#endif
