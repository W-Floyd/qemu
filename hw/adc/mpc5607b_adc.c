/*
 * MPC5607B Analog-to-Digital Converter (ADC_0, ADC_1)
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * Reference: MPC5607BRM Rev. 7.1 chapter 28. The two instances differ in
 * resolution and channels (Figure 28-1): ADC_0 is 10-bit with precision
 * channels 0-15, standard 32-59 and external 64-95; ADC_1 is 12-bit with
 * precision 0-15 and standard 32-39. Properties "resolution",
 * "num-standard", "num-external" and "num-thresholds" select them; the
 * registers of a group or threshold the instance lacks are reserved.
 *
 * Modelled:
 *   - normal conversions in one-shot and scan mode and injected
 *     conversions, started by software (MCR[NSTART], MCR[JSTART]), with
 *     ABORT and ABORTCHAIN (28.3.1);
 *   - MSR, ISR, CEOCFR0-2, IMR and CIMR0-2, and the ADC_EOC interrupt
 *     (28.3.8, 28.4.3);
 *   - CDRn with VALID (cleared by a read), RESULT and the alignment of
 *     MCR[WLSIDE]; with MCR[OWREN] clear an unread result is kept and
 *     OVERW stays 0, with it set the result is replaced and OVERW tells
 *     (28.4.10.2).
 * A conversion gives the value of the QOM property "input[n]", a raw
 * result of "resolution" bits, at the time it ends. The property can be
 * set at run time.
 *
 * Timing (28.3.3): a conversion takes INPSAMP + 10 * INPCMP cycles of the
 * ADC clock on the 10-bit ADC (INPSAMP at least 3, INPCMP at least 1) and
 * INPSAMP + 12 * INPCMP on the 12-bit one (INPSAMP at least 8, INPCMP 0
 * counting as 4), from the CTR of the channel's group. An external
 * channel waits DSDR[DSD] peripheral clock cycles more (28.4.9.1). The
 * ADC clock is the "clock-frequency" property (peripheral set 3) or half
 * of it (MCR[ADCLKSEL]). The converter is not stepped in real time: the
 * registers are brought up to date when they are accessed, and a timer
 * runs only while an interrupt is awaited.
 *
 * Not modelled: CTU and PIT triggers (MCR[CTUEN], MCR[JTRGEN]), DMA,
 * presampling, the analog watchdogs and so the ADC_WD interrupt, the
 * power-down exit delay (PDEDR) and the MA[2:0] decode outputs. Their
 * registers keep what is written to them. Power down stops a conversion
 * at once, where the part finishes it first (28.3.10).
 *
 * Table 28-10 puts ADC_1's CEOCFR1 at 0x1C; Figure 28-14 has it at 0x18,
 * as on ADC_0, and that is what is modelled.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "hw/adc/mpc5607b_adc.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "trace.h"

#define A_MCR           0x000
#define A_MSR           0x004
#define A_ISR           0x010
#define A_CEOCFR0       0x014
#define A_IMR           0x020
#define A_CIMR0         0x024
#define A_WTISR         0x030
#define A_WTIMR         0x034
#define A_DMAE          0x040
#define A_DMAR0         0x044
#define A_THRHLR0       0x060
#define A_PSCR          0x080
#define A_PSR0          0x084
#define A_CTR0          0x094
#define A_NCMR0         0x0a4
#define A_JCMR0         0x0b4
#define A_DSDR          0x0c4
#define A_PDEDR         0x0c8
#define A_CDR           0x100
#define A_CDR_END       0x280
#define A_THRHLR4       0x280
#define A_CWSELR0       0x2b0
#define A_CWENR0        0x2e0
#define A_AWORR0        0x2f0
#define A_END           0x300

#define REG(s, addr)    ((s)->regs[(addr) / 4])

#define MCR_OWREN       0x80000000
#define MCR_WLSIDE      0x40000000
#define MCR_MODE        0x20000000
#define MCR_NSTART      0x01000000
#define MCR_JTRGEN      0x00400000
#define MCR_JEDGE       0x00200000
#define MCR_JSTART      0x00100000
#define MCR_CTUEN       0x00010000
#define MCR_ADCLKSEL    0x00000100
#define MCR_ABORT_CHAIN 0x00000080
#define MCR_ABORT       0x00000040
#define MCR_ACKO        0x00000020
#define MCR_PWDN        0x00000001
#define MCR_WMASK       (MCR_OWREN | MCR_WLSIDE | MCR_MODE | MCR_NSTART | \
                         MCR_JTRGEN | MCR_JEDGE | MCR_JSTART | MCR_CTUEN | \
                         MCR_ADCLKSEL | MCR_ABORT_CHAIN | MCR_ABORT | \
                         MCR_ACKO | MCR_PWDN)

#define MSR_NSTART      0x01000000
#define MSR_JSTART      0x00100000
#define MSR_CHADDR_SHIFT 9
#define MSR_ACKO        0x00000020
#define MSR_POWER_DOWN  1
#define MSR_SAMPLE      4
#define MSR_CONVERSION  6

#define ISR_JEOC        0x08
#define ISR_JECH        0x04
#define ISR_EOC         0x02
#define ISR_ECH         0x01
#define ISR_MASK        0x1f

#define CTR_INPLATCH    0x00008000
#define CTR_OFFSHIFT    0x00003000      /* CTR0 only */
#define CTR_INPCMP_SHIFT 9
#define CTR_INPCMP      0x00000600
#define CTR_INPSAMP     0x000000ff
#define CTR_RESET       0x00000205

#define CDR_VALID       0x00080000
#define CDR_OVERW       0x00040000
#define CDR_RESULT_SHIFT 16
#define RESULT_NORMAL   0
#define RESULT_INJECTED 1

static bool adc_busy(MPC5607BADCState *s)
{
    return s->n_active || s->j_active;
}

static bool adc_has_channel(MPC5607BADCState *s, unsigned ch)
{
    return ch < MPC5607B_ADC_NUM_CHANNELS &&
           (s->group_mask[ch / 32] & BIT(ch % 32));
}

/* The first channel from @ch on that @mask selects, or -1 */
static int adc_next_channel(const uint32_t *mask, unsigned ch)
{
    for (; ch < MPC5607B_ADC_NUM_CHANNELS; ch++) {
        if (mask[ch / 32] & BIT(ch % 32)) {
            return ch;
        }
    }
    return -1;
}

static bool adc_mask_empty(const uint32_t *mask)
{
    return adc_next_channel(mask, 0) < 0;
}

static uint64_t adc_ns(MPC5607BADCState *s, uint64_t cycles, uint32_t hz)
{
    return MAX(muldiv64(cycles, NANOSECONDS_PER_SECOND, hz), 1);
}

static uint32_t adc_clock_hz(MPC5607BADCState *s)
{
    return REG(s, A_MCR) & MCR_ADCLKSEL ? s->freq_hz : s->freq_hz / 2;
}

/* 28.3.3: the evaluation phase, in ADC clock cycles */
static uint32_t adc_eval_cycles(MPC5607BADCState *s, unsigned ch)
{
    uint32_t ctr = REG(s, A_CTR0 + 4 * (ch / 32));
    uint32_t inpcmp = (ctr & CTR_INPCMP) >> CTR_INPCMP_SHIFT;

    if (s->resolution == 12) {
        return 12 * (inpcmp ? inpcmp : 4);
    }
    return s->resolution * MAX(inpcmp, 1);
}

static uint64_t adc_eval_ns(MPC5607BADCState *s, unsigned ch)
{
    return adc_ns(s, adc_eval_cycles(s, ch), adc_clock_hz(s));
}

/* The length of the conversion of @ch */
static uint64_t adc_conv_ns(MPC5607BADCState *s, unsigned ch)
{
    uint32_t inpsamp = REG(s, A_CTR0 + 4 * (ch / 32)) & CTR_INPSAMP;
    uint64_t ns;

    inpsamp = MAX(inpsamp, s->resolution == 12 ? 8 : 3);
    ns = adc_ns(s, inpsamp + adc_eval_cycles(s, ch), adc_clock_hz(s));
    if (ch >= 64) {
        ns += muldiv64(REG(s, A_DSDR), NANOSECONDS_PER_SECOND, s->freq_hz);
    }
    return ns;
}

static unsigned adc_current(MPC5607BADCState *s)
{
    return s->j_active ? s->j_ch : s->n_ch;
}

static void adc_load_mask(MPC5607BADCState *s, uint32_t *mask, hwaddr base)
{
    int g;

    for (g = 0; g < MPC5607B_ADC_NUM_GROUPS; g++) {
        mask[g] = REG(s, base + 4 * g);
    }
}

/* Start the chain that MCR[NSTART] asks for */
static void adc_start_normal(MPC5607BADCState *s)
{
    bool scan = REG(s, A_MCR) & MCR_MODE;

    adc_load_mask(s, s->n_mask, A_NCMR0);
    trace_mpc5607b_adc_chain(s->id, scan ? "scan" : "one-shot",
                             s->n_mask[0], s->n_mask[1], s->n_mask[2]);
    if (!scan) {
        /* 28.3.1.3: one shot frees the bit for the next request */
        REG(s, A_MCR) &= ~MCR_NSTART;
    }
    if (adc_mask_empty(s->n_mask)) {
        /* 28.3.1.2: without a channel the chain is over at once */
        REG(s, A_ISR) |= ISR_ECH;
        return;
    }
    s->n_active = true;
    s->n_ch = adc_next_channel(s->n_mask, 0);
}

static void adc_start_injected(MPC5607BADCState *s)
{
    adc_load_mask(s, s->j_mask, A_JCMR0);
    trace_mpc5607b_adc_chain(s->id, "injected",
                             s->j_mask[0], s->j_mask[1], s->j_mask[2]);
    REG(s, A_MCR) &= ~MCR_JSTART;
    if (adc_mask_empty(s->j_mask)) {
        REG(s, A_ISR) |= ISR_JECH;
        return;
    }
    s->j_active = true;
    s->j_ch = adc_next_channel(s->j_mask, 0);
}

static void adc_store(MPC5607BADCState *s, unsigned ch, unsigned result)
{
    uint32_t old = s->cdr[ch];

    /* 28.4.10.2: without OWREN an unread result stays and OVERW is 0 */
    if (!(old & CDR_VALID) || (REG(s, A_MCR) & MCR_OWREN)) {
        s->cdr[ch] = CDR_VALID | (old & CDR_VALID ? CDR_OVERW : 0) |
                     (result << CDR_RESULT_SHIFT) | s->input[ch];
    }
    REG(s, A_CEOCFR0 + 4 * (ch / 32)) |= BIT(ch % 32);
}

/*
 * The conversion under way is over: with a result, or without one when
 * it was aborted. Go to the next channel, chain or request. Returns
 * whether another conversion follows.
 */
static bool adc_next(MPC5607BADCState *s, bool store)
{
    int next;

    if (s->j_active) {
        if (store) {
            adc_store(s, s->j_ch, RESULT_INJECTED);
            REG(s, A_ISR) |= ISR_JEOC;
        }
        next = adc_next_channel(s->j_mask, s->j_ch + 1);
        if (next >= 0) {
            s->j_ch = next;
        } else {
            REG(s, A_ISR) |= ISR_JECH;
            s->j_active = false;
            if (REG(s, A_MCR) & MCR_JSTART) {
                adc_start_injected(s);
            }
            /* Else the normal chain takes up the channel it was at */
        }
    } else {
        if (store) {
            adc_store(s, s->n_ch, RESULT_NORMAL);
            REG(s, A_ISR) |= ISR_EOC;
        }
        next = adc_next_channel(s->n_mask, s->n_ch + 1);
        if (next >= 0) {
            s->n_ch = next;
        } else {
            REG(s, A_ISR) |= ISR_ECH;
            s->n_active = false;
            /* Scan mode, or a request made while the chain was running */
            if (REG(s, A_MCR) & MCR_NSTART) {
                adc_start_normal(s);
            }
        }
    }
    return adc_busy(s);
}

/* Do the conversions that ended since the registers were last looked at */
static void adc_run(MPC5607BADCState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->n_active && !s->j_active && s->conv_end <= now &&
        (REG(s, A_MCR) & MCR_MODE) && (REG(s, A_MCR) & MCR_NSTART)) {
        /*
         * A scan left alone: after two rounds every channel holds a
         * valid result and more rounds change nothing.
         */
        uint64_t chain_ns = 0;
        uint64_t chains;
        int ch;

        for (ch = adc_next_channel(s->n_mask, 0); ch >= 0;
             ch = adc_next_channel(s->n_mask, ch + 1)) {
            chain_ns += adc_conv_ns(s, ch);
        }
        chains = (now - s->conv_end) / chain_ns;
        if (chains > 2) {
            s->conv_end += (chains - 2) * chain_ns;
        }
    }
    while (adc_busy(s) && s->conv_end <= now) {
        if (adc_next(s, true)) {
            s->conv_end += adc_conv_ns(s, adc_current(s));
        }
    }
}

static bool adc_channel_pending(MPC5607BADCState *s)
{
    int g;

    for (g = 0; g < MPC5607B_ADC_NUM_GROUPS; g++) {
        if (REG(s, A_CEOCFR0 + 4 * g) & REG(s, A_CIMR0 + 4 * g)) {
            return true;
        }
    }
    return false;
}

static bool adc_channel_masked(MPC5607BADCState *s)
{
    int g;

    for (g = 0; g < MPC5607B_ADC_NUM_GROUPS; g++) {
        if (REG(s, A_CIMR0 + 4 * g)) {
            return true;
        }
    }
    return false;
}

static void adc_update(MPC5607BADCState *s)
{
    uint32_t imr = REG(s, A_IMR);
    uint32_t pending = REG(s, A_ISR) & imr;
    bool level = (pending & (ISR_ECH | ISR_JECH)) ||
                 ((pending & (ISR_EOC | ISR_JEOC)) && adc_channel_pending(s));
    bool wanted = (imr & (ISR_ECH | ISR_JECH)) ||
                  ((imr & (ISR_EOC | ISR_JEOC)) && adc_channel_masked(s));

    qemu_set_irq(s->irq, level);
    if (!level && wanted && adc_busy(s)) {
        timer_mod(&s->timer, s->conv_end);
    } else {
        timer_del(&s->timer);
    }
}

static void adc_timer(void *opaque)
{
    MPC5607BADCState *s = opaque;

    adc_run(s);
    adc_update(s);
}

static void adc_write_mcr(MPC5607BADCState *s, uint32_t val)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t old = REG(s, A_MCR);

    val &= MCR_WMASK;
    if (!(old & MCR_PWDN)) {
        /* The clock selection can be written in power down only */
        val = (val & ~MCR_ADCLKSEL) | (old & MCR_ADCLKSEL);
    }
    if (val & MCR_PWDN) {
        val &= ~(MCR_NSTART | MCR_JSTART | MCR_ABORT | MCR_ABORT_CHAIN);
        s->n_active = false;
        s->j_active = false;
        REG(s, A_MCR) = val;
        return;
    }
    /* The abort bits clear themselves and do nothing to an idle ADC */
    REG(s, A_MCR) = val & ~(MCR_ABORT | MCR_ABORT_CHAIN);

    if ((val & MCR_ABORT_CHAIN) && adc_busy(s)) {
        if (s->j_active) {
            /* An injected chain goes, and the normal one under it */
            s->j_active = false;
            s->n_active = false;
        } else if (val & MCR_MODE) {
            /* Scan mode: the chain is reported over and a new one runs */
            REG(s, A_ISR) |= ISR_ECH;
            adc_start_normal(s);
            if (s->n_active) {
                s->conv_end = now + adc_conv_ns(s, s->n_ch);
            }
        } else {
            s->n_active = false;
        }
    } else if ((val & MCR_ABORT) && adc_busy(s)) {
        if (adc_next(s, false)) {
            s->conv_end = now + adc_conv_ns(s, adc_current(s));
        }
    }
    if ((REG(s, A_MCR) & MCR_JSTART) && !s->j_active) {
        adc_start_injected(s);
        if (s->j_active) {
            /* Whatever normal conversion was under way starts over later */
            s->conv_end = now + adc_conv_ns(s, s->j_ch);
        }
    }
    if ((REG(s, A_MCR) & MCR_NSTART) && !s->n_active) {
        adc_start_normal(s);
        if (s->n_active && !s->j_active) {
            s->conv_end = now + adc_conv_ns(s, s->n_ch);
        }
    }
}

static uint32_t adc_read_msr(MPC5607BADCState *s)
{
    uint32_t mcr = REG(s, A_MCR);
    uint32_t val = mcr & MCR_ACKO ? MSR_ACKO : 0;

    if (s->n_active) {
        val |= MSR_NSTART;
    }
    if (s->j_active) {
        val |= MSR_JSTART;
    }
    if (mcr & MCR_PWDN) {
        val |= MSR_POWER_DOWN;
    } else if (adc_busy(s)) {
        unsigned ch = adc_current(s);
        int64_t left = s->conv_end - qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        val |= ch << MSR_CHADDR_SHIFT;
        val |= left > adc_eval_ns(s, ch) ? MSR_SAMPLE : MSR_CONVERSION;
    }
    return val;
}

/* The bits of register @reg this instance has; 0 for a reserved offset */
static uint32_t adc_reg_mask(MPC5607BADCState *s, hwaddr reg)
{
    static const hwaddr group_regs[] = {
        A_CEOCFR0, A_CIMR0, A_DMAR0, A_PSR0, A_NCMR0, A_JCMR0, A_CWENR0,
        A_AWORR0,
    };
    uint32_t data = MAKE_64BIT_MASK(0, s->resolution);
    unsigned i, g;

    for (i = 0; i < ARRAY_SIZE(group_regs); i++) {
        if (reg >= group_regs[i] && reg < group_regs[i] + 12) {
            return s->group_mask[(reg - group_regs[i]) / 4];
        }
    }
    if (reg >= A_CTR0 && reg < A_CTR0 + 12) {
        g = (reg - A_CTR0) / 4;
        if (!s->group_mask[g]) {
            return 0;
        }
        return CTR_INPLATCH | CTR_INPCMP | CTR_INPSAMP |
               (g == 0 ? CTR_OFFSHIFT : 0);
    }
    if ((reg >= A_THRHLR0 && reg < A_THRHLR0 + 16) ||
        (reg >= A_THRHLR4 && reg < A_THRHLR4 + 8)) {
        i = reg < A_THRHLR4 ? (reg - A_THRHLR0) / 4
                            : 4 + (reg - A_THRHLR4) / 4;
        return i < s->num_thresholds ? data << 16 | data : 0;
    }
    if (reg >= A_CWSELR0 && reg < A_CWSELR0 + 48) {
        /* Eight 3-bit fields: CWSELR0-1, 4-7 and 8-11 for each group */
        i = (reg - A_CWSELR0) / 4;
        g = i / 4;
        return (i % 4) * 8 < ctpop32(s->group_mask[g]) ? 0x77777777 : 0;
    }
    switch (reg) {
    case A_MCR:
        return MCR_WMASK;
    case A_ISR:
    case A_IMR:
        return ISR_MASK;
    case A_WTISR:
    case A_WTIMR:
        return (1u << (2 * s->num_thresholds)) - 1;
    case A_DMAE:
        return 0x3;
    case A_PSCR:
    case A_PDEDR:
        return 0xff;
    case A_DSDR:
        return s->group_mask[2] ? 0xfff : 0;
    }
    return 0;
}

static uint64_t adc_read(void *opaque, hwaddr addr, unsigned size)
{
    MPC5607BADCState *s = opaque;
    hwaddr reg = addr & ~3;
    unsigned shift = 8 * (4 - size - (addr & 3));
    uint32_t val = 0;

    adc_run(s);
    if (reg >= A_CDR && reg < A_CDR_END) {
        unsigned ch = (reg - A_CDR) / 4;

        if (adc_has_channel(s, ch)) {
            uint32_t data = MAKE_64BIT_MASK(0, s->resolution);
            uint32_t cdata = s->cdr[ch] & data;

            if (REG(s, A_MCR) & MCR_WLSIDE) {
                cdata <<= 16 - s->resolution;
            }
            val = (s->cdr[ch] & ~data) | cdata;
            trace_mpc5607b_adc_cdr_read(s->id, ch, val);
            /* 28.4.10.2: reading the data takes VALID away */
            s->cdr[ch] &= ~CDR_VALID;
        }
    } else if (reg == A_MSR) {
        val = adc_read_msr(s);
    } else if (reg < A_END) {
        val = REG(s, reg);
    }
    adc_update(s);
    return (val >> shift) & MAKE_64BIT_MASK(0, 8 * size);
}

static void adc_write(void *opaque, hwaddr addr, uint64_t val64,
                      unsigned size)
{
    MPC5607BADCState *s = opaque;
    hwaddr reg = addr & ~3;
    unsigned shift = 8 * (4 - size - (addr & 3));
    uint32_t mask = MAKE_64BIT_MASK(0, 8 * size) << shift;
    uint32_t val = (val64 << shift) & mask;
    uint32_t rmask;

    if (reg >= A_END) {
        return;
    }
    trace_mpc5607b_adc_write(s->id, addr, val64, size);
    rmask = adc_reg_mask(s, reg);
    adc_run(s);

    switch (reg) {
    case A_MCR:
        adc_write_mcr(s, (REG(s, reg) & ~mask) | val);
        break;
    case A_ISR:
    case A_CEOCFR0 ... A_CEOCFR0 + 8:
    case A_WTISR:
    case A_AWORR0 ... A_AWORR0 + 8:
        /* Write 1 to clear */
        REG(s, reg) &= ~(val & rmask);
        break;
    default:
        /* MSR, the CDRs and reserved offsets have a mask of 0 */
        REG(s, reg) = ((REG(s, reg) & ~mask) | val) & rmask;
        break;
    }
    adc_update(s);
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read,
    .write = adc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void adc_get_input(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    MPC5607BADCState *s = MPC5607B_ADC(obj);

    visit_type_uint16(v, name, &s->input[(uintptr_t)opaque], errp);
}

static void adc_set_input(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    MPC5607BADCState *s = MPC5607B_ADC(obj);
    uint16_t val;

    if (!visit_type_uint16(v, name, &val, errp)) {
        return;
    }
    if (val > MAKE_64BIT_MASK(0, s->resolution)) {
        error_setg(errp, "%s: %u does not fit the ADC's %u bits", name, val,
                   s->resolution);
        return;
    }
    /* Conversions that ended before now saw the old level */
    adc_run(s);
    adc_update(s);
    s->input[(uintptr_t)opaque] = val;
}

static void adc_reset_enter(Object *obj, ResetType type)
{
    MPC5607BADCState *s = MPC5607B_ADC(obj);
    hwaddr reg;

    /* The inputs are the outside world: they keep their values */
    memset(s->regs, 0, sizeof(s->regs));
    REG(s, A_MCR) = MCR_PWDN;
    for (reg = A_CTR0; reg < A_CTR0 + 12; reg += 4) {
        if (adc_reg_mask(s, reg)) {
            REG(s, reg) = CTR_RESET;
        }
    }
    /* THRH all ones (Figures 28-30, 28-31) */
    for (reg = A_THRHLR0; reg < A_END; reg += 4) {
        if ((reg < A_THRHLR0 + 16 || (reg >= A_THRHLR4 && reg < A_CWSELR0))
            && adc_reg_mask(s, reg)) {
            REG(s, reg) = adc_reg_mask(s, reg) & 0xffff0000;
        }
    }
    memset(s->cdr, 0, sizeof(s->cdr));
    s->n_active = false;
    s->j_active = false;
    timer_del(&s->timer);
}

static void adc_reset_hold(Object *obj, ResetType type)
{
    qemu_irq_lower(MPC5607B_ADC(obj)->irq);
}

static void adc_realize(DeviceState *dev, Error **errp)
{
    MPC5607BADCState *s = MPC5607B_ADC(dev);
    const char *id = object_get_canonical_path_component(OBJECT(dev));
    uintptr_t ch;

    if (s->freq_hz < 2) {
        error_setg(errp, "%s: clock-frequency must be at least 2",
                   TYPE_MPC5607B_ADC);
        return;
    }
    if (s->resolution != 10 && s->resolution != 12) {
        error_setg(errp, "%s: resolution must be 10 or 12", TYPE_MPC5607B_ADC);
        return;
    }
    if (s->num_standard > 32 || s->num_external > 32 ||
        s->num_thresholds > 6) {
        error_setg(errp, "%s: at most 32 standard and 32 external channels "
                   "and 6 thresholds", TYPE_MPC5607B_ADC);
        return;
    }
    s->group_mask[0] = MAKE_64BIT_MASK(0, 16);
    /* MAKE_64BIT_MASK() wants a length of at least 1 */
    s->group_mask[1] = (1ULL << s->num_standard) - 1;
    s->group_mask[2] = (1ULL << s->num_external) - 1;
    s->id = g_strdup(id ? id : TYPE_MPC5607B_ADC);

    for (ch = 0; ch < MPC5607B_ADC_NUM_CHANNELS; ch++) {
        g_autofree char *name = NULL;

        if (!adc_has_channel(s, ch)) {
            continue;
        }
        name = g_strdup_printf("input[%d]", (int)ch);
        object_property_add(OBJECT(s), name, "uint16", &uint16_type_info,
                            adc_get_input, adc_set_input, NULL, (void *)ch);
    }
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, adc_timer, s);
}

static void adc_init(Object *obj)
{
    MPC5607BADCState *s = MPC5607B_ADC(obj);

    memory_region_init_io(&s->mmio, obj, &adc_ops, s, TYPE_MPC5607B_ADC,
                          MPC5607B_ADC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void adc_finalize(Object *obj)
{
    g_free(MPC5607B_ADC(obj)->id);
}

static const VMStateDescription vmstate_adc = {
    .name = TYPE_MPC5607B_ADC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, MPC5607BADCState, MPC5607B_ADC_NUM_REGS),
        VMSTATE_UINT32_ARRAY(cdr, MPC5607BADCState,
                             MPC5607B_ADC_NUM_CHANNELS),
        VMSTATE_UINT16_ARRAY(input, MPC5607BADCState,
                             MPC5607B_ADC_NUM_CHANNELS),
        VMSTATE_BOOL(n_active, MPC5607BADCState),
        VMSTATE_BOOL(j_active, MPC5607BADCState),
        VMSTATE_UINT32_ARRAY(n_mask, MPC5607BADCState,
                             MPC5607B_ADC_NUM_GROUPS),
        VMSTATE_UINT32_ARRAY(j_mask, MPC5607BADCState,
                             MPC5607B_ADC_NUM_GROUPS),
        VMSTATE_UINT8(n_ch, MPC5607BADCState),
        VMSTATE_UINT8(j_ch, MPC5607BADCState),
        VMSTATE_INT64(conv_end, MPC5607BADCState),
        VMSTATE_TIMER(timer, MPC5607BADCState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property adc_properties[] = {
    DEFINE_PROP_UINT32("clock-frequency", MPC5607BADCState, freq_hz,
                       64000000),
    DEFINE_PROP_UINT8("resolution", MPC5607BADCState, resolution, 10),
    DEFINE_PROP_UINT8("num-standard", MPC5607BADCState, num_standard, 28),
    DEFINE_PROP_UINT8("num-external", MPC5607BADCState, num_external, 32),
    DEFINE_PROP_UINT8("num-thresholds", MPC5607BADCState, num_thresholds, 6),
};

static void adc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "MPC5607B ADC (e200 fork)";
    dc->realize = adc_realize;
    dc->vmsd = &vmstate_adc;
    rc->phases.enter = adc_reset_enter;
    rc->phases.hold = adc_reset_hold;
    device_class_set_props(dc, adc_properties);
}

static const TypeInfo adc_info = {
    .name              = TYPE_MPC5607B_ADC,
    .parent            = TYPE_SYS_BUS_DEVICE,
    .instance_size     = sizeof(MPC5607BADCState),
    .instance_init     = adc_init,
    .instance_finalize = adc_finalize,
    .class_init        = adc_class_init,
};

static void adc_register_types(void)
{
    type_register_static(&adc_info);
}

type_init(adc_register_types)
