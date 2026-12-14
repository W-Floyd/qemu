/*
 * QTest: the mpc5607b machine's ADC_0 (10-bit) and ADC_1 (12-bit).
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * Expected values come from MPC5607BRM Rev. 7.1 chapter 28. The times are
 * the model's: with CTR at reset (INPSAMP 5, INPCMP 1) and the ADC clock
 * at half the 64 MHz peripheral clock, a conversion takes 15 cycles on
 * ADC_0 (468 ns) and 20 on ADC_1 (625 ns), INPSAMP counting as 8 there.
 * The machine has no boot image: the core stays halted.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define MCR         0x000
#define MSR         0x004
#define ISR         0x010
#define CEOCFR(g)   (0x014 + 4 * (g))
#define IMR         0x020
#define CIMR(g)     (0x024 + 4 * (g))
#define THRHLR0     0x060
#define CTR(g)      (0x094 + 4 * (g))
#define NCMR(g)     (0x0A4 + 4 * (g))
#define JCMR(g)     (0x0B4 + 4 * (g))
#define CDR(n)      (0x100 + 4 * (n))

#define MCR_OWREN   0x80000000
#define MCR_WLSIDE  0x40000000
#define MCR_MODE    0x20000000
#define MCR_NSTART  0x01000000
#define MCR_JSTART  0x00100000
#define MCR_PWDN    0x00000001

#define MSR_NSTART  0x01000000
#define MSR_CHADDR(n) ((n) << 9)
#define MSR_PWDN    1
#define MSR_SAMPLE  4

#define ISR_JEOC    0x08
#define ISR_JECH    0x04
#define ISR_EOC     0x02
#define ISR_ECH     0x01

#define CDR_VALID   0x00080000
#define CDR_OVERW   0x00040000
#define CDR_INJECTED 0x00010000

typedef struct {
    const char *name;
    uint64_t base;
    int bits;
    uint64_t conv_ns;
    /* Inputs set over the machine option, then converted in one chain */
    const char *option;
    int channels[4];
    uint32_t values[4];
    /* Channel groups the instance lacks, and its THRHLR0 at reset */
    uint32_t absent_groups;
    uint32_t thrhlr0;
} ADCCase;

static const ADCCase cases[] = {
    {
        "adc_0", 0xFFE00000, 10, 468, "adc0=9=3ff:40=155:70=2a",
        { 9, 40, 70, -1 }, { 0x3FF, 0x155, 0x2A }, 0, 0x03FF0000,
    }, {
        "adc_1", 0xFFE04000, 12, 625, "adc1=5=fff:39=abc",
        { 5, 39, -1 }, { 0xFFF, 0xABC }, 1u << 2, 0x0FFF0000,
    },
};

static QTestState *start(const ADCCase *c, bool option)
{
    g_autofree char *path = g_strdup_printf("/machine/%s", c->name);
    QTestState *qts = qtest_initf("-M mpc5607b%s%s", option ? "," : "",
                                  option ? c->option : "");

    qtest_irq_intercept_out_named(qts, path, "sysbus-irq");
    return qts;
}

static uint32_t rd(QTestState *qts, const ADCCase *c, uint64_t off)
{
    return qtest_readl(qts, c->base + off);
}

static void wr(QTestState *qts, const ADCCase *c, uint64_t off, uint32_t v)
{
    qtest_writel(qts, c->base + off, v);
}

static QDict *set_input(QTestState *qts, const ADCCase *c, int ch, int v)
{
    g_autofree char *path = g_strdup_printf("/machine/%s", c->name);
    g_autofree char *prop = g_strdup_printf("input[%d]", ch);

    return qtest_qmp(qts, "{'execute': 'qom-set', 'arguments': "
                     "{'path': %s, 'property': %s, 'value': %d}}",
                     path, prop, v);
}

static void set_input_ok(QTestState *qts, const ADCCase *c, int ch, int v)
{
    QDict *rsp = set_input(qts, c, ch, v);

    g_assert(qdict_haskey(rsp, "return"));
    qobject_unref(rsp);
}

static void select_channels(QTestState *qts, const ADCCase *c, uint64_t reg)
{
    uint32_t mask[3] = { 0 };
    int i, g;

    for (i = 0; c->channels[i] >= 0; i++) {
        mask[c->channels[i] / 32] |= 1u << (c->channels[i] % 32);
    }
    for (g = 0; g < 3; g++) {
        wr(qts, c, reg + 4 * g, mask[g]);
    }
}

static void test_reset_values(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, false);
    int g;

    g_assert_cmphex(rd(qts, c, MCR), ==, MCR_PWDN);
    g_assert_cmphex(rd(qts, c, MSR), ==, MSR_PWDN);
    g_assert_cmphex(rd(qts, c, CTR(0)), ==, 0x205);
    g_assert_cmphex(rd(qts, c, THRHLR0), ==, c->thrhlr0);
    /* No result before a conversion */
    g_assert_cmphex(rd(qts, c, CDR(c->channels[0])), ==, 0);

    /* A group the instance lacks is reserved: reads 0, ignores writes */
    for (g = 0; g < 3; g++) {
        uint32_t want = c->absent_groups & (1u << g) ? 0 : 1;

        wr(qts, c, NCMR(g), 1);
        g_assert_cmphex(rd(qts, c, NCMR(g)), ==, want);
        g_assert_cmphex(rd(qts, c, CTR(g)), ==, want ? 0x205 : 0);
    }
    qtest_quit(qts);
}

/* 28.3.1.3 one shot; 28.4.10.2 CDR */
static void test_one_shot(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, true);
    uint32_t ceocfr[3] = { 0 };
    int i, n, g;

    for (n = 0; c->channels[n] >= 0; n++) {
        ceocfr[c->channels[n] / 32] |= 1u << (c->channels[n] % 32);
    }
    select_channels(qts, c, NCMR(0));
    wr(qts, c, MCR, 0);
    wr(qts, c, MCR, MCR_NSTART);
    /* MCR[NSTART] is free again at once, MSR[NSTART] tells */
    g_assert_cmphex(rd(qts, c, MCR), ==, 0);
    g_assert_cmphex(rd(qts, c, MSR), ==,
                    MSR_NSTART | MSR_CHADDR(c->channels[0]) | MSR_SAMPLE);

    qtest_clock_step(qts, c->conv_ns - 1);
    g_assert_cmphex(rd(qts, c, ISR), ==, 0);
    qtest_clock_step(qts, n * c->conv_ns);
    g_assert_cmphex(rd(qts, c, ISR), ==, ISR_EOC | ISR_ECH);
    g_assert_cmphex(rd(qts, c, MSR), ==, 0);
    for (g = 0; g < 3; g++) {
        g_assert_cmphex(rd(qts, c, CEOCFR(g)), ==, ceocfr[g]);
    }
    for (i = 0; i < n; i++) {
        /* The value set, at the converter's width; VALID goes with a read */
        g_assert_cmphex(rd(qts, c, CDR(c->channels[i])), ==,
                        CDR_VALID | c->values[i]);
        g_assert_cmphex(rd(qts, c, CDR(c->channels[i])), ==, c->values[i]);
    }
    /* Read-only */
    wr(qts, c, CDR(c->channels[0]), 0x123);
    g_assert_cmphex(rd(qts, c, CDR(c->channels[0])), ==, c->values[0]);
    /* Write 1 to clear */
    wr(qts, c, ISR, ISR_EOC);
    g_assert_cmphex(rd(qts, c, ISR), ==, ISR_ECH);
    wr(qts, c, CEOCFR(0), ceocfr[0]);
    g_assert_cmphex(rd(qts, c, CEOCFR(0)), ==, 0);

    /* Nothing converts after the chain */
    qtest_clock_step(qts, 100 * c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(c->channels[0])), ==, c->values[0]);

    /* Left-aligned (MCR[WLSIDE]): from bit 15 down */
    wr(qts, c, MCR, MCR_WLSIDE | MCR_NSTART);
    qtest_clock_step(qts, n * c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(c->channels[0])), ==,
                    CDR_VALID | c->values[0] << (16 - c->bits));

    /* 28.3.1.2: a chain without a channel is over at once */
    wr(qts, c, ISR, ISR_EOC | ISR_ECH);
    for (g = 0; g < 3; g++) {
        wr(qts, c, NCMR(g), 0);
    }
    wr(qts, c, MCR, MCR_NSTART);
    g_assert_cmphex(rd(qts, c, ISR), ==, ISR_ECH);
    g_assert_cmphex(rd(qts, c, MSR), ==, 0);
    qtest_quit(qts);
}

/* An input set while running is what the next conversion gives */
static void test_runtime_input(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, false);
    int ch = c->channels[0];
    uint32_t max = (1u << c->bits) - 1;
    QDict *rsp;

    wr(qts, c, NCMR(ch / 32), 1u << (ch % 32));
    wr(qts, c, MCR, 0);
    set_input_ok(qts, c, ch, 1);
    wr(qts, c, MCR, MCR_NSTART);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, CDR_VALID | 1);

    set_input_ok(qts, c, ch, max);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, 1);
    wr(qts, c, MCR, MCR_NSTART);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, CDR_VALID | max);

    /* Wider than the converter, or a channel it lacks */
    rsp = set_input(qts, c, ch, max + 1);
    g_assert(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    rsp = set_input(qts, c, 16, 0);
    g_assert(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    qtest_quit(qts);
}

/* 28.3.1.3 scan, and MCR[OWREN] (28.4.10.2) */
static void test_scan(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, false);
    int ch = c->channels[0];

    set_input_ok(qts, c, ch, 100);
    wr(qts, c, NCMR(ch / 32), 1u << (ch % 32));
    wr(qts, c, MCR, MCR_MODE);
    wr(qts, c, MCR, MCR_MODE | MCR_NSTART);
    g_assert_cmphex(rd(qts, c, MCR), ==, MCR_MODE | MCR_NSTART);

    /* Without OWREN the unread result stays and OVERW is frozen at 0 */
    qtest_clock_step(qts, c->conv_ns);
    set_input_ok(qts, c, ch, 200);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(rd(qts, c, MSR) & MSR_NSTART, ==, MSR_NSTART);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, CDR_VALID | 100);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, CDR_VALID | 200);

    /* With it the newest result, and OVERW */
    wr(qts, c, MCR, MCR_MODE | MCR_NSTART | MCR_OWREN);
    set_input_ok(qts, c, ch, 300);
    qtest_clock_step(qts, 3 * c->conv_ns);
    g_assert_cmphex(rd(qts, c, CDR(ch)), ==, CDR_VALID | CDR_OVERW | 300);

    /* Without the start bit the scan stops after its chain */
    wr(qts, c, MCR, MCR_MODE | MCR_OWREN);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, MSR), ==, 0);
    qtest_quit(qts);
}

/* 28.3.1.4: an injected chain puts the normal conversion off */
static void test_injected(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, true);
    int a = c->channels[0], b = c->channels[1];

    wr(qts, c, NCMR(b / 32), 1u << (b % 32));
    wr(qts, c, JCMR(a / 32), 1u << (a % 32));
    wr(qts, c, MCR, 0);
    wr(qts, c, MCR, MCR_NSTART);
    qtest_clock_step(qts, c->conv_ns / 2);
    wr(qts, c, MCR, MCR_JSTART);
    g_assert_cmphex(rd(qts, c, MCR), ==, 0);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, ISR), ==, ISR_JEOC | ISR_JECH);
    g_assert_cmphex(rd(qts, c, CDR(a)), ==,
                    CDR_VALID | CDR_INJECTED | c->values[0]);
    g_assert_cmphex(rd(qts, c, CDR(b)), ==, 0);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_cmphex(rd(qts, c, ISR), ==,
                    ISR_JEOC | ISR_JECH | ISR_EOC | ISR_ECH);
    g_assert_cmphex(rd(qts, c, CDR(b)), ==, CDR_VALID | c->values[1]);
    qtest_quit(qts);
}

/* 28.3.8: ADC_EOC, for end of chain or the channels CIMR selects */
static void test_interrupts(const void *opaque)
{
    const ADCCase *c = opaque;
    QTestState *qts = start(c, false);
    int a = c->channels[0], b = c->channels[1];

    wr(qts, c, NCMR(a / 32), 1u << (a % 32));
    wr(qts, c, NCMR(b / 32), rd(qts, c, NCMR(b / 32)) | 1u << (b % 32));
    wr(qts, c, MCR, 0);

    wr(qts, c, IMR, ISR_ECH);
    wr(qts, c, MCR, MCR_NSTART);
    qtest_clock_step(qts, 2 * c->conv_ns - 1);
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_clock_step(qts, 1);
    g_assert_true(qtest_get_irq(qts, 0));
    wr(qts, c, ISR, ISR_ECH | ISR_EOC);
    g_assert_false(qtest_get_irq(qts, 0));
    wr(qts, c, CEOCFR(a / 32), 0xFFFFFFFF);
    wr(qts, c, CEOCFR(b / 32), 0xFFFFFFFF);

    /* Only the second channel's EOC */
    wr(qts, c, IMR, ISR_EOC);
    wr(qts, c, CIMR(b / 32), 1u << (b % 32));
    wr(qts, c, MCR, MCR_NSTART);
    qtest_clock_step(qts, c->conv_ns);
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_clock_step(qts, c->conv_ns);
    g_assert_true(qtest_get_irq(qts, 0));
    wr(qts, c, CEOCFR(b / 32), 1u << (b % 32));
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    static const struct {
        const char *name;
        GTestDataFunc fn;
    } tests[] = {
        { "reset-values", test_reset_values },
        { "one-shot", test_one_shot },
        { "runtime-input", test_runtime_input },
        { "scan", test_scan },
        { "injected", test_injected },
        { "interrupts", test_interrupts },
    };
    int i, j;

    g_test_init(&argc, &argv, NULL);
    for (i = 0; i < ARRAY_SIZE(cases); i++) {
        for (j = 0; j < ARRAY_SIZE(tests); j++) {
            g_autofree char *path = g_strdup_printf("/mpc5607b-adc/%s/%s",
                                                    cases[i].name,
                                                    tests[j].name);

            qtest_add_data_func(path, &cases[i], tests[j].fn);
        }
    }
    return g_test_run();
}
