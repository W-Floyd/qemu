/*
 * qtest for the MPC5744P FlexCAN (CAN_0, CAN_1)
 *
 * e200 fork only (github.com/dapperfu/qemu, branch e200-vle-mpc5744p).
 * Written with AI assistance; under docs/devel/code-provenance.rst it must
 * never be submitted to upstream QEMU. Plan: plans/qemu-mpc5744p.md, T4.
 *
 * Expected values come from MPC5744PRM Rev. 6 chapter 37 (modes, message
 * buffer codes, receive masks, flags). CAN_0 and CAN_1 share one can-bus.
 * The machine has no boot image: it stays in static mode with the core
 * halted, which these registers do not depend on. The candump log is the
 * can-host-candump host endpoint (can-utils candump -l).
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define CAN0        0xFFEC0000
#define CAN1        0xFFEC4000
#define MCR         0x00
#define TIMER       0x08
#define RXMGMASK    0x10
#define RX14MASK    0x14
#define IMASK1      0x28
#define IFLAG1      0x30
#define MB_CS(n)    (0x80 + 16 * (n))
#define MB_ID(n)    (0x84 + 16 * (n))
#define MB_D0(n)    (0x88 + 16 * (n))
#define MB_D1(n)    (0x8C + 16 * (n))
#define RXIMR(n)    (0x880 + 4 * (n))

#define MCR_RESET   0xD890000F
#define MCR_MDIS    0x80000000
#define MCR_FRZ     0x40000000
#define MCR_HALT    0x10000000
#define MCR_NOTRDY  0x08000000
#define MCR_SOFTRST 0x02000000
#define MCR_FRZACK  0x01000000
#define MCR_LPMACK  0x00100000
#define MCR_SRXDIS  0x00020000
#define MCR_IRMQ    0x00010000
#define MCR_RUN     0x0000003F      /* 64 buffers */

#define CODE(cs)    (((cs) >> 24) & 0xf)
#define DLC(cs)     (((cs) >> 16) & 0xf)
#define CS(code, dlc) (((code) << 24) | ((dlc) << 16))
#define CS_SRR      0x00400000
#define CS_IDE      0x00200000
#define CS_RTR      0x00100000
#define RX_EMPTY    0x4
#define RX_FULL     0x2
#define RX_OVERRUN  0x6
#define TX_INACTIVE 0x8
#define TX_DATA     0xc
#define STD(id)     ((uint32_t)(id) << 18)
/* Longer than any frame at the model's 500 kbit/s */
#define FRAME_NS    1000000

/*
 * The pins of CAN_0 and CAN_1 (MPC5744PRM Table 4-7): CAN0 TXD on PB0
 * (MSCR16 SSS 1), RXD from PB1 (IMCR32 SSS 2); CAN1 TXD on PA14 (MSCR14
 * SSS 1), RXD from PA15 (IMCR33 SSS 1)
 */
#define SIUL2_PATH  "/machine/soc/siul2"
#define SIUL2       0xFFFC0000
#define MSCR(n)     (SIUL2 + 0x240 + 4 * (n))
#define IMCR(n)     (SIUL2 + 0xA40 + 4 * (n))
#define MSCR_OBE    0x02000000
#define MSCR_IBE    0x00080000
#define CAN0_TXD    16
#define CAN0_RXD    17
#define CAN1_TXD    14
#define CAN1_RXD    15
/* pad-drive (hw/gpio/mpc57xx_siul2.h): a module drives the pad high */
#define DRIVE_HIGH      0x02
#define DRIVE_MODULE    0x80

/* Interrupt output of the buffers 4-7 (after error, bus off, 0-3) */
#define IRQ_MB4_7   3

static void mux_can0(QTestState *qts, bool tx, bool rx)
{
    qtest_writel(qts, MSCR(CAN0_TXD), tx ? MSCR_OBE | 1 : 0);
    qtest_writel(qts, MSCR(CAN0_RXD), MSCR_IBE);
    qtest_writel(qts, IMCR(32), rx ? 2 : 0);
}

static void mux_can1(QTestState *qts, bool tx, bool rx)
{
    qtest_writel(qts, MSCR(CAN1_TXD), tx ? MSCR_OBE | 1 : 0);
    qtest_writel(qts, MSCR(CAN1_RXD), MSCR_IBE);
    qtest_writel(qts, IMCR(33), rx ? 1 : 0);
}

static QTestState *can_start_unrouted(void)
{
    QTestState *qts = qtest_init("-object can-bus,id=bus "
                                 "-M devkit-mpc5744p,canbus0=bus,canbus1=bus");

    qtest_irq_intercept_out_named(qts, "/machine/soc/can_1", "sysbus-irq");
    return qts;
}

static QTestState *can_start(void)
{
    QTestState *qts = can_start_unrouted();

    mux_can0(qts, true, true);
    mux_can1(qts, true, true);
    return qts;
}

static int pad_drive(QTestState *qts, int pad)
{
    g_autofree char *prop = g_strdup_printf("drive[%d]", pad);
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                           "{ 'path': %s, 'property': %s } }",
                           SIUL2_PATH, prop);
    int val = qdict_get_int(rsp, "return");

    qobject_unref(rsp);
    return val;
}

static uint32_t rd(QTestState *qts, uint32_t can, uint32_t reg)
{
    return qtest_readl(qts, can + reg);
}

static void wr(QTestState *qts, uint32_t can, uint32_t reg, uint32_t val)
{
    qtest_writel(qts, can + reg, val);
}

/* Let what was sent cross the bus */
static void bus_pass(QTestState *qts)
{
    qtest_clock_step(qts, FRAME_NS);
}

/* Send from buffer @mb of @can, and let the frame cross the bus */
static void can_send(QTestState *qts, uint32_t can, int mb, uint32_t cs_flags,
                 uint32_t id, int dlc, uint32_t d0, uint32_t d1)
{
    wr(qts, can, MB_ID(mb), id);
    wr(qts, can, MB_D0(mb), d0);
    wr(qts, can, MB_D1(mb), d1);
    wr(qts, can, MB_CS(mb), CS(TX_DATA, dlc) | cs_flags);
    bus_pass(qts);
}

static void test_modes(void)
{
    QTestState *qts = can_start();

    g_assert_cmphex(rd(qts, CAN0, MCR), ==, MCR_RESET);
    g_assert_cmphex(rd(qts, CAN0, RXMGMASK), ==, 0xFFFFFFFF);

    /* Enabled, with FRZ and HALT still set: freeze mode */
    wr(qts, CAN0, MCR, MCR_RESET & ~MCR_MDIS);
    g_assert_cmphex(rd(qts, CAN0, MCR) &
                    (MCR_MDIS | MCR_LPMACK | MCR_FRZACK | MCR_NOTRDY), ==,
                    MCR_FRZACK | MCR_NOTRDY);

    wr(qts, CAN0, MCR, MCR_RUN);
    g_assert_cmphex(rd(qts, CAN0, MCR), ==, MCR_RUN);

    wr(qts, CAN0, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    g_assert_cmphex(rd(qts, CAN0, MCR), ==,
                    MCR_RUN | MCR_FRZ | MCR_HALT | MCR_FRZACK | MCR_NOTRDY);

    wr(qts, CAN0, MCR, MCR_RUN | MCR_MDIS);
    g_assert_cmphex(rd(qts, CAN0, MCR), ==,
                    MCR_RUN | MCR_MDIS | MCR_LPMACK | MCR_NOTRDY);

    /* Soft reset: MCR back to reset, the masks and buffers stay */
    wr(qts, CAN0, RXMGMASK, 0x12345678);
    wr(qts, CAN0, MB_ID(3), STD(0x55));
    wr(qts, CAN0, IMASK1, 0xFF);
    wr(qts, CAN0, MCR, MCR_SOFTRST);
    g_assert_cmphex(rd(qts, CAN0, MCR), ==, MCR_RESET);
    g_assert_cmphex(rd(qts, CAN0, IMASK1), ==, 0);
    g_assert_cmphex(rd(qts, CAN0, RXMGMASK), ==, 0x12345678);
    g_assert_cmphex(rd(qts, CAN0, MB_ID(3)), ==, STD(0x55));
    qtest_quit(qts);
}

static void test_transfer(void)
{
    QTestState *qts = can_start();
    uint32_t cs;

    wr(qts, CAN1, MB_ID(4), STD(0x123));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MB_ID(5), STD(0x124));
    wr(qts, CAN1, MB_CS(5), CS(RX_EMPTY, 0));
    wr(qts, CAN1, IMASK1, 1 << 4);
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    can_send(qts, CAN0, 0, 0, STD(0x123), 8, 0x11223344, 0x55667788);

    /* The sender: buffer inactive again, its flag set */
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(0))), ==, TX_INACTIVE);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, 1 << 0);

    /* The receiver: only the buffer with this identifier */
    cs = rd(qts, CAN1, MB_CS(4));
    g_assert_cmphex(CODE(cs), ==, RX_FULL);
    g_assert_cmphex(DLC(cs), ==, 8);
    g_assert_cmphex(rd(qts, CAN1, MB_ID(4)), ==, STD(0x123));
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0x11223344);
    g_assert_cmphex(rd(qts, CAN1, MB_D1(4)), ==, 0x55667788);
    g_assert_cmphex(CODE(rd(qts, CAN1, MB_CS(5))), ==, RX_EMPTY);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 4);
    g_assert_true(qtest_get_irq(qts, IRQ_MB4_7));

    /* Data bytes are in bus order from the first byte of the word */
    g_assert_cmphex(qtest_readb(qts, CAN1 + MB_D0(4)), ==, 0x11);
    g_assert_cmphex(qtest_readb(qts, CAN1 + MB_D1(4) + 3), ==, 0x88);

    /* Read, and unlocked by the C/S read of buffer 5: still full */
    can_send(qts, CAN0, 0, 0, STD(0x123), 2, 0xAABB0000, 0);
    cs = rd(qts, CAN1, MB_CS(4));
    g_assert_cmphex(CODE(cs), ==, RX_FULL);
    g_assert_cmphex(DLC(cs), ==, 2);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0xAABB0000);

    /* Locked by that read: a frame waits until the timer is read */
    can_send(qts, CAN0, 0, 0, STD(0x123), 3, 0xCCDDEE00, 0);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0xAABB0000);
    rd(qts, CAN1, TIMER);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0xCCDDEE00);

    /* A second frame before the buffer is read: overrun */
    can_send(qts, CAN0, 0, 0, STD(0x123), 1, 0x99000000, 0);
    cs = rd(qts, CAN1, MB_CS(4));
    g_assert_cmphex(CODE(cs), ==, RX_OVERRUN);
    g_assert_cmphex(DLC(cs), ==, 1);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0x99000000);
    rd(qts, CAN1, TIMER);

    /* An identifier no buffer has is dropped */
    wr(qts, CAN1, IFLAG1, 1 << 4);
    can_send(qts, CAN0, 0, 0, STD(0x321), 1, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 0);
    qtest_quit(qts);
}

static void test_flags(void)
{
    QTestState *qts = can_start();

    wr(qts, CAN1, MB_ID(4), STD(0x10));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MB_ID(9), STD(0x11));
    wr(qts, CAN1, MB_CS(9), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    can_send(qts, CAN0, 0, 0, STD(0x10), 0, 0, 0);
    can_send(qts, CAN0, 0, 0, STD(0x11), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, (1 << 4) | (1 << 9));

    /* Masked: no interrupt until IMASK1 has the bit */
    g_assert_false(qtest_get_irq(qts, IRQ_MB4_7));
    wr(qts, CAN1, IMASK1, 1 << 4);
    g_assert_true(qtest_get_irq(qts, IRQ_MB4_7));

    /* Writing 0 clears nothing; a byte write clears in its byte only */
    wr(qts, CAN1, IFLAG1, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, (1 << 4) | (1 << 9));
    qtest_writeb(qts, CAN1 + IFLAG1 + 3, 1 << 4);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 9);
    g_assert_false(qtest_get_irq(qts, IRQ_MB4_7));
    qtest_quit(qts);
}

static void test_masks(void)
{
    QTestState *qts = can_start();

    /* The global mask leaves the low four identifier bits out */
    wr(qts, CAN1, RXMGMASK, STD(0x7F0));
    wr(qts, CAN1, MB_ID(4), STD(0x200));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    can_send(qts, CAN0, 0, 0, STD(0x210), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 0);
    can_send(qts, CAN0, 0, 0, STD(0x20A), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 4);
    /* The buffer shows the identifier that came */
    g_assert_cmphex(rd(qts, CAN1, MB_ID(4)), ==, STD(0x20A));

    /* Buffer 14 has a mask of its own */
    wr(qts, CAN1, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    wr(qts, CAN1, IFLAG1, 0xFFFFFFFF);
    wr(qts, CAN1, MB_CS(4), 0);
    wr(qts, CAN1, RX14MASK, 0);
    wr(qts, CAN1, MB_ID(14), STD(0x001));
    wr(qts, CAN1, MB_CS(14), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    can_send(qts, CAN0, 0, 0, STD(0x555), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 14);

    /* MCR[IRMQ]: one mask per buffer */
    wr(qts, CAN1, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    wr(qts, CAN1, IFLAG1, 0xFFFFFFFF);
    wr(qts, CAN1, MB_CS(14), 0);
    wr(qts, CAN1, RXIMR(6), STD(0x700));
    wr(qts, CAN1, MB_ID(6), STD(0x300));
    wr(qts, CAN1, MB_CS(6), CS(RX_EMPTY, 0));
    wr(qts, CAN1, RXIMR(7), STD(0x700));
    wr(qts, CAN1, MB_ID(7), STD(0x300));
    wr(qts, CAN1, MB_CS(7), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN | MCR_IRMQ);
    can_send(qts, CAN0, 0, 0, STD(0x3FF), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 6);

    /* Unread buffers queue: the next goes on, the last match overruns */
    can_send(qts, CAN0, 0, 0, STD(0x3FF), 0, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, (1 << 6) | (1 << 7));
    can_send(qts, CAN0, 0, 0, STD(0x3FF), 0, 0, 0);
    g_assert_cmphex(CODE(rd(qts, CAN1, MB_CS(6))), ==, RX_FULL);
    g_assert_cmphex(CODE(rd(qts, CAN1, MB_CS(7))), ==, RX_OVERRUN);
    qtest_quit(qts);
}

static void test_extended_id(void)
{
    QTestState *qts = can_start();
    uint32_t cs;

    wr(qts, CAN1, MB_ID(4), 0x1ABCDEF0);
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0) | CS_IDE);
    /* Same 29 bits as a standard buffer would hold: must not match */
    wr(qts, CAN1, MB_ID(5), 0x1ABCDEF0);
    wr(qts, CAN1, MB_CS(5), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    can_send(qts, CAN0, 0, CS_IDE | CS_SRR, 0x1ABCDEF0, 3, 0x01020300, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 4);
    cs = rd(qts, CAN1, MB_CS(4));
    g_assert_cmphex(CODE(cs), ==, RX_FULL);
    g_assert_cmphex(cs & (CS_IDE | CS_SRR), ==, CS_IDE | CS_SRR);
    g_assert_cmphex(DLC(cs), ==, 3);
    g_assert_cmphex(rd(qts, CAN1, MB_ID(4)), ==, 0x1ABCDEF0);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0x01020300);
    qtest_quit(qts);
}

static void test_send_after_freeze(void)
{
    QTestState *qts = can_start();

    wr(qts, CAN1, MB_ID(4), STD(0x40));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);

    /* CAN_0 is in freeze mode: the frame waits */
    wr(qts, CAN0, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    can_send(qts, CAN0, 2, 0, STD(0x40), 1, 0x99000000, 0);
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(2))), ==, TX_DATA);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 0);

    wr(qts, CAN0, MCR, MCR_RUN);
    bus_pass(qts);
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(2))), ==, TX_INACTIVE);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, 1 << 2);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 1 << 4);

    /* A receiver in freeze mode takes nothing */
    wr(qts, CAN1, IFLAG1, 1 << 4);
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    can_send(qts, CAN0, 2, 0, STD(0x40), 1, 0, 0);
    g_assert_cmphex(rd(qts, CAN1, IFLAG1), ==, 0);
    qtest_quit(qts);
}

static void test_self_reception(void)
{
    QTestState *qts = can_start();

    wr(qts, CAN0, MB_ID(8), STD(0x77));
    wr(qts, CAN0, MB_CS(8), CS(RX_EMPTY, 0));
    wr(qts, CAN0, MCR, MCR_RUN);
    can_send(qts, CAN0, 0, 0, STD(0x77), 1, 0x42000000, 0);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, (1 << 0) | (1 << 8));
    g_assert_cmphex(rd(qts, CAN0, MB_D0(8)), ==, 0x42000000);

    wr(qts, CAN0, IFLAG1, 0xFFFFFFFF);
    wr(qts, CAN0, MB_CS(8), CS(RX_EMPTY, 0));
    wr(qts, CAN0, MCR, MCR_RUN | MCR_FRZ | MCR_HALT);
    wr(qts, CAN0, MCR, MCR_RUN | MCR_SRXDIS);
    can_send(qts, CAN0, 0, 0, STD(0x77), 1, 0, 0);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, 1 << 0);
    qtest_quit(qts);
}

/*
 * can-host-candump writes candump -l lines. The default interface name
 * is can0; if= selects another. No receive buffer is armed: the log is
 * the bus, not what a controller accepts.
 */
static void assert_candump_line(const char *line, const char *iface,
                                const char *frame, long long *prev_us)
{
    const char *dot, *paren, *sp;
    char got_if[32];
    long long sec, usec, stamp;
    int n;

    g_assert_nonnull(line);
    g_assert_cmpint(line[0], ==, '(');
    dot = strchr(line, '.');
    paren = dot ? strchr(dot, ')') : NULL;
    g_assert_nonnull(dot);
    g_assert_nonnull(paren);
    g_assert_cmpint(dot - (line + 1), ==, 10);
    g_assert_cmpint(paren - (dot + 1), ==, 6);

    n = sscanf(line, "(%lld.%lld) %31s", &sec, &usec, got_if);
    g_assert_cmpint(n, ==, 3);
    g_assert_cmpint(usec, >=, 0);
    g_assert_cmpint(usec, <=, 999999);
    g_assert_cmpstr(got_if, ==, iface);

    sp = strrchr(line, ' ');
    g_assert_nonnull(sp);
    g_assert_cmpstr(sp + 1, ==, frame);

    stamp = sec * 1000000 + usec;
    g_assert_cmpint(stamp, >=, *prev_us);
    *prev_us = stamp;
}

static void assert_candump_file(const char *path, const char *iface,
                                const char *const *frames, int nframes)
{
    g_autofree char *contents = NULL;
    g_auto(GStrv) lines = NULL;
    GError *err = NULL;
    long long prev_us = -1;
    int i;

    g_assert_true(g_file_get_contents(path, &contents, NULL, &err));
    g_assert_no_error(err);
    lines = g_strsplit(contents, "\n", -1);
    /* A trailing newline produces one empty string after the last frame. */
    g_assert_cmpint(g_strv_length(lines), ==, nframes + 1);
    g_assert_cmpstr(lines[nframes], ==, "");
    for (i = 0; i < nframes; i++) {
        assert_candump_line(lines[i], iface, frames[i], &prev_us);
    }
}

static void test_candump_log(void)
{
    g_autofree char *path_a = g_strdup_printf("%s/qemu-candump-%u-a.log",
                                              g_get_tmp_dir(),
                                              (unsigned)getpid());
    g_autofree char *path_b = g_strdup_printf("%s/qemu-candump-%u-b.log",
                                              g_get_tmp_dir(),
                                              (unsigned)getpid());
    g_autofree char *args = g_strdup_printf(
        "-object can-bus,id=bus "
        "-object can-host-candump,id=loga,canbus=bus,file=%s "
        "-object can-host-candump,id=logb,canbus=bus,file=%s,if=vcan0 "
        "-M devkit-mpc5744p,canbus0=bus",
        path_a, path_b);
    static const char *frames[] = {
        "000#",
        "005#ABCD",
        "123#1122334455667788",
        "010#R",
        "011#R4",
        "1ABCDEF0#010203",
    };
    QTestState *qts;

    g_unlink(path_a);
    g_unlink(path_b);
    qts = qtest_init(args);
    mux_can0(qts, true, true);
    wr(qts, CAN0, MCR, MCR_RUN);
    can_send(qts, CAN0, 0, 0, STD(0x000), 0, 0, 0);
    can_send(qts, CAN0, 0, 0, STD(0x005), 2, 0xABCD0000, 0);
    can_send(qts, CAN0, 0, 0, STD(0x123), 8, 0x11223344, 0x55667788);
    can_send(qts, CAN0, 0, CS_RTR, STD(0x010), 0, 0, 0);
    can_send(qts, CAN0, 0, CS_RTR, STD(0x011), 4, 0, 0);
    can_send(qts, CAN0, 0, CS_IDE | CS_SRR, 0x1ABCDEF0, 3, 0x01020300, 0);
    qtest_quit(qts);

    assert_candump_file(path_a, "can0", frames, G_N_ELEMENTS(frames));
    assert_candump_file(path_b, "vcan0", frames, G_N_ELEMENTS(frames));
    g_unlink(path_a);
    g_unlink(path_b);
}

/*
 * A FlexCAN reaches the bus only through its pads (MPC5744PRM 16.2.11,
 * 16.2.12, Table 4-9). Without CAN Rx the controller cannot see its own
 * frame or the acknowledge, so a frame stays pending (45.3.9 ESR1 BIT0ERR,
 * ACKERR) until both pins are set up; a receiver without CAN Rx hears
 * nothing.
 */
static void test_pins(void)
{
    QTestState *qts = can_start_unrouted();

    wr(qts, CAN1, MB_ID(4), STD(0x123));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    g_assert_cmpint(pad_drive(qts, CAN0_TXD) & DRIVE_MODULE, ==, 0);
    can_send(qts, CAN0, 0, 0, STD(0x123), 1, 0x5A000000, 0);
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(0))), ==, TX_DATA);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, 0);

    /* CAN Tx alone: the recessive level is on PB0, the frame still waits */
    mux_can0(qts, true, false);
    g_assert_cmphex(pad_drive(qts, CAN0_TXD), ==, DRIVE_MODULE | DRIVE_HIGH);
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(0))), ==, TX_DATA);

    /* Both pins: the frame goes, but CAN_1 has no CAN Rx */
    mux_can0(qts, true, true);
    g_assert_cmphex(CODE(rd(qts, CAN0, MB_CS(0))), ==, TX_INACTIVE);
    g_assert_cmphex(rd(qts, CAN0, IFLAG1), ==, 1 << 0);
    g_assert_cmphex(CODE(rd(qts, CAN1, MB_CS(4))), ==, RX_EMPTY);
    /* With MCR[IRMQ] = 0 that read locked the empty buffer */
    rd(qts, CAN1, TIMER);

    mux_can1(qts, false, true);
    can_send(qts, CAN0, 0, 0, STD(0x123), 1, 0xA5000000, 0);
    g_assert_cmphex(CODE(rd(qts, CAN1, MB_CS(4))), ==, RX_FULL);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0xA5000000);
    qtest_quit(qts);
}

/* Firmware fills the data field byte by byte */
static void test_byte_writes(void)
{
    QTestState *qts = can_start();
    int i;

    wr(qts, CAN1, MB_ID(4), STD(0x100));
    wr(qts, CAN1, MB_CS(4), CS(RX_EMPTY, 0));
    wr(qts, CAN1, MCR, MCR_RUN);
    wr(qts, CAN0, MCR, MCR_RUN);

    wr(qts, CAN0, MB_ID(1), STD(0x100));
    for (i = 0; i < 8; i++) {
        qtest_writeb(qts, CAN0 + MB_D0(1) + i, 0xA0 + i);
    }
    wr(qts, CAN0, MB_CS(1), CS(TX_DATA, 8));
    bus_pass(qts);
    g_assert_cmphex(rd(qts, CAN1, MB_D0(4)), ==, 0xA0A1A2A3);
    g_assert_cmphex(rd(qts, CAN1, MB_D1(4)), ==, 0xA4A5A6A7);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/mpc5744p-flexcan/modes", test_modes);
    qtest_add_func("/mpc5744p-flexcan/transfer", test_transfer);
    qtest_add_func("/mpc5744p-flexcan/flags", test_flags);
    qtest_add_func("/mpc5744p-flexcan/masks", test_masks);
    qtest_add_func("/mpc5744p-flexcan/extended-id", test_extended_id);
    qtest_add_func("/mpc5744p-flexcan/send-after-freeze",
                   test_send_after_freeze);
    qtest_add_func("/mpc5744p-flexcan/self-reception", test_self_reception);
    qtest_add_func("/mpc5744p-flexcan/byte-writes", test_byte_writes);
    qtest_add_func("/mpc5744p-flexcan/pins", test_pins);
    qtest_add_func("/mpc5744p-flexcan/candump-log", test_candump_log);
    return g_test_run();
}
