/*
 * MPC57xx Serial Peripheral Interface (DSPI/SPI)
 *
 * e200 fork only (github.com/dapperfu/qemu, branch e200-vle-mpc5744p).
 * Written with AI assistance; under docs/devel/code-provenance.rst it must
 * never be submitted to upstream QEMU.
 *
 * Reference: MPC5744PRM Rev. 6 chapter 49 (the module) and MPC5744P RM
 * Addendum Rev. 2: 2.4.9 (four instances, no DSI, no global interrupt;
 * SPI_0 and SPI_1 have 8 PCS, SPI_2 and SPI_3 have 4), Figure 2-8 (the
 * protocol clock is PBRIDGEx_CLK), Table 7-16 (five vectors each).
 *
 * The module is a master in SPI configuration (MCR[DCONF] = 0) with the
 * TX and RX FIFOs (5 entries each), four CTARs, the transfer counter,
 * the six flags and their interrupt and DMA requests (Table 49-11).
 *
 * A frame is played out in virtual time on the pins: PCS assertion, the
 * PCS to SCK delay, 2 x FMSZ+1 SCK edges at the baud rate of the CTAR,
 * SOUT changing and SIN sampled on the edges that CPOL, CPHA and MTFE
 * select (49.4.4), the after SCK delay, PCS negation unless the command
 * asks for continuous selection (49.4.4.5), then the delay after
 * transfer before the next frame (49.4.3). The outputs reach a pad only
 * where the firmware's SIUL2 MSCR routes them, through the board model
 * (hw/misc/e200_board.c); SIN is read from the pad its IMCR selects,
 * through that pad's input buffer (the Addendum 2.4.9 note: the DSPI
 * does not turn on its input buffers). So the firmware's pin multiplexing
 * decides whether a frame goes anywhere, and anything on the board's nets
 * (a lab SPI device, a fault the harness injects) is what SIN samples.
 * Without a siul2 link (a chip whose pads are not modelled), every
 * signal counts as routed and SIN is the selected peripheral's answer.
 *
 * The SSI bus "dspiN" carries QEMU's SSI peripherals (a cs property of n
 * for PCSn). They are transaction devices: at PCS assertion, a peripheral
 * whose PCSn net is at its active level (as the board resolves it) is
 * selected and receives the frame as SOUT carries it: stuck or shorted
 * SOUT gives a stuck word, an unrouted SOUT gives 0, and with no SCK on a
 * routed net nothing is transferred. Its answer is driven bit by bit
 * onto the net of the SIN pad, so that faults on SIN, and other drivers
 * there, act on it as on any part.
 *
 * Fidelity, in the terms of the laboratory plan: edge-resolved, routed
 * and fault-coupled for the pins and for lab devices on the nets; routed
 * transaction, coupled to static faults, for SSI peripherals.
 *
 * Simplifications: SCK has a 50% duty cycle (Table 49-2 gives other duty
 * cycles with DBR = 1); the modified transfer format samples SIN half an
 * SCK period after the classic sample point, as if the slave's output
 * delay covered MCR[SMPL_PT], since pads and traces have no delay here;
 * a continuous (CONT) frame starts after the PCS to SCK delay as the first
 * one does; the TFFF and RFDF flags follow the FIFO levels, the DMA
 * acknowledgement that would clear them not being modelled (no eDMA).
 *
 * Not modelled, and reported with LOG_UNIMP: slave mode (MCR[MSTR] = 0),
 * the continuous SCK (MCR[CONT_SCKE]), debug mode (MCR[FRZ]) and the
 * reserved DCONF values.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/mpc57xx_siul2.h"
#include "hw/misc/e200_board.h"
#include "hw/ssi/mpc57xx_dspi.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Registers (MPC5744PRM 49.3) */
#define A_MCR           0x00
#define A_TCR           0x08
#define A_CTAR0         0x0c
#define A_SR            0x2c
#define A_RSER          0x30
#define A_PUSHR         0x34
#define A_POPR          0x38
#define A_TXFR0         0x3c
#define A_RXFR0         0x7c

/* MCR (49.3.1); bit 0 of the manual is the MSB */
#define MCR_MSTR        0x80000000u
#define MCR_CONT_SCKE   0x40000000u
#define MCR_DCONF       0x30000000u
#define MCR_FRZ         0x08000000u
#define MCR_MTFE        0x04000000u
#define MCR_PCSSE       0x02000000u
#define MCR_ROOE        0x01000000u
#define MCR_PCSIS_SHIFT 16
#define MCR_MDIS        0x00004000u
#define MCR_DIS_TXF     0x00002000u
#define MCR_DIS_RXF     0x00001000u
#define MCR_CLR_TXF     0x00000800u
#define MCR_CLR_RXF     0x00000400u
#define MCR_SMPL_PT     0x00000300u
#define MCR_HALT        0x00000001u
#define MCR_RESET       0x00004001u

/* CTAR (49.3.3) */
#define CTAR_DBR        0x80000000u
#define CTAR_CPOL       0x04000000u
#define CTAR_CPHA       0x02000000u
#define CTAR_LSBFE      0x01000000u
#define CTAR_RESET      0x78000000u

/* SR (49.3.5) */
#define SR_TCF          0x80000000u
#define SR_TXRXS        0x40000000u
#define SR_EOQF         0x10000000u
#define SR_TFUF         0x08000000u
#define SR_TFFF         0x02000000u
#define SR_RFOF         0x00080000u
#define SR_RFDF         0x00020000u
#define SR_W1C          (SR_TCF | SR_EOQF | SR_TFUF | SR_RFOF)

/* RSER (49.3.6) */
#define RSER_TCF_RE     0x80000000u
#define RSER_EOQF_RE    0x10000000u
#define RSER_TFUF_RE    0x08000000u
#define RSER_TFFF_RE    0x02000000u
#define RSER_TFFF_DIRS  0x01000000u
#define RSER_RFOF_RE    0x00080000u
#define RSER_RFDF_RE    0x00020000u
#define RSER_RFDF_DIRS  0x00010000u
#define RSER_WMASK      (RSER_TCF_RE | RSER_EOQF_RE | RSER_TFUF_RE | \
                         RSER_TFFF_RE | RSER_TFFF_DIRS | RSER_RFOF_RE | \
                         RSER_RFDF_RE | RSER_RFDF_DIRS)

/* PUSHR command half (49.3.7) */
#define CMD_CONT        0x80000000u
#define CMD_EOQ         0x08000000u
#define CMD_CTCNT       0x04000000u

/* Frame events, in the order they take at the same instant */
enum {
    EV_PCS_ASSERT,
    EV_SAMPLE,
    EV_SCK,
    EV_SOUT,
    EV_MISO,
    EV_PCSS,
    EV_PCS_NEGATE,
    EV_END,
};

/* Prescalers and scalers (49.3.3, Tables 49-3 and 49-4) */
static const uint8_t dspi_prescaler[4] = { 1, 3, 5, 7 };
static const uint8_t dspi_baud_prescaler[4] = { 2, 3, 5, 7 };

static uint32_t dspi_delay_scaler(unsigned field)
{
    return 2u << field;
}

static uint32_t dspi_baud_scaler(unsigned field)
{
    static const uint16_t low[4] = { 2, 4, 6, 8 };

    return field < 4 ? low[field] : 1u << field;
}

static unsigned dspi_fmsz(uint32_t ctar)
{
    return extract32(ctar, 27, 4) + 1;
}

/* The CTAR that PUSHR[CTAS] of @cmd selects; 4 to 7 are reserved */
static unsigned dspi_ctas(MPC57xxDSPIState *s, uint32_t cmd)
{
    unsigned ctas = extract32(cmd, 28, 3);

    if (ctas >= MPC57XX_DSPI_MAX_CTAR) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: PUSHR[CTAS] %u is reserved, "
                      "CTAR%u used\n", s->module, ctas,
                      ctas % MPC57XX_DSPI_MAX_CTAR);
        ctas %= MPC57XX_DSPI_MAX_CTAR;
    }
    return ctas;
}

static bool dspi_master(MPC57xxDSPIState *s)
{
    return s->mcr & MCR_MSTR;
}

static bool dspi_running(MPC57xxDSPIState *s)
{
    return !(s->mcr & (MCR_HALT | MCR_MDIS)) && !(s->sr & SR_EOQF);
}

static unsigned dspi_tx_depth(MPC57xxDSPIState *s)
{
    return (s->mcr & MCR_DIS_TXF) ? 1 : s->fifo_depth;
}

static unsigned dspi_rx_depth(MPC57xxDSPIState *s)
{
    return (s->mcr & MCR_DIS_RXF) ? 1 : s->fifo_depth;
}

static uint32_t dspi_sr(MPC57xxDSPIState *s)
{
    uint32_t sr = s->sr & SR_W1C;

    if (dspi_running(s)) {
        sr |= SR_TXRXS;
    }
    if (s->tx_count < dspi_tx_depth(s)) {
        sr |= SR_TFFF;
    }
    if (s->rx_count) {
        sr |= SR_RFDF;
    }
    return sr | (s->tx_count << 12) | (s->tx_next << 8) |
           (s->rx_count << 4) | s->rx_next;
}

static void dspi_update_irq(MPC57xxDSPIState *s)
{
    uint32_t sr = dspi_sr(s), re = s->rser;
    bool tfff = (sr & SR_TFFF) && (re & RSER_TFFF_RE);
    bool rfdf = (sr & SR_RFDF) && (re & RSER_RFDF_RE);

    qemu_set_irq(s->irq[MPC57XX_DSPI_IRQ_TFUF_RFOF],
                 ((sr & SR_TFUF) && (re & RSER_TFUF_RE)) ||
                 ((sr & SR_RFOF) && (re & RSER_RFOF_RE)));
    qemu_set_irq(s->irq[MPC57XX_DSPI_IRQ_EOQF],
                 (sr & SR_EOQF) && (re & RSER_EOQF_RE));
    qemu_set_irq(s->irq[MPC57XX_DSPI_IRQ_TFFF],
                 tfff && !(re & RSER_TFFF_DIRS));
    qemu_set_irq(s->irq[MPC57XX_DSPI_IRQ_TCF],
                 (sr & SR_TCF) && (re & RSER_TCF_RE));
    qemu_set_irq(s->irq[MPC57XX_DSPI_IRQ_RFDF],
                 rfdf && !(re & RSER_RFDF_DIRS));
    qemu_set_irq(s->dma_tx, tfff && (re & RSER_TFFF_DIRS));
    qemu_set_irq(s->dma_rx, rfdf && (re & RSER_RFDF_DIRS));
}

/* The board the pads are on, once the machine has wired it */
static E200BoardState *dspi_board(MPC57xxDSPIState *s)
{
    Object *board;
    int i;

    if (s->board || !s->siul2 ||
        !object_property_find(OBJECT(s->siul2), "e200-board")) {
        return s->board;
    }
    board = object_property_get_link(OBJECT(s->siul2), "e200-board",
                                     &error_abort);
    s->board = E200_BOARD(board);
    s->out_sck = e200_board_add_periph_output(s->board, s->module, "SCK");
    s->out_sout = e200_board_add_periph_output(s->board, s->module, "SOUT");
    for (i = 0; i < s->num_pcs; i++) {
        g_autofree char *cs = g_strdup_printf("CS%d", i);

        s->out_pcs[i] = e200_board_add_periph_output(s->board, s->module,
                                                     cs);
    }
    s->miso_drive = g_new(int, s->board->desc->num_nets);
    for (i = 0; i < s->board->desc->num_nets; i++) {
        s->miso_drive[i] = -1;
    }
    s->miso_net = -1;
    return s->board;
}

static void dspi_set_output(MPC57xxDSPIState *s, int out, int level)
{
    if (dspi_board(s)) {
        e200_board_set_periph_output(s->board, out, level);
    }
}

/* Whether a pad's MSCR routes the output @signal of this module */
static bool dspi_routed(MPC57xxDSPIState *s, const char *signal)
{
    MPC57xxSIUL2Class *c;
    MPC57xxPadInfo info;
    unsigned pad;

    /* No pad model: the machine wires the signals straight to the bus */
    if (!s->siul2) {
        return true;
    }
    c = MPC57XX_SIUL2_GET_CLASS(s->siul2);
    for (pad = 0; pad < c->num_pads; pad++) {
        mpc57xx_siul2_pad_info(s->siul2, pad, &info);
        if (info.function &&
            (info.drive & MPC57XX_SIUL2_DRIVE_MASK) ==
            MPC57XX_SIUL2_DRIVE_PERIPH &&
            !strcmp(info.function->module, s->module) &&
            !strcmp(info.function->signal, signal)) {
            return true;
        }
    }
    return false;
}

/* The pins at rest: SCK at the CPOL of the last CTAR, PCS inactive */
static void dspi_idle_outputs(MPC57xxDSPIState *s)
{
    uint8_t pcsis = extract32(s->mcr, MCR_PCSIS_SHIFT, 8);
    int i;

    if (s->busy) {
        return;
    }
    s->sck_level = !!(s->ctar[s->last_ctar] & CTAR_CPOL);
    s->pcs_level = (pcsis & ~s->pcs_held) | (~pcsis & s->pcs_held);
    if (!dspi_master(s)) {
        /* SCK and PCS0/SS are inputs of a slave */
        dspi_set_output(s, s->out_sck, E200_BOARD_PERIPH_RELEASE);
        for (i = 0; i < s->num_pcs; i++) {
            dspi_set_output(s, s->out_pcs[i], E200_BOARD_PERIPH_RELEASE);
        }
        return;
    }
    dspi_set_output(s, s->out_sck, s->sck_level);
    dspi_set_output(s, s->out_sout, s->sout_level);
    for (i = 0; i < s->num_pcs; i++) {
        bool level = extract32(s->pcs_level, i, 1);

        dspi_set_output(s, s->out_pcs[i], level);
        qemu_set_irq(s->pcs_out[i], level);
    }
}

/* Bit @k of a frame of @n bits, in the order it goes on the wire */
static bool dspi_bit(uint32_t data, unsigned n, unsigned k, bool lsbfe)
{
    return extract32(data, lsbfe ? k : n - 1 - k, 1);
}

/* What SIN gives the module now */
static bool dspi_sin(MPC57xxDSPIState *s, unsigned k, unsigned n,
                     bool lsbfe)
{
    MPC57xxPadInfo info;
    int pad;

    if (!s->siul2) {
        return s->ssi_active ? dspi_bit(s->ssi_resp, n, k, lsbfe) : 0;
    }
    pad = mpc57xx_siul2_input_pad(s->siul2, s->module, "SIN");
    if (pad < 0) {
        /* IMCR[SSS] = 0 disables the input (MPC5744PRM Table 4-9) */
        trace_mpc57xx_dspi_sin(s->module, -1, "not routed");
        return 0;
    }
    mpc57xx_siul2_pad_info(s->siul2, pad, &info);
    if (!(info.drive & MPC57XX_SIUL2_IBE)) {
        trace_mpc57xx_dspi_sin(s->module, pad, "input buffer off");
        return 0;
    }
    if (!dspi_board(s) && s->ssi_active) {
        return dspi_bit(s->ssi_resp, n, k, lsbfe);
    }
    if (info.level == MPC57XX_SIUL2_LEVEL_UNDEFINED) {
        trace_mpc57xx_dspi_sin(s->module, pad, "undefined, reads 0");
        return 0;
    }
    return info.level;
}

/* The net of the pad that the SIN IMCR selects, or -1 */
static int dspi_sin_net(MPC57xxDSPIState *s)
{
    int pad;

    if (!dspi_board(s)) {
        return -1;
    }
    pad = mpc57xx_siul2_input_pad(s->siul2, s->module, "SIN");
    return pad < 0 ? -1 : e200_board_pad_net(s->board, pad);
}

/* Put an SSI peripheral answer bit on the SIN net, or let it go */
static void dspi_drive_miso(MPC57xxDSPIState *s, int level)
{
    E200BoardDrive d = { .kind = E200_BOARD_DRIVE_NONE };
    int net;

    if (!dspi_board(s)) {
        return;
    }
    net = level >= 0 ? dspi_sin_net(s) : s->miso_net;
    if (s->miso_net >= 0 && s->miso_net != net) {
        e200_board_part_drive(s->board, s->miso_drive[s->miso_net], &d);
    }
    s->miso_net = net;
    if (net < 0) {
        return;
    }
    if (s->miso_drive[net] < 0) {
        g_autofree char *owner = g_strdup_printf("%s SSI bus", s->module);

        s->miso_drive[net] = e200_board_add_part_drive(s->board, net, owner);
    }
    if (level >= 0) {
        d = (E200BoardDrive) { .kind = E200_BOARD_DRIVE_STRONG,
                               .value = level };
    }
    e200_board_part_drive(s->board, s->miso_drive[net], &d);
    if (level < 0) {
        s->miso_net = -1;
    }
}

/*
 * Whether a module output reaches a net that carries it: with a board,
 * a routed pad whose net is not stuck, shorted or cut by a fault.
 */
static bool dspi_output_ok(MPC57xxDSPIState *s, int out, const char *signal)
{
    int net;

    if (!dspi_board(s)) {
        return dspi_routed(s, signal);
    }
    net = e200_board_periph_net(s->board, out);
    return net >= 0 &&
           e200_board_fault(s->board, net) == E200_BOARD_FAULT_NONE;
}

/* Whether the slave on PCSn sees its select asserted */
static bool dspi_pcs_selected(MPC57xxDSPIState *s, int n)
{
    g_autofree char *signal = g_strdup_printf("CS%d", n);
    uint8_t pcsis = extract32(s->mcr, MCR_PCSIS_SHIFT, 8);
    E200BoardValue v;
    int net;

    if (!extract32(s->cmd, 16 + n, 1)) {
        return false;
    }
    if (!dspi_board(s)) {
        return dspi_routed(s, signal);
    }
    net = e200_board_periph_net(s->board, s->out_pcs[n]);
    if (net < 0) {
        return false;
    }
    v = e200_board_value(s->board, net);
    return v == (extract32(pcsis, n, 1) ? E200_BOARD_LOW : E200_BOARD_HIGH);
}

/* The word SOUT puts on its net for a frame of @n bits */
static uint32_t dspi_mosi_word(MPC57xxDSPIState *s, uint32_t data,
                               unsigned n)
{
    uint32_t mask = MAKE_64BIT_MASK(0, n);
    int net;

    if (!dspi_board(s)) {
        return dspi_routed(s, "SOUT") ? data & mask : 0;
    }
    net = e200_board_periph_net(s->board, s->out_sout);
    if (net < 0) {
        return 0;
    }
    switch (e200_board_fault(s->board, net)) {
    case E200_BOARD_FAULT_STUCK_HIGH:
    case E200_BOARD_FAULT_SHORT_SUPPLY:
        return mask;
    case E200_BOARD_FAULT_STUCK_LOW:
    case E200_BOARD_FAULT_SHORT_GND:
        return 0;
    default:
        return data & mask;
    }
}

static void dspi_set_ssi_cs(MPC57xxDSPIState *s, bool on)
{
    BusChild *kid;

    QTAILQ_FOREACH(kid, &BUS(s->ssi)->children, sibling) {
        SSIPeripheral *p = SSI_PERIPHERAL(kid->child);
        SSIPeripheralClass *pc = SSI_PERIPHERAL_GET_CLASS(p);
        bool sel = on && p->cs_index < s->num_pcs &&
                   dspi_pcs_selected(s, p->cs_index);

        if (pc->cs_polarity == SSI_CS_NONE) {
            continue;
        }
        qemu_set_irq(qdev_get_gpio_in_named(DEVICE(p), SSI_GPIO_CS, 0),
                     pc->cs_polarity == SSI_CS_HIGH ? sel : !sel);
        if (sel) {
            s->ssi_active = true;
        }
    }
}

/* PCS asserted: select the SSI peripherals and exchange the frame */
static void dspi_ssi_frame(MPC57xxDSPIState *s, unsigned n)
{
    s->ssi_active = false;
    s->ssi_resp = 0;
    dspi_set_ssi_cs(s, true);
    if (!s->ssi_active) {
        return;
    }
    if (!dspi_output_ok(s, s->out_sck, "SCK")) {
        /* No clock reaches the peripheral: nothing is shifted */
        trace_mpc57xx_dspi_ssi(s->module, 0, 0, "no SCK");
        s->ssi_active = false;
        return;
    }
    s->ssi_resp = ssi_transfer(s->ssi,
                               dspi_mosi_word(s, s->cmd & 0xffff, n)) &
                  MAKE_64BIT_MASK(0, n);
    trace_mpc57xx_dspi_ssi(s->module, s->cmd & 0xffff, s->ssi_resp, "ok");
}

static void dspi_add_event(MPC57xxDSPIState *s, int64_t t, int kind,
                           int arg)
{
    assert(s->num_events < MPC57XX_DSPI_MAX_EVENTS);
    s->events[s->num_events++] = (MPC57xxDSPIEvent) {
        .t = t, .kind = kind, .arg = arg,
    };
}

static int dspi_event_cmp(const void *a, const void *b)
{
    const MPC57xxDSPIEvent *x = a, *y = b;

    if (x->t != y->t) {
        return x->t < y->t ? -1 : 1;
    }
    if (x->kind != y->kind) {
        return x->kind - y->kind;
    }
    return x->arg - y->arg;
}

/* The ns of @ticks of the protocol clock */
static int64_t dspi_ns(MPC57xxDSPIState *s, uint64_t ticks)
{
    return clock_ticks_to_ns(s->clk, ticks);
}

/*
 * The events of the frame of s->cmd, in ns from its start (49.4.3,
 * 49.4.4 and Figures 49-6, 49-7, 49-14, 49-15): PCS is asserted at 0,
 * the first SCK edge comes after tCSC, the 2N edges half an SCK period
 * apart, PCS is negated tASC after the last edge (not for a CONT frame
 * that is not the end of the queue), and the next frame starts no
 * earlier than tDT after the negation.
 */
static void dspi_plan_frame(MPC57xxDSPIState *s, int64_t *next)
{
    uint32_t ctar = s->ctar[dspi_ctas(s, s->cmd)];
    unsigned n = dspi_fmsz(ctar), i;
    bool cpol = ctar & CTAR_CPOL;
    bool cpha = (ctar & CTAR_CPHA) || (s->mcr & MCR_CONT_SCKE);
    bool mtfe = s->mcr & MCR_MTFE;
    bool dbr = ctar & CTAR_DBR;
    uint64_t sck = (uint64_t)dspi_baud_prescaler[extract32(ctar, 16, 2)] *
                   dspi_baud_scaler(extract32(ctar, 0, 4));
    unsigned pcssck = dspi_prescaler[extract32(ctar, 22, 2)];
    unsigned pasc = dspi_prescaler[extract32(ctar, 20, 2)];
    int64_t tcsc = dspi_ns(s, (uint64_t)pcssck *
                           dspi_delay_scaler(extract32(ctar, 12, 4)));
    int64_t tasc = dspi_ns(s, (uint64_t)pasc *
                           dspi_delay_scaler(extract32(ctar, 8, 4)));
    int64_t tdt = dspi_ns(s, (uint64_t)dspi_prescaler[extract32(ctar, 18, 2)]
                          * dspi_delay_scaler(extract32(ctar, 4, 4)));
    int64_t half, tl, tend;
    bool negate = !(s->cmd & CMD_CONT) || (s->cmd & CMD_EOQ);

    /* A half SCK period: the period is PBR x BR / (1 + DBR) clocks */
    half = dspi_ns(s, sck) / (2 * (1 + dbr));
    s->num_events = 0;
    dspi_add_event(s, 0, EV_PCS_ASSERT, 0);
    if (!cpha) {
        dspi_add_event(s, 0, EV_SOUT, 0);
        dspi_add_event(s, 0, EV_MISO, 0);
    }
    for (i = 0; i < 2 * n; i++) {
        int64_t te = tcsc + dspi_ns(s, sck * i) / (2 * (1 + dbr));
        bool leading = !(i & 1);

        dspi_add_event(s, te, EV_SCK, leading ? !cpol : cpol);
        if (leading == !cpha) {
            /* Sample edge: odd-numbered for CPHA = 0, even for 1 */
            dspi_add_event(s, te + (mtfe ? half : 0), EV_SAMPLE, i / 2);
        } else if ((i + 1) / 2 < n || cpha) {
            unsigned bit = cpha ? i / 2 : (i + 1) / 2;

            dspi_add_event(s, te, EV_SOUT, bit);
            dspi_add_event(s, te, EV_MISO, bit);
        }
    }
    tl = tcsc + dspi_ns(s, sck * (2 * n - 1)) / (2 * (1 + dbr));
    tend = tl + MAX(tasc, mtfe && cpha ? half : 0);
    if ((s->mcr & MCR_PCSSE) && s->num_pcs > 5) {
        /* PCSS: tPCSSCK after PCS, negated tPASC before it (49.4.3.5) */
        dspi_add_event(s, dspi_ns(s, pcssck), EV_PCSS, 0);
        dspi_add_event(s, tend - dspi_ns(s, pasc), EV_PCSS, 1);
    }
    if (negate) {
        dspi_add_event(s, tend, EV_PCS_NEGATE, 0);
    }
    dspi_add_event(s, tend, EV_END, negate);
    qsort(s->events, s->num_events, sizeof(s->events[0]), dspi_event_cmp);
    *next = tend + (negate ? tdt : 0);
}

static void dspi_rx_push(MPC57xxDSPIState *s, uint32_t data)
{
    if (s->rx_count < dspi_rx_depth(s)) {
        s->rxfifo[(s->rx_next + s->rx_count) % s->fifo_depth] = data;
        s->rx_count++;
    } else if (!s->rx_shift_full) {
        /* The shift register holds it until there is room */
        s->rx_shift = data;
        s->rx_shift_full = true;
    } else if (s->mcr & MCR_ROOE) {
        /* 49.3.1 ROOE: the new frame is shifted in over the held one */
        s->rx_shift = data;
    }
}

static void dspi_kick(MPC57xxDSPIState *s);

static void dspi_event(MPC57xxDSPIState *s, const MPC57xxDSPIEvent *ev)
{
    uint32_t ctar = s->ctar[s->last_ctar];
    unsigned n = dspi_fmsz(ctar);
    bool lsbfe = ctar & CTAR_LSBFE;
    uint8_t pcsis = extract32(s->mcr, MCR_PCSIS_SHIFT, 8);
    uint8_t sel = extract32(s->cmd, 16, 8) & MAKE_64BIT_MASK(0, s->num_pcs);
    int i;

    switch (ev->kind) {
    case EV_PCS_ASSERT:
        /* Selected PCS go to the level that is not their PCSIS */
        s->pcs_level = (pcsis & ~sel) | (~pcsis & sel);
        for (i = 0; i < s->num_pcs; i++) {
            bool level = extract32(s->pcs_level, i, 1);

            dspi_set_output(s, s->out_pcs[i], level);
            qemu_set_irq(s->pcs_out[i], level);
        }
        dspi_ssi_frame(s, n);
        break;
    case EV_SCK:
        s->sck_level = ev->arg;
        dspi_set_output(s, s->out_sck, s->sck_level);
        break;
    case EV_SOUT:
        s->sout_level = dspi_bit(s->cmd, n, ev->arg, lsbfe);
        dspi_set_output(s, s->out_sout, s->sout_level);
        break;
    case EV_MISO:
        if (s->ssi_active && ev->arg < n) {
            dspi_drive_miso(s, dspi_bit(s->ssi_resp, n, ev->arg, lsbfe));
        }
        break;
    case EV_SAMPLE:
        if (dspi_sin(s, ev->arg, n, lsbfe)) {
            s->rx_data = deposit32(s->rx_data, lsbfe ? ev->arg :
                                   n - 1 - ev->arg, 1, 1);
        }
        break;
    case EV_PCSS:
        /* PCS5 is the active-low strobe while MCR[PCSSE] is set */
        dspi_set_output(s, s->out_pcs[5], ev->arg);
        qemu_set_irq(s->pcs_out[5], ev->arg);
        break;
    case EV_PCS_NEGATE:
        s->pcs_level = pcsis;
        for (i = 0; i < s->num_pcs; i++) {
            bool level = extract32(s->pcs_level, i, 1);

            dspi_set_output(s, s->out_pcs[i], level);
            qemu_set_irq(s->pcs_out[i], level);
        }
        dspi_set_ssi_cs(s, false);
        dspi_drive_miso(s, -1);
        break;
    case EV_END:
        trace_mpc57xx_dspi_frame_done(s->module, s->cmd, s->rx_data);
        dspi_rx_push(s, s->rx_data);
        s->sr |= SR_TCF;
        s->tcr = (s->tcr + 0x10000) & 0xffff0000;
        if (s->cmd & CMD_EOQ) {
            s->sr |= SR_EOQF;
        }
        s->pcs_held = ev->arg ? 0 : sel;
        s->busy = false;
        dspi_update_irq(s);
        dspi_kick(s);
        break;
    }
}

/* Play the events that are due */
static void dspi_timer(void *opaque)
{
    MPC57xxDSPIState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->busy) {
        dspi_kick(s);
        return;
    }
    while (s->busy && s->cur_event < s->num_events &&
           s->frame_start + s->events[s->cur_event].t <= now) {
        dspi_event(s, &s->events[s->cur_event++]);
    }
    if (s->busy && s->cur_event < s->num_events) {
        timer_mod(s->timer, s->frame_start + s->events[s->cur_event].t);
    }
}

/* Start the next frame if the module may (49.4.1) */
static void dspi_kick(MPC57xxDSPIState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), next;

    if (s->busy || !dspi_running(s) || !s->tx_count) {
        if (!s->busy) {
            dspi_idle_outputs(s);
        }
        return;
    }
    if (!dspi_master(s)) {
        qemu_log_mask(LOG_UNIMP, "%s: slave mode is not modelled\n",
                      s->module);
        return;
    }
    if (!clock_get_hz(s->clk)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: no protocol clock\n", s->module);
        return;
    }
    if (now < s->next_frame) {
        timer_mod(s->timer, s->next_frame);
        return;
    }
    if (s->mcr & MCR_CONT_SCKE) {
        qemu_log_mask(LOG_UNIMP, "%s: continuous SCK is not modelled; "
                      "frames run as with CPHA = 1\n", s->module);
    }
    if (s->mcr & MCR_DCONF) {
        qemu_log_mask(LOG_UNIMP, "%s: MCR[DCONF] %u is reserved\n",
                      s->module, extract32(s->mcr, 28, 2));
    }
    s->cmd = s->txfifo[s->tx_next];
    s->tx_next = (s->tx_next + 1) % s->fifo_depth;
    s->tx_count--;
    if (s->cmd & CMD_CTCNT) {
        s->tcr = 0;
    }
    if (s->rx_count >= dspi_rx_depth(s) && s->rx_shift_full) {
        /* RX FIFO and shift register full as a transfer starts */
        s->sr |= SR_RFOF;
    }
    s->rx_data = 0;
    s->last_ctar = dspi_ctas(s, s->cmd);
    s->busy = true;
    s->cur_event = 0;
    s->frame_start = now;
    dspi_plan_frame(s, &next);
    s->next_frame = now + next;
    trace_mpc57xx_dspi_frame(s->module, s->cmd);
    dspi_update_irq(s);
    dspi_timer(s);
}

static void dspi_push(MPC57xxDSPIState *s, uint32_t val)
{
    if (s->mcr & MCR_MDIS) {
        return;
    }
    if (!dspi_master(s)) {
        val &= 0xffff;
    }
    if (s->tx_count >= dspi_tx_depth(s)) {
        /* 49.4.2.4.1: ignored, no error */
        return;
    }
    s->txfifo[(s->tx_next + s->tx_count) % s->fifo_depth] = val;
    s->tx_count++;
    dspi_update_irq(s);
    dspi_kick(s);
}

static uint32_t dspi_pop(MPC57xxDSPIState *s)
{
    uint32_t val = s->rxfifo[s->rx_next];

    if (s->mcr & MCR_MDIS) {
        return val;
    }
    if (!s->rx_count) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: POPR read with the RX FIFO "
                      "empty\n", s->module);
        return val;
    }
    s->rx_next = (s->rx_next + 1) % s->fifo_depth;
    s->rx_count--;
    if (s->rx_shift_full) {
        s->rx_shift_full = false;
        dspi_rx_push(s, s->rx_shift);
    }
    dspi_update_irq(s);
    return val;
}

/* Whether @reg is a register of this module, and if it may be written */
static bool dspi_valid(MPC57xxDSPIState *s, hwaddr reg, bool write)
{
    switch (reg) {
    case A_MCR:
    case A_TCR:
    case A_SR:
    case A_RSER:
    case A_PUSHR:
        return true;
    case A_POPR:
        return !write;
    }
    if (reg >= A_CTAR0 && reg < A_CTAR0 + 4 * MPC57XX_DSPI_MAX_CTAR) {
        return true;
    }
    if (reg >= A_TXFR0 && reg < A_TXFR0 + 4 * s->fifo_depth) {
        return true;
    }
    if (reg >= A_RXFR0 && reg < A_RXFR0 + 4 * s->fifo_depth) {
        return !write;
    }
    return false;
}

static uint32_t dspi_read_reg(MPC57xxDSPIState *s, hwaddr reg)
{
    switch (reg) {
    case A_MCR:
        return s->mcr;
    case A_TCR:
        return s->tcr;
    case A_SR:
        return dspi_sr(s);
    case A_RSER:
        return s->rser;
    case A_PUSHR:
        return s->pushr;
    case A_POPR:
        return dspi_pop(s);
    }
    if (reg >= A_CTAR0 && reg < A_TXFR0) {
        return s->ctar[(reg - A_CTAR0) / 4];
    }
    if (reg >= A_TXFR0 && reg < A_RXFR0) {
        return s->txfifo[(reg - A_TXFR0) / 4];
    }
    return s->rxfifo[(reg - A_RXFR0) / 4];
}

static void dspi_write_mcr(MPC57xxDSPIState *s, uint32_t val)
{
    uint32_t wmask = MCR_MSTR | MCR_CONT_SCKE | MCR_DCONF | MCR_FRZ |
                     MCR_MTFE | MCR_PCSSE | MCR_ROOE | MCR_MDIS |
                     MCR_DIS_TXF | MCR_DIS_RXF | MCR_SMPL_PT | MCR_HALT |
                     (MAKE_64BIT_MASK(0, s->num_pcs) << MCR_PCSIS_SHIFT);

    if (dspi_running(s) && s->busy &&
        ((val ^ s->mcr) & wmask & ~(MCR_HALT | MCR_MDIS))) {
        /* 49.3.1: only HALT and MDIS change while Running */
        qemu_log_mask(LOG_GUEST_ERROR, "%s: MCR written while running\n",
                      s->module);
        wmask = MCR_HALT | MCR_MDIS;
    }
    if (val & MCR_MDIS) {
        /* DIS_TXF and DIS_RXF are written only with MDIS clear */
        wmask &= ~(MCR_DIS_TXF | MCR_DIS_RXF);
    }
    if ((val & MCR_FRZ) && !(s->mcr & MCR_FRZ)) {
        qemu_log_mask(LOG_UNIMP, "%s: MCR[FRZ]: there is no debug mode "
                      "to freeze in\n", s->module);
    }
    s->mcr = (s->mcr & ~wmask) | (val & wmask);
    if (!(s->mcr & MCR_MDIS)) {
        if (val & MCR_CLR_TXF) {
            s->tx_count = 0;
        }
        if (val & MCR_CLR_RXF) {
            s->rx_count = 0;
            s->rx_shift_full = false;
        }
    }
}

static void dspi_write_reg(MPC57xxDSPIState *s, hwaddr reg, uint32_t val,
                           uint32_t mask)
{
    switch (reg) {
    case A_MCR:
        dspi_write_mcr(s, (s->mcr & ~mask) | (val & mask));
        break;
    case A_TCR:
        if (!(s->mcr & MCR_MDIS)) {
            s->tcr = ((s->tcr & ~mask) | (val & mask)) & 0xffff0000;
        }
        break;
    case A_SR:
        if (!(s->mcr & MCR_MDIS)) {
            s->sr &= ~(val & mask & SR_W1C);
        }
        break;
    case A_RSER:
        s->rser = ((s->rser & ~mask) | (val & mask)) & RSER_WMASK;
        break;
    case A_PUSHR:
        s->pushr = (s->pushr & ~mask) | (val & mask);
        /* An 8 or 16 bit write of TXDATA pushes all 32 bits (49.3.7) */
        if (mask & 0xffff) {
            dspi_push(s, s->pushr);
        }
        break;
    default:
        if (reg >= A_CTAR0 && reg < A_TXFR0) {
            uint32_t *ctar = &s->ctar[(reg - A_CTAR0) / 4];

            *ctar = (*ctar & ~mask) | (val & mask);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: TXFR%d is read-only\n",
                          s->module, (int)(reg - A_TXFR0) / 4);
        }
        break;
    }
    dspi_update_irq(s);
    dspi_kick(s);
}

/* The registers are 32-bit and big-endian; PUSHR and POPR take any size */
static MemTxResult dspi_read(void *opaque, hwaddr addr, uint64_t *data,
                             unsigned size, MemTxAttrs attrs)
{
    MPC57xxDSPIState *s = opaque;
    hwaddr reg = addr & ~3;
    unsigned shift = (4 - (addr & 3) - size) * 8;

    if (!dspi_valid(s, reg, false)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: read of reserved offset 0x%"
                      HWADDR_PRIx "\n", s->module, addr);
        return MEMTX_DECODE_ERROR;
    }
    *data = extract32(dspi_read_reg(s, reg), shift, size * 8);
    trace_mpc57xx_dspi_read(s->module, addr, *data, size);
    return MEMTX_OK;
}

static MemTxResult dspi_write(void *opaque, hwaddr addr, uint64_t data,
                              unsigned size, MemTxAttrs attrs)
{
    MPC57xxDSPIState *s = opaque;
    hwaddr reg = addr & ~3;
    unsigned shift = (4 - (addr & 3) - size) * 8;
    uint32_t mask = MAKE_64BIT_MASK(shift, size * 8);

    trace_mpc57xx_dspi_write(s->module, addr, data, size);
    if (!dspi_valid(s, reg, true)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write of 0x%" HWADDR_PRIx
                      " (reserved, POPR or RXFR)\n", s->module, addr);
        return MEMTX_DECODE_ERROR;
    }
    dspi_write_reg(s, reg, (uint32_t)data << shift, mask);
    return MEMTX_OK;
}

static const MemoryRegionOps dspi_ops = {
    .read_with_attrs = dspi_read,
    .write_with_attrs = dspi_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void dspi_reset_hold(Object *obj, ResetType type)
{
    MPC57xxDSPIState *s = MPC57XX_DSPI(obj);
    int i;

    timer_del(s->timer);
    s->mcr = MCR_RESET;
    s->tcr = 0;
    for (i = 0; i < MPC57XX_DSPI_MAX_CTAR; i++) {
        s->ctar[i] = CTAR_RESET;
    }
    s->sr = 0;
    s->rser = 0;
    s->pushr = 0;
    memset(s->txfifo, 0, sizeof(s->txfifo));
    memset(s->rxfifo, 0, sizeof(s->rxfifo));
    s->tx_count = s->tx_next = 0;
    s->rx_count = s->rx_next = 0;
    s->rx_shift = 0;
    s->rx_shift_full = false;
    s->busy = false;
    s->cmd = 0;
    s->rx_data = 0;
    s->ssi_active = false;
    s->next_frame = 0;
    s->num_events = s->cur_event = 0;
    s->pcs_held = 0;
    s->sout_level = 0;
    s->last_ctar = 0;
}

static void dspi_reset_exit(Object *obj, ResetType type)
{
    MPC57xxDSPIState *s = MPC57XX_DSPI(obj);

    dspi_drive_miso(s, -1);
    dspi_set_ssi_cs(s, false);
    dspi_idle_outputs(s);
    dspi_update_irq(s);
}

static void dspi_realize(DeviceState *dev, Error **errp)
{
    MPC57xxDSPIState *s = MPC57XX_DSPI(dev);
    g_autofree char *bus = g_strdup_printf("dspi%u", s->instance);

    if (!s->num_pcs || s->num_pcs > MPC57XX_DSPI_MAX_PCS) {
        error_setg(errp, "mpc57xx-dspi: num-pcs must be 1 to %d",
                   MPC57XX_DSPI_MAX_PCS);
        return;
    }
    if (!s->fifo_depth || s->fifo_depth > MPC57XX_DSPI_MAX_FIFO) {
        error_setg(errp, "mpc57xx-dspi: fifo-depth must be 1 to %d",
                   MPC57XX_DSPI_MAX_FIFO);
        return;
    }
    snprintf(s->module, sizeof(s->module), "DSPI%u", s->instance);
    s->ssi = ssi_create_bus(dev, bus);
    qdev_init_gpio_out_named(dev, s->pcs_out, MPC57XX_DSPI_PCS, s->num_pcs);
}

static void dspi_init(Object *obj)
{
    MPC57xxDSPIState *s = MPC57XX_DSPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &dspi_ops, s, TYPE_MPC57XX_DSPI,
                          MPC57XX_DSPI_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    for (i = 0; i < MPC57XX_DSPI_NUM_IRQS; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx, MPC57XX_DSPI_DMA_TX, 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx, MPC57XX_DSPI_DMA_RX, 1);
    s->clk = qdev_init_clock_in(DEVICE(obj), "clk", NULL, NULL, 0);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dspi_timer, s);
    s->miso_net = -1;
}

static const VMStateDescription dspi_event_vmstate = {
    .name = "mpc57xx-dspi/event",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(t, MPC57xxDSPIEvent),
        VMSTATE_UINT8(kind, MPC57xxDSPIEvent),
        VMSTATE_UINT8(arg, MPC57xxDSPIEvent),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription dspi_vmstate = {
    .name = TYPE_MPC57XX_DSPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mcr, MPC57xxDSPIState),
        VMSTATE_UINT32(tcr, MPC57xxDSPIState),
        VMSTATE_UINT32_ARRAY(ctar, MPC57xxDSPIState, MPC57XX_DSPI_MAX_CTAR),
        VMSTATE_UINT32(sr, MPC57xxDSPIState),
        VMSTATE_UINT32(rser, MPC57xxDSPIState),
        VMSTATE_UINT32(pushr, MPC57xxDSPIState),
        VMSTATE_UINT32_ARRAY(txfifo, MPC57xxDSPIState, MPC57XX_DSPI_MAX_FIFO),
        VMSTATE_UINT8(tx_count, MPC57xxDSPIState),
        VMSTATE_UINT8(tx_next, MPC57xxDSPIState),
        VMSTATE_UINT32_ARRAY(rxfifo, MPC57xxDSPIState, MPC57XX_DSPI_MAX_FIFO),
        VMSTATE_UINT8(rx_count, MPC57xxDSPIState),
        VMSTATE_UINT8(rx_next, MPC57xxDSPIState),
        VMSTATE_UINT32(rx_shift, MPC57xxDSPIState),
        VMSTATE_BOOL(rx_shift_full, MPC57xxDSPIState),
        VMSTATE_BOOL(busy, MPC57xxDSPIState),
        VMSTATE_UINT32(cmd, MPC57xxDSPIState),
        VMSTATE_UINT32(rx_data, MPC57xxDSPIState),
        VMSTATE_UINT32(ssi_resp, MPC57xxDSPIState),
        VMSTATE_BOOL(ssi_active, MPC57xxDSPIState),
        VMSTATE_INT64(frame_start, MPC57xxDSPIState),
        VMSTATE_INT64(next_frame, MPC57xxDSPIState),
        VMSTATE_UINT32(num_events, MPC57xxDSPIState),
        VMSTATE_UINT32(cur_event, MPC57xxDSPIState),
        VMSTATE_STRUCT_ARRAY(events, MPC57xxDSPIState,
                             MPC57XX_DSPI_MAX_EVENTS, 1, dspi_event_vmstate,
                             MPC57xxDSPIEvent),
        VMSTATE_UINT8(pcs_level, MPC57xxDSPIState),
        VMSTATE_UINT8(pcs_held, MPC57xxDSPIState),
        VMSTATE_UINT8(sck_level, MPC57xxDSPIState),
        VMSTATE_UINT8(sout_level, MPC57xxDSPIState),
        VMSTATE_UINT8(last_ctar, MPC57xxDSPIState),
        VMSTATE_TIMER_PTR(timer, MPC57xxDSPIState),
        VMSTATE_CLOCK(clk, MPC57xxDSPIState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property dspi_properties[] = {
    DEFINE_PROP_UINT8("instance", MPC57xxDSPIState, instance, 0),
    DEFINE_PROP_UINT8("num-pcs", MPC57xxDSPIState, num_pcs, 8),
    DEFINE_PROP_UINT8("fifo-depth", MPC57xxDSPIState, fifo_depth, 5),
    DEFINE_PROP_LINK("siul2", MPC57xxDSPIState, siul2, TYPE_MPC57XX_SIUL2,
                     MPC57xxSIUL2State *),
};

static void dspi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "MPC57xx DSPI (e200 fork)";
    dc->realize = dspi_realize;
    dc->vmsd = &dspi_vmstate;
    /* The SoC wires its clock, interrupts and SIUL2 */
    dc->user_creatable = false;
    rc->phases.hold = dspi_reset_hold;
    rc->phases.exit = dspi_reset_exit;
    device_class_set_props(dc, dspi_properties);
}

static const TypeInfo dspi_info = {
    .name          = TYPE_MPC57XX_DSPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MPC57xxDSPIState),
    .instance_init = dspi_init,
    .class_init    = dspi_class_init,
};

static void dspi_register_types(void)
{
    type_register_static(&dspi_info);
}

type_init(dspi_register_types)
