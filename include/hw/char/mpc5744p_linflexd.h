/*
 * MPC5744P LINFlexD (LIN controller with UART mode)
 *
 * e200 fork only; not for upstream (docs/devel/code-provenance.rst).
 * Plan: plans/qemu-mpc5744p.md, Q2. Reference: MPC5744PRM Rev. 6
 * chapter 52, chip configuration 7.10.6.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_MPC5744P_LINFLEXD_H
#define HW_CHAR_MPC5744P_LINFLEXD_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "qom/object.h"

#define TYPE_MPC5744P_LINFLEXD "mpc5744p-linflexd"
OBJECT_DECLARE_SIMPLE_TYPE(MPC5744PLinFlexDState, MPC5744P_LINFLEXD)

/* Size of a LINFlexD slot in the memory map (MPC5744PRM Table 5-1) */
#define MPC5744P_LINFLEXD_MMIO_SIZE  0x4000

/* Interrupt outputs, in sysbus IRQ order (MPC5744PRM Table 52-19) */
enum {
    MPC5744P_LINFLEXD_IRQ_RX,
    MPC5744P_LINFLEXD_IRQ_TX,
    MPC5744P_LINFLEXD_IRQ_ERR,
    MPC5744P_LINFLEXD_NUM_IRQS,
};

#define MPC5744P_LINFLEXD_NUM_FILTERS 16

/*
 * Pin lines, for the SIUL2 (see mpc57xx_siul2.h): "txd" gives the level
 * of TXD; "txd-routed" and "rxd-routed" say whether TXD reaches a pad and
 * RXD comes from one. Unconnected, both count as routed.
 */
#define MPC5744P_LINFLEXD_TXD           "txd"
#define MPC5744P_LINFLEXD_TXD_ROUTED    "txd-routed"
#define MPC5744P_LINFLEXD_RXD_ROUTED    "rxd-routed"

struct MPC5744PLinFlexDState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    CharFrontend chr;
    qemu_irq irq[MPC5744P_LINFLEXD_NUM_IRQS];
    qemu_irq txd;
    bool tx_routed;
    bool rx_routed;
    const char *name;   /* QOM child name, for traces and logs */
    bool has_fifo_mode;         /* property: UARTCR TFBM/RFBM exist */
    QEMUTimer *rx_timer;        /* paces LIN reception */
    QEMUTimer *tx_timer;        /* the end of a LIN transmission */
    QEMUTimer *timeout_timer;   /* LIN header and response timeout */

    /* Properties */
    uint32_t clock_hz;
    bool echo;

    uint32_t lincr1;
    uint32_t linier;
    uint32_t linsr;     /* flags only; LINS and RDI are computed */
    uint32_t linesr;
    uint32_t uartcr;
    uint32_t uartsr;    /* flags only; RDI is computed */
    uint32_t lintcsr;
    uint32_t linocr;
    uint32_t lintocr;
    uint32_t linfbrr;
    uint32_t linibrr;
    uint32_t lincfr;
    uint32_t lincr2;
    uint32_t bidr;
    uint8_t bdr[8];     /* DATA0..DATA7 */
    uint32_t ifer;
    uint32_t ifmi;
    uint32_t ifmr;
    uint32_t ifcr[MPC5744P_LINFLEXD_NUM_FILTERS];
    uint32_t gcr;
    uint32_t uartpto;
    uint32_t dmatxe;
    uint32_t dmarxe;

    /* UART buffer-mode receiver: bytes of the frame being received */
    uint8_t rx_frame[4];
    uint32_t rx_count;

    /* LIN: the receiver state (a LINSR[LINS] value) and the data so far */
    uint32_t lin_state;
    uint8_t lin_data[8];
    bool lin_tx;        /* sending the response; lin_state is LINS_DATA */
    int64_t rx_next;    /* when the next byte may be taken */
};

#endif
