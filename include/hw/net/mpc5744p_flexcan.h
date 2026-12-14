/*
 * MPC5744P FlexCAN
 *
 * e200 fork only; not for upstream (docs/devel/code-provenance.rst).
 * Plan: plans/qemu-mpc5744p.md, Q8. Reference: MPC5744PRM Rev. 6
 * chapter 37.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_MPC5744P_FLEXCAN_H
#define HW_NET_MPC5744P_FLEXCAN_H

#include "hw/core/sysbus.h"
#include "net/can_emu.h"
#include "qom/object.h"

#define TYPE_MPC5744P_FLEXCAN "mpc5744p-flexcan"
OBJECT_DECLARE_SIMPLE_TYPE(MPC5744PFlexCANState, MPC5744P_FLEXCAN)

#define MPC5744P_FLEXCAN_MMIO_SIZE  0x4000
#define MPC5744P_FLEXCAN_NUM_MB     64
#define MPC5744P_FLEXCAN_NUM_REGS   (0x980 / 4)
/* Frames from the bus backend waiting for their turn on the bus */
#define MPC5744P_FLEXCAN_RX_QUEUE   64

/*
 * Interrupt outputs, in the order of the INTC vectors of one module
 * (MPC5744PRM Table 7-22): error, bus off and warnings, then the message
 * buffer groups 0-3, 4-7, 8-11, 12-15, 16-31, 32-39, 40-47, 48-55, 56-63.
 */
#define MPC5744P_FLEXCAN_NUM_IRQS   11

/*
 * Pin lines, for the SIUL2 (see mpc57xx_siul2.h): "tx" gives the level of
 * CAN Tx; "tx-routed" and "rx-routed" say whether CAN Tx reaches a pad and
 * CAN Rx comes from one. Unconnected, both count as routed.
 */
#define MPC5744P_FLEXCAN_TX         "tx"
#define MPC5744P_FLEXCAN_TX_ROUTED  "tx-routed"
#define MPC5744P_FLEXCAN_RX_ROUTED  "rx-routed"

struct MPC5744PFlexCANState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq[MPC5744P_FLEXCAN_NUM_IRQS];
    CanBusState *canbus;
    CanBusClientState bus_client;
    qemu_irq tx;
    bool tx_routed;
    bool rx_routed;

    /* Registers as 32-bit words, indexed by offset / 4 */
    uint32_t regs[MPC5744P_FLEXCAN_NUM_REGS];

    /*
     * Reception paced at the bus's rate: frames the backend hands over at
     * once go on the bus one after another, each received when it ends.
     */
    QEMUTimer *bus_timer;
    qemu_can_frame rx_queue[MPC5744P_FLEXCAN_RX_QUEUE];
    uint32_t rx_head;
    uint32_t rx_len;
    int64_t bus_free;   /* QEMU_CLOCK_VIRTUAL ns: when the last queued frame ends */

    /*
     * Buffer locking (MPC5607BRM 25.5.7.3): the buffer whose C/S word was
     * read last (-1: none), the buffers read and unlocked since a frame
     * last went in, and the frame (with the buffer that sent it, or -1)
     * waiting in the serial message buffer for the locked one.
     */
    int32_t locked;
    uint64_t serviced;
    bool smb_full;
    int32_t smb_skip;
    qemu_can_frame smb;
};

#endif
