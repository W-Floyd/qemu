/*
 * MPC5607B Interrupt Controller (INTC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_MPC5607B_INTC_H
#define HW_INTC_MPC5607B_INTC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_MPC5607B_INTC "mpc5607b-intc"
OBJECT_DECLARE_SIMPLE_TYPE(MPC5607BINTCState, MPC5607B_INTC)

#define MPC5607B_INTC_MMIO_SIZE     0x4000
/* Sources 0-7 are the software interrupts, the rest are GPIO inputs */
#define MPC5607B_INTC_NUM_VECTORS   256
#define MPC5607B_INTC_NUM_SW        8
#define MPC5607B_INTC_LIFO_DEPTH    16

struct MPC5607BINTCState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;

    uint32_t mcr;
    uint32_t cpr;
    uint32_t iackr;
    uint8_t psr[MPC5607B_INTC_NUM_VECTORS];
    uint8_t level[MPC5607B_INTC_NUM_VECTORS];
    uint8_t lifo[MPC5607B_INTC_LIFO_DEPTH];
    uint32_t lifo_depth;
};

#endif
