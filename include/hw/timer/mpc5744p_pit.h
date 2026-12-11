/*
 * MPC5744P Periodic Interrupt Timer (PIT)
 *
 * e200 fork only; not for upstream (docs/devel/code-provenance.rst).
 * Plan: plans/qemu-mpc5744p.md, Q7. Reference: MPC5744PRM Rev. 6
 * chapter 41.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_MPC5744P_PIT_H
#define HW_TIMER_MPC5744P_PIT_H

#include "hw/core/sysbus.h"
#include "hw/core/ptimer.h"
#include "qom/object.h"

#define TYPE_MPC5744P_PIT "mpc5744p-pit"
OBJECT_DECLARE_SIMPLE_TYPE(MPC5744PPITState, MPC5744P_PIT)

#define MPC5744P_PIT_MMIO_SIZE      0x4000
#define MPC5744P_PIT_NUM_CHANNELS   8   /* the most of any user */

typedef struct MPC5744PPITChannel {
    struct MPC5744PPITState *pit;
    ptimer_state *timer;
    qemu_irq irq;
    uint32_t ldval;
    uint32_t tctrl;
    uint32_t tflg;
} MPC5744PPITChannel;

struct MPC5744PPITState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint32_t freq_hz;       /* property: the module clock */
    uint32_t num_channels;  /* property: channels this chip has */
    uint32_t mcr;
    MPC5744PPITChannel ch[MPC5744P_PIT_NUM_CHANNELS];
};

#endif
