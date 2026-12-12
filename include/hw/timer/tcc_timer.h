/*
 * Telechips general-purpose timer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_TCC_TIMER_H
#define HW_TIMER_TCC_TIMER_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_TCC_TIMER "tcc-timer"
OBJECT_DECLARE_SIMPLE_TYPE(TccTimerState, TCC_TIMER)

#define TCC_TIMER_CHANNELS  6
#define TCC_TIMER_STRIDE    0x100

typedef struct TccTimerChannel {
    uint32_t cfg;
    uint32_t lvd;
    uint32_t cmp[2];
    uint32_t irq_ctrl;
    uint32_t frozen;        /* raw clock ticks while stopped, or at restart */
    int64_t start_ns;       /* virtual time the count started */
    uint32_t cmp_mask;      /* IRQ_CTRL [17:16]: compare-match enables */
    uint32_t cmp_pending;   /* IRQ_CTRL [9:8]: compare-match latches */
    bool tick_mask;         /* IRQ_CTRL bit 19: main-counter tick enable */
    bool tick_pending;      /* IRQ_CTRL bit 31: main-counter tick latch */
    QEMUTimer *tick;
    struct TccTimerState *owner;
    unsigned index;
} TccTimerChannel;

struct TccTimerState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq[TCC_TIMER_CHANNELS];
    uint32_t clock_hz;      /* property: the timer clock */
    uint32_t channels;      /* property: how many channels this block has */
    TccTimerChannel ch[TCC_TIMER_CHANNELS];
};

#endif
