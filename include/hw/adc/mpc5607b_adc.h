/*
 * MPC5607B Analog-to-Digital Converter (ADC_0, ADC_1)
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 * Reference: MPC5607BRM Rev. 7.1 chapter 28.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ADC_MPC5607B_ADC_H
#define HW_ADC_MPC5607B_ADC_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_MPC5607B_ADC "mpc5607b-adc"
OBJECT_DECLARE_SIMPLE_TYPE(MPC5607BADCState, MPC5607B_ADC)

#define MPC5607B_ADC_MMIO_SIZE      0x4000
#define MPC5607B_ADC_NUM_REGS       (0x300 / 4)
/* Precision 0-15, standard 32-63, external 64-95 */
#define MPC5607B_ADC_NUM_GROUPS     3
#define MPC5607B_ADC_NUM_CHANNELS   96

struct MPC5607BADCState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;                   /* ADC_EOC */
    QEMUTimer timer;
    char *id;                       /* for traces */

    /* Properties */
    uint32_t freq_hz;               /* peripheral set 3 clock */
    uint8_t resolution;             /* 10 (ADC_0) or 12 (ADC_1) */
    uint8_t num_standard;           /* channels 32 up */
    uint8_t num_external;           /* channels 64 up */
    uint8_t num_thresholds;         /* THRHLRn */

    /* The channels this instance has, per group */
    uint32_t group_mask[MPC5607B_ADC_NUM_GROUPS];

    uint32_t regs[MPC5607B_ADC_NUM_REGS];
    /* VALID, OVERW, RESULT and the right-aligned result of each channel */
    uint32_t cdr[MPC5607B_ADC_NUM_CHANNELS];
    /* The analog inputs as raw results: QOM properties "input[n]" */
    uint16_t input[MPC5607B_ADC_NUM_CHANNELS];

    /* The normal and the injected chain: running, channels, position */
    bool n_active;
    bool j_active;
    uint32_t n_mask[MPC5607B_ADC_NUM_GROUPS];
    uint32_t j_mask[MPC5607B_ADC_NUM_GROUPS];
    uint8_t n_ch;
    uint8_t j_ch;
    /* When the conversion under way ends, in virtual time */
    int64_t conv_end;
};

#endif
