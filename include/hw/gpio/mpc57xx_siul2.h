/*
 * MPC57xx System Integration Unit Lite2 (SIUL2): MPC5744P and MPC5748G
 *
 * e200 fork only; not for upstream (docs/devel/code-provenance.rst).
 * Reference: MPC5744PRM Rev. 6 chapter 16 and Table 4-7; MPC5748GRM
 * Rev. 7.1 chapter 15 and its attached IO Signal Table.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_MPC57XX_SIUL2_H
#define HW_GPIO_MPC57XX_SIUL2_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_MPC57XX_SIUL2  "mpc57xx-siul2"
#define TYPE_MPC5744P_SIUL2 "mpc5744p-siul2"
#define TYPE_MPC5748G_SIUL2 "mpc5748g-siul2"
OBJECT_DECLARE_TYPE(MPC57xxSIUL2State, MPC57xxSIUL2Class, MPC57XX_SIUL2)

#define MPC57XX_SIUL2_MMIO_SIZE     0x4000

/* The largest of the two chips: MSCR0-263, IMCR0-511 (MPC5748GRM 4.1.1) */
#define MPC57XX_SIUL2_MAX_PADS      264
#define MPC57XX_SIUL2_MAX_PORTS     17
#define MPC57XX_SIUL2_MAX_IMCR      512
#define MPC57XX_SIUL2_NUM_EIRQ      32
/* One request to the INTC for each group of eight REQ pins */
#define MPC57XX_SIUL2_NUM_IRQS      4

/* MPC5744P: pads A[0] to J[10], MSCR0 to MSCR154; IMCR32 to IMCR233 */
#define MPC5744P_SIUL2_NUM_PADS     155
/* MPC5748G: pads A[0] to Q[7], MSCR0 to MSCR263 */
#define MPC5748G_SIUL2_NUM_PADS     264

/* The pad number of port pin P[n], for example PAD('C', 11) for PC11 */
#define MPC57XX_SIUL2_PAD(port, n)  (((port) - 'A') * 16 + (n))

/*
 * GPIO lines, one for each pad:
 *   "pad-in"     level the board puts on the pad: 0, 1,
 *                MPC57XX_SIUL2_LEVEL_UNDEFINED when the board cannot
 *                tell (contention, or nothing drives or pulls the net),
 *                or a negative level when the board does not resolve
 *                the pad, so that the SIUL2 does it from its own driver
 *                and pull alone
 *   "pad-out"    level of the pad, 0 or 1 (undefined reads as 0)
 *   "pad-drive"  what the pad contributes to its net: the
 *                MPC57XX_SIUL2_DRIVE_* bits below
 */
#define MPC57XX_SIUL2_PAD_IN        "pad-in"
#define MPC57XX_SIUL2_PAD_OUT       "pad-out"
#define MPC57XX_SIUL2_PAD_DRIVE     "pad-drive"

#define MPC57XX_SIUL2_LEVEL_UNDEFINED   2

#define MPC57XX_SIUL2_DRIVE_MASK    0x07
#define MPC57XX_SIUL2_DRIVE_NONE    0x00    /* output buffer off */
#define MPC57XX_SIUL2_DRIVE_LOW     0x01    /* GPIO drives 0 */
#define MPC57XX_SIUL2_DRIVE_HIGH    0x02    /* GPIO drives 1 */
#define MPC57XX_SIUL2_DRIVE_PERIPH  0x03    /* a module output owns the pad */
#define MPC57XX_SIUL2_PULL_DOWN     0x08
#define MPC57XX_SIUL2_PULL_UP       0x10
#define MPC57XX_SIUL2_IBE           0x20    /* input buffer on */
#define MPC57XX_SIUL2_NULL_STATE    0x40    /* reserved SSS: buffers off */
/*
 * Set with DRIVE_LOW, DRIVE_HIGH or DRIVE_NONE when a module output owns
 * the pad and gives its level (see "module-out" below). A module that does
 * not give its level leaves the pad at DRIVE_PERIPH, with this bit clear.
 */
#define MPC57XX_SIUL2_DRIVE_MODULE  0x80

/*
 * Module ports, the internal side of MPC5744PRM Figures 16-2 and 16-3.
 *
 * Each module output of the pin table (for example "TXD" of "LIN0") has:
 *   "module-out"         an input line through which the module gives its
 *                        level: 0, 1 or MPC57XX_SIUL2_MODULE_HIZ when its
 *                        output driver is off. A pad whose MSCR[SSS]
 *                        selects the signal and whose OBE is set drives
 *                        that level (after MSCR[INV]) onto its net. Until
 *                        the module first gives a level the pad stays at
 *                        DRIVE_PERIPH, as for a module without a model.
 *   "module-out-routed"  an output line, 1 while at least one pad selects
 *                        the signal with its output buffer on, so that a
 *                        module whose traffic has a native backend (UART,
 *                        CAN) can tell whether it reaches a pin at all.
 * Each IMCR (module input) has:
 *   "module-in"          an output line, the level the module sees: the
 *                        input buffer of the pad that IMCR[SSS] selects,
 *                        after IMCR[INV]; 0 while it selects none.
 *   "module-in-routed"   an output line, 1 while IMCR[SSS] selects a pad
 *                        whose input buffer is on (MSCR[IBE]). IMCR[SSS]
 *                        0000 is "Disable" (MPC5744PRM Table 4-9).
 * The line numbers come from mpc57xx_siul2_module_out() and
 * mpc57xx_siul2_module_in(). Every output line is sent again when the
 * SIUL2 resets, so a module need not reset what it was last told.
 */
#define MPC57XX_SIUL2_MODULE_OUT        "module-out"
#define MPC57XX_SIUL2_MODULE_OUT_ROUTED "module-out-routed"
#define MPC57XX_SIUL2_MODULE_IN         "module-in"
#define MPC57XX_SIUL2_MODULE_IN_ROUTED  "module-in-routed"

#define MPC57XX_SIUL2_MODULE_HIZ    2       /* module output driver off */

#define MPC57XX_SIUL2_MAX_MODULE_OUT    512

/* One pad of the chip, from the manual's pin table */
typedef struct MPC57xxPad {
    uint16_t mscr;
    const char *name;
    uint16_t lqfp;          /* pin in the LQFP package, 0 if not bonded */
    const char *ball;       /* ball in the first BGA package */
    const char *ball2;      /* ball in the second BGA package, or "-" */
    bool input_only;
} MPC57xxPad;

/* The output function that MSCR[SSS] selects for a pad */
typedef struct MPC57xxPadFunction {
    uint16_t mscr;
    uint8_t sss;
    const char *signal;
    const char *module;
    const char *dir;
} MPC57xxPadFunction;

/* The pad that IMCRn[SSS] connects to a module input */
typedef struct MPC57xxInputFunction {
    uint16_t imcr;
    uint8_t sss;
    uint16_t mscr;
    const char *signal;
    const char *module;
} MPC57xxInputFunction;

/* What the chip's configuration says about a pad, for traces */
typedef struct MPC57xxPadInfo {
    const MPC57xxPad *pad;          /* NULL: no pad behind this MSCR */
    uint32_t mscr;
    const MPC57xxPadFunction *function; /* NULL: reserved SSS */
    uint8_t drive;                  /* MPC57XX_SIUL2_DRIVE_* bits */
    uint8_t level;                  /* 0, 1 or LEVEL_UNDEFINED */
} MPC57xxPadInfo;

struct MPC57xxSIUL2Class {
    SysBusDeviceClass parent_class;

    const char *chip;
    unsigned num_pads;
    unsigned num_ports;
    unsigned imcr_first;            /* lowest implemented IMCR */
    unsigned num_imcr;
    unsigned eirq_imcr;             /* IMCR that selects REQ0/EIRQ0 */
    uint32_t mscr_wmask;
    uint32_t imcr_wmask;
    uint32_t mscr_reset;
    bool no_pad_error;              /* MSCR without a pad: bus error */
    bool mscr_word_read;            /* MSCRs take 32-bit reads only */
    uint32_t midr1;
    uint32_t midr2;
    const MPC57xxPad *pads;
    size_t num_pad_rows;
    const MPC57xxPadFunction *functions;
    size_t num_functions;
    const MPC57xxInputFunction *inputs;
    size_t num_inputs;

    /* Built from the tables when the class is initialised */
    const MPC57xxPad *pad[MPC57XX_SIUL2_MAX_PADS];
    uint16_t sss_valid[MPC57XX_SIUL2_MAX_PADS];
    /* The module outputs: the first function row of each */
    const MPC57xxPadFunction *module_out[MPC57XX_SIUL2_MAX_MODULE_OUT];
    unsigned num_module_out;
    /* The module output that MSCR[SSS] gives a pad, or -1 */
    int16_t pad_module_out[MPC57XX_SIUL2_MAX_PADS][16];
    /* The pad that IMCR[SSS] selects, or -1; indexed from imcr_first */
    int16_t imcr_pad[MPC57XX_SIUL2_MAX_IMCR][16];
};

struct MPC57xxSIUL2State {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq[MPC57XX_SIUL2_NUM_IRQS];
    qemu_irq pad_out[MPC57XX_SIUL2_MAX_PADS];
    qemu_irq pad_drive[MPC57XX_SIUL2_MAX_PADS];

    /* Properties */
    uint32_t midr1;
    uint32_t midr2;

    uint32_t disr;
    uint32_t direr;
    uint32_t dirsr;
    uint32_t ireer;
    uint32_t ifeer;
    uint32_t ifer;
    uint32_t ifmcr[MPC57XX_SIUL2_NUM_EIRQ];
    uint32_t ifcpr;
    uint32_t mscr[MPC57XX_SIUL2_MAX_PADS];
    uint32_t imcr[MPC57XX_SIUL2_MAX_IMCR];
    /* PDO, one byte for each eight pads, pad 8n in bit 7 as in PGPDO */
    uint8_t pdo[MPC57XX_SIUL2_MAX_PORTS * 2];

    /* What the board puts on each pad; kept over a reset */
    uint8_t ext[MPC57XX_SIUL2_MAX_PADS];
    /* The level of each pad: 0, 1 or LEVEL_UNDEFINED */
    uint8_t level[MPC57XX_SIUL2_MAX_PADS];
    /* What each pad drives, as last sent on pad-drive */
    uint8_t drive[MPC57XX_SIUL2_MAX_PADS];
    /* The REQ inputs after the IMCR selection, for the edge detection */
    uint32_t req;

    /* Module ports (see "module-out" above) */
    qemu_irq module_out_routed[MPC57XX_SIUL2_MAX_MODULE_OUT];
    qemu_irq module_in[MPC57XX_SIUL2_MAX_IMCR];
    qemu_irq module_in_routed[MPC57XX_SIUL2_MAX_IMCR];
    /* What each module gives: 0, 1, MODULE_HIZ, or MODULE_UNKNOWN */
    uint8_t module_level[MPC57XX_SIUL2_MAX_MODULE_OUT];
    /* As last sent: bit 0 the level or routing, bit 1 set once sent */
    uint8_t out_routed[MPC57XX_SIUL2_MAX_MODULE_OUT];
    uint8_t in_level[MPC57XX_SIUL2_MAX_IMCR];
    uint8_t in_routed[MPC57XX_SIUL2_MAX_IMCR];

    bool updating;
    bool update_again;
    void (*undefined_read)(void *opaque, unsigned pad);
    void *undefined_read_opaque;
};

/* The level of a pad: 0, 1 or MPC57XX_SIUL2_LEVEL_UNDEFINED */
uint8_t mpc57xx_siul2_pad_level(MPC57xxSIUL2State *s, unsigned pad);

/* The pad behind an MSCR and what its configuration selects */
void mpc57xx_siul2_pad_info(MPC57xxSIUL2State *s, unsigned pad,
                            MPC57xxPadInfo *info);

/* The pad that the input @signal of @module is connected to, or -1 */
int mpc57xx_siul2_input_pad(MPC57xxSIUL2State *s, const char *module,
                            const char *signal);

/*
 * The "module-out" and "module-out-routed" line of the output @signal of
 * @module, as the pin table names them ("TXD", "LIN0"), or -1 when no pad
 * can carry it
 */
int mpc57xx_siul2_module_out(MPC57xxSIUL2State *s, const char *module,
                             const char *signal);

/*
 * The "module-in" and "module-in-routed" line of the input @signal of
 * @module ("RXD", "LIN0"), or -1 when no IMCR selects it
 */
int mpc57xx_siul2_module_in(MPC57xxSIUL2State *s, const char *module,
                            const char *signal);

/*
 * @cb is called when the firmware reads a pad whose level is undefined
 * through GPDI or PGPDI with its input buffer on: the read gives 0, which
 * is not what the hardware promises.
 */
void mpc57xx_siul2_set_undefined_read(MPC57xxSIUL2State *s,
                                      void (*cb)(void *opaque, unsigned pad),
                                      void *opaque);

#endif
