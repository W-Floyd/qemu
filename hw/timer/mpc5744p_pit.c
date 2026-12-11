/*
 * MPC5744P Periodic Interrupt Timer (PIT)
 *
 * e200 fork only (github.com/dapperfu/qemu, branch e200-vle-mpc5744p).
 * Written with AI assistance; under docs/devel/code-provenance.rst it must
 * never be submitted to upstream QEMU. Plan: plans/qemu-mpc5744p.md, Q7.
 *
 * Reference: MPC5744PRM Rev. 6 chapter 41:
 *   - PIT_MCR (0x00): MDIS (resets to 1) and FRZ;
 *   - four channels at 0x100 + 0x10 * n: LDVAL, CVAL, TCTRL (TEN, TIE),
 *     TFLG (TIF, write 1 to clear). A channel counts down from LDVAL and
 *     sets TIF when it reaches 0, then reloads: the period is LDVAL + 1
 *     clock cycles. A new LDVAL is taken at the next reload (41.4.1.1).
 * The module clock is the "clock-frequency" property (40 MHz, what the NXP
 * examples set PBRIDGEx_CLK to) until MC_CGM is modelled (plan Q6).
 * Not modelled: chained channels (TCTRL[CHN]), the lifetime timer and the
 * RTI channel, which this chip does not have.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/timer/mpc5744p_pit.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define A_MCR       0x00
#define A_CH0       0x100
#define A_CH_END    (A_CH0 + 0x10 * s->num_channels)
#define CH_LDVAL    0x0
#define CH_CVAL     0x4
#define CH_TCTRL    0x8
#define CH_TFLG     0xc

#define MCR_FRZ     BIT(0)
#define MCR_MDIS    BIT(1)
#define MCR_RESET   MCR_MDIS
#define TCTRL_TEN   BIT(0)
#define TCTRL_TIE   BIT(1)
#define TCTRL_CHN   BIT(2)
#define TFLG_TIF    BIT(0)

static void pit_update_irq(MPC5744PPITChannel *c)
{
    qemu_set_irq(c->irq, (c->tflg & TFLG_TIF) && (c->tctrl & TCTRL_TIE));
}

static bool pit_running(MPC5744PPITChannel *c)
{
    return !(c->pit->mcr & MCR_MDIS) && (c->tctrl & TCTRL_TEN);
}

/* Call inside a ptimer transaction */
static void pit_start_stop(MPC5744PPITChannel *c, bool was_running)
{
    bool run = pit_running(c);

    if (run && !was_running) {
        /* LDVAL + 1 cycles from the start to the first flag */
        ptimer_set_limit(c->timer, (uint64_t)c->ldval + 1, 1);
        ptimer_run(c->timer, 0);
    } else if (!run && was_running) {
        ptimer_stop(c->timer);
    }
}

static void pit_hit(void *opaque)
{
    MPC5744PPITChannel *c = opaque;

    /*
     * The ptimer has reloaded already, with the limit that the last write
     * of LDVAL left it, and counts from the time of this hit. Reloading
     * it here would count from the time this function runs instead,
     * which is later by however long the host took to get here.
     */
    c->tflg |= TFLG_TIF;
    pit_update_irq(c);
}

static uint64_t pit_read(void *opaque, hwaddr addr, unsigned size)
{
    MPC5744PPITState *s = opaque;
    MPC5744PPITChannel *c;

    if (addr == A_MCR) {
        return s->mcr;
    }
    if (addr < A_CH0 || addr >= A_CH_END) {
        return 0;
    }
    c = &s->ch[(addr - A_CH0) / 0x10];
    switch (addr & 0xf) {
    case CH_LDVAL:
        return c->ldval;
    case CH_CVAL:
        if (!pit_running(c)) {
            return c->ldval;
        }
        /* The ptimer counts LDVAL + 1 .. 1, the PIT LDVAL .. 0 */
        return ptimer_get_count(c->timer) - 1;
    case CH_TCTRL:
        return c->tctrl;
    default:
        return c->tflg;
    }
}

static void pit_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    MPC5744PPITState *s = opaque;
    MPC5744PPITChannel *c;
    bool was[MPC5744P_PIT_NUM_CHANNELS];
    int i;

    if (addr == A_MCR) {
        for (i = 0; i < MPC5744P_PIT_NUM_CHANNELS; i++) {
            was[i] = pit_running(&s->ch[i]);
        }
        s->mcr = val & (MCR_MDIS | MCR_FRZ);
        for (i = 0; i < MPC5744P_PIT_NUM_CHANNELS; i++) {
            ptimer_transaction_begin(s->ch[i].timer);
            pit_start_stop(&s->ch[i], was[i]);
            ptimer_transaction_commit(s->ch[i].timer);
        }
        return;
    }
    if (addr < A_CH0 || addr >= A_CH_END) {
        return;
    }
    c = &s->ch[(addr - A_CH0) / 0x10];
    switch (addr & 0xf) {
    case CH_LDVAL:
        c->ldval = val;
        if (pit_running(c)) {
            /* For the next reload: the count under way goes on */
            ptimer_transaction_begin(c->timer);
            ptimer_set_limit(c->timer, (uint64_t)c->ldval + 1, 0);
            ptimer_transaction_commit(c->timer);
        }
        break;
    case CH_TCTRL:
        was[0] = pit_running(c);
        c->tctrl = val & (TCTRL_TEN | TCTRL_TIE | TCTRL_CHN);
        if (val & TCTRL_CHN) {
            qemu_log_mask(LOG_UNIMP, "mpc5744p-pit: chained channels are "
                          "not implemented\n");
        }
        ptimer_transaction_begin(c->timer);
        pit_start_stop(c, was[0]);
        ptimer_transaction_commit(c->timer);
        pit_update_irq(c);
        break;
    case CH_TFLG:
        c->tflg &= ~(val & TFLG_TIF);
        pit_update_irq(c);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps pit_ops = {
    .read = pit_read,
    .write = pit_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void pit_reset(DeviceState *dev)
{
    MPC5744PPITState *s = MPC5744P_PIT(dev);
    int i;

    s->mcr = MCR_RESET;
    for (i = 0; i < MPC5744P_PIT_NUM_CHANNELS; i++) {
        MPC5744PPITChannel *c = &s->ch[i];

        c->ldval = 0;
        c->tctrl = 0;
        c->tflg = 0;
        ptimer_transaction_begin(c->timer);
        ptimer_stop(c->timer);
        ptimer_transaction_commit(c->timer);
        pit_update_irq(c);
    }
}

static void pit_init(Object *obj)
{
    MPC5744PPITState *s = MPC5744P_PIT(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &pit_ops, s, TYPE_MPC5744P_PIT,
                          MPC5744P_PIT_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    for (i = 0; i < MPC5744P_PIT_NUM_CHANNELS; i++) {
        s->ch[i].pit = s;
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->ch[i].irq);
    }
}

static void pit_realize(DeviceState *dev, Error **errp)
{
    MPC5744PPITState *s = MPC5744P_PIT(dev);
    int i;

    if (s->freq_hz == 0) {
        error_setg(errp, "%s: clock-frequency must not be 0",
                   TYPE_MPC5744P_PIT);
        return;
    }
    if (s->num_channels == 0 || s->num_channels > MPC5744P_PIT_NUM_CHANNELS) {
        error_setg(errp, "%s: num-channels must be 1-%d", TYPE_MPC5744P_PIT,
                   MPC5744P_PIT_NUM_CHANNELS);
        return;
    }
    for (i = 0; i < MPC5744P_PIT_NUM_CHANNELS; i++) {
        MPC5744PPITChannel *c = &s->ch[i];

        c->timer = ptimer_init(pit_hit, c, PTIMER_POLICY_LEGACY);
        ptimer_transaction_begin(c->timer);
        ptimer_set_freq(c->timer, s->freq_hz);
        ptimer_transaction_commit(c->timer);
    }
}

static const VMStateDescription vmstate_pit_channel = {
    .name = "mpc5744p-pit-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PTIMER(timer, MPC5744PPITChannel),
        VMSTATE_UINT32(ldval, MPC5744PPITChannel),
        VMSTATE_UINT32(tctrl, MPC5744PPITChannel),
        VMSTATE_UINT32(tflg, MPC5744PPITChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_pit = {
    .name = TYPE_MPC5744P_PIT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mcr, MPC5744PPITState),
        VMSTATE_STRUCT_ARRAY(ch, MPC5744PPITState, MPC5744P_PIT_NUM_CHANNELS,
                             1, vmstate_pit_channel, MPC5744PPITChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const Property pit_properties[] = {
    DEFINE_PROP_UINT32("clock-frequency", MPC5744PPITState, freq_hz,
                       40000000),
    DEFINE_PROP_UINT32("num-channels", MPC5744PPITState, num_channels, 4),
};

static void pit_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "MPC5744P periodic interrupt timer (e200 fork)";
    dc->realize = pit_realize;
    dc->vmsd = &vmstate_pit;
    device_class_set_legacy_reset(dc, pit_reset);
    device_class_set_props(dc, pit_properties);
}

static const TypeInfo pit_info = {
    .name          = TYPE_MPC5744P_PIT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MPC5744PPITState),
    .instance_init = pit_init,
    .class_init    = pit_class_init,
};

static void pit_register_types(void)
{
    type_register_static(&pit_info);
}

type_init(pit_register_types)
