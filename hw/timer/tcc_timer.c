/*
 * Telechips general-purpose timer (TCC803x/TCC805x "Timer-0..5")
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * Six channels, 0x100 apart, each with OP_EN_CFG (0x00: prescaler in the
 * low bits, CNT_EN bit 24, LDZERO bit 25, one-shot mode bit 26),
 * MAIN_CNT_LVD (0x04: the value the main counter wraps at), CMP_VALUE0/1
 * (0x08/0x0c), PSCL_CNT (0x10), MAIN_CNT (0x14) and IRQ_CTRL (0x18).
 *
 * The main counter counts up from zero at the timer clock divided by
 * (prescaler + 1) while CNT_EN is set and wraps after MAIN_CNT_LVD (a zero
 * load value runs the full 32 bits). PSCL_CNT is the remainder below that
 * divide. IRQ_CTRL carries the compare-match enables in [17:16] and their
 * write-one-to-clear latches in [9:8]; bit 19 enables an interrupt on every
 * main-counter step and bit 31 is its latch, which a write of bit 31 clears.
 * Not modelled yet: the compare matches themselves and one-shot mode.
 *
 * The region is lockless: a bootloader's delay loop polls MAIN_CNT
 * continuously, and under the BQL every poll stalls the other vCPUs.
 * Counter reads compute from the virtual clock without the BQL; every
 * other access takes it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/atomic.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/timer/tcc_timer.h"
#include "migration/vmstate.h"

#define A_OP_EN_CFG     0x00
#define A_MAIN_CNT_LVD  0x04
#define A_CMP_VALUE0    0x08
#define A_CMP_VALUE1    0x0c
#define A_PSCL_CNT      0x10
#define A_MAIN_CNT      0x14
#define A_IRQ_CTRL      0x18

#define CFG_PSCL_MASK   0x00ffffffu
#define CFG_CNT_EN      (1u << 24)

static uint32_t tcc_timer_period(TccTimerChannel *c)
{
    return (qatomic_read(&c->cfg) & CFG_PSCL_MASK) + 1;
}

/* Raw timer-clock ticks since the channel was started. */
static uint64_t tcc_timer_raw(TccTimerState *s, TccTimerChannel *c)
{
    uint64_t ns;

    if (!(qatomic_read(&c->cfg) & CFG_CNT_EN)) {
        return qatomic_read(&c->frozen);
    }
    ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - qatomic_read(&c->start_ns);
    return qatomic_read(&c->frozen) +
           muldiv64(ns, s->clock_hz, NANOSECONDS_PER_SECOND);
}

static uint32_t tcc_timer_count(TccTimerState *s, TccTimerChannel *c)
{
    uint64_t t = tcc_timer_raw(s, c) / tcc_timer_period(c);
    uint32_t lvd = qatomic_read(&c->lvd);

    return lvd ? t % ((uint64_t)lvd + 1) : (uint32_t)t;
}

static void tcc_timer_update_irq(TccTimerState *s, TccTimerChannel *c)
{
    qemu_set_irq(s->irq[c->index],
                 (c->cmp_pending & c->cmp_mask) != 0 ||
                 (c->tick_pending && c->tick_mask));
}

/* The next main-counter step, while its latch is clear. */
static void tcc_timer_arm(TccTimerState *s, TccTimerChannel *c)
{
    uint32_t period = tcc_timer_period(c);
    uint64_t delta;

    timer_del(c->tick);
    if (c->tick_pending || !(c->cfg & CFG_CNT_EN) || !s->clock_hz) {
        return;
    }
    delta = period - tcc_timer_raw(s, c) % period;
    timer_mod(c->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (delta * NANOSECONDS_PER_SECOND + s->clock_hz - 1) / s->clock_hz);
}

static void tcc_timer_tick(void *opaque)
{
    TccTimerChannel *c = opaque;

    timer_del(c->tick);
    c->tick_pending = true;
    tcc_timer_update_irq(c->owner, c);
}

/* A busy TCG vCPU can read the latch before the main loop runs the timer. */
static void tcc_timer_settle(TccTimerState *s, TccTimerChannel *c)
{
    if (timer_pending(c->tick) &&
        timer_expired(c->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))) {
        tcc_timer_tick(c);
    }
}

static uint32_t tcc_timer_irq_status(TccTimerChannel *c)
{
    return (c->cmp_mask << 16) | (c->cmp_pending << 8) |
           (c->tick_mask ? 1u << 19 : 0) | (c->tick_pending ? 1u << 31 : 0);
}

static uint64_t tcc_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    TccTimerState *s = opaque;
    TccTimerChannel *c = &s->ch[addr / TCC_TIMER_STRIDE];

    switch (addr % TCC_TIMER_STRIDE) {
    case A_PSCL_CNT:
        return tcc_timer_raw(s, c) % tcc_timer_period(c);
    case A_MAIN_CNT:
        return tcc_timer_count(s, c);
    }

    BQL_LOCK_GUARD();
    tcc_timer_settle(s, c);
    switch (addr % TCC_TIMER_STRIDE) {
    case A_OP_EN_CFG:
        return c->cfg;
    case A_MAIN_CNT_LVD:
        return c->lvd;
    case A_CMP_VALUE0:
        return c->cmp[0];
    case A_CMP_VALUE1:
        return c->cmp[1];
    case A_IRQ_CTRL:
        return tcc_timer_irq_status(c);
    default:
        return 0;
    }
}

static void tcc_timer_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    TccTimerState *s = opaque;
    TccTimerChannel *c = &s->ch[addr / TCC_TIMER_STRIDE];

    BQL_LOCK_GUARD();
    tcc_timer_settle(s, c);
    switch (addr % TCC_TIMER_STRIDE) {
    case A_OP_EN_CFG:
        if ((val & CFG_CNT_EN) && !(c->cfg & CFG_CNT_EN)) {
            qatomic_set(&c->frozen, 0);         /* starts from zero */
            qatomic_set(&c->start_ns, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        } else if (!(val & CFG_CNT_EN) && (c->cfg & CFG_CNT_EN)) {
            qatomic_set(&c->frozen, tcc_timer_raw(s, c));
        }
        qatomic_set(&c->cfg, val);
        tcc_timer_arm(s, c);
        break;
    case A_MAIN_CNT_LVD:
        qatomic_set(&c->lvd, val);
        break;
    case A_CMP_VALUE0:
        c->cmp[0] = val;
        break;
    case A_CMP_VALUE1:
        c->cmp[1] = val;
        break;
    case A_IRQ_CTRL:
        c->irq_ctrl = val;
        c->cmp_mask = (val >> 16) & 3;
        c->cmp_pending &= ~((val >> 8) & 3);
        if (val & (1u << 31)) {
            c->cmp_pending = 0;
            c->tick_pending = false;
            tcc_timer_arm(s, c);
        }
        /* The acknowledgement writes bit 31 alone; it leaves the mask be. */
        if (val != (1u << 31)) {
            c->tick_mask = (val >> 19) & 1;
        }
        if (c->cmp_mask) {
            qemu_log_mask(LOG_UNIMP, "tcc-timer: compare matches are not "
                          "modelled\n");
        }
        tcc_timer_update_irq(s, c);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps tcc_timer_ops = {
    .read = tcc_timer_read,
    .write = tcc_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_timer_reset(DeviceState *dev)
{
    TccTimerState *s = TCC_TIMER(dev);
    int i;

    for (i = 0; i < TCC_TIMER_CHANNELS; i++) {
        TccTimerChannel *c = &s->ch[i];

        timer_del(c->tick);
        c->cfg = c->lvd = c->irq_ctrl = c->frozen = 0;
        c->cmp[0] = c->cmp[1] = 0;
        c->cmp_mask = c->cmp_pending = 0;
        c->tick_mask = c->tick_pending = false;
        c->start_ns = 0;
        tcc_timer_update_irq(s, c);
    }
}

static void tcc_timer_init(Object *obj)
{
    TccTimerState *s = TCC_TIMER(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &tcc_timer_ops, s, TYPE_TCC_TIMER,
                          TCC_TIMER_STRIDE * TCC_TIMER_CHANNELS);
    memory_region_enable_lockless_io(&s->mmio);
    for (i = 0; i < TCC_TIMER_CHANNELS; i++) {
        s->ch[i].owner = s;
        s->ch[i].index = i;
        s->ch[i].tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, tcc_timer_tick,
                                     &s->ch[i]);
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
}

static void tcc_timer_realize(DeviceState *dev, Error **errp)
{
    TccTimerState *s = TCC_TIMER(dev);

    if (!s->channels || s->channels > TCC_TIMER_CHANNELS) {
        error_setg(errp, "tcc-timer: channels must be 1..%d",
                   TCC_TIMER_CHANNELS);
        return;
    }
    memory_region_set_size(&s->mmio, TCC_TIMER_STRIDE * s->channels);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
}

static const VMStateDescription vmstate_tcc_timer_channel = {
    .name = "tcc-timer-channel",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cfg, TccTimerChannel),
        VMSTATE_UINT32(lvd, TccTimerChannel),
        VMSTATE_UINT32_ARRAY(cmp, TccTimerChannel, 2),
        VMSTATE_UINT32(irq_ctrl, TccTimerChannel),
        VMSTATE_UINT32(frozen, TccTimerChannel),
        VMSTATE_INT64(start_ns, TccTimerChannel),
        VMSTATE_UINT32(cmp_mask, TccTimerChannel),
        VMSTATE_UINT32(cmp_pending, TccTimerChannel),
        VMSTATE_BOOL(tick_mask, TccTimerChannel),
        VMSTATE_BOOL(tick_pending, TccTimerChannel),
        VMSTATE_END_OF_LIST()
    },
};

static int tcc_timer_post_load(void *opaque, int version_id)
{
    TccTimerState *s = opaque;

    /* No step deadlines in the stream: the next step from each count. */
    if (version_id < 2) {
        for (unsigned i = 0; i < TCC_TIMER_CHANNELS; i++) {
            tcc_timer_arm(s, &s->ch[i]);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_tcc_timer = {
    .name = TYPE_TCC_TIMER,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = tcc_timer_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, TccTimerState, TCC_TIMER_CHANNELS, 1,
                             vmstate_tcc_timer_channel, TccTimerChannel),
        VMSTATE_TIMER_PTR_V(ch[0].tick, TccTimerState, 2),
        VMSTATE_TIMER_PTR_V(ch[1].tick, TccTimerState, 2),
        VMSTATE_TIMER_PTR_V(ch[2].tick, TccTimerState, 2),
        VMSTATE_TIMER_PTR_V(ch[3].tick, TccTimerState, 2),
        VMSTATE_TIMER_PTR_V(ch[4].tick, TccTimerState, 2),
        VMSTATE_TIMER_PTR_V(ch[5].tick, TccTimerState, 2),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tcc_timer_properties[] = {
    DEFINE_PROP_UINT32("clock-frequency", TccTimerState, clock_hz, 12000000),
    DEFINE_PROP_UINT32("channels", TccTimerState, channels, TCC_TIMER_CHANNELS),
};

static void tcc_timer_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Telechips general-purpose timer (e200 fork)";
    dc->realize = tcc_timer_realize;
    dc->vmsd = &vmstate_tcc_timer;
    device_class_set_legacy_reset(dc, tcc_timer_reset);
    device_class_set_props(dc, tcc_timer_properties);
}

static const TypeInfo tcc_timer_info = {
    .name          = TYPE_TCC_TIMER,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccTimerState),
    .instance_init = tcc_timer_init,
    .class_init    = tcc_timer_class_init,
};

static void tcc_timer_register_types(void)
{
    type_register_static(&tcc_timer_info);
}

type_init(tcc_timer_register_types)
