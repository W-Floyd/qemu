/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence; its register
 * knowledge is kept intact. */
/* Timer channels and shared TIREQ. The stock vsync driver uses a periodic
 * interrupt to advance its media clock. LK also polls one-shot expiry.
 * The AP watchdog is timer channel 6: the stock driver uses TIREQ bits 6/14
 * and GIC SPI 39 (INTID 71), also present as TCC-WDT in the live IRQ capture.
 * Its 12 MHz clock, EN/IEN bits and divider selectors follow the stock
 * drivers/watchdog/tcc_wdt.c programming. The PMU reset watchdog is separate. */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/timer.h"

#define TYPE_TCC_TIMER_CHANNELS_DEV "tcc-timer-channels"
OBJECT_DECLARE_SIMPLE_TYPE(TccTimerChannels, TCC_TIMER_CHANNELS_DEV)

struct TccTimerChannels {
    SysBusDevice parent_obj;
    MemoryRegion channels_reg, tireq_reg, watchdog_reg;
    uint32_t channels[24];
    uint32_t tireq;
    uint32_t watchdog[3];
    QEMUTimer *expiry[6];
    QEMUTimer *watchdog_expiry;
    qemu_irq irq[6];
    qemu_irq watchdog_irq;
    struct { TccTimerChannels *owner; unsigned id; } context[6];
};

static const uint16_t timer_dividers[] = { 2, 4, 8, 16, 32, 1024, 4096 };

static uint64_t period_ns(TccTimerChannels *s, unsigned id)
{
    uint32_t *regs = &s->channels[id * 4];
    unsigned selector = (regs[0] >> 4) & 0xf;
    if (!(regs[0] & 1) || !regs[2] ||
        selector >= ARRAY_SIZE(timer_dividers)) {
        return 0;
    }
    uint64_t ticks = (uint64_t)regs[2] * timer_dividers[selector];
    /* ceil(ticks * 1e9 / 12e6), reduced before multiplication. */
    return (ticks * 250 + 2) / 3;
}

static void update_irq(TccTimerChannels *s, unsigned id)
{
    qemu_set_irq(s->irq[id], (s->channels[id * 4] & 9) == 9 &&
                            (s->tireq & (1u << id)) != 0);
}

static void watchdog_update_irq(TccTimerChannels *s)
{
    qemu_set_irq(s->watchdog_irq, (s->watchdog[0] & 9) == 9 &&
                                  (s->tireq & (1u << 6)) != 0);
}

static void expire(void *opaque)
{
    typeof(((TccTimerChannels *)0)->context[0]) *ctx = opaque;
    TccTimerChannels *s = ctx->owner;
    unsigned id = ctx->id;
    s->tireq |= (1u << id) | (1u << (8 + id));
    update_irq(s, id);
    if (s->channels[id * 4] & 8) {
        uint64_t period = period_ns(s, id);
        if (period) {
            timer_mod(s->expiry[id],
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
        }
    }
}

static uint64_t channels_read(void *opaque, hwaddr offset, unsigned size)
{
    TccTimerChannels *s = opaque;
    return s->channels[offset / 4];
}

static void channels_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    TccTimerChannels *s = opaque;
    unsigned id = offset / 16, reg = offset % 16;
    s->channels[offset / 4] = value;
    if (reg == 0 || reg == 4 || reg == 8) {
        timer_del(s->expiry[id]);
        uint64_t period = period_ns(s, id);
        if (period) {
            timer_mod(s->expiry[id], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      period);
        }
    }
    update_irq(s, id);
}

static uint64_t tireq_read(void *opaque, hwaddr offset, unsigned size)
{
    return ((TccTimerChannels *)opaque)->tireq;
}

static void tireq_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    TccTimerChannels *s = opaque;
    uint32_t clear = (value | (value >> 8)) & 0x7f;
    s->tireq = (s->tireq & 0x7f7f & ~(clear | (clear << 8))) |
               (value & ~0x7f7fu);
    for (unsigned i = 0; i < 6; i++) {
        update_irq(s, i);
    }
    watchdog_update_irq(s);
}

static uint64_t watchdog_period_ns(TccTimerChannels *s)
{
    unsigned selector = (s->watchdog[0] >> 4) & 0xf;
    if (!(s->watchdog[0] & 1) || !s->watchdog[2] ||
        selector >= ARRAY_SIZE(timer_dividers)) {
        return 0;
    }
    uint64_t ticks = (uint64_t)s->watchdog[2] * timer_dividers[selector];
    return (ticks * 250 + 2) / 3;
}

/* TWDCNT is a down-counter. Derive its visible value from the migrated
 * virtual-time deadline while it is running. */
static void watchdog_sync_count(TccTimerChannels *s)
{
    if (!timer_pending(s->watchdog_expiry)) {
        return;
    }
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t deadline = timer_expire_time_ns(s->watchdog_expiry);
    if (deadline <= now) {
        s->watchdog[2] = 0;
        return;
    }
    unsigned selector = (s->watchdog[0] >> 4) & 0xf;
    if (selector >= ARRAY_SIZE(timer_dividers)) {
        s->watchdog[2] = 0;
        return;
    }
    uint64_t divisor = timer_dividers[selector];
    uint64_t remaining = muldiv64(deadline - now, 12000000,
                                  divisor * NANOSECONDS_PER_SECOND);
    s->watchdog[2] = MIN((uint64_t)s->watchdog[2], remaining);
}

static void watchdog_arm(TccTimerChannels *s)
{
    timer_del(s->watchdog_expiry);
    uint64_t period = watchdog_period_ns(s);
    if (period) {
        timer_mod(s->watchdog_expiry,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
    }
}

static void watchdog_expire(void *opaque)
{
    TccTimerChannels *s = opaque;
    s->watchdog[2] = 0;
    s->tireq |= (1u << 6) | (1u << 14);
    watchdog_update_irq(s);
}

static uint64_t watchdog_read(void *opaque, hwaddr offset, unsigned size)
{
    TccTimerChannels *s = opaque;
    if (offset == 8) {
        watchdog_sync_count(s);
    }
    return s->watchdog[offset / 4];
}

static void watchdog_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    TccTimerChannels *s = opaque;
    watchdog_sync_count(s);
    switch (offset) {
    case 0:
        s->watchdog[0] = value;
        watchdog_arm(s);
        watchdog_update_irq(s);
        break;
    case 4:
        s->watchdog[1] = value;
        if (!value) {
            /* The stock pre-timeout handler writes zero here to kick. */
            s->watchdog[2] = 0xffff;
            watchdog_arm(s);
        }
        break;
    case 8:
        s->watchdog[2] = value;
        watchdog_arm(s);
        break;
    }
}

#define TIMER_OPS(rd, wr) { .read = rd, .write = wr, \
    .endianness = DEVICE_LITTLE_ENDIAN, \
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false }, \
    .impl = { .min_access_size = 4, .max_access_size = 4 } }
static const MemoryRegionOps channel_ops = TIMER_OPS(channels_read, channels_write);
static const MemoryRegionOps tireq_ops = TIMER_OPS(tireq_read, tireq_write);

static bool watchdog_accepts(void *opaque, hwaddr offset, unsigned size,
                             bool is_write, MemTxAttrs attrs)
{
    return size == 4 && !(offset & 3);
}

static const MemoryRegionOps watchdog_ops = {
    .read = watchdog_read,
    .write = watchdog_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8,
               .unaligned = false, .accepts = watchdog_accepts },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void channels_reset(DeviceState *dev)
{
    TccTimerChannels *s = TCC_TIMER_CHANNELS_DEV(dev);
    unsigned i;
    for (i = 0; i < 6; i++) {
        timer_del(s->expiry[i]);
    }
    memset(s->channels, 0, sizeof(s->channels));
    s->tireq = 0;
    timer_del(s->watchdog_expiry);
    memset(s->watchdog, 0, sizeof(s->watchdog));
    for (i = 0; i < 6; i++) {
        update_irq(s, i);
    }
    watchdog_update_irq(s);
}

static int channels_post_load(void *opaque, int version_id)
{
    TccTimerChannels *s = opaque;
    unsigned i;
    for (i = 0; i < 6; i++) {
        if (version_id < 6) {
            /* No deadline in the stream: start a period from now. */
            uint64_t period = period_ns(s, i);

            timer_del(s->expiry[i]);
            if (period) {
                timer_mod(s->expiry[i],
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
            }
        }
        update_irq(s, i);
    }
    if (version_id < 2) {
        memset(s->watchdog, 0, sizeof(s->watchdog));
    }
    if (version_id < 5) {
        /* Old snapshots contain no AP watchdog deadline. Leave them stopped
         * rather than arming an unmeasured expiry during migration. */
        timer_del(s->watchdog_expiry);
    }
    watchdog_update_irq(s);
    return 0;
}

static const VMStateDescription channels_vmstate = {
    .name = TYPE_TCC_TIMER_CHANNELS_DEV,
    .version_id = 6,
    .minimum_version_id = 1,
    .post_load = channels_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(channels, TccTimerChannels, 24),
        VMSTATE_UINT32(tireq, TccTimerChannels),
        VMSTATE_UINT32_ARRAY_V(watchdog, TccTimerChannels, 3, 2),
        VMSTATE_TIMER_PTR_V(watchdog_expiry, TccTimerChannels, 5),
        VMSTATE_ARRAY_OF_POINTER(expiry, TccTimerChannels, 6, 6,
                                 vmstate_info_timer, QEMUTimer),
        VMSTATE_END_OF_LIST()
    },
};

static void channels_init(Object *obj)
{
    TccTimerChannels *s = TCC_TIMER_CHANNELS_DEV(obj);
    unsigned i;
    for (i = 0; i < 6; i++) {
        s->context[i].owner = s;
        s->context[i].id = i;
        s->expiry[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL, expire, &s->context[i]);
        sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq[i]);
    }
    s->watchdog_expiry = timer_new_ns(QEMU_CLOCK_VIRTUAL, watchdog_expire, s);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->watchdog_irq);
    memory_region_init_io(&s->channels_reg, obj, &channel_ops, s,
                          "tcc.timer-channels", 0x60);
    memory_region_init_io(&s->tireq_reg, obj, &tireq_ops, s,
                          "tcc.timer-shared-tireq", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->channels_reg);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->tireq_reg);
    memory_region_init_io(&s->watchdog_reg, obj, &watchdog_ops, s,
                          "tcc.watchdog", 0xc);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->watchdog_reg);
}

static void channels_finalize(Object *obj)
{
    TccTimerChannels *s = TCC_TIMER_CHANNELS_DEV(obj);
    unsigned i;
    for (i = 0; i < 6; i++) {
        timer_free(s->expiry[i]);
    }
    timer_free(s->watchdog_expiry);
}

static void channels_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    device_class_set_legacy_reset(dc, channels_reset);
    dc->vmsd = &channels_vmstate;
    dc->desc = "TCC803x timer channels, shared TIREQ and AP watchdog";
}

static const TypeInfo channels_type = {
    .name = TYPE_TCC_TIMER_CHANNELS_DEV,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccTimerChannels),
    .instance_init = channels_init,
    .class_init = channels_class_init,
    .instance_finalize = channels_finalize,
};
static void channels_register(void)
{
    type_register_static(&channels_type);
}
type_init(channels_register)
