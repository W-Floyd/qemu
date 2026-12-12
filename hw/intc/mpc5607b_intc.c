/*
 * MPC5607B Interrupt Controller (INTC), software vector mode
 *
 * The MPC560xB layout of the INTC in mpc5744p_intc.c: INTC_MCR (0x00),
 * INTC_CPR (0x08, 4-bit priority, resets to 15), INTC_IACKR (0x10,
 * VTBA in bits 0-20), INTC_EOIR (0x18), 8-bit INTC_SSCIR0-7 (0x20) and
 * 8-bit INTC_PSR0-n (0x40). Hardware vector mode is not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/intc/mpc5607b_intc.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"

#define A_MCR       0x00
#define A_CPR       0x08
#define A_IACKR     0x10
#define A_EOIR      0x18
#define A_SSCIR     0x20
#define A_PSR       0x40

#define MCR_HVEN        BIT(0)
#define PRI_MASK        0x0f
#define CPR_RESET       0x0f
#define IACKR_VTBA_MASK 0xfffff800u
#define SSCIR_SET       BIT(1)
#define SSCIR_CLR       BIT(0)

/* Highest priority pending source above the current priority, or -1 */
static int intc_pending(MPC5607BINTCState *s, int *pri)
{
    int best = -1;
    int best_pri = s->cpr & PRI_MASK;
    int i;

    for (i = 0; i < MPC5607B_INTC_NUM_VECTORS; i++) {
        int p = s->psr[i] & PRI_MASK;

        if (s->level[i] && p > best_pri) {
            best = i;
            best_pri = p;
        }
    }
    if (pri) {
        *pri = best_pri;
    }
    return best;
}

static void intc_update(MPC5607BINTCState *s)
{
    qemu_set_irq(s->irq, intc_pending(s, NULL) >= 0);
}

static void intc_set_irq(void *opaque, int n, int level)
{
    MPC5607BINTCState *s = opaque;

    s->level[MPC5607B_INTC_NUM_SW + n] = !!level;
    intc_update(s);
}

static uint32_t intc_ack(MPC5607BINTCState *s)
{
    int pri;
    int vec = intc_pending(s, &pri);

    if (vec < 0) {
        return s->iackr;
    }
    if (s->lifo_depth < MPC5607B_INTC_LIFO_DEPTH) {
        s->lifo[s->lifo_depth] = s->cpr & PRI_MASK;
    }
    s->lifo_depth++;
    s->cpr = pri;
    s->iackr = (s->iackr & IACKR_VTBA_MASK) | (vec << 2);
    qemu_log_mask(CPU_LOG_INT, "mpc5607b-intc: ack %d prio %d (cpr was %d, "
                  "depth %u)\n", vec, pri,
                  s->lifo[MIN(s->lifo_depth, MPC5607B_INTC_LIFO_DEPTH) - 1],
                  s->lifo_depth);
    intc_update(s);
    return s->iackr;
}

static void intc_eoi(MPC5607BINTCState *s)
{
    if (s->lifo_depth == 0) {
        s->cpr = 0;
    } else {
        s->lifo_depth--;
        if (s->lifo_depth < MPC5607B_INTC_LIFO_DEPTH) {
            s->cpr = s->lifo[s->lifo_depth];
        }
    }
    intc_update(s);
}

static uint8_t intc_read_byte(MPC5607BINTCState *s, hwaddr addr)
{
    if (addr >= A_SSCIR && addr < A_SSCIR + MPC5607B_INTC_NUM_SW) {
        return s->level[addr - A_SSCIR] ? SSCIR_CLR : 0;
    }
    if (addr >= A_PSR && addr < A_PSR + MPC5607B_INTC_NUM_VECTORS) {
        return s->psr[addr - A_PSR];
    }
    return 0;
}

static void intc_write_byte(MPC5607BINTCState *s, hwaddr addr, uint8_t val)
{
    if (addr >= A_SSCIR && addr < A_SSCIR + MPC5607B_INTC_NUM_SW) {
        int n = addr - A_SSCIR;

        /* CLR clears the flag only when SET is not written with it */
        if (val & SSCIR_SET) {
            s->level[n] = 1;
        } else if (val & SSCIR_CLR) {
            s->level[n] = 0;
        }
    } else if (addr >= A_PSR && addr < A_PSR + MPC5607B_INTC_NUM_VECTORS) {
        s->psr[addr - A_PSR] = val & PRI_MASK;
    }
}

static uint64_t intc_read(void *opaque, hwaddr addr, unsigned size)
{
    MPC5607BINTCState *s = opaque;
    uint64_t val = 0;
    unsigned i;

    if (addr >= A_SSCIR) {
        for (i = 0; i < size; i++) {
            val = (val << 8) | intc_read_byte(s, addr + i);
        }
        return val;
    }
    switch (addr & ~3) {
    case A_MCR:
        val = s->mcr;
        break;
    case A_CPR:
        val = s->cpr;
        break;
    case A_IACKR:
        val = intc_ack(s);
        break;
    default:
        return 0;
    }
    return extract64(val, (4 - size - (addr & 3)) * 8, size * 8);
}

static void intc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    MPC5607BINTCState *s = opaque;
    unsigned i;

    if (addr >= A_SSCIR) {
        for (i = 0; i < size; i++) {
            intc_write_byte(s, addr + i, val >> (8 * (size - 1 - i)));
        }
        intc_update(s);
        return;
    }
    if (size != 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "mpc5607b-intc: %u byte write at 0x%"
                      HWADDR_PRIx "\n", size, addr);
        return;
    }
    switch (addr) {
    case A_MCR:
        s->mcr = val;
        if (val & MCR_HVEN) {
            qemu_log_mask(LOG_UNIMP, "mpc5607b-intc: hardware vector mode "
                          "is not implemented\n");
        }
        break;
    case A_CPR:
        s->cpr = val & PRI_MASK;
        break;
    case A_IACKR:
        s->iackr = (s->iackr & ~IACKR_VTBA_MASK) | (val & IACKR_VTBA_MASK);
        break;
    case A_EOIR:
        intc_eoi(s);
        break;
    default:
        break;
    }
    intc_update(s);
}

static const MemoryRegionOps intc_ops = {
    .read = intc_read,
    .write = intc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void intc_reset(DeviceState *dev)
{
    MPC5607BINTCState *s = MPC5607B_INTC(dev);
    int i;

    s->mcr = 0;
    s->cpr = CPR_RESET;
    s->iackr = 0;
    s->lifo_depth = 0;
    memset(s->psr, 0, sizeof(s->psr));
    for (i = 0; i < MPC5607B_INTC_NUM_SW; i++) {
        s->level[i] = 0;
    }
    intc_update(s);
}

static void intc_init(Object *obj)
{
    MPC5607BINTCState *s = MPC5607B_INTC(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    memory_region_init_io(&s->mmio, obj, &intc_ops, s, TYPE_MPC5607B_INTC,
                          MPC5607B_INTC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_in(DEVICE(obj), intc_set_irq,
                      MPC5607B_INTC_NUM_VECTORS - MPC5607B_INTC_NUM_SW);
}

static const VMStateDescription vmstate_intc = {
    .name = TYPE_MPC5607B_INTC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mcr, MPC5607BINTCState),
        VMSTATE_UINT32(cpr, MPC5607BINTCState),
        VMSTATE_UINT32(iackr, MPC5607BINTCState),
        VMSTATE_UINT8_ARRAY(psr, MPC5607BINTCState,
                            MPC5607B_INTC_NUM_VECTORS),
        VMSTATE_UINT8_ARRAY(level, MPC5607BINTCState,
                            MPC5607B_INTC_NUM_VECTORS),
        VMSTATE_UINT8_ARRAY(lifo, MPC5607BINTCState,
                            MPC5607B_INTC_LIFO_DEPTH),
        VMSTATE_UINT32(lifo_depth, MPC5607BINTCState),
        VMSTATE_END_OF_LIST()
    },
};

static void intc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "MPC5607B interrupt controller";
    dc->vmsd = &vmstate_intc;
    device_class_set_legacy_reset(dc, intc_reset);
}

static const TypeInfo intc_info = {
    .name          = TYPE_MPC5607B_INTC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MPC5607BINTCState),
    .instance_init = intc_init,
    .class_init    = intc_class_init,
};

static void intc_register_types(void)
{
    type_register_static(&intc_info);
}

type_init(intc_register_types)
