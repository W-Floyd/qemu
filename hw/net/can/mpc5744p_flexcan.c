/*
 * MPC5744P FlexCAN
 *
 * e200 fork only (github.com/dapperfu/qemu, branch e200-vle-mpc5744p).
 * Written with AI assistance; under docs/devel/code-provenance.rst it must
 * never be submitted to upstream QEMU. Plan: plans/qemu-mpc5744p.md, Q8.
 *
 * Written for the big-endian register layout and the interrupt groups of
 * this chip instead of adapting hw/net/can/flexcan.c, which is tied to the
 * i.MX clock controller and has one interrupt output.
 *
 * Reference: MPC5744PRM Rev. 6 chapter 37:
 *   - CAN_MCR (0x00, resets to 0xD890000F): MDIS with LPMACK, FRZ and HALT
 *     with FRZACK, NOTRDY, SOFTRST, SRXDIS, IRMQ, MAXMB;
 *   - CAN_CTRL1, CAN_TIMER, CAN_RXMGMASK, CAN_RX14MASK, CAN_RX15MASK,
 *     CAN_ECR, CAN_ESR1, CAN_IMASK2/1, CAN_IFLAG2/1 (write 1 to clear),
 *     CAN_CTRL2, 64 message buffers at 0x80, CAN_RXIMR0-63 at 0x880;
 *   - transmission (37.4.2): CODE 0b1100 written to a buffer sends the
 *     frame; the buffer goes to 0b1000 and its flag is set;
 *   - reception (37.4.4): a frame goes to the first matching buffer that
 *     is free to receive, else to the last matching one, or with
 *     MCR[IRMQ] = 0 to the first matching one either way; it gets CODE
 *     0b0010 (full) if the buffer was free, else 0b0110 (overrun), the
 *     time stamp and its flag. The mask is CAN_RXIMRn with MCR[IRMQ] = 1,
 *     else CAN_RX14MASK, CAN_RX15MASK or CAN_RXMGMASK;
 *   - buffer locking (MPC5607BRM 25.5.6, 25.5.7.3, Table 25-5; MCR[BCC]
 *     there is MCR[IRMQ]): reading the C/S word of a full or overrun
 *     buffer (any receive buffer with MCR[IRMQ] = 0) locks it, and
 *     reading CAN_TIMER or another buffer's C/S word unlocks it. A buffer
 *     is free to receive when empty, or full or overrun and read and
 *     unlocked since its frame came: the guest needs no write to take a
 *     frame. A frame for a locked buffer waits until it is unlocked; one
 *     more overwrites it unseen. A C/S write to the locked buffer
 *     unlocks it and loses that frame (deactivation, 25.5.7.2);
 *   - self reception unless MCR[SRXDIS] = 1.
 * A frame sent is on the bus as soon as it is written: there is no
 * arbitration and no error. Frames from the bus backend, which hands them
 * over as fast as the host makes them, are received one after another at
 * the bus's rate, each when its last bit would have passed (data frames of
 * 47 + 8 * DLC bits, 67 + 8 * DLC extended, without stuffing), so that the
 * guest has a frame's time to take each from its buffer as on a real bus.
 * The bit rate, for that and for the free running timer, is a nominal
 * 500 kbit/s.
 * Not modelled: the Rx FIFO (MCR[RFEN]), remote frame replies, abort
 * (MCR[AEN]), error and bus-off states, listen-only and
 * loop-back modes, the ECC registers.
 *
 * Pins (MPC5744PRM 45.2, 16.2.11, 16.2.12, Tables 4-7 and 4-9): frames
 * reach the CAN bus backend only while the SIUL2 routes CAN Tx to a pad
 * and CAN Rx from one ("tx-routed", "rx-routed"). A transmitter that is
 * not on the bus, or cannot hear it through CAN Rx, never sees its ACK
 * slot (ACKERR, BIT0ERR in 45.3.9): as errors are not modelled, its
 * buffer stays pending (CODE 0b1100) until both pads are muxed, and is
 * sent then. Frames on the bus while CAN Rx comes from no pad are lost.
 * With nothing on those inputs both count as routed. The "tx" output
 * gives the SIUL2 the level of CAN Tx: recessive (1, 45.2.2) between
 * frames; the bits of a frame are not rendered as pin edges.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/net/mpc5744p_flexcan.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "trace.h"

#define A_MCR       0x00
#define A_CTRL1     0x04
#define A_TIMER     0x08
#define A_RXMGMASK  0x10
#define A_RX14MASK  0x14
#define A_RX15MASK  0x18
#define A_ECR       0x1c
#define A_ESR1      0x20
#define A_IMASK2    0x24
#define A_IMASK1    0x28
#define A_IFLAG2    0x2c
#define A_IFLAG1    0x30
#define A_MB        0x80
#define A_MB_END    (A_MB + 16 * MPC5744P_FLEXCAN_NUM_MB)
#define A_RXIMR     0x880
#define A_END       0x980

#define R(addr)     ((addr) / 4)

#define MCR_MDIS    BIT(31)
#define MCR_FRZ     BIT(30)
#define MCR_RFEN    BIT(29)
#define MCR_HALT    BIT(28)
#define MCR_NOTRDY  BIT(27)
#define MCR_SOFTRST BIT(25)
#define MCR_FRZACK  BIT(24)
#define MCR_LPMACK  BIT(20)
#define MCR_SRXDIS  BIT(17)
#define MCR_IRMQ    BIT(16)
#define MCR_MAXMB   0x7f
#define MCR_RESET   0xd890000fu
#define MCR_RO      (MCR_NOTRDY | MCR_FRZACK | MCR_LPMACK | MCR_SOFTRST)

#define CS_CODE_SHIFT   24
#define CS_CODE_MASK    (0xfu << CS_CODE_SHIFT)
#define CS_SRR          BIT(22)
#define CS_IDE          BIT(21)
#define CS_RTR          BIT(20)
#define CS_DLC_SHIFT    16
#define CS_DLC_MASK     (0xfu << CS_DLC_SHIFT)
#define CS_TIMESTAMP    0xffffu

#define CODE_RX_EMPTY   0x4
#define CODE_RX_FULL    0x2
#define CODE_RX_OVERRUN 0x6
#define CODE_TX_INACT   0x8
#define CODE_TX_DATA    0xc

#define ID_EXT_MASK     0x1fffffffu
#define ID_STD_SHIFT    18

#define TIMER_HZ        500000

static uint32_t *fc_mb(MPC5744PFlexCANState *s, int n)
{
    return &s->regs[R(A_MB) + 4 * n];
}

static bool fc_running(MPC5744PFlexCANState *s)
{
    return !(s->regs[R(A_MCR)] & (MCR_NOTRDY | MCR_MDIS));
}

static int fc_num_mb(MPC5744PFlexCANState *s)
{
    return MIN((s->regs[R(A_MCR)] & MCR_MAXMB) + 1, MPC5744P_FLEXCAN_NUM_MB);
}

static uint32_t fc_timer(MPC5744PFlexCANState *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), TIMER_HZ,
                    NANOSECONDS_PER_SECOND) & 0xffff;
}

static void fc_update_irq(MPC5744PFlexCANState *s)
{
    static const uint64_t group[MPC5744P_FLEXCAN_NUM_IRQS - 2] = {
        0x000000000000000full, 0x00000000000000f0ull, 0x0000000000000f00ull,
        0x000000000000f000ull, 0x00000000ffff0000ull, 0x000000ff00000000ull,
        0x0000ff0000000000ull, 0x00ff000000000000ull, 0xff00000000000000ull,
    };
    uint64_t pending = ((uint64_t)s->regs[R(A_IFLAG2)] << 32 |
                        s->regs[R(A_IFLAG1)]) &
                       ((uint64_t)s->regs[R(A_IMASK2)] << 32 |
                        s->regs[R(A_IMASK1)]);
    int i;

    for (i = 0; i < ARRAY_SIZE(group); i++) {
        qemu_set_irq(s->irq[2 + i], !!(pending & group[i]));
    }
}

static void fc_set_flag(MPC5744PFlexCANState *s, int n)
{
    s->regs[n < 32 ? R(A_IFLAG1) : R(A_IFLAG2)] |= 1u << (n & 31);
}

/* Put a frame in a matching receive buffer; true when one took it */
static bool fc_rx(MPC5744PFlexCANState *s, const qemu_can_frame *f, int skip)
{
    bool ext = f->can_id & QEMU_CAN_EFF_FLAG;
    uint32_t id = ext ? f->can_id & QEMU_CAN_EFF_MASK
                      : (f->can_id & QEMU_CAN_SFF_MASK) << ID_STD_SHIFT;
    bool queue = s->regs[R(A_MCR)] & MCR_IRMQ;
    int nmb = fc_num_mb(s);
    int target = -1;
    bool avail = false;
    uint32_t *mb;
    uint32_t code;
    int dlc = MIN(f->can_dlc, 8);
    int i;

    for (i = 0; i < nmb; i++) {
        uint32_t mask;

        mb = fc_mb(s, i);
        code = (mb[0] & CS_CODE_MASK) >> CS_CODE_SHIFT;
        if (i == skip || (code != CODE_RX_EMPTY && code != CODE_RX_FULL &&
                          code != CODE_RX_OVERRUN)) {
            continue;
        }
        if (!!(mb[0] & CS_IDE) != ext) {
            continue;
        }
        if (queue) {
            mask = s->regs[R(A_RXIMR) + i];
        } else if (i == 14) {
            mask = s->regs[R(A_RX14MASK)];
        } else if (i == 15) {
            mask = s->regs[R(A_RX15MASK)];
        } else {
            mask = s->regs[R(A_RXMGMASK)];
        }
        mask &= ext ? ID_EXT_MASK : (0x7ffu << ID_STD_SHIFT);
        if ((mb[1] ^ id) & mask) {
            continue;
        }
        target = i;
        avail = i != s->locked &&
               (code == CODE_RX_EMPTY || (s->serviced & BIT_ULL(i)));
        if (avail || !queue) {
            break;
        }
    }
    if (target < 0) {
        return false;
    }
    if (target == s->locked) {
        s->smb = *f;
        s->smb_skip = skip;
        s->smb_full = true;
        return true;
    }

    mb = fc_mb(s, target);
    if (!avail) {
        trace_mpc5744p_flexcan_rx_overrun(target, f->can_id, mb[1]);
    }
    code = avail ? CODE_RX_FULL : CODE_RX_OVERRUN;
    s->serviced &= ~BIT_ULL(target);
    mb[0] = (code << CS_CODE_SHIFT) | (ext ? CS_IDE | CS_SRR : 0) |
            (f->can_id & QEMU_CAN_RTR_FLAG ? CS_RTR : 0) |
            (dlc << CS_DLC_SHIFT) | fc_timer(s);
    mb[1] = (mb[1] & ~ID_EXT_MASK) | id;
    mb[2] = ldl_be_p(&f->data[0]);
    mb[3] = ldl_be_p(&f->data[4]);
    fc_set_flag(s, target);
    trace_mpc5744p_flexcan_rx(target, f->can_id, dlc);
    return true;
}

/*
 * The guest read buffer n's C/S word (n < 0: CAN_TIMER): unlock the
 * buffer locked before, which has been serviced, and lock n.
 */
static void fc_lock(MPC5744PFlexCANState *s, int n)
{
    int was = s->locked;
    uint32_t code;

    if (was == n) {
        return;
    }
    s->locked = -1;
    if (n >= 0) {
        code = (fc_mb(s, n)[0] & CS_CODE_MASK) >> CS_CODE_SHIFT;
        if (code == CODE_RX_FULL || code == CODE_RX_OVERRUN ||
            (code == CODE_RX_EMPTY && !(s->regs[R(A_MCR)] & MCR_IRMQ))) {
            s->locked = n;
        }
    }
    if (was < 0) {
        return;
    }
    s->serviced |= BIT_ULL(was);
    if (s->smb_full) {
        s->smb_full = false;
        if (fc_running(s)) {
            fc_rx(s, &s->smb, s->smb_skip);
            fc_update_irq(s);
        }
    }
}

/* How long f takes on the bus, in QEMU_CLOCK_VIRTUAL ns */
static int64_t fc_frame_ns(const qemu_can_frame *f)
{
    int bits = (f->can_id & QEMU_CAN_EFF_FLAG ? 67 : 47) +
               (f->can_id & QEMU_CAN_RTR_FLAG ? 0 : 8 * MIN(f->can_dlc, 8));

    return muldiv64(bits, NANOSECONDS_PER_SECOND, TIMER_HZ);
}

static void fc_bus_schedule(MPC5744PFlexCANState *s)
{
    const qemu_can_frame *f;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->rx_len || timer_pending(s->bus_timer)) {
        return;
    }
    f = &s->rx_queue[s->rx_head];
    s->bus_free = MAX(s->bus_free, now) + fc_frame_ns(f);
    timer_mod(s->bus_timer, s->bus_free);
}

/* The frame at the head of the queue has passed: receive it */
static void fc_bus_timer(void *opaque)
{
    MPC5744PFlexCANState *s = opaque;
    qemu_can_frame f = s->rx_queue[s->rx_head];

    s->rx_head = (s->rx_head + 1) % MPC5744P_FLEXCAN_RX_QUEUE;
    s->rx_len--;
    /* A module that left the bus meanwhile, or lost CAN Rx, misses it */
    if (fc_running(s) && s->rx_routed) {
        fc_rx(s, &f, -1);
        fc_update_irq(s);
    }
    fc_bus_schedule(s);
}

static void fc_bus_flush(MPC5744PFlexCANState *s)
{
    s->rx_head = 0;
    s->rx_len = 0;
    s->bus_free = 0;
    if (s->bus_timer) {
        timer_del(s->bus_timer);
    }
}

static void fc_tx(MPC5744PFlexCANState *s, int n)
{
    uint32_t *mb = fc_mb(s, n);
    qemu_can_frame f = { 0 };
    int dlc = MIN((mb[0] & CS_DLC_MASK) >> CS_DLC_SHIFT, 8);

    if (mb[0] & CS_IDE) {
        f.can_id = (mb[1] & ID_EXT_MASK) | QEMU_CAN_EFF_FLAG;
    } else {
        f.can_id = (mb[1] >> ID_STD_SHIFT) & 0x7ff;
    }
    if (mb[0] & CS_RTR) {
        f.can_id |= QEMU_CAN_RTR_FLAG;
    }
    f.can_dlc = dlc;
    stl_be_p(&f.data[0], mb[2]);
    stl_be_p(&f.data[4], mb[3]);
    memset(&f.data[dlc], 0, 8 - dlc);

    trace_mpc5744p_flexcan_tx(n, f.can_id, dlc);
    if (s->canbus) {
        can_bus_client_send(&s->bus_client, &f, 1);
    }
    mb[0] = (mb[0] & ~(CS_CODE_MASK | CS_TIMESTAMP)) |
            (CODE_TX_INACT << CS_CODE_SHIFT) | fc_timer(s);
    fc_set_flag(s, n);
    if (!(s->regs[R(A_MCR)] & MCR_SRXDIS)) {
        fc_rx(s, &f, n);
    }
}

/* Send what is waiting in the transmit buffers */
static void fc_tx_pending(MPC5744PFlexCANState *s)
{
    int nmb = fc_num_mb(s);
    int i;

    if (!fc_running(s)) {
        return;
    }
    if (!s->tx_routed || !s->rx_routed) {
        /* Off the bus: no ACK, so the frames stay pending (see top) */
        trace_mpc5744p_flexcan_unrouted(s->tx_routed, s->rx_routed);
        return;
    }
    for (i = 0; i < nmb; i++) {
        if ((fc_mb(s, i)[0] & CS_CODE_MASK) >> CS_CODE_SHIFT == CODE_TX_DATA) {
            fc_tx(s, i);
        }
    }
}

static void fc_soft_reset(MPC5744PFlexCANState *s)
{
    /* The registers 37.4.9.1 lists as reset; buffers and masks stay */
    s->regs[R(A_MCR)] = MCR_RESET;
    s->regs[R(A_ECR)] = 0;
    s->regs[R(A_ESR1)] = 0;
    s->regs[R(A_IMASK1)] = 0;
    s->regs[R(A_IMASK2)] = 0;
    s->regs[R(A_IFLAG1)] = 0;
    s->regs[R(A_IFLAG2)] = 0;
    fc_bus_flush(s);
    s->locked = -1;
    s->smb_full = false;
}

static void fc_write_mcr(MPC5744PFlexCANState *s, uint32_t val)
{
    uint32_t mcr;

    if (val & MCR_SOFTRST) {
        fc_soft_reset(s);
        return;
    }
    mcr = val & ~MCR_RO;
    if (mcr & MCR_MDIS) {
        mcr |= MCR_LPMACK | MCR_NOTRDY;
    } else if ((mcr & MCR_FRZ) && (mcr & MCR_HALT)) {
        mcr |= MCR_FRZACK | MCR_NOTRDY;
    }
    if (mcr & MCR_RFEN) {
        qemu_log_mask(LOG_UNIMP, "mpc5744p-flexcan: the Rx FIFO is not "
                      "implemented\n");
    }
    s->regs[R(A_MCR)] = mcr;
    fc_tx_pending(s);
}

static uint32_t fc_read32(MPC5744PFlexCANState *s, hwaddr addr)
{
    if (addr >= A_END) {
        return 0;
    }
    if (addr == A_TIMER) {
        return fc_timer(s);
    }
    return s->regs[R(addr)];
}

static void fc_write32(MPC5744PFlexCANState *s, hwaddr addr, uint32_t val)
{
    if (addr >= A_END) {
        return;
    }
    switch (addr) {
    case A_MCR:
        fc_write_mcr(s, val);
        break;
    case A_TIMER:
    case A_ECR:
        break;
    case A_ESR1:
        s->regs[R(addr)] &= ~val;
        break;
    case A_IFLAG1:
    case A_IFLAG2:
        s->regs[R(addr)] &= ~val;
        break;
    default:
        if (addr >= A_MB && addr < A_MB_END && (addr & 0xc) == 0) {
            uint32_t was = (s->regs[R(addr)] & CS_CODE_MASK) >> CS_CODE_SHIFT;

            int n = (addr - A_MB) / 16;

            if ((was == CODE_RX_FULL || was == CODE_RX_OVERRUN) &&
                (val & CS_CODE_MASK) >> CS_CODE_SHIFT == CODE_RX_EMPTY) {
                trace_mpc5744p_flexcan_mb_freed(n, was == CODE_RX_OVERRUN);
            }
            s->serviced &= ~BIT_ULL(n);
            if (n == s->locked) {
                s->locked = -1;
                s->smb_full = false;
            }
        }
        s->regs[R(addr)] = val;
        if (addr >= A_MB && addr < A_MB_END && (addr & 0xc) == 0 &&
            (val & CS_CODE_MASK) >> CS_CODE_SHIFT == CODE_TX_DATA) {
            fc_tx_pending(s);
        }
        break;
    }
    fc_update_irq(s);
}

/* Write 1 to clear registers: a narrow write must not clear other bytes */
static bool fc_is_w1c(hwaddr addr)
{
    return addr == A_ESR1 || addr == A_IFLAG1 || addr == A_IFLAG2;
}

static uint64_t fc_read(void *opaque, hwaddr addr, unsigned size)
{
    MPC5744PFlexCANState *s = opaque;
    hwaddr reg = addr & ~3;
    uint32_t val = fc_read32(s, reg);
    unsigned shift = 8 * (4 - size - (addr & 3));

    /* After the value: a read that locks shows the buffer as it was */
    if (reg == A_TIMER) {
        fc_lock(s, -1);
    } else if (reg >= A_MB && reg < A_MB_END && (reg & 0xc) == 0) {
        fc_lock(s, (reg - A_MB) / 16);
    }
    return (val >> shift) & MAKE_64BIT_MASK(0, 8 * size);
}

static void fc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    MPC5744PFlexCANState *s = opaque;
    hwaddr reg = addr & ~3;

    if (size != 4) {
        unsigned shift = 8 * (4 - size - (addr & 3));
        uint32_t mask = MAKE_64BIT_MASK(0, 8 * size) << shift;
        uint32_t old = fc_is_w1c(reg) ? 0 : fc_read32(s, reg);

        val = (old & ~mask) | ((val << shift) & mask);
    }
    fc_write32(s, reg, val);
}

static const MemoryRegionOps fc_ops = {
    .read = fc_read,
    .write = fc_write,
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

static bool fc_can_receive(CanBusClientState *client)
{
    MPC5744PFlexCANState *s = container_of(client, MPC5744PFlexCANState,
                                           bus_client);

    return fc_running(s);
}

static ssize_t fc_receive(CanBusClientState *client,
                          const qemu_can_frame *frames, size_t frames_cnt)
{
    MPC5744PFlexCANState *s = container_of(client, MPC5744PFlexCANState,
                                           bus_client);
    size_t i;

    if (!fc_running(s)) {
        return 0;
    }
    if (!s->rx_routed) {
        /* CAN Rx comes from no pad: the frames are lost */
        return frames_cnt;
    }
    for (i = 0; i < frames_cnt; i++) {
        if (frames[i].can_id & QEMU_CAN_ERR_FLAG ||
            frames[i].flags & QEMU_CAN_FRMF_TYPE_FD) {
            continue;
        }
        if (s->rx_len == MPC5744P_FLEXCAN_RX_QUEUE) {
            /* More than the bus could carry meanwhile: the newest is lost */
            trace_mpc5744p_flexcan_rx_lost(frames[i].can_id);
            continue;
        }
        s->rx_queue[(s->rx_head + s->rx_len) % MPC5744P_FLEXCAN_RX_QUEUE] =
            frames[i];
        s->rx_len++;
    }
    fc_bus_schedule(s);
    return frames_cnt;
}

static CanBusClientInfo fc_bus_client_info = {
    .can_receive = fc_can_receive,
    .receive = fc_receive,
};

static void fc_reset(DeviceState *dev)
{
    MPC5744PFlexCANState *s = MPC5744P_FLEXCAN(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R(A_MCR)] = MCR_RESET;
    fc_bus_flush(s);
    s->locked = -1;
    s->serviced = 0;
    s->smb_full = false;
    /* The global masks reset to all ones: every identifier bit compares */
    s->regs[R(A_RXMGMASK)] = 0xffffffffu;
    s->regs[R(A_RX14MASK)] = 0xffffffffu;
    s->regs[R(A_RX15MASK)] = 0xffffffffu;
    fc_update_irq(s);
    /* CAN Tx is recessive between frames; the routing is the SIUL2's */
    qemu_set_irq(s->tx, 1);
}

static void fc_set_tx_routed(void *opaque, int n, int level)
{
    MPC5744PFlexCANState *s = opaque;

    s->tx_routed = level;
    fc_tx_pending(s);
    fc_update_irq(s);
}

static void fc_set_rx_routed(void *opaque, int n, int level)
{
    MPC5744PFlexCANState *s = opaque;

    s->rx_routed = level;
    fc_tx_pending(s);
    fc_update_irq(s);
}

static void fc_init(Object *obj)
{
    MPC5744PFlexCANState *s = MPC5744P_FLEXCAN(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &fc_ops, s, TYPE_MPC5744P_FLEXCAN,
                          MPC5744P_FLEXCAN_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    for (i = 0; i < MPC5744P_FLEXCAN_NUM_IRQS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
    /* Routed until a SIUL2 says otherwise */
    s->tx_routed = true;
    s->rx_routed = true;
    qdev_init_gpio_out_named(DEVICE(obj), &s->tx, MPC5744P_FLEXCAN_TX, 1);
    qdev_init_gpio_in_named(DEVICE(obj), fc_set_tx_routed,
                            MPC5744P_FLEXCAN_TX_ROUTED, 1);
    qdev_init_gpio_in_named(DEVICE(obj), fc_set_rx_routed,
                            MPC5744P_FLEXCAN_RX_ROUTED, 1);
}

static void fc_realize(DeviceState *dev, Error **errp)
{
    MPC5744PFlexCANState *s = MPC5744P_FLEXCAN(dev);

    s->bus_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fc_bus_timer, s);
    if (s->canbus) {
        s->bus_client.info = &fc_bus_client_info;
        if (can_bus_insert_client(s->canbus, &s->bus_client) < 0) {
            error_setg(errp, "%s: cannot connect to the CAN bus",
                       TYPE_MPC5744P_FLEXCAN);
        }
    }
}

static const VMStateDescription vmstate_fc_frame = {
    .name = TYPE_MPC5744P_FLEXCAN "/frame",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(can_id, qemu_can_frame),
        VMSTATE_UINT8(can_dlc, qemu_can_frame),
        VMSTATE_UINT8(flags, qemu_can_frame),
        VMSTATE_UINT8_SUB_ARRAY(data, qemu_can_frame, 0, 8),  /* not CAN FD */
        VMSTATE_END_OF_LIST()
    },
};

static bool fc_bus_needed(void *opaque)
{
    MPC5744PFlexCANState *s = opaque;

    return s->rx_len > 0;
}

static int fc_bus_post_load(void *opaque, int version_id)
{
    MPC5744PFlexCANState *s = opaque;

    return s->rx_head < MPC5744P_FLEXCAN_RX_QUEUE &&
           s->rx_len <= MPC5744P_FLEXCAN_RX_QUEUE ? 0 : -EINVAL;
}

/* Only while frames are on their way: a stream without it has none */
static const VMStateDescription vmstate_fc_bus = {
    .name = TYPE_MPC5744P_FLEXCAN "/bus",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = fc_bus_needed,
    .post_load = fc_bus_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(rx_queue, MPC5744PFlexCANState,
                             MPC5744P_FLEXCAN_RX_QUEUE, 1, vmstate_fc_frame,
                             qemu_can_frame),
        VMSTATE_UINT32(rx_head, MPC5744PFlexCANState),
        VMSTATE_UINT32(rx_len, MPC5744PFlexCANState),
        VMSTATE_INT64(bus_free, MPC5744PFlexCANState),
        VMSTATE_TIMER_PTR(bus_timer, MPC5744PFlexCANState),
        VMSTATE_END_OF_LIST()
    },
};

static int fc_lock_post_load(void *opaque, int version_id)
{
    MPC5744PFlexCANState *s = opaque;

    return s->locked >= -1 && s->locked < MPC5744P_FLEXCAN_NUM_MB &&
           s->smb_skip >= -1 && s->smb_skip < MPC5744P_FLEXCAN_NUM_MB
           ? 0 : -EINVAL;
}

static const VMStateDescription vmstate_fc_lock = {
    .name = TYPE_MPC5744P_FLEXCAN "/lock",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fc_lock_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(locked, MPC5744PFlexCANState),
        VMSTATE_UINT64(serviced, MPC5744PFlexCANState),
        VMSTATE_BOOL(smb_full, MPC5744PFlexCANState),
        VMSTATE_INT32(smb_skip, MPC5744PFlexCANState),
        VMSTATE_STRUCT(smb, MPC5744PFlexCANState, 1, vmstate_fc_frame,
                       qemu_can_frame),
        VMSTATE_END_OF_LIST()
    },
};

static int fc_pre_load(void *opaque)
{
    MPC5744PFlexCANState *s = opaque;

    /* What was on its way before the load is not in the loaded machine */
    fc_bus_flush(s);
    /*
     * A stream from before locking was modelled has no lock state: its
     * full buffers count as read, so the next frame is no overrun.
     */
    s->locked = -1;
    s->serviced = ~0ull;
    s->smb_full = false;
    s->smb_skip = -1;
    return 0;
}

static const VMStateDescription vmstate_fc = {
    .name = TYPE_MPC5744P_FLEXCAN,
    .version_id = 2,
    .minimum_version_id = 2,
    .pre_load = fc_pre_load,
    .subsections = (const VMStateDescription * const []) {
        &vmstate_fc_bus,
        &vmstate_fc_lock,
        NULL
    },
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, MPC5744PFlexCANState,
                             MPC5744P_FLEXCAN_NUM_REGS),
        VMSTATE_BOOL(tx_routed, MPC5744PFlexCANState),
        VMSTATE_BOOL(rx_routed, MPC5744PFlexCANState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property fc_properties[] = {
    DEFINE_PROP_LINK("canbus", MPC5744PFlexCANState, canbus, TYPE_CAN_BUS,
                     CanBusState *),
};

static void fc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "MPC5744P FlexCAN (e200 fork)";
    dc->realize = fc_realize;
    dc->vmsd = &vmstate_fc;
    device_class_set_legacy_reset(dc, fc_reset);
    device_class_set_props(dc, fc_properties);
}

static const TypeInfo fc_info = {
    .name          = TYPE_MPC5744P_FLEXCAN,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MPC5744PFlexCANState),
    .instance_init = fc_init,
    .class_init    = fc_class_init,
};

static void fc_register_types(void)
{
    type_register_static(&fc_info);
}

type_init(fc_register_types)
