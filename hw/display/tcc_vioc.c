/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TCC803x VIOC register model, fixed offline conversion and RGB scanout.
 * Progressive display timing runs from a fixed pixel clock (VIOC_INPUT_CLOCK_HZ).
 *
 * Ported from a model published under the same licence; its register
 * knowledge is kept intact.
 */
#ifdef TCC_VIOC_STANDALONE
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#else
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ui/console.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/atomic.h"
#endif

#include "tcc-vioc-map.h"

typedef struct TccVIOCRegs {
    /* Group 0 retains its original migration fields. Groups 1-3 are indexed
     * by group - 1 and have independent select/mask maps. */
    uint32_t mask[3], select[3];
    uint32_t mask_123[3][3], select_123[3][3];
    uint32_t disp_mask[3], disp_status[3];
    uint32_t wdma_mask[9], wdma_status[9];
    uint32_t wdma_high_mask[3], wdma_high_status[3];
    uint32_t vin[4];
    uint32_t rdma_words[0x1200 / 4];
    uint32_t disp_words[0x300 / 4];
    uint32_t wdma_words[0x900 / 4];
    uint32_t wdma_high_words[0x300 / 4];
    uint32_t vin_words[0x4000 / 4];
    /* Display LUT at 0x9000 (DT vioc_lut@12009000, 0x800 bytes). The video
     * IE stack programs gamma/brightness tables here in
     * tcc_set_lut_table/init_tcc_video_ie; plain RW round-trips, scanout
     * keeps showing the uncorrected framebuffer. */
    uint32_t lut_words[0x800 / 4];
    uint32_t wmix_words[7][0x6c / 4];
    uint32_t wmix_mpat[7][3];
    uint32_t sc_words[8][0x20 / 4];
    uint32_t sc_path[9];
    uint32_t cfg_words[0x100 / 4 + 0x300 / 4 + 0x100 / 4];
    uint32_t outcfg;
    uint32_t cfg_misc[2];
    /* VIOC_CFG per-RDMA mixer-connect word (0xA03C). The video stack
     * reads it in tca_get_MC_Connect_to_RDMA to route an RDMA channel;
     * no DT-described reset or update semantics attach to it, so plain
     * RW round-trips (initial 0 = default routing). */
    uint32_t cfg_03c;
    /* VIOC_CFG MISC0/MISC1 scratch (0xA040/0xA084). The video stack
     * RMWs MISC1 bit 23 in vioc_config_stop_req (config-update stop
     * latch); the model applies CFG writes immediately, so the latch
     * is functionally a no-op and plain RW round-trips correctly. */
    /* VIOC soft-reset banks, indexed by (addr - 0xA0D4) / 4 for the
     * 0xA0D4/0xA0D8/0xA0DC triple plus storage for 0xA12C (SC reset)
     * and 0xA1A0 (PWDN3). Bank assignment is DT ground truth (guest
     * dtb: RDMA nodes -> rst 0xA0D8, WDMA0-8/WMIX nodes -> rst 0xA0DC,
     * SC nodes -> rst 0xA12C): 0xA0D8 resets the 18 RDMA channels,
     * 0xA0DC resets 9 WDMA + 7 WMIX, and 0xA12C resets the eight scaler
     * banks. 0xA0D4 has no DT user; it keeps the legacy RDMA-bank
     * behavior (harmless). */
    uint32_t softreset[5];
    /* SWR4 at 0xA1A4 resets WDMA9-11 through bits 0-2. */
    uint32_t swr4;
    /* One outstanding scanout-RDMA disable completion per channel (0-11). */
    uint32_t rdma_disable_pending;
} TccVIOCRegs;

#define VIOC_RDMA_IEN (1u << 28)
#define VIOC_RDMA_SDEOF (1u << 19)
#define VIOC_RDMA_UPD (1u << 16)
#define VIOC_RDMA_UPDD (1u << 3)

static void vioc_rdma_reset(TccVIOCRegs *s, unsigned channel)
{
    uint32_t *rdma = &s->rdma_words[channel * 0x40];
    s->rdma_disable_pending &= ~(1u << channel);
    memset(rdma, 0, 0x100);
    /* Consumers that use DISP vsync can leave local RDMA IRQs masked. */
    rdma[0x2c / 4] = 0x7f;
}

/* CFG source bits are local interrupt outputs, before global masking. */
static uint32_t vioc_sources(const TccVIOCRegs *s, unsigned bank)
{
    uint32_t pending = 0;
    if (bank == 0) {
        for (unsigned i = 0; i < 3; i++) {
            if (s->disp_status[i] & ~s->disp_mask[i] & 0x3f) {
                pending |= 1u << i;
            }
        }
        /* RDMA0-17 use CFG IDs 4-21. STAT is W1C and IRQMSK is active
         * low. Display boundaries latch EOFR and EOFF. */
        for (unsigned i = 0; i < 18; i++) {
            uint32_t stat = s->rdma_words[i * 0x40 + 0x28 / 4] & 0x7f;
            uint32_t msk = s->rdma_words[i * 0x40 + 0x2c / 4] & 0x7f;
            if (stat & ~msk) {
                pending |= 1u << (4 + i);
            }
        }
    }
    if (bank == 1) {
        for (unsigned i = 0; i < 9; i++) {
            if (s->wdma_status[i] & ~s->wdma_mask[i] & 0x1ff) {
                pending |= 1u << i;
            }
        }
    }
    return pending;
}

static uint32_t vioc_group_select(const TccVIOCRegs *s,
                                  unsigned group, unsigned bank)
{
    return group ? s->select_123[group - 1][bank] : s->select[bank];
}

static uint32_t vioc_selected_sources(const TccVIOCRegs *s,
                                      unsigned group, unsigned bank)
{
    uint32_t raw = vioc_sources(s, bank);
    /* Latched event status is visible through both selector modes; no analog
     * synchronization pipeline is modeled. */
    uint32_t synchronized = raw;
    uint32_t select = vioc_group_select(s, group, bank);
    return (raw & ~select) | (synchronized & select);
}

/* stLTIMING encodes each progressive timing component as count - 1.
 * DCLKDIV zero leaves the input unscaled; otherwise the DRM driver divides
 * by 2 * DCLKDIV. Use exact total pixel clocks and round only the final ns.
 * The pixel clock comes from the LVDS PHY's PLL, which is not modelled: this
 * is the clock that refreshes the panel at its 60 Hz with the stock
 * timing, 2162 x 768 clocks a frame. */
#define VIOC_INPUT_CLOCK_HZ (2162ULL * 768 * 60)
#define VIOC_DISP_IREQ_DD 0x10
#define VIOC_NEXT_VSR 0
#define VIOC_NEXT_VSF 1
#define VIOC_NEXT_DD 2

static bool vioc_display_disable_requested(uint32_t old_ctrl, uint32_t new_ctrl)
{
    return (old_ctrl & 1) && !(new_ctrl & 1);
}

static void vioc_rdma_control_write(TccVIOCRegs *s, unsigned channel,
                                    uint32_t old_ctrl, uint32_t new_ctrl)
{
    uint32_t bit = 1u << channel;
    uint32_t *stat = &s->rdma_words[channel * 0x40 + 0x28 / 4];
    if (channel >= 12) {
        return; /* Offline RDMA12-17 have no display disable boundary. */
    }
    if ((old_ctrl & VIOC_RDMA_IEN) && !(new_ctrl & VIOC_RDMA_IEN)) {
        /* A new request supersedes any retained device-EOF indication. */
        *stat &= ~VIOC_RDMA_SDEOF;
        s->rdma_disable_pending |= bit;
    } else if (!(old_ctrl & VIOC_RDMA_IEN) && (new_ctrl & VIOC_RDMA_IEN)) {
        /* Re-enable cancels an outstanding request and retires stale SDEOF. */
        s->rdma_disable_pending &= ~bit;
        *stat &= ~VIOC_RDMA_SDEOF;
    }
}

static uint32_t vioc_display_htotal(const TccVIOCRegs *s, unsigned display)
{
    const uint32_t *disp = &s->disp_words[display * 0x40];
    return (disp[0x0c / 4] & 0x3fff) +
           ((disp[0x0c / 4] >> 16) & 0x1ff) +
           (disp[0x10 / 4] & 0xfff) +
           ((disp[0x10 / 4] >> 16) & 0x1ff) + 4;
}

static uint32_t vioc_display_vtotal(const TccVIOCRegs *s, unsigned display)
{
    const uint32_t *disp = &s->disp_words[display * 0x40];
    return (disp[0x14 / 4] & 0x3fff) +
           ((disp[0x14 / 4] >> 16) & 0x3f) +
           (disp[0x18 / 4] & 0x1ff) +
           ((disp[0x18 / 4] >> 16) & 0x1ff) + 4;
}

static uint64_t vioc_display_ns(const TccVIOCRegs *s, unsigned display,
                                uint32_t lines)
{
    const uint32_t *disp = &s->disp_words[display * 0x40];
    uint32_t divider = disp[0x08 / 4] & 0xff;
    uint64_t clocks = vioc_display_htotal(s, display) * (uint64_t)lines *
                      (divider ? 2 * divider : 1);
    uint64_t seconds = clocks / VIOC_INPUT_CLOCK_HZ;
    uint64_t remainder = clocks % VIOC_INPUT_CLOCK_HZ;
    return seconds * 1000000000ULL +
           (remainder * 1000000000ULL + VIOC_INPUT_CLOCK_HZ / 2) /
           VIOC_INPUT_CLOCK_HZ;
}

static uint64_t vioc_display_period_ns(const TccVIOCRegs *s,
                                       unsigned display)
{
    return vioc_display_ns(s, display, vioc_display_vtotal(s, display));
}

static uint64_t vioc_display_vsync_ns(const TccVIOCRegs *s,
                                      unsigned display)
{
    uint32_t lines = ((s->disp_words[display * 0x40 + 0x14 / 4] >> 16) &
                      0x3f) + 1;
    return vioc_display_ns(s, display, lines);
}

/* Logical progressive VSYNC edges; output polarity and interlace are not
 * modeled. RU and scanout RDMA EOF occur at the VSF register-update boundary.
 * Offline RDMA channels receive no periodic display EOF. */
static void vioc_display_vsr(TccVIOCRegs *s, unsigned display)
{
    if (s->disp_words[display * 0x40] & 1) {
        s->disp_status[display] |= 0x02;
    }
}

static void vioc_display_vsf(TccVIOCRegs *s, unsigned display)
{
    if (!(s->disp_words[display * 0x40] & 1)) {
        return;
    }
    s->disp_status[display] |= 0x0c; /* VSF and RU */
    for (unsigned j = 0; j < 4; j++) {
        unsigned channel = 4 * display + j;
        uint32_t *rdma = &s->rdma_words[channel * 0x40];
        if (rdma[0] & VIOC_RDMA_UPD) {
            /* UPD is one pending request, not an event counter. Publish its
             * completion with this display's register update and consume it. */
            rdma[0] &= ~VIOC_RDMA_UPD;
            rdma[0x28 / 4] |= VIOC_RDMA_UPDD;
        }
        if (s->rdma_disable_pending & (1u << channel)) {
            /* SDEOF is a read-only device status, not a CFG interrupt/W1C
             * source. Retain it until re-enable, reset or a new real request. */
            rdma[0x28 / 4] |= VIOC_RDMA_SDEOF;
            s->rdma_disable_pending &= ~(1u << channel);
        } else if (rdma[0] & VIOC_RDMA_IEN) {
            rdma[0x28 / 4] |= 0x06;
        }
    }
}

static uint32_t vioc_word_mask(const VIOCRegisterMap *map, unsigned count,
                               unsigned offset)
{
    unsigned i;
    for (i = 0; i < count; i++) {
        if (map[i].offset == offset) { return map[i].mask; }
    }
    /* Unnamed words latch independently. The reserved DISP decimal-stride
     * words are unobserved by the surveyed drivers. Storage/read-back is an
     * explicit model choice, not measured silicon behavior. */
    return UINT32_MAX;
}

/* Aligned 32-bit DISP/RDMA/WDMA/VIN storage follows the TOPST TCC803x map.
 * Named words retain documented field masks. Display timing is frame-level.
 * CFG and other blocks outside these windows remain sparse and strict.
 * MASKSET/MASKCLR alias one mask latch. Local DIM/IRQMASK are ordinary RW;
 * local status is W1C. VIN combines RW enables with W1C status bits. */
static bool vioc_access(TccVIOCRegs *s, uint32_t addr,
                        unsigned size, bool write, uint32_t *value)
{
    uint32_t *reg = NULL, bits = UINT32_MAX;
    enum { RW, W1C, SET, CLEAR } kind = RW;
    unsigned i;
    if ((addr == 0xa0d4 || addr == 0xa0d8) && size == 4) {
        unsigned bank = (addr - 0xa0d4) / 4;
        if (!write) { *value = s->softreset[bank]; return true; }
        s->softreset[bank] = *value;
        /* Both 0xA0D4 (legacy) and 0xA0D8 (DT RDMA reset) clear the
         * RDMA channel state for set channel bits. */
        for (i = 0; i < 18; i++) {
            if (*value & (1u << i)) {
                vioc_rdma_reset(s, i);
            }
        }
        return true;
    }
    if (addr == 0xa0dc && size == 4) {
        /* DT WDMA/WMIX reset: bits 0-8 reset WDMA0-8, bits 9-15 reset
         * WMIX0-6 (driver RMWs this in vioc_wdma_swreset /
         * wmixer open; unmapped reads abort the guest with a
         * synchronous external abort). */
        if (!write) { *value = s->softreset[2]; return true; }
        s->softreset[2] = *value;
        for (i = 0; i < 9; i++) {
            if (*value & (1u << i)) {
                memset(&s->wdma_words[i*0x40], 0, 0x100);
                s->wdma_status[i] = s->wdma_mask[i] = 0;
            }
        }
        for (i = 0; i < 7; i++) {
            if (*value & (1u << (i+9))) {
                memset(s->wmix_words[i], 0, sizeof(s->wmix_words[i]));
                memset(s->wmix_mpat[i], 0, sizeof(s->wmix_mpat[i]));
            }
        }
        return true;
    }
    if (addr == 0xa12c && size == 4) {
        /* DT SC reset: bits 16-23 reset SC0-SC7. */
        if (!write) { *value = s->softreset[3]; return true; }
        s->softreset[3] = *value;
        for (i = 0; i < 8; i++) {
            if (*value & (1u << (i + 16))) {
                memset(s->sc_words[i], 0, sizeof(s->sc_words[i]));
            }
        }
        return true;
    }
    if (addr == 0xa1a0 && size == 4) {
        /* PWDN3 has no reset side effect. */
        if (!write) { *value = s->softreset[4]; return true; }
        s->softreset[4] = *value;
        return true;
    }
    if (addr == 0xa1a4 && size == 4) {
        if (!write) { *value = s->swr4; return true; }
        s->swr4 = *value;
        for (i = 0; i < 3; i++) {
            if (*value & (1u << i)) {
                memset(&s->wdma_high_words[i * 0x40], 0, 0x100);
                s->wdma_high_status[i] = s->wdma_high_mask[i] = 0;
            }
        }
        return true;
    }
    if (addr == 0x10020c && size == 4) {
        if (write) { s->outcfg = *value & 0x33333; }
        else { *value = s->outcfg; }
        return true;
    }
    if ((addr == 0xa040 || addr == 0xa084) && size == 4) {
        unsigned idx = addr == 0xa040 ? 0 : 1;
        if (!write) { *value = s->cfg_misc[idx]; return true; }
        s->cfg_misc[idx] = *value;
        return true;
    }
    if (addr == 0xa03c && size == 4) {
        if (!write) { *value = s->cfg_03c; return true; }
        s->cfg_03c = *value;
        return true;
    }
    if (size != 4 || (addr & 3)) {
        return false;
    }
    static const uint16_t sc_path_offsets[] = {
        0xa044, 0xa048, 0xa04c, 0xa050, 0xa054, 0xa0f8, 0xa0fc, 0xa1a8, 0xa1ac,
    };
    for (i = 0; i < sizeof(sc_path_offsets) / sizeof(sc_path_offsets[0]); i++) {
        if (addr == sc_path_offsets[i]) {
            /* EN selects CONNECTED (2) or DISCONNECTED (0). */
            if (write) {
                s->sc_path[i] = (*value & 0x800000ff) |
                                ((*value & (1u << 31)) ? 0x00020000 : 0);
            } else {
                *value = s->sc_path[i];
            }
            return true;
        }
    }
    if (addr < 0x300) {
        reg = &s->disp_words[addr / 4];
        bits = vioc_word_mask(vioc_disp_map,
                             sizeof(vioc_disp_map) / sizeof(vioc_disp_map[0]),
                             addr % 0x100);
    } else if (addr >= 0x400 && addr < 0x1600) {
        unsigned offset = (addr - 0x400) % 0x100;
        reg = &s->rdma_words[(addr - 0x400) / 4];
        bits = vioc_word_mask(vioc_rdma_map,
                             sizeof(vioc_rdma_map) / sizeof(vioc_rdma_map[0]), offset);
        if (write && offset == 0) {
            vioc_rdma_control_write(s, (addr - 0x400) / 0x100,
                                    *reg, *value & bits);
        }
        if (offset == 0x28) { kind = W1C; bits = 0x7f; }
    } else if (addr >= 0x1800 && addr < 0x1f00 &&
               (addr & 0xff) <= 0x6c) {
        /* Vendor structures_display.h: WMIX control, size, background,
         * positions, chroma keys, alpha words and ROP patterns. No mixer
         * activity. Offset 0x0c is plain RW storage (stock
         * test_registers probes 0x1d0c); 0x38 is W1C, 0x3c masked. */
        unsigned offset = addr & 0xff;
        unsigned bank = (addr - 0x1800) / 0x100;
        if (offset == 0x4c || offset == 0x5c || offset == 0x6c) {
            reg = &s->wmix_mpat[bank][(offset - 0x4c) / 0x10];
            bits = 0x00ffffff;
        } else {
            reg = &s->wmix_words[bank][offset / 4];
        }
        if (offset == 0x38) { kind = W1C; bits = 0x1f; }
        if (offset == 0x3c) { bits = 0x1f; }
    } else if (addr >= 0x2000 && addr < 0x2800 && (addr & 0xff) < 0x20) {
        /* SC0-SC7 control, source/destination/output geometry and local
         * interrupt words. The SC1 writeback route uses this geometry when
         * WDMA4 starts a transfer. */
        unsigned offset = addr & 0xff;
        reg = &s->sc_words[(addr - 0x2000) / 0x100][offset / 4];
        if (offset == 0) { bits = 0xc0010001; }
        if (offset == 8 || offset == 0x0c || offset == 0x10 || offset == 0x14) {
            bits = 0x1fff1fff;
        }
        if (offset == 0x18) { kind = W1C; bits = 0x0f; }
        if (offset == 0x1c) { bits = 0x0f; }
    } else if (addr >= 0x2800 && addr < 0x3100) {
        unsigned offset = addr & 0xff;
        if (write && offset == 0 && *value == 0x3ff) {
            /* Stock bootloader interrupt initialization (observed on V016 image) writes the all-masked value
             * to WDMACTRL, including its reserved bits. Honor that mask
             * request so a bootloader EOF cannot hold the shared IRQ high. */
            s->wdma_mask[(addr - 0x2800) / 0x100] = 0x1ff;
        }
        reg = &s->wdma_words[(addr - 0x2800) / 4];
        bits = vioc_word_mask(vioc_wdma_map,
                             sizeof(vioc_wdma_map) / sizeof(vioc_wdma_map[0]),
                             (addr - 0x2800) % 0x100);
    } else if (addr >= 0x14000 && addr < 0x14300) {
        unsigned offset = addr & 0xff;
        if (write && offset == 0 && *value == 0x3ff) {
            s->wdma_high_mask[(addr - 0x14000) / 0x100] = 0x1ff;
        }
        reg = &s->wdma_high_words[(addr - 0x14000) / 4];
        bits = vioc_word_mask(vioc_wdma_map,
                             sizeof(vioc_wdma_map) / sizeof(vioc_wdma_map[0]),
                             offset);
    } else if (addr >= 0x9000 && addr < 0x9800) {
        /* DT ground truth: vioc_lut@12009000, 0x800 bytes of table data.
         * No narrower field mask is documented; full 32-bit RW storage. */
        reg = &s->lut_words[(addr - 0x9000) / 4];
    } else if (addr >= 0x4000 && addr < 0x8000) {
        unsigned offset = (addr - 0x4000) % 0x1000;
        reg = &s->vin_words[(addr - 0x4000) / 4];
        bits = vioc_word_mask(vioc_vin_map,
                             sizeof(vioc_vin_map) / sizeof(vioc_vin_map[0]), offset);
        if (offset >= 0x28 && offset <= 0x38) {
            /* Read-only input monitor values remain zero without video. */
            if (!write) { *value = 0; }
            return true;
        }
        if (offset == 0x24) {
            /* Monitor-clear strobe; all monitor values are already zero. */
            if (!write) { *value = 0; }
            return true;
        }
    }
    for (i = 0; i < 3; i++) {
        if (addr == 0xa000 + 4*i || addr == 0xa010 + 4*i) {
            if (write) { return false; }
            *value = vioc_sources(s, i); /* Frame-level synchronization. */
            return true;
        }
        if (addr == 0x50 + 0x100*i) {
            reg = &s->disp_status[i]; bits = 0x3f; kind = W1C;
        }
        if (addr == 0x54 + 0x100*i) { reg = &s->disp_mask[i]; bits = 0x3f; }
    }
    /* TCC803x CFG has four independent 0x30-byte output-group maps. */
    for (i = 0; i < 4; i++) {
        for (unsigned bank = 0; bank < 3; bank++) {
            uint32_t base = 0xa400 + 0x30 * i;
            if (addr == base + 4 * bank) {
                reg = i ? &s->select_123[i - 1][bank] : &s->select[bank];
            }
            if (addr == base + 0x10 + 4 * bank) {
                reg = i ? &s->mask_123[i - 1][bank] : &s->mask[bank];
                kind = SET;
            }
            if (addr == base + 0x20 + 4 * bank) {
                reg = i ? &s->mask_123[i - 1][bank] : &s->mask[bank];
                kind = CLEAR;
            }
        }
    }
    for (i = 0; i < 9; i++) {
        if (addr == 0x2840 + 0x100*i) {
            reg = &s->wdma_status[i]; bits = 0x1ff; kind = W1C;
        }
        if (addr == 0x2844 + 0x100*i) { reg = &s->wdma_mask[i]; bits = 0x1ff; }
    }
    for (i = 0; i < 3; i++) {
        if (addr == 0x14040 + 0x100*i) {
            reg = &s->wdma_high_status[i]; bits = 0x1ff; kind = W1C;
        }
        if (addr == 0x14044 + 0x100*i) {
            reg = &s->wdma_high_mask[i]; bits = 0x1ff;
        }
    }
    for (i = 0; i < 4; i++) {
        if (addr == 0x4060 + 0x1000*i) {
            if (write) {
                s->vin[i] = (s->vin[i] & 0xf & ~*value) | (*value & 0x800f0000);
            } else {
                *value = s->vin[i];
            }
            return true;
        }
    }
    /* CM4 early-display setup also uses these configuration windows. Named
     * registers above retain their specialized behavior; the remaining words
     * are independent RW storage and reset to zero. */
    if (!reg && addr >= 0xa000 && addr < 0xa100 && addr != 0xa020) {
        reg = &s->cfg_words[(addr - 0xa000) / 4];
    }
    if (!reg && addr >= 0xd000 && addr < 0xd300) {
        reg = &s->cfg_words[0x40 + (addr - 0xd000) / 4];
    }
    if (!reg && addr >= 0x3b00 && addr < 0x3c00) {
        reg = &s->cfg_words[0x100 + (addr - 0x3b00) / 4];
    }
    if (!reg) { return false; }
    if (!write) { *value = *reg; return true; }
    switch (kind) {
    case RW: *reg = *value & bits; break;
    case W1C: *reg &= ~(*value & bits); break;
    case SET: *reg |= *value; break;
    case CLEAR: *reg &= ~*value; break;
    }
    return true;
}

#ifndef TCC_VIOC_STANDALONE
#include "hw/display/tcc-vioc.h"
#define TYPE_TCC_VIOC "tcc-vioc"
OBJECT_DECLARE_SIMPLE_TYPE(TccVIOCState, TCC_VIOC)
struct TccVIOCState {
    SysBusDevice parent_obj;
    MemoryRegion backing, regs, outcfg;
    QemuConsole *console;
    qemu_irq irq[4];
    TccVIOCRegs r;
    /* Host console scanout uses DISP0's active register bank. Offline
     * conversions continue to use their independently programmed channels. */
    uint32_t scanout_rdma[4][8];
    uint32_t scanout_ovp;
    QemuMutex *framebuffer_lock;
    /* Keep display 0 on the legacy migration field. Each timer alternates
     * between VSR and VSF; deadline is the next event's virtual-clock time. */
    QEMUTimer *frame_timer;
    QEMUTimer *frame_timer_12[2];
    uint8_t display_next_event[3];
    int64_t display_deadline[3];
    QEMUTimer *wdma_timer;
    QEMUTimer *scaler_wdma_timer;
    uint64_t diagnostic_tick_count;
    bool diagnostic_last_enabled;
};

static QEMUTimer *vioc_display_timer(TccVIOCState *s, unsigned display)
{
    return display ? s->frame_timer_12[display - 1] : s->frame_timer;
}

static void vioc_update_irq(TccVIOCState *s)
{
    uint32_t sources[3];

    for (unsigned i = 0; i < 3; i++) {
        sources[i] = vioc_selected_sources(&s->r, 0, i);
    }

    /* Raw and synchronized selectors see the same latched sources. */
    for (unsigned group = 0; group < 4; group++) {
        bool level = false;
        for (unsigned bank = 0; bank < 3; bank++) {
            uint32_t mask = group ? s->r.mask_123[group - 1][bank] :
                                    s->r.mask[bank];
            level |= (sources[bank] & ~mask) != 0;
        }
        qemu_set_irq(s->irq[group], level);
    }
}

static void vioc_schedule_display(TccVIOCState *s, unsigned display)
{
    QEMUTimer *timer = vioc_display_timer(s, display);
    if (!(s->r.disp_words[display * 0x40] & 1) &&
        s->display_next_event[display] == VIOC_NEXT_DD &&
        s->display_deadline[display] > 0) {
        /* A disabled timing/control rewrite does not restart an already
         * requested shutdown. Re-enabling takes the ordinary path below and
         * cancels that phase; a later disable starts a new request. */
        timer_mod(timer, s->display_deadline[display]);
        return;
    }
    timer_del(timer);
    s->display_next_event[display] = VIOC_NEXT_VSR;
    s->display_deadline[display] = 0;
    if (s->r.disp_words[display * 0x40] & 1) {
        s->display_deadline[display] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                       vioc_display_period_ns(&s->r, display);
        timer_mod(timer, s->display_deadline[display]);
    }
}

static void vioc_disable_display(TccVIOCState *s, unsigned display)
{
    QEMUTimer *timer = vioc_display_timer(s, display);
    if (s->display_next_event[display] > VIOC_NEXT_VSF ||
        s->display_deadline[display] <= 0) {
        /* An enabled display normally always has a deadline. Retain a bounded
         * frame boundary even if an old/invalid migrated state did not. */
        s->display_deadline[display] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                       vioc_display_period_ns(&s->r, display);
    }
    /* vioc_disp.c clears LEN and then polls DSTATUS.DD. Reuse the already
     * programmed next VSR/VSF deadline as the logical shutdown boundary, but
     * replace that sync callback so no VSR/VSF/RU/RDMA EOF is emitted for the
     * disabled display. DD is a one-shot phase on the same per-display timer. */
    s->display_next_event[display] = VIOC_NEXT_DD;
    timer_mod(timer, s->display_deadline[display]);
}

static void vioc_present(TccVIOCState *s, uint32_t rdma[4][8], uint32_t ovp);

static void vioc_present_vblank(TccVIOCState *s)
{
    for (unsigned i = 0; i < 4; i++) {
        const uint32_t *rdma = &s->r.rdma_words[i * 0x40];
        if (rdma[0] & VIOC_RDMA_UPD) {
            memcpy(s->scanout_rdma[i], rdma, sizeof(s->scanout_rdma[i]));
        }
        if (!(rdma[0] & VIOC_RDMA_IEN)) {
            s->scanout_rdma[i][0] &= ~VIOC_RDMA_IEN;
        }
    }
    s->scanout_ovp = s->r.wmix_words[0][0];
    /* Snapshot pixels before RU wakes the guest. The old buffer can be
     * reused as soon as the driver observes that the address was latched. */
    vioc_present(s, s->scanout_rdma, s->scanout_ovp);
}

static void vioc_display_tick(TccVIOCState *s, unsigned display)
{
    bool enabled = false;
    for (unsigned i = 0; i < 3; i++) {
        enabled |= (s->r.disp_words[i * 0x40] & 1) != 0;
    }
    if (enabled != s->diagnostic_last_enabled) {
        qemu_log_mask(LOG_UNIMP, "tcc-vioc-frame: t=%" PRIu64 " enabled=%d\n",
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), enabled);
        s->diagnostic_last_enabled = enabled;
    }
    if (s->display_next_event[display] == VIOC_NEXT_DD) {
        s->display_next_event[display] = VIOC_NEXT_VSR;
        s->display_deadline[display] = 0;
        if (s->r.disp_words[display * 0x40] & 1) {
            /* Defensive only: re-enable normally cancels this timer phase. */
            vioc_schedule_display(s, display);
            vioc_update_irq(s);
            return;
        }
        s->r.disp_status[display] |= VIOC_DISP_IREQ_DD;
        vioc_update_irq(s);
        return; /* Expired one-shot: no following sync event or duplicate DD. */
    }
    if (!(s->r.disp_words[display * 0x40] & 1)) {
        s->display_next_event[display] = VIOC_NEXT_VSR;
        s->display_deadline[display] = 0;
        vioc_update_irq(s);
        return;
    }

    uint64_t period = vioc_display_period_ns(&s->r, display);
    uint64_t vsync = vioc_display_vsync_ns(&s->r, display);
    int64_t late = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                   s->display_deadline[display];
    if (late > 0 && (uint64_t)late / period > 1) {
        /* Missed frames latch the same status bits. Retain a full overdue
         * period so both edges and any pending RDMA update are processed,
         * without replaying every elapsed frame under the BQL. */
        s->display_deadline[display] += ((uint64_t)late / period - 1) * period;
    }
    if (s->display_next_event[display] == VIOC_NEXT_VSF) {
        if (display == 0) {
            vioc_present_vblank(s);
        }
        vioc_display_vsf(&s->r, display);
        s->display_next_event[display] = VIOC_NEXT_VSR;
        s->display_deadline[display] += period - vsync;
    } else {
        vioc_display_vsr(&s->r, display);
        s->display_next_event[display] = VIOC_NEXT_VSF;
        s->display_deadline[display] += vsync;
        if (++s->diagnostic_tick_count % 600 == 0) {
            qemu_log_mask(LOG_UNIMP,
                          "tcc-vioc-frame: t=%" PRIu64 " tick=%" PRIu64
                          " status=%x/%x/%x mask=%x/%x/%x\n",
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                          s->diagnostic_tick_count,
                          s->r.disp_status[0], s->r.disp_status[1],
                          s->r.disp_status[2], s->r.mask[0], s->r.mask[1],
                          s->r.mask[2]);
        }
    }
    timer_mod(vioc_display_timer(s, display), s->display_deadline[display]);
    vioc_update_irq(s);
}

static void vioc_frame_tick(void *opaque)
{
    vioc_display_tick(opaque, 0);
}

static void vioc_frame1_tick(void *opaque)
{
    vioc_display_tick(opaque, 1);
}

static void vioc_frame2_tick(void *opaque)
{
    vioc_display_tick(opaque, 2);
}

static uint8_t vioc_clamp(int value) { return MIN(255, MAX(0, value)); }

static void vioc_yuv_to_rgb(int yy, int cb, int cr, uint8_t *out)
{
    out[0] = vioc_clamp(yy + ((116130*cb) >> 16));
    out[1] = vioc_clamp(yy - ((22554*cb + 46802*cr) >> 16));
    out[2] = vioc_clamp(yy + ((91881*cr) >> 16));
    out[3] = 0xff;
}

/* LK's fixed default offline path: RDMA13 -> WMIX3 -> WDMA3. Other
 * routes and blending remain unsupported. Complete only real DMA writes.
 * RDMA format 21 is planar YUV444. Formats 28/29 are NV12/NV21: one
 * full-width Y plane and one full-width interleaved chroma plane,
 * subsampled 2x in each direction (vioc_global.h and tccfb_ioctrl.h). */
static bool vioc_convert(TccVIOCState *s)
{
    uint32_t *r = &s->r.rdma_words[13*0x40];
    uint32_t *w = &s->r.wdma_words[3*0x40];
    unsigned width = w[2] & 0x1fff, height = (w[2] >> 16) & 0x1fff;
    unsigned ys = r[0x1c/4] & 0xffff, cs = r[0x1c/4] >> 16;
    unsigned stride = w[0x1c/4] & 0xffff;
    unsigned format = r[0] & 31;
    unsigned wformat = w[0] & 31;
    bool interleaved = format == 28 || format == 29;
    bool to_rgb = (w[0] & (1 << 17)) != 0;
    unsigned dcs = w[0x1c/4] >> 16;
    if ((r[0] & 0x10000000) == 0 || (format != 21 && !interleaved) ||
        (to_rgb && wformat != 12) ||
        (!to_rgb && (!interleaved || wformat != format)) ||
        !width || !height || width > 4096 || height > 4096 ||
        ys < width || cs < width ||
        (to_rgb && stride < width*4) ||
        (!to_rgb && (stride < width || dcs < width)) ||
        (interleaved && ((width | height) & 1))) { return false; }
    uint8_t *planes = g_malloc(width*3), *out = g_malloc(width*4);
    bool ok = true;
    for (unsigned y = 0; y < height && ok; y++) {
        if (interleaved && !to_rgb) {
            /* Straight NV12/NV21 copy: preserve the interleaved plane and
             * chroma order. This is the Android video writeback path. */
            if (dma_memory_read(&address_space_memory,
                                (uint64_t)r[0x0c/4] + y*ys,
                                planes, width,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
                dma_memory_read(&address_space_memory,
                                (uint64_t)r[0x14/4] + (y/2)*cs,
                                planes + width, width,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
                dma_memory_write(&address_space_memory,
                                 (uint64_t)w[3] + y*stride,
                                 planes, width,
                                 MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
                dma_memory_write(&address_space_memory,
                                 (uint64_t)w[5] + (y/2)*dcs,
                                 planes + width, width,
                                 MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                ok = false;
            }
            continue;
        }
        if (interleaved) {
            if (dma_memory_read(&address_space_memory,
                                (uint64_t)r[0x0c/4] + y*ys,
                                planes, width,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
                dma_memory_read(&address_space_memory,
                                (uint64_t)r[0x14/4] + (y/2)*cs,
                                planes + width, width,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                ok = false;
                break;
            }
            for (unsigned x = 0; x < width; x++) {
                int cb = planes[width + 2*(x/2) +
                                (format == 29 ? 1 : 0)] - 128;
                int cr = planes[width + 2*(x/2) +
                                (format == 29 ? 0 : 1)] - 128;
                vioc_yuv_to_rgb(planes[x], cb, cr, out + 4*x);
            }
        } else {
            for (unsigned i = 0; i < 3; i++) {
                unsigned off = i == 0 ? 0x0c : i == 1 ? 0x14 : 0x18;
                if (dma_memory_read(&address_space_memory,
                                    (uint64_t)r[off/4] + y*(i ? cs : ys),
                                    planes + width*i, width,
                                    MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                    ok = false;
                    break;
                }
            }
            if (!ok) { break; }
            for (unsigned x = 0; x < width; x++) {
                vioc_yuv_to_rgb(planes[x], planes[width+x]-128,
                                planes[width*2+x]-128, out + 4*x);
            }
        }
        ok = dma_memory_write(&address_space_memory,
                              (uint64_t)w[3] + y*stride,
                              out, width*4, MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
    }
    g_free(out); g_free(planes);
    return ok;
}

/* Stock scaler1 path: RDMA15 -> SC1 -> WMIX4 -> WDMA4. WDMA consumes
 * packed YUYV, with vertically upsampled chroma from the NV12 source.
 * Use nearest-neighbor scaling for the programmed destination and crop. */
static bool vioc_scaler_writeback(TccVIOCState *s)
{
    const uint32_t *r = &s->r.rdma_words[15 * 0x40];
    const uint32_t *sc = s->r.sc_words[1];
    const uint32_t *w = &s->r.wdma_words[4 * 0x40];
    unsigned sw = r[2] & 0x1fff, sh = (r[2] >> 16) & 0x1fff;
    unsigned dw = w[2] & 0x1fff, dh = (w[2] >> 16) & 0x1fff;
    unsigned scaled_w = sc[3] & 0x1fff, scaled_h = (sc[3] >> 16) & 0x1fff;
    unsigned xoff = sc[4] & 0x1fff, yoff = (sc[4] >> 16) & 0x1fff;
    unsigned ys = r[7] & 0xffff, cs = r[7] >> 16;
    unsigned ds = w[7] & 0xffff;
    unsigned format = r[0] & 31;

    if ((s->r.sc_path[1] & 0x800000ff) != 0x8000000f ||
        !(r[0] & (1u << 28)) || (format != 28 && format != 29) ||
        (w[0] & 31) != 26 || !sw || !sh || !dw || !dh ||
        ((sw | sh | dw) & 1) || MAX(sw, dw) > 4096 ||
        MAX(sh, dh) > 4096 || ys < sw || cs < sw || ds < dw * 2) {
        return false;
    }
    if (sc[0] & 1) {
        scaled_w = sw;
        scaled_h = sh;
    }
    if (xoff + dw > scaled_w || yoff + dh > scaled_h) {
        return false;
    }

    g_autofree uint8_t *row = g_malloc(2 * sw + 2 * dw);
    uint8_t *uv = row + sw;
    uint8_t *out = uv + sw;
    for (unsigned y = 0; y < dh; y++) {
        unsigned sy = (y + yoff) * sh / scaled_h;
        if (dma_memory_read(&address_space_memory,
                            (uint64_t)r[3] + sy * ys, row, sw,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
            dma_memory_read(&address_space_memory,
                            (uint64_t)r[5] + (sy / 2) * cs, uv, sw,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        for (unsigned x = 0; x < dw; x += 2) {
            unsigned sx0 = (x + xoff) * sw / scaled_w;
            unsigned sx1 = (x + xoff + 1) * sw / scaled_w;
            unsigned chroma = sx0 & ~1u;
            unsigned order = format == 29;
            out[2 * x] = row[sx0];
            out[2 * x + 1] = uv[chroma + order];
            out[2 * x + 2] = row[sx1];
            out[2 * x + 3] = uv[chroma + (1 - order)];
        }
        if (dma_memory_write(&address_space_memory,
                             (uint64_t)w[3] + y * ds, out, dw * 2,
                             MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
    }
    return true;
}

static void vioc_wdma_complete(TccVIOCState *s, unsigned channel)
{
    /* vioc_wdma_set_image clears IRQSTS after enabling the channel. Publish
     * completion after that clear, not synchronously with WDMACTRL. */
    s->r.wdma_status[channel] |= 1u << 5;
    s->r.wdma_words[channel * 0x40] &= ~(1u << 28);
    vioc_update_irq(s);
}

static void vioc_wdma_done(void *opaque)
{
    vioc_wdma_complete(opaque, 3);
}

static void vioc_scaler_wdma_done(void *opaque)
{
    vioc_wdma_complete(opaque, 4);
}

static void vioc_present(TccVIOCState *s, uint32_t rdma[4][8], uint32_t ovp)
{
    /* A GPU writeback already in progress leaves the previous complete
     * frame visible until the next scanout. Never wait under the BQL. */
    if (s->framebuffer_lock && qemu_mutex_trylock(s->framebuffer_lock)) {
        return;
    }
    /* Display0 shows WMIX0 (RDMA0-3). The profile this was captured from
     * uses OVP=24
     * (Image0-Image1-Image2-Image3 bottom to top); other profiles rotate
     * which RDMA is background. Decode background from OVP[4:3] as
     * bg = 3 - (OVP>>3), then remaining layers ascend. The largest valid
     * layer wins so a small video overlay does not shrink the console away
     * from fullscreen UI; ties prefer the topmost (e.g. fullscreen video
     * over fullscreen UI). Scanout accepts linear ARGB8888 and packed YUYV.
     * Invalid RAM spans are skipped without device
     * reads; with no valid layer the prior surface stays. */
    unsigned bg = 3 - ((ovp >> 3) & 3);
    unsigned order[4];
    order[0] = bg;
    unsigned at = 1;
    for (unsigned j = 0; j < 4; j++) {
        if (j != bg) { order[at++] = j; }
    }
    unsigned zrank[4];
    for (unsigned k = 0; k < 4; k++) { zrank[order[k]] = k; }
    unsigned cand[4];
    unsigned ncand = 0;
    for (unsigned i = 0; i < 4; i++) {
        const uint32_t *r = rdma[i];
        unsigned format = r[0] & 31;
        if (!(r[0] & (1u << 28)) || (format != 12 && format != 26)) {
            continue;
        }
        unsigned width = r[2] & 0x1fff, height = (r[2] >> 16) & 0x1fff;
        unsigned stride = r[0x1c / 4] & 0xffff;
        unsigned bpp = format == 12 ? 4 : 2;
        if (!width || !height || width > 4096 || height > 4096 ||
            stride < width * bpp || (format == 26 && (width & 1))) {
            continue;
        }
        cand[ncand++] = i;
    }
    /* Sort by area descending, z-rank descending (topmost first on ties). */
    for (unsigned a = 0; a < ncand; a++) {
        for (unsigned b = a + 1; b < ncand; b++) {
            const uint32_t *ra = rdma[cand[a]];
            const uint32_t *rb = rdma[cand[b]];
            unsigned aa = (ra[2] & 0x1fff) * ((ra[2] >> 16) & 0x1fff);
            unsigned ab = (rb[2] & 0x1fff) * ((rb[2] >> 16) & 0x1fff);
            if (ab > aa ||
                (ab == aa && zrank[cand[b]] > zrank[cand[a]])) {
                unsigned t = cand[a]; cand[a] = cand[b]; cand[b] = t;
            }
        }
    }
    for (unsigned c = 0; c < ncand; c++) {
        unsigned i = cand[c];
        const uint32_t *r = rdma[i];
        unsigned width = r[2] & 0x1fff, height = (r[2] >> 16) & 0x1fff;
        unsigned stride = r[0x1c / 4] & 0xffff;
        bool yuyv = (r[0] & 31) == 26;
        /* Scanout is RAM-only. Validate the complete strided span before
         * changing the surface; an invalid source must neither read MMIO
         * nor show a partial frame. Hold one native RAM mapping per pick. */
        uint64_t span = (uint64_t)(height - 1) * stride + width * (yuyv ? 2 : 4);
        MemoryRegionSection section =
            memory_region_find(get_system_memory(), r[3], span);
        if (!section.mr) { continue; }
        if (!memory_region_is_ram(section.mr) ||
            int128_lt(section.size, int128_make64(span))) {
            memory_region_unref(section.mr);
            continue;
        }
        const uint8_t *pixels =
            (const uint8_t *)memory_region_get_ram_ptr(section.mr) +
            section.offset_within_region;
        bool resized = qemu_console_get_width(s->console, 0) != width ||
                       qemu_console_get_height(s->console, 0) != height;
        if (resized) {
            qemu_console_resize(s->console, width, height);
        }
        DisplaySurface *surface = qemu_console_surface(s->console);
        unsigned first_dirty = height, last_dirty = 0;
        for (unsigned y = 0; y < height; y++) {
            uint8_t *out = surface_data(surface) + y * surface_stride(surface);
            const uint8_t *in = pixels + y * stride;
            if (yuyv) {
                for (unsigned x = 0; x < width; x += 2) {
                    int cb = in[2 * x + 1] - 128;
                    int cr = in[2 * x + 3] - 128;
                    vioc_yuv_to_rgb(in[2 * x], cb, cr, out + 4 * x);
                    vioc_yuv_to_rgb(in[2 * x + 2], cb, cr, out + 4 * x + 4);
                }
            } else {
                /* Skip identical rows before notifying display listeners. */
                if (!resized && memcmp(out, in, width * 4) == 0) {
                    continue;
                }
                memcpy(out, in, width * 4);
            }
            first_dirty = MIN(first_dirty, y);
            last_dirty = y;
        }
        memory_region_unref(section.mr);
        if (first_dirty < height) {
            qemu_console_update(s->console, 0, first_dirty, width,
                                last_dirty - first_dirty + 1);
        }
        break;
    }
    if (s->framebuffer_lock) {
        qemu_mutex_unlock(s->framebuffer_lock);
    }
}

void tcc_vioc_set_framebuffer_lock(DeviceState *vioc, QemuMutex *lock)
{
    TCC_VIOC(vioc)->framebuffer_lock = lock;
}

static bool vioc_gfx_update(void *opaque)
{
    TccVIOCState *s = opaque;
    if (!(s->r.disp_words[0] & 1)) {
        /* The untimed console path also displays the boot splash and
         * supports explicit framebuffer readback while timing is disabled. */
        uint32_t rdma[4][8];
        for (unsigned i = 0; i < 4; i++) {
            memcpy(rdma[i], &s->r.rdma_words[i * 0x40], sizeof(rdma[i]));
        }
        vioc_present(s, rdma, s->r.wmix_words[0][0]);
    }
    return true;
}
static const GraphicHwOps vioc_gfx_ops = { .gfx_update = vioc_gfx_update };
static MemTxResult vioc_read(void *opaque, hwaddr addr, uint64_t *value,
                              unsigned size, MemTxAttrs attrs)
{
    TccVIOCState *s = opaque;
    uint32_t word = 0;

    /*
     * The region is lockless for RDMA status alone: the Cortex-M4's
     * early-camera firmware polls it in a 128K-read timeout loop whenever it
     * stops a layer, and under the BQL every poll stalls the other vCPUs.
     * The word is only ever changed under the BQL.
     */
    if (size == 4 && addr >= 0x400 && addr < 0x1600 &&
        (addr - 0x400) % 0x100 == 0x28) {
        *value = qatomic_read(&s->r.rdma_words[(addr - 0x400) / 4]);
        return MEMTX_OK;
    }
    BQL_LOCK_GUARD();
    if (!vioc_access(&s->r, addr, size, false, &word)) {
        qemu_log_mask(LOG_UNIMP, "tcc-vioc: unsupported read 0x%" HWADDR_PRIx "\n", addr);
        return MEMTX_ERROR;
    }
    *value = word;
    return MEMTX_OK;
}
static MemTxResult vioc_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size, MemTxAttrs attrs)
{
    TccVIOCState *s = opaque;
    uint32_t word = value;
    unsigned display = addr / 0x100;
    BQL_LOCK_GUARD();
    unsigned offset = addr % 0x100;
    bool display_timing = display < 3 &&
                          (offset == 0 || (offset >= 0x08 && offset <= 0x18));
    uint32_t old_timing = 0;

    if (display_timing) {
        old_timing = s->r.disp_words[addr / 4];
    }
    if (!vioc_access(&s->r, addr, size, true, &word)) {
        qemu_log_mask(LOG_UNIMP, "tcc-vioc: unsupported write 0x%" HWADDR_PRIx "\n", addr);
        return MEMTX_ERROR;
    }
    if (addr == 0xa0d8) {
        for (unsigned i = 0; i < 4; i++) {
            if (word & (1u << i)) {
                memset(s->scanout_rdma[i], 0, sizeof(s->scanout_rdma[i]));
            }
        }
    }
    if (addr == 0x2b00) {
        timer_del(s->wdma_timer);
        if (word & (1u << 28)) {
            if (vioc_convert(s)) {
                timer_mod(s->wdma_timer,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
            } else {
                uint32_t *rdma = &s->r.rdma_words[13 * 0x40];
                uint32_t *wdma = &s->r.wdma_words[3 * 0x40];
                qemu_log_mask(LOG_UNIMP,
                              "tcc-vioc: WDMA3 failed: RDMA13 ctrl=%08x "
                              "size=%08x stride=%08x, WDMA3 ctrl=%08x "
                              "size=%08x stride=%08x\n",
                              rdma[0], rdma[2], rdma[7],
                              wdma[0], wdma[2], wdma[7]);
            }
        }
    }
    if (addr == 0xa0dc && (word & (1u << 3))) {
        timer_del(s->wdma_timer);
    }
    if (addr == 0x2c00) {
        timer_del(s->scaler_wdma_timer);
        if (word & (1u << 28)) {
            if (vioc_scaler_writeback(s)) {
                timer_mod(s->scaler_wdma_timer,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
            } else {
                qemu_log_mask(LOG_UNIMP, "tcc-vioc: unsupported WDMA4 conversion\n");
            }
        }
    }
    if (addr == 0xa0dc && (word & (1u << 4))) {
        timer_del(s->scaler_wdma_timer);
    }
    if (display_timing) {
        uint32_t new_timing = s->r.disp_words[addr / 4];
        if (!offset && vioc_display_disable_requested(old_timing, new_timing)) {
            vioc_disable_display(s, display);
        } else if ((old_timing ^ new_timing) & (offset ? UINT32_MAX : 1)) {
            /* Framebuffer commits can rewrite DCTRL every frame. An
             * unchanged LEN does not restart the running scanout. */
            vioc_schedule_display(s, display);
        }
    }
    vioc_update_irq(s);
    return MEMTX_OK;
}
/* The upstream fast lockless u32 read path is not in this tree: these
 * registers are read under the BQL like any other. */
static const MemoryRegionOps vioc_ops = {
    .read_with_attrs = vioc_read, .write_with_attrs = vioc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static void vioc_reset(DeviceState *dev)
{
    TccVIOCState *s = TCC_VIOC(dev);
    timer_del(s->frame_timer);
    for (unsigned i = 0; i < 2; i++) {
        timer_del(s->frame_timer_12[i]);
    }
    memset(s->display_next_event, 0, sizeof(s->display_next_event));
    memset(s->display_deadline, 0, sizeof(s->display_deadline));
    timer_del(s->wdma_timer);
    timer_del(s->scaler_wdma_timer);
    s->diagnostic_tick_count = 0;
    s->diagnostic_last_enabled = false;
    memset(s->scanout_rdma, 0, sizeof(s->scanout_rdma));
    s->scanout_ovp = 0;
    memset(&s->r, 0, sizeof(s->r));
    /* Every group's three IRQMASKSET words reset to all ones. Local status
     * remains visible while its output IRQ is masked. */
    for (unsigned i = 0; i < 3; i++) {
        s->r.mask[i] = UINT32_MAX;
        for (unsigned bank = 0; bank < 3; bank++) {
            s->r.mask_123[i][bank] = UINT32_MAX;
        }
    }
    for (unsigned i = 0; i < 18; i++) {
        vioc_rdma_reset(&s->r, i);
    }
    vioc_update_irq(s);
}
static int vioc_pre_load(void *opaque)
{
    vioc_reset(DEVICE(opaque));
    return 0;
}

static int vioc_post_load(void *opaque, int version_id)
{
    TccVIOCState *s = opaque;
    if (version_id < 17) {
        for (unsigned i = 0; i < 4; i++) {
            memcpy(s->scanout_rdma[i], &s->r.rdma_words[i * 0x40],
                   sizeof(s->scanout_rdma[i]));
        }
        s->scanout_ovp = s->r.wmix_words[0][0];
    }
    if (s->r.disp_words[0] & 1) {
        vioc_present(s, s->scanout_rdma, s->scanout_ovp);
    }
    if (version_id < 15) {
        /* Older streams cannot contain this feature's request or device EOF. */
        s->r.rdma_disable_pending = 0;
        for (unsigned i = 0; i < 18; i++) {
            s->r.rdma_words[i * 0x40 + 0x28 / 4] &= ~VIOC_RDMA_SDEOF;
        }
    }
    s->r.rdma_disable_pending &= 0xfff;
    for (unsigned i = 0; i < 12; i++) {
        if (s->r.rdma_words[i * 0x40] & VIOC_RDMA_IEN) {
            s->r.rdma_disable_pending &= ~(1u << i);
        }
    }
    for (unsigned i = 0; i < 3; i++) {
        QEMUTimer *timer = vioc_display_timer(s, i);
        bool enabled = (s->r.disp_words[i * 0x40] & 1) != 0;
        bool disable_pending = !enabled &&
                               s->display_next_event[i] == VIOC_NEXT_DD &&
                               s->display_deadline[i] > 0;
        if (version_id < 14 || s->display_next_event[i] > VIOC_NEXT_DD ||
            (!enabled && !disable_pending) ||
            (enabled && s->display_next_event[i] == VIOC_NEXT_DD) ||
            s->display_deadline[i] <= 0) {
            /* Legacy streams have only a shared 60 Hz deadline and cannot
             * contain DD. Never carry that deadline into a new event. */
            vioc_schedule_display(s, i);
            continue;
        }
        /* Rebuild one pending timer from the migrated per-display phase and
         * deadline. VIOC_NEXT_DD fits the existing v14 fields, so an in-flight
         * disable resumes once without adding or resizing migration arrays. */
        timer_del(timer);
        timer_mod(timer, s->display_deadline[i]);
    }
    vioc_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_vioc = {
    .name = TYPE_TCC_VIOC, .version_id = 18, .minimum_version_id = 2,
    .pre_load = vioc_pre_load,
    .post_load = vioc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(r.mask, TccVIOCState, 3),
        VMSTATE_UINT32_ARRAY(r.select, TccVIOCState, 3),
        VMSTATE_UINT32_2DARRAY_V(r.mask_123, TccVIOCState, 3, 3, 13),
        VMSTATE_UINT32_2DARRAY_V(r.select_123, TccVIOCState, 3, 3, 13),
        VMSTATE_UINT32_ARRAY(r.disp_mask, TccVIOCState, 3),
        VMSTATE_UINT32_ARRAY(r.disp_status, TccVIOCState, 3),
        VMSTATE_UINT32_ARRAY(r.wdma_mask, TccVIOCState, 9),
        VMSTATE_UINT32_ARRAY(r.wdma_status, TccVIOCState, 9),
        VMSTATE_UINT32_ARRAY_V(r.wdma_high_mask, TccVIOCState, 3, 12),
        VMSTATE_UINT32_ARRAY_V(r.wdma_high_status, TccVIOCState, 3, 12),
        VMSTATE_UINT32_ARRAY(r.vin, TccVIOCState, 4),
        VMSTATE_UINT32_ARRAY(r.rdma_words, TccVIOCState, 0x1200 / 4),
        VMSTATE_UINT32_ARRAY(r.disp_words, TccVIOCState, 0x300 / 4),
        VMSTATE_UINT32_ARRAY(r.wdma_words, TccVIOCState, 0x900 / 4),
        VMSTATE_UINT32_ARRAY_V(r.wdma_high_words, TccVIOCState, 0x300 / 4, 12),
        VMSTATE_UINT32_ARRAY(r.vin_words, TccVIOCState, 0x4000 / 4),
        VMSTATE_UINT32_ARRAY_V(r.lut_words, TccVIOCState, 0x800 / 4, 18),
        VMSTATE_UINT32_ARRAY_V(r.softreset, TccVIOCState, 5, 5),
        VMSTATE_UINT32_V(r.swr4, TccVIOCState, 12),
        VMSTATE_UINT32_ARRAY_V(r.cfg_misc, TccVIOCState, 2, 6),
        VMSTATE_UINT32_V(r.cfg_03c, TccVIOCState, 7),
        VMSTATE_UINT32_V(r.outcfg, TccVIOCState, 3),
        VMSTATE_UINT32_2DARRAY_V(r.wmix_words, TccVIOCState, 7, 0x6c / 4, 3),
        VMSTATE_UINT32_2DARRAY_V(r.wmix_mpat, TccVIOCState, 7, 3, 11),
        VMSTATE_UINT32_2DARRAY_V(r.sc_words, TccVIOCState, 8, 0x20 / 4, 8),
        VMSTATE_UINT32_ARRAY_V(r.sc_path, TccVIOCState, 9, 8),
        VMSTATE_UINT32_ARRAY_V(r.cfg_words, TccVIOCState, 0x140, 16),
        VMSTATE_TIMER_PTR_V(frame_timer, TccVIOCState, 4),
        VMSTATE_TIMER_PTR_V(frame_timer_12[0], TccVIOCState, 14),
        VMSTATE_TIMER_PTR_V(frame_timer_12[1], TccVIOCState, 14),
        VMSTATE_UINT8_ARRAY_V(display_next_event, TccVIOCState, 3, 14),
        VMSTATE_INT64_ARRAY_V(display_deadline, TccVIOCState, 3, 14),
        VMSTATE_UINT32_V(r.rdma_disable_pending, TccVIOCState, 15),
        VMSTATE_TIMER_PTR_V(wdma_timer, TccVIOCState, 9),
        VMSTATE_TIMER_PTR_V(scaler_wdma_timer, TccVIOCState, 10),
        VMSTATE_UINT32_2DARRAY_V(scanout_rdma, TccVIOCState, 4, 8, 17),
        VMSTATE_UINT32_V(scanout_ovp, TccVIOCState, 17),
        VMSTATE_END_OF_LIST()
    }
};
static void vioc_init(Object *obj)
{
    TccVIOCState *s = TCC_VIOC(obj);
    memory_region_init_io(&s->backing, obj, &vioc_ops, s, "tcc.vioc-storage", 0x100210);
    memory_region_enable_lockless_io(&s->backing);
    memory_region_init_alias(&s->regs, obj, "tcc.vioc", &s->backing, 0, 0x14300);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->regs);
    memory_region_init_alias(&s->outcfg, obj, "tcc.vioc-outcfg", &s->backing,
                             0x10020c, 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->outcfg);

    for (unsigned i = 0; i < 4; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }

}
static void vioc_realize(DeviceState *dev, Error **errp)
{
    TccVIOCState *s = TCC_VIOC(dev);
    s->frame_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vioc_frame_tick, s);
    s->frame_timer_12[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, vioc_frame1_tick, s);
    s->frame_timer_12[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, vioc_frame2_tick, s);
    s->wdma_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vioc_wdma_done, s);
    s->scaler_wdma_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                       vioc_scaler_wdma_done, s);
    s->console = qemu_graphic_console_create(dev, 0, &vioc_gfx_ops, s);
}
static void vioc_finalize(Object *obj)
{
    TccVIOCState *s = TCC_VIOC(obj);
    timer_free(s->frame_timer);
    for (unsigned i = 0; i < 2; i++) {
        timer_free(s->frame_timer_12[i]);
    }
    timer_free(s->wdma_timer);
    timer_free(s->scaler_wdma_timer);
}

static void vioc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    device_class_set_legacy_reset(dc, vioc_reset);
    dc->vmsd = &vmstate_vioc;
    dc->realize = vioc_realize;
}
static const TypeInfo vioc_type = {
    .name = TYPE_TCC_VIOC, .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccVIOCState), .instance_init = vioc_init,
    .class_init = vioc_class_init, .instance_finalize = vioc_finalize,
};
static void register_vioc(void) { type_register_static(&vioc_type); }
type_init(register_vioc)

/* The RDMA arbiter is a hole in the VIOC aperture with its own sparse
 * decode: four words 0x20 apart, everything between them an abort. The
 * display driver ioremaps and reads it while probing, so it has to answer
 * rather than fall through to the aperture's own reject.
 *
 * Ported from a model published under the same licence.
 */
#define TYPE_TCC_RDMA_ARBITER "tcc-rdma-arbiter"
OBJECT_DECLARE_SIMPLE_TYPE(TccRDMAArbiter, TCC_RDMA_ARBITER)

struct TccRDMAArbiter {
    SysBusDevice parent_obj;
    MemoryRegion regs;
    uint32_t words[4];
};

static bool arbiter_accepts(void *opaque, hwaddr offset, unsigned size,
                            bool is_write, MemTxAttrs attrs)
{
    return size == 4 && offset < 0x80 && offset % 0x20 == 0;
}

static uint64_t arbiter_read(void *opaque, hwaddr offset, unsigned size)
{
    TccRDMAArbiter *s = opaque;
    return s->words[offset / 0x20];
}

static void arbiter_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    TccRDMAArbiter *s = opaque;
    s->words[offset / 0x20] = value;
}

static const MemoryRegionOps arbiter_ops = {
    .read = arbiter_read,
    .write = arbiter_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false, .accepts = arbiter_accepts },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void arbiter_reset(DeviceState *dev)
{
    TccRDMAArbiter *s = TCC_RDMA_ARBITER(dev);
    memset(s->words, 0, sizeof(s->words));
}

static const VMStateDescription arbiter_vmstate = {
    .name = TYPE_TCC_RDMA_ARBITER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(words, TccRDMAArbiter, 4),
        VMSTATE_END_OF_LIST()
    },
};

static void arbiter_init(Object *obj)
{
    TccRDMAArbiter *s = TCC_RDMA_ARBITER(obj);
    memory_region_init_io(&s->regs, obj, &arbiter_ops, s,
                          "tcc.rdma-arbiter", 0x80);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->regs);
}

static void arbiter_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    device_class_set_legacy_reset(dc, arbiter_reset);
    dc->vmsd = &arbiter_vmstate;
    dc->desc = "TCC803x sparse RDMA arbiter storage";
}

static const TypeInfo arbiter_type = {
    .name = TYPE_TCC_RDMA_ARBITER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccRDMAArbiter),
    .instance_init = arbiter_init,
    .class_init = arbiter_class_init,
};
static void arbiter_register(void)
{
    type_register_static(&arbiter_type);
}
type_init(arbiter_register)
#endif
