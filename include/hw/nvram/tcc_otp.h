/*
 * Telechips OTP controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NVRAM_TCC_OTP_H
#define HW_NVRAM_TCC_OTP_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_OTP "tcc-otp"
OBJECT_DECLARE_SIMPLE_TYPE(TccOtpState, TCC_OTP)

#define TCC_OTP_MMIO_SIZE 0x100
#define TCC_OTP_DATA_WORDS 8

struct TccOtpState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    char *file;
    uint32_t size;
    uint8_t *fuses;

    uint32_t addr;
    uint32_t status;
    uint32_t data[TCC_OTP_DATA_WORDS];
};

#endif
