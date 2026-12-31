/*
 * SigmaStar Infinity6C crypto engine (AESDMA): AES, SHA and RSA
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_AESDMA_H
#define HW_MISC_SSTAR_AESDMA_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_AESDMA "sstar-aesdma"
OBJECT_DECLARE_SIMPLE_TYPE(SStarAesdmaState, SSTAR_AESDMA)

/* One RIU bank */
#define SSTAR_AESDMA_NUM_REGS   0x80
#define SSTAR_AESDMA_IOSIZE     (SSTAR_AESDMA_NUM_REGS * 4)

/* The RSA engine's memory: E, N, A and Z, 64 words each */
#define SSTAR_AESDMA_RSA_WORDS  0x100

struct SStarAesdmaState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    uint64_t dram_base;         /* CPU address of bus address 0 */

    uint16_t regs[SSTAR_AESDMA_NUM_REGS];
    uint16_t key_hi[8];         /* a 192 or 256-bit key's second part */
    uint32_t rsa_mem[SSTAR_AESDMA_RSA_WORDS];
    bool aes_done;              /* an AES run ended since the soft reset */
};

#endif /* HW_MISC_SSTAR_AESDMA_H */
