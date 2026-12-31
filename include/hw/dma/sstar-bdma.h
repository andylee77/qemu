/*
 * SigmaStar BDMA: a group of four byte DMA channels
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DMA_SSTAR_BDMA_H
#define HW_DMA_SSTAR_BDMA_H

#include "hw/core/sysbus.h"
#include "hw/misc/sstar-fsp.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_BDMA "sstar-bdma"
OBJECT_DECLARE_SIMPLE_TYPE(SStarBdmaState, SSTAR_BDMA)

#define SSTAR_BDMA_CHANNELS     4
#define SSTAR_BDMA_CH_STRIDE    0x80
#define SSTAR_BDMA_CH_REGS      (SSTAR_BDMA_CH_STRIDE / 4)
#define SSTAR_BDMA_SIZE         (SSTAR_BDMA_CHANNELS * SSTAR_BDMA_CH_STRIDE)

typedef struct SStarBdmaChannel {
    SStarBdmaState *group;
    QEMUTimer timer;            /* a long transfer's next slice */
} SStarBdmaChannel;

struct SStarBdmaState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    SStarFspState *fsp;         /* the SPI source and the FSP destination */
    uint64_t dram_base;         /* CPU address of MIU address 0 */
    uint64_t imi_base;          /* CPU address of IMI offset 0 */

    uint16_t regs[SSTAR_BDMA_CHANNELS][SSTAR_BDMA_CH_REGS];
    uint32_t pos[SSTAR_BDMA_CHANNELS];  /* bytes moved so far */
    bool held[SSTAR_BDMA_CHANNELS];     /* started, waiting for the FSP */
    SStarBdmaChannel ch[SSTAR_BDMA_CHANNELS];
};

#endif /* HW_DMA_SSTAR_BDMA_H */
