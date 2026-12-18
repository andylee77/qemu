/*
 * SigmaStar Infinity6C EMAC with its internal 10/100 PHY
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_SSTAR_EMAC_H
#define HW_NET_SSTAR_EMAC_H

#include "hw/core/sysbus.h"
#include "net/net.h"
#include "qom/object.h"

#define TYPE_SSTAR_EMAC "sstar-emac"
OBJECT_DECLARE_SIMPLE_TYPE(SStarEmacState, SSTAR_EMAC)

/* MMIO 0: the 16-bit RIU view, banks 0x1510 to 0x1513 */
#define SSTAR_EMAC_RIU_SIZE     0x800
/* MMIO 1: the 32-bit view */
#define SSTAR_EMAC_X32_SIZE     0x600
/* MMIO 2: the PHY's IEEE registers, bank 0x1518 */
#define SSTAR_EMAC_PHY_SIZE     0x200

/* 32-bit registers at offsets 0x000 to 0x3FC: the MAC's, then JULIAN's */
#define SSTAR_EMAC_NUM_REGS     0x100
#define SSTAR_EMAC_X32_HI_REGS  ((SSTAR_EMAC_X32_SIZE - 0x200) / 4)
#define SSTAR_EMAC_PHY_REGS     (SSTAR_EMAC_PHY_SIZE / 4)

struct SStarEmacState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion riu_io;
    MemoryRegion x32_io;
    MemoryRegion phy_io;
    qemu_irq irq;
    NICState *nic;
    NICConf conf;
    uint64_t dram_base;         /* CPU address of bus address 0 */

    uint32_t regs[SSTAR_EMAC_NUM_REGS];
    uint32_t x32_hi[SSTAR_EMAC_X32_HI_REGS];
    uint32_t isr;
    uint32_t imr;
    uint32_t tsr;
    uint32_t rx_idx;            /* the next RX descriptor */
    uint16_t phy[SSTAR_EMAC_PHY_REGS];
};

#endif /* HW_NET_SSTAR_EMAC_H */
