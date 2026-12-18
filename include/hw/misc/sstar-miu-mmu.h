/*
 * SigmaStar Infinity6C MIU MMU: the bus masters' page table
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_MIU_MMU_H
#define HW_MISC_SSTAR_MIU_MMU_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_MIU_MMU "sstar-miu-mmu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarMiuMmuState, SSTAR_MIU_MMU)

#define TYPE_SSTAR_MIU_MMU_IOMMU_MEMORY_REGION "sstar-miu-mmu-iommu"

/* Registers 0x00 to 0x0B of bank 0x1659; the rest is MIU protect */
#define SSTAR_MIU_MMU_NUM_REGS  0x0c
#define SSTAR_MIU_MMU_IOSIZE    (SSTAR_MIU_MMU_NUM_REGS * 4)
#define SSTAR_MIU_MMU_ENTRIES   4096

struct SStarMiuMmuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    /* The bus masters' view: MIU addresses, 4 GiB */
    IOMMUMemoryRegion miu;
    MemoryRegion *downstream;   /* the CPU's map, where DRAM is */
    AddressSpace downstream_as;
    uint64_t dram_base;         /* MIU address 0 in the CPU's map */
    qemu_irq irq;

    uint16_t regs[SSTAR_MIU_MMU_NUM_REGS];
    bool init_done;
    uint16_t entry[SSTAR_MIU_MMU_ENTRIES];
};

#endif /* HW_MISC_SSTAR_MIU_MMU_H */
