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
/* Register 0x14, the invalid entry, a region of its own (mmio 2) */
#define SSTAR_MIU_MMU_INV_REG   0x14
#define SSTAR_MIU_MMU_ENTRIES   4096

struct SStarMiuMmuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    MemoryRegion inv_iomem;
    /* The view through the MMU: MIU addresses, 4 GiB */
    IOMMUMemoryRegion miu;
    /* What it translates to: the DRAM, repeated, and nothing above */
    MemoryRegion *dram;
    uint64_t dram_window;       /* the DRAM repeats up to here */
    MemoryRegion phys;
    MemoryRegion *repeat;
    MemoryRegion none;          /* reads 0, ignores writes */
    AddressSpace phys_as;
    AddressSpace none_as;       /* for a page not mapped */
    QEMUBH *irq_bh;
    qemu_irq irq;

    uint16_t regs[SSTAR_MIU_MMU_NUM_REGS];
    uint16_t inv_entry;         /* register 0x14 */
    bool init_done;
    uint16_t entry[SSTAR_MIU_MMU_ENTRIES];
};

/*
 * Copy @len bytes between @buf and MIU address @addr of @as, a bus master's
 * view of the MIU space. As address_space_read() and _write(), but what no
 * DRAM answers (reads 0, writes lost) is passed over a page at a time, not
 * asked for bus access by bus access
 */
void sstar_miu_read(AddressSpace *as, hwaddr addr, void *buf, hwaddr len);
void sstar_miu_write(AddressSpace *as, hwaddr addr, const void *buf,
                     hwaddr len);

/*
 * Whether the DRAM answers all of the @len bytes at MIU address @addr. What
 * it does not is an access that missed, as one of the above
 */
bool sstar_miu_backed(AddressSpace *as, hwaddr addr, hwaddr len, bool write);

#endif /* HW_MISC_SSTAR_MIU_MMU_H */
