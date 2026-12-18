/*
 * SigmaStar Infinity6C FCIE SD host
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SD_SSTAR_FCIE_H
#define HW_SD_SSTAR_FCIE_H

#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"
#include "qom/object.h"

#define TYPE_SSTAR_FCIE "sstar-fcie"
OBJECT_DECLARE_SIMPLE_TYPE(SStarFcieState, SSTAR_FCIE)

#define TYPE_SSTAR_FCIE_BUS "sstar-fcie-bus"

/* Three RIU banks: the host, the CIFD buffer, one more */
#define SSTAR_FCIE_BANK_REGS    0x80
#define SSTAR_FCIE_NUM_REGS     (3 * SSTAR_FCIE_BANK_REGS)
#define SSTAR_FCIE_IOSIZE       (SSTAR_FCIE_NUM_REGS * 4)

struct SStarFcieState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cdz;               /* card detect: low while a card is in */
    SDBus sdbus;
    char *bus_name;
    uint64_t dram_base;         /* CPU address of bus address 0 */

    uint16_t regs[SSTAR_FCIE_NUM_REGS];
};

#endif /* HW_SD_SSTAR_FCIE_H */
