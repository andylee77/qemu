/*
 * SigmaStar Infinity6C USB host: its EHCI on the RIU and the UTMI PHY
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_USB_SSTAR_UHC_H
#define HW_USB_SSTAR_UHC_H

#include "hw/core/sysbus.h"
#include "hw/usb/hcd-ehci.h"
#include "qom/object.h"

#define TYPE_SSTAR_UHC "sstar-uhc"
OBJECT_DECLARE_SIMPLE_TYPE(SStarUhcState, SSTAR_UHC)

/* One RIU bank each: the EHCI's 0x100 bytes as 16-bit halves, the PHY */
#define SSTAR_UHC_BANK_REGS     0x80
#define SSTAR_UHC_IOSIZE        (SSTAR_UHC_BANK_REGS * 4)
#define SSTAR_UHC_EHCI_SIZE     0x100
/* EHCI offsets from here on are the glue's, not the EHCI core's */
#define SSTAR_UHC_EXT_BASE      0x80

struct SStarUhcState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    FUSBH200EHCIState ehci;
    MemoryRegion uhc;           /* the EHCI's RIU view */
    MemoryRegion utmi;          /* the UTMI PHY's bank */
    AddressSpace regs_as;       /* the EHCI's own 32-bit registers */
    MemoryRegion dma_mr;        /* bus addresses onto the CPU's map */
    AddressSpace dma_as;
    uint64_t dram_base;         /* CPU address of bus address 0 */

    uint16_t low[SSTAR_UHC_EHCI_SIZE / 4];  /* low halves written */
    uint32_t held;              /* bit x / 4: low waits for its high half */
    uint32_t ext[(SSTAR_UHC_EHCI_SIZE - SSTAR_UHC_EXT_BASE) / 4];
    uint16_t utmi_regs[SSTAR_UHC_BANK_REGS];
};

#endif /* HW_USB_SSTAR_UHC_H */
