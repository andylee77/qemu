/*
 * SigmaStar Infinity6C JPEG encoder (JPE)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_JPE_H
#define HW_MISC_SSTAR_JPE_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_JPE "sstar-jpe"
OBJECT_DECLARE_SIMPLE_TYPE(SStarJpeState, SSTAR_JPE)

/* Bank 0x1232: 16-bit registers in 4-byte slots */
#define SSTAR_JPE_NUM_REGS      0x80
#define SSTAR_JPE_IOSIZE        (SSTAR_JPE_NUM_REGS * 4)

struct SStarJpeState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;               /* to the CPU (main intc IRQ 29) */
    qemu_irq trig;              /* JPE0_TRIG, to the CMDQ trigger bus */
    MemoryRegion *miu;          /* the MIU MMU's view, for every buffer */
    AddressSpace miu_as;

    uint16_t regs[SSTAR_JPE_NUM_REGS];
    uint16_t status;            /* reg 0x22, toward the CPU */
    uint16_t status2;           /* reg 0x2A, toward the CMDQ */
    bool busy;                  /* a picture is being coded */
    /* The worker's picture, one dropped by a reset too, and the next */
    struct SStarJpeJob *job, *next;
    uint32_t gen;               /* a job of another generation is dropped */
    uint32_t pictures;          /* pictures done since reset */
};

#endif /* HW_MISC_SSTAR_JPE_H */
