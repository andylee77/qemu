/*
 * SigmaStar main interrupt controller (Infinity6C, RIU bank 0x1009)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_SSTAR_INTC_H
#define HW_INTC_SSTAR_INTC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_INTC "sstar-intc"
OBJECT_DECLARE_SIMPLE_TYPE(SStarIntcState, SSTAR_INTC)

#define SSTAR_INTC_NUM_IRQ      128     /* IRQ group lines */
#define SSTAR_INTC_NUM_FIQ      32      /* FIQ group lines */

/* Registers 0x40 to 0x7F of the bank */
#define SSTAR_INTC_REG_FIRST    0x40
#define SSTAR_INTC_NUM_REGS     0x40
#define SSTAR_INTC_IOSIZE       (SSTAR_INTC_NUM_REGS * 4)

/*
 * GPIO inputs: IRQ lines 0 to 127, then FIQ lines 0 to 31 (128 + k).
 * Sysbus IRQ outputs in the same order, each to its own GIC SPI.
 */
#define SSTAR_INTC_FIQ_BASE     SSTAR_INTC_NUM_IRQ

struct SStarIntcState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq out[SSTAR_INTC_NUM_IRQ + SSTAR_INTC_NUM_FIQ];

    uint16_t regs[SSTAR_INTC_NUM_REGS];
    uint64_t irq_level[SSTAR_INTC_NUM_IRQ / 64];    /* raw inputs */
    uint32_t fiq_level;                             /* raw inputs */
    uint32_t fiq_latch;                             /* latched requests */
};

#endif /* HW_INTC_SSTAR_INTC_H */
