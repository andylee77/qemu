/*
 * SigmaStar Infinity6C scaler (SCL): its top and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_SCL_H
#define HW_MISC_SSTAR_SCL_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_SCL "sstar-scl"
OBJECT_DECLARE_SIMPLE_TYPE(SStarSclState, SSTAR_SCL)

/* Banks 0x1210 (top) and 0x1211 (interrupts) */
#define SSTAR_SCL_NUM_BANKS     2
#define SSTAR_SCL_NUM_REGS      0x80
#define SSTAR_SCL_IOSIZE        (SSTAR_SCL_NUM_BANKS * SSTAR_SCL_NUM_REGS * 4)
#define SSTAR_SCL_INSTANCES     4
#define SSTAR_SCL_PORTS         4

struct SStarSclState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq[SSTAR_SCL_INSTANCES];
    qemu_irq trig[SSTAR_SCL_INSTANCES];     /* SC_LV_TRIG0-3, to CMDQ */

    /* Where the output ports write, and the RIU their blocks are in */
    MemoryRegion *miu;
    MemoryRegion *bus;
    uint64_t riu_base;
    AddressSpace miu_as;
    AddressSpace bus_as;

    uint16_t regs[SSTAR_SCL_NUM_BANKS][SSTAR_SCL_NUM_REGS];
    uint64_t pending;           /* the 48 interrupt sources */
    uint64_t frames;            /* frames instance 0 has finished */
};

#endif /* HW_MISC_SSTAR_SCL_H */
