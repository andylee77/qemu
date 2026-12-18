/*
 * SigmaStar Infinity6C ISP: its control and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_ISP_H
#define HW_MISC_SSTAR_ISP_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_ISP "sstar-isp"
OBJECT_DECLARE_SIMPLE_TYPE(SStarIspState, SSTAR_ISP)

/* isp0, isp1 and isp2: banks 0x1302 to 0x1304 */
#define SSTAR_ISP_NUM_BANKS     3
#define SSTAR_ISP_NUM_REGS      0x80
#define SSTAR_ISP_IOSIZE        (SSTAR_ISP_NUM_BANKS * SSTAR_ISP_NUM_REGS * 4)
#define SSTAR_ISP_NUM_GROUPS    8

/* The CMDQ trigger-bus sources it drives: ISP_CMDQ_DONE, GP_INT0-4, INT2 */
#define SSTAR_ISP_NUM_CMDQ_EV   7

struct SStarIspState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cmdq[SSTAR_ISP_NUM_CMDQ_EV];
    qemu_irq out[2];            /* the frame's start and end, to the SCL */

    /* Where the statistics go, and the RIU their bank is in */
    MemoryRegion *miu;
    MemoryRegion *bus;
    uint64_t riu_base;
    AddressSpace miu_as;
    AddressSpace bus_as;

    uint16_t regs[SSTAR_ISP_NUM_BANKS][SSTAR_ISP_NUM_REGS];
    uint16_t status[SSTAR_ISP_NUM_GROUPS];  /* latched sources */
    bool busy;                  /* a frame is passing */
    bool in_frame;              /* this frame was taken in */
};

#endif /* HW_MISC_SSTAR_ISP_H */
