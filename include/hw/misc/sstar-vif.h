/*
 * SigmaStar Infinity6C video input front end (VIF)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_VIF_H
#define HW_MISC_SSTAR_VIF_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_VIF "sstar-vif"
OBJECT_DECLARE_SIMPLE_TYPE(SStarVifState, SSTAR_VIF)

/* Three banks of four channels each */
#define SSTAR_VIF_NUM_BANKS     3
#define SSTAR_VIF_NUM_REGS      0x80
#define SSTAR_VIF_IOSIZE        (SSTAR_VIF_NUM_BANKS * SSTAR_VIF_NUM_REGS * 4)

/* The "frame" GPIO outputs, raised for a moment as the frame passes */
#define SSTAR_VIF_FRAME_START   0
#define SSTAR_VIF_FRAME_END     1

struct SStarVifState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq frame[2];
    QEMUTimer *timer;

    uint16_t regs[SSTAR_VIF_NUM_BANKS][SSTAR_VIF_NUM_REGS];
    uint16_t pending[SSTAR_VIF_NUM_BANKS];  /* per-channel nibbles */
    uint64_t frame_no;          /* frames the sensor has sent */
    bool mid_frame;             /* between a frame's start and its end */
    /* When this frame, or else the next one, begins: QEMU_CLOCK_VIRTUAL ns */
    int64_t frame_due;
};

#endif /* HW_MISC_SSTAR_VIF_H */
