/*
 * Ingenic A1 VDE: the video display engine (mixer and output timing)
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_INGENIC_A1_VDE_H
#define HW_DISPLAY_INGENIC_A1_VDE_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "hw/misc/ingenic-a1-cpm.h"

#define TYPE_INGENIC_A1_VDE "ingenic-a1-vde"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicA1VdeState, INGENIC_A1_VDE)

#define INGENIC_A1_VDE_SIZE     0x80000
#define INGENIC_A1_VDE_INTP     5
#define INGENIC_A1_VDE_ZOOM_WORDS   (257 * 2)

struct IngenicA1VdeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *frame, *mixer, *early, *late;
    QEMUTimer *half;            /* unused: version 1's stream has it */
    int64_t frame_ns;
    int64_t frame_due;
    QemuConsole *con;

    uint32_t regs[INGENIC_A1_VDE_SIZE / 4];
    uint32_t intp[INGENIC_A1_VDE_INTP];    /* the raw status of each */

    /* The top block's and the mixer's registers since their last latch */
    uint32_t live_top[0x700 / 4];
    uint32_t live_mixer[0x400 / 4];
    /* V0's zoom, rows and columns: tables, and where the next word goes */
    uint32_t zoom_ram[2][INGENIC_A1_VDE_ZOOM_WORDS];
    uint32_t zoom_at[2];
    bool stalled;               /* by a zoom that is not possible */

    uint32_t refresh_hz;        /* 0: from the timing */
    bool v0_size_check;         /* V0 without the zoom needs fitting sizes */
    IngenicA1CpmState *cpm;     /* CLKGR0 bit 28 gates the window */
};

#endif /* HW_DISPLAY_INGENIC_A1_VDE_H */
