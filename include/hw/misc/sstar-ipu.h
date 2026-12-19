/*
 * SigmaStar Infinity6C IPU (DLA) engine: the job handshake
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IPU_H
#define HW_MISC_SSTAR_IPU_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_IPU "sstar-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarIpuState, SSTAR_IPU)

/* The engine aperture, 0x19000000-0x1938FFFF */
#define SSTAR_IPU_IOSIZE        0x390000

struct SStarIpuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;               /* SPI 85 (main intc IRQ 53) */
    QEMUTimer *timer;           /* the job in progress ends */

    uint32_t delay_us;          /* start to done, virtual time */
    uint32_t pending;           /* starts not yet done */
    bool done;                  /* +0x6C bit 0 */
    bool mask;                  /* +0x70 bit 0 */
};

#endif /* HW_MISC_SSTAR_IPU_H */
