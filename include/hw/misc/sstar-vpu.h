/*
 * SigmaStar Infinity6C video encoder's host interface (Wave5 family)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_VPU_H
#define HW_MISC_SSTAR_VPU_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_VPU "sstar-vpu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarVpuState, SSTAR_VPU)

#define SSTAR_VPU_IOSIZE        0x800
#define SSTAR_VPU_NUM_FIO       8

struct SStarVpuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t regs[SSTAR_VPU_IOSIZE / 4];
    /* The FIO registers the driver writes, by address */
    uint32_t fio_addr[SSTAR_VPU_NUM_FIO];
    uint32_t fio_data[SSTAR_VPU_NUM_FIO];
    uint32_t pc;                /* VCPU_CUR_PC, moving once started */
};

#endif /* HW_MISC_SSTAR_VPU_H */
