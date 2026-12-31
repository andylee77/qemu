/*
 * SigmaStar Infinity6C IPU (DLA) engine: the registers and the job
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IPU_H
#define HW_MISC_SSTAR_IPU_H

#include "hw/core/sysbus.h"
#include "hw/misc/sstar-ipu-net.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_IPU "sstar-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarIpuState, SSTAR_IPU)

/* The engine aperture, 0x19000000-0x1938FFFF */
#define SSTAR_IPU_IOSIZE        0x390000
/* The registers a start takes */
#define SSTAR_IPU_NUM_REGS      13

struct SStarIpuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    MemoryRegion *miu;          /* the bus masters' view of the DRAM */
    AddressSpace miu_as;
    qemu_irq irq;               /* SPI 85 (main intc IRQ 53) */
    QEMUTimer *timer;           /* the job's time has passed */

    uint32_t delay_us;          /* start to done at the least, virtual */
    uint32_t regs[SSTAR_IPU_NUM_REGS];
    uint32_t job_regs[SSTAR_IPU_NUM_REGS];  /* as the start took them */
    uint64_t cycles;            /* +0x308 */
    bool running;               /* a job is in progress */
    bool done;                  /* +0x6C bit 0 */
    bool mask;                  /* +0x70 bit 0 */

    /* Not migrated: what a job in progress has so far */
    bool ready;                 /* nothing is to be waited for but time */
    bool computed;              /* and the outputs are in the network */
    struct SStarIpuJob *job;    /* on the worker, a dropped one too */
    SStarIpuNet *net;           /* the last one read; the worker's if job */
    bool net_logged;            /* that it can not be run */
    const char *refused;        /* why the last job was, if not its net */
};

#endif /* HW_MISC_SSTAR_IPU_H */
