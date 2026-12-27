/*
 * Ingenic A1 IPU: the descriptor-driven 2D engine
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_A1_IPU_H
#define HW_MISC_INGENIC_A1_IPU_H

#include "hw/core/sysbus.h"
#include "hw/misc/ingenic-a1-cpm.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_INGENIC_A1_IPU "ingenic-a1-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicA1IpuState, INGENIC_A1_IPU)

#define INGENIC_A1_IPU_IOSIZE   0x10000
#define INGENIC_A1_IPU_NREGS    (0x1200 / 4)

struct IngenicA1IpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    IngenicA1CpmState *cpm;     /* CLKGR0 bit 29 gates the window */

    uint32_t regs[INGENIC_A1_IPU_NREGS];
    uint32_t status;            /* +0x20, cleared through +0x24 */
    uint32_t status_mask;       /* +0x2c */
    uint32_t iip_raw;           /* +0x1014, cleared through +0x1018 */
    uint32_t iip_mask;          /* +0x101c */
    uint32_t chain;             /* +0x14: the descriptor to run at +0x10 */
    uint32_t nodes;             /* +0x5c */
    uint32_t nodes_due;         /* its low half when the chain is done */
    int64_t busy_ns;            /* how long the descriptor in flight takes */
    uint64_t work;              /* pixels the chain went through so far */
    bool running;
    /* a chain run in pieces: where it stands (never in a snapshot) */
    bool pending;
    bool chain_held;            /* the clock waits for it */
    uint32_t chain_at, chain_mark;
    unsigned chain_n, chain_lap;
    bool chain_endless;
    int64_t chain_t0;           /* virtual time of its GO */
    QEMUBH *step_bh;
    uint32_t slice_us;          /* 0: 4000 with the clock on the host's */
    bool hold;                  /* the guest's clock waits for the host */
    QEMUBH *due_bh;
    bool held;                  /* due_bh is to let the clock go */
    uint32_t host_delay_ms;     /* tests: the host is this slow */
};

#endif
