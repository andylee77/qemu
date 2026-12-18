/*
 * SigmaStar Infinity6C command queue engines (CMDQ)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_CMDQ_H
#define HW_MISC_SSTAR_CMDQ_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_CMDQ "sstar-cmdq"
OBJECT_DECLARE_SIMPLE_TYPE(SStarCmdqState, SSTAR_CMDQ)

/* Twelve engines in three groups of four; one RIU bank each */
#define SSTAR_CMDQ_NUM_ENGINES  12
#define SSTAR_CMDQ_GROUP_SIZE   4
#define SSTAR_CMDQ_NUM_GROUPS   3
#define SSTAR_CMDQ_NUM_REGS     0x80
#define SSTAR_CMDQ_IOSIZE       (SSTAR_CMDQ_NUM_REGS * 4)
#define SSTAR_CMDQ_NUM_SLOTS    16

/*
 * The hardware events a WAIT can name, by their trigger-bus source code;
 * the "event" GPIO input n is source n, raised for one moment per event
 */
enum {
    SSTAR_CMDQ_EV_ISP_DONE = 0,     /* ISP_CMDQ_DONE */
    SSTAR_CMDQ_EV_ISP_GP0 = 1,      /* ISP0_GP_INT0 to 4: 1 to 5 */
    SSTAR_CMDQ_EV_ISP_INT2 = 6,     /* CMDQ_ISP0_INT2 */
    SSTAR_CMDQ_EV_SC_TRIG0 = 7,     /* SC_LV_TRIG0 to 3: 7 to 10 */
    SSTAR_CMDQ_EV_DISP = 11,
    SSTAR_CMDQ_EV_JPE = 12,
    SSTAR_CMDQ_EV_IVE = 13,
    SSTAR_CMDQ_EV_CODEC = 14,
    SSTAR_CMDQ_EV_CMDQ0_INT2 = 15,
    SSTAR_CMDQ_EV_CMDQ1_INT2 = 16,
    SSTAR_CMDQ_EV_LDC = 17,
    SSTAR_CMDQ_NUM_EVENTS = 64,     /* the 6-bit code */
};

typedef enum {
    CMDQ_IDLE,
    CMDQ_RUN,
    CMDQ_WAIT,                  /* on trigger-bus slots */
    CMDQ_POLL,                  /* a register not yet as polled for */
    CMDQ_HALT,                  /* after a timeout or a fault */
} SStarCmdqEngineState;

typedef struct SStarCmdqEngine {
    struct SStarCmdqState *cmdq;
    int index;
    MemoryRegion iomem;
    QEMUTimer *timer;           /* the poll's retry and the timeout */
    uint16_t regs[SSTAR_CMDQ_NUM_REGS];
    uint32_t state;
    uint64_t rp;                /* the next command, a MIU address */
    uint32_t cmd[2];            /* the command a WAIT or POLL holds at */
    int64_t deadline;           /* its timeout, QEMU_CLOCK_VIRTUAL ns */
} SStarCmdqEngine;

struct SStarCmdqState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    SStarCmdqEngine engine[SSTAR_CMDQ_NUM_ENGINES];
    qemu_irq irq[SSTAR_CMDQ_NUM_GROUPS];
    QEMUBH *bh;
    MemoryRegion *miu;          /* the bus masters' view, for the rings */
    MemoryRegion *bus;          /* the CPU's map, for the RIU writes */
    AddressSpace miu_as;
    AddressSpace bus_as;
    hwaddr riu_base;
    uint32_t clk_mhz;           /* the timeout tick's clock */

    uint16_t latched[SSTAR_CMDQ_NUM_GROUPS];    /* events per slot */
};

/* Engine @engine's RIU bank */
uint16_t sstar_cmdq_bank(int engine);

#endif /* HW_MISC_SSTAR_CMDQ_H */
