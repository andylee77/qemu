/*
 * SigmaStar Infinity6C PM timers and watchdog (RIU bank 0x0030)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_SSTAR_TIMER_H
#define HW_TIMER_SSTAR_TIMER_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/timer.h"

#define TYPE_SSTAR_TIMER "sstar-timer"
OBJECT_DECLARE_SIMPLE_TYPE(SStarTimerState, SSTAR_TIMER)

#define SSTAR_TIMER_NUM         3
#define SSTAR_TIMER_BANK_REGS   0x80
#define SSTAR_TIMER_IOSIZE      (SSTAR_TIMER_BANK_REGS * 4)

/* Sysbus IRQ outputs */
#define SSTAR_TIMER_IRQ_WDT     SSTAR_TIMER_NUM

typedef struct SStarTimerChannel {
    QEMUTimer *timer;
    uint16_t ctrl;
    uint16_t hit;
    uint32_t max;
    uint16_t div;
    uint16_t cnt_h_latch;
    uint32_t start_count;       /* the count at start_ns */
    int64_t start_ns;
} SStarTimerChannel;

struct SStarTimerState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq[SSTAR_TIMER_NUM + 1];

    SStarTimerChannel ch[SSTAR_TIMER_NUM];

    QEMUTimer *wdt_timer;
    uint32_t wdt_max;
    int64_t wdt_start_ns;       /* the last kick */
    uint16_t wdt_rst;           /* WDT_RST_RSTLEN; survives a chip reset */
    uint16_t wdt_dummy;
    uint16_t wdt_intr_period;

    uint16_t regs[SSTAR_TIMER_BANK_REGS];   /* the bank's other registers */
};

#endif /* HW_TIMER_SSTAR_TIMER_H */
