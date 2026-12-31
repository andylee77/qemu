/*
 * SigmaStar Infinity6C RTC and power controller (RTCPWC)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RTC_SSTAR_RTCPWC_H
#define HW_RTC_SSTAR_RTCPWC_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SSTAR_RTCPWC "sstar-rtcpwc"
OBJECT_DECLARE_SIMPLE_TYPE(SStarRtcpwcState, SSTAR_RTCPWC)

/* One RIU bank */
#define SSTAR_RTCPWC_NUM_REGS   0x80
#define SSTAR_RTCPWC_IOSIZE     (SSTAR_RTCPWC_NUM_REGS * 4)

struct SStarRtcpwcState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *alarm_timer;

    /* The digital side's registers */
    uint16_t regs[SSTAR_RTCPWC_NUM_REGS];
    bool ack;                   /* ISO_EN_ACK */

    /* The always-on domain, kept across a chip reset */
    uint32_t base;              /* seconds since 1970 at counter 0 */
    int64_t cnt_zero;           /* rtc_clock seconds at counter 0 */
    uint32_t alarm;             /* in counter seconds */
    uint16_t sw[4];
    bool alarm_en;
    bool alarm_pending;
    uint32_t cnt_vmstate;       /* the counter, for migration */
};

#endif /* HW_RTC_SSTAR_RTCPWC_H */
