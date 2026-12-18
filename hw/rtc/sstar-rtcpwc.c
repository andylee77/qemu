/*
 * SigmaStar Infinity6C RTC and power controller (RTCPWC)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The clock and the power controller sit in an always-on domain behind an
 * isolation cell. Software reaches the domain only through commands: it
 * sets a flag in register 0x00 or 0x01 (with WRDATA for a write), writes
 * ISO_TRIG, waits for ISO_EN_ACK, writes ISO_EN_CLR and waits for the ack
 * to fall. A read's answer is then in RDDATA. The registers are 16 bits
 * in the RIU's 4-byte slots:
 *
 *   0x00  flags: bit 1 BASE_WR, 2 BASE_RD, 3 CNT_RST_WR, 4 ALARM_WR,
 *         5 SW0_WR, 6 SW1_WR, 7 SW0_RD, 8 SW1_RD, 9 SW2_WR, 10 SW3_WR
 *   0x01  flags: bit 0 CNT_RD, 1 ALARM_RD, 2 ALARM_EN (a level), 3 INT_CLR
 *   0x04, 0x05  WRDATA; 0x09, 0x0A  RDDATA
 *   0x08  bit 0 the alarm enabled, bit 1 the alarm interrupt pending
 *   0x0B  CNT_UPDATING; 0x0C, 0x0D  the latched counter
 *   0x0E  CNT_RD_TRIG: writing bit 0 latches the counter
 *   0x13  STATE2: bit 1 32K_OK, the domain's clock runs
 *   0x30  ISO_TRIG, 0x31 ISO_EN_ACK, 0x32 ISO_EN_CLR
 *   0x41, 0x42  SW2 and SW3, read without a command
 *
 * The time is the base, in seconds since 1970, plus a seconds counter
 * that CNT_RST_WR restarts from 0. SW0 holding 0xBABE tells the drivers
 * the base was set. The domain starts with QEMU's RTC time (-rtc) as its
 * base, the counter at 0 and SW0 and SW1 marking it set, as a board whose
 * clock kept running; a chip reset leaves the domain alone.
 *
 * The alarm, in counter seconds, raises the interrupt when the counter
 * reaches it while ALARM_EN is set; INT_CLR clears it. The power
 * controller's registers hold what is written and switch nothing.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/rtc/sstar-rtcpwc.h"
#include "migration/vmstate.h"
#include "system/rtc.h"
#include "system/system.h"

#define R_FLAG0         0x00
#define R_FLAG1         0x01
#define R_WRDATA_L      0x04
#define R_WRDATA_H      0x05
#define R_VALID         0x07
#define R_ALARM_STS     0x08
#define R_RDDATA_L      0x09
#define R_RDDATA_H      0x0a
#define R_CNT_UPDATING  0x0b
#define R_CNT_L         0x0c
#define R_CNT_H         0x0d
#define R_CNT_RD_TRIG   0x0e
#define R_PWC_FLAG      0x11
#define R_PWC_STATE     0x12
#define R_STATE2        0x13
#define R_ISO_TRIG      0x30
#define R_ISO_EN_ACK    0x31
#define R_ISO_EN_CLR    0x32
#define R_SW2           0x41
#define R_SW3           0x42

#define F0_BASE_WR      BIT(1)
#define F0_BASE_RD      BIT(2)
#define F0_CNT_RST_WR   BIT(3)
#define F0_ALARM_WR     BIT(4)
#define F0_SW0_WR       BIT(5)
#define F0_SW1_WR       BIT(6)
#define F0_SW0_RD       BIT(7)
#define F0_SW1_RD       BIT(8)
#define F0_SW2_WR       BIT(9)
#define F0_SW3_WR       BIT(10)
#define F1_ALARM_RD     BIT(1)
#define F1_ALARM_EN     BIT(2)
#define F1_INT_CLR      BIT(3)

#define ALARM_STS_EN    BIT(0)
#define ALARM_STS_INT   BIT(1)
#define STATE2_32K_OK   BIT(1)

#define SW0_SET_MAGIC   0xbabe

/* The digital side's values on a running unit; every other register 0 */
static const struct {
    int reg;
    uint16_t value;
} rtcpwc_presets[] = {
    { 0x0f, 0x0005 },           /* PWR_EN_CTRL: the supply on */
    { 0x10, 0x00ff },           /* OPT */
    { 0x15, 0x0018 },           /* RTC_TESTBUS */
    { 0x20, 0x0011 },           /* PWR2_EN_CTRL */
    { 0x21, 0x001b },           /* WOS_V_SEL */
    { 0x22, 0x0001 },           /* WOS_CTRL */
    { 0x33, 0x0062 },           /* ISO_TIMER_L */
    { 0x40, 0x0040 },
};

static int64_t rtcpwc_now(void)
{
    return qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static uint32_t rtcpwc_counter(SStarRtcpwcState *s)
{
    return rtcpwc_now() - s->cnt_zero;
}

static void rtcpwc_update(SStarRtcpwcState *s)
{
    uint32_t cnt = rtcpwc_counter(s);

    qemu_set_irq(s->irq, s->alarm_pending);
    /* The alarm fires as the counter reaches it, not past it */
    if (s->alarm_en && !s->alarm_pending && s->alarm > cnt) {
        timer_mod(s->alarm_timer,
                  (s->cnt_zero + s->alarm) * NANOSECONDS_PER_SECOND);
    } else {
        timer_del(s->alarm_timer);
    }
}

static void rtcpwc_alarm(void *opaque)
{
    SStarRtcpwcState *s = opaque;

    s->alarm_pending = true;
    rtcpwc_update(s);
}

/* The command the flags name, carried into the domain */
static void rtcpwc_command(SStarRtcpwcState *s)
{
    uint16_t f0 = s->regs[R_FLAG0];
    uint16_t f1 = s->regs[R_FLAG1];
    uint32_t wr = s->regs[R_WRDATA_L] | s->regs[R_WRDATA_H] << 16;
    int64_t rd = -1;

    if (f0 & F0_BASE_WR) {
        s->base = wr;
    }
    if (f0 & F0_ALARM_WR) {
        s->alarm = wr;
    }
    if (f0 & F0_SW0_WR) {
        s->sw[0] = wr;
    }
    if (f0 & F0_SW1_WR) {
        s->sw[1] = wr;
    }
    if (f0 & F0_SW2_WR) {
        s->sw[2] = wr;
    }
    if (f0 & F0_SW3_WR) {
        s->sw[3] = wr;
    }
    if (f0 & F0_CNT_RST_WR) {
        s->cnt_zero = rtcpwc_now();
    }

    /* SW0 and SW1 read back with RDDATA_H 0 */
    if (f0 & F0_BASE_RD) {
        rd = s->base;
    } else if (f0 & F0_SW0_RD) {
        rd = s->sw[0];
    } else if (f0 & F0_SW1_RD) {
        rd = s->sw[1];
    } else if (f1 & F1_ALARM_RD) {
        rd = s->alarm;
    }
    if (rd >= 0) {
        s->regs[R_RDDATA_L] = rd;
        s->regs[R_RDDATA_H] = rd >> 16;
    }

    s->alarm_en = f1 & F1_ALARM_EN;
    if (f1 & F1_INT_CLR) {
        s->alarm_pending = false;
    }
    rtcpwc_update(s);
}

static uint64_t rtcpwc_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarRtcpwcState *s = SSTAR_RTCPWC(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = s->regs[r];

    switch (r) {
    case R_ALARM_STS:
        v = (s->alarm_en ? ALARM_STS_EN : 0) |
            (s->alarm_pending ? ALARM_STS_INT : 0);
        break;
    case R_CNT_UPDATING:
    case R_CNT_RD_TRIG:
    case R_ISO_TRIG:
    case R_ISO_EN_CLR:
        v = 0;
        break;
    case R_STATE2:
        v = STATE2_32K_OK;
        break;
    case R_ISO_EN_ACK:
        v = s->ack;
        break;
    case R_SW2:
        v = s->sw[2];
        break;
    case R_SW3:
        v = s->sw[3];
        break;
    }
    return sstar_riu_slot_read(v, addr, size);
}

static void rtcpwc_write(void *opaque, hwaddr addr, uint64_t value,
                         unsigned size)
{
    SStarRtcpwcState *s = SSTAR_RTCPWC(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[r], addr, size, value);
    uint32_t cnt;

    switch (r) {
    case R_VALID:
    case R_ALARM_STS:
    case R_RDDATA_L:
    case R_RDDATA_H:
    case R_CNT_UPDATING:
    case R_CNT_L:
    case R_CNT_H:
    case R_PWC_FLAG:
    case R_PWC_STATE:
    case R_STATE2:
    case R_ISO_EN_ACK:
    case R_SW2:
    case R_SW3:
        break;
    case R_CNT_RD_TRIG:
        if (v & 1) {
            cnt = rtcpwc_counter(s);
            s->regs[R_CNT_L] = cnt;
            s->regs[R_CNT_H] = cnt >> 16;
        }
        break;
    case R_ISO_TRIG:
        if (v & 1) {
            rtcpwc_command(s);
            s->ack = true;
        }
        break;
    case R_ISO_EN_CLR:
        if (v & 1) {
            s->ack = false;
        }
        break;
    default:
        s->regs[r] = v;
        break;
    }
}

static const MemoryRegionOps rtcpwc_ops = {
    .read = rtcpwc_read,
    .write = rtcpwc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_rtcpwc_reset_hold(Object *obj, ResetType type)
{
    SStarRtcpwcState *s = SSTAR_RTCPWC(obj);

    /* not confirmed on silicon: the reset values are a running unit's */
    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(rtcpwc_presets); i++) {
        s->regs[rtcpwc_presets[i].reg] = rtcpwc_presets[i].value;
    }
    s->ack = false;
    rtcpwc_update(s);
}

static void sstar_rtcpwc_realize(DeviceState *dev, Error **errp)
{
    SStarRtcpwcState *s = SSTAR_RTCPWC(dev);
    struct tm tm;

    qemu_get_timedate(&tm, 0);
    s->base = mktimegm(&tm);
    s->cnt_zero = rtcpwc_now();
    s->sw[0] = SW0_SET_MAGIC;
    s->sw[1] = s->base;
    s->alarm_timer = timer_new_ns(rtc_clock, rtcpwc_alarm, s);
}

static void sstar_rtcpwc_init(Object *obj)
{
    SStarRtcpwcState *s = SSTAR_RTCPWC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &rtcpwc_ops, s, TYPE_SSTAR_RTCPWC,
                          SSTAR_RTCPWC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static int sstar_rtcpwc_pre_save(void *opaque)
{
    SStarRtcpwcState *s = opaque;

    s->cnt_vmstate = rtcpwc_counter(s);
    return 0;
}

static int sstar_rtcpwc_post_load(void *opaque, int version_id)
{
    SStarRtcpwcState *s = opaque;

    /* The counter goes on from where it was saved */
    s->cnt_zero = rtcpwc_now() - s->cnt_vmstate;
    rtcpwc_update(s);
    return 0;
}

static const VMStateDescription vmstate_sstar_rtcpwc = {
    .name = TYPE_SSTAR_RTCPWC,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = sstar_rtcpwc_pre_save,
    .post_load = sstar_rtcpwc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarRtcpwcState, SSTAR_RTCPWC_NUM_REGS),
        VMSTATE_BOOL(ack, SStarRtcpwcState),
        VMSTATE_UINT32(base, SStarRtcpwcState),
        VMSTATE_UINT32(cnt_vmstate, SStarRtcpwcState),
        VMSTATE_UINT32(alarm, SStarRtcpwcState),
        VMSTATE_UINT16_ARRAY(sw, SStarRtcpwcState, 4),
        VMSTATE_BOOL(alarm_en, SStarRtcpwcState),
        VMSTATE_BOOL(alarm_pending, SStarRtcpwcState),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_rtcpwc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_rtcpwc_realize;
    dc->vmsd = &vmstate_sstar_rtcpwc;
    rc->phases.hold = sstar_rtcpwc_reset_hold;
}

static const TypeInfo sstar_rtcpwc_types[] = {
    {
        .name = TYPE_SSTAR_RTCPWC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SStarRtcpwcState),
        .instance_init = sstar_rtcpwc_init,
        .class_init = sstar_rtcpwc_class_init,
    },
};

DEFINE_TYPES(sstar_rtcpwc_types)
