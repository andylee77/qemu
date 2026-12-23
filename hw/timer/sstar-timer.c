/*
 * SigmaStar Infinity6C PM timers and watchdog (RIU bank 0x0030)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * One watchdog (registers 0x00-0x07) and three 32-bit timers (0x10, 0x20,
 * 0x30, seven registers each), all counting the 12 MHz crystal clock.
 *
 * Timer:
 *   +0 CTRL   bit 0 EN: count 0 to MAX, then over from 0; bit 1 TRIG:
 *             count 0 to MAX once and hold; setting one clears the other
 *             and restarts the count from 0. Bit 8: interrupt on a hit.
 *   +1 HIT    bit 0 set as the count reaches MAX; write 1, or start the
 *             count or write MAX, to clear. Bits 15:8 read 0.
 *   +2,+3     MAX, low and high halves
 *   +4,+5     the count, low and high; reading the low half latches the
 *             high half
 *   +6 DIV    the count runs at 12 MHz / (DIV + 1)
 * A stopped timer reads a count of 0. A hit with bit 8 set pulses the
 * timer's line; no driver clears anything in its handler.
 *
 * Watchdog:
 *   0x00 CLR  write 1 to restart the count from 0; reads 0
 *   0x02      WDT_RST_RSTLEN: bit 0 is set when the watchdog resets the
 *             chip; it survives that reset
 *   0x04,0x05 the timeout in counts, low and high; 0 is off
 *   0x06,0x07 the running count, low and high
 * The count matching the timeout resets the chip. The count is 32 bits
 * and wraps; a timeout written at or below it matches only after the wrap,
 * so a stop that clears MAX_H before MAX_L does not reset on the way.
 *
 * The bank's other registers hold what is written.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/misc/sstar-riu.h"
#include "hw/timer/sstar-timer.h"
#include "migration/vmstate.h"
#include "system/watchdog.h"

#define CLK_HZ              12000000

#define WDT_CLR             0x00
#define WDT_DUMMY           0x01
#define WDT_RST_RSTLEN      0x02
#define WDT_INTR_PERIOD     0x03
#define WDT_MAX_L           0x04
#define WDT_MAX_H           0x05
#define WDT_CNT_L           0x06
#define WDT_CNT_H           0x07

#define TMR_BASE(i)         (0x10 * ((i) + 1))
#define TMR_CTRL            0
#define TMR_HIT             1
#define TMR_MAX_L           2
#define TMR_MAX_H           3
#define TMR_CNT_L           4
#define TMR_CNT_H           5
#define TMR_DIV             6
#define TMR_NUM_REGS        7

#define CTRL_EN             BIT(0)
#define CTRL_TRIG           BIT(1)
#define CTRL_INT_EN         BIT(8)
#define CTRL_RUN            (CTRL_EN | CTRL_TRIG)

/* WDT_RST_RSTLEN at power-on; bits 8 and 11 as silicon reads them */
#define WDT_RST_POWER_ON    0x0900

static uint64_t ns_to_ticks(int64_t ns)
{
    return muldiv64(ns, CLK_HZ, NANOSECONDS_PER_SECOND);
}

/* The first instant @ticks counts have passed */
static int64_t ticks_to_ns(uint64_t ticks)
{
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, CLK_HZ) + 1;
}

static uint32_t ch_count(SStarTimerChannel *c, int64_t now)
{
    uint64_t n;

    if (!(c->ctrl & CTRL_RUN)) {
        return 0;
    }
    n = c->start_count + ns_to_ticks(now - c->start_ns) / (c->div + 1);
    if (c->ctrl & CTRL_EN) {
        return n % ((uint64_t)c->max + 1);
    }
    return MIN(n, c->max);
}

static void ch_rebase(SStarTimerChannel *c, int64_t now, uint32_t count)
{
    c->start_count = count;
    c->start_ns = now;
}

/* Schedule the next hit, if the count will reach MAX */
static void ch_arm(SStarTimerChannel *c, int64_t now)
{
    uint64_t k, n;

    if (!(c->ctrl & CTRL_RUN)) {
        timer_del(&c->timer);
        return;
    }
    k = c->start_count + ns_to_ticks(now - c->start_ns) / (c->div + 1);
    if (c->ctrl & CTRL_EN) {
        uint64_t period = (uint64_t)c->max + 1;

        n = k / period * period + c->max;
        if (n <= k) {
            n += period;
        }
    } else {
        if (k >= c->max) {
            timer_del(&c->timer);
            return;
        }
        n = c->max;
    }
    timer_mod(&c->timer, c->start_ns +
              ticks_to_ns((n - c->start_count) * (c->div + 1)));
}

static void ch_fire(SStarTimerState *s, int i)
{
    SStarTimerChannel *c = &s->ch[i];

    c->hit = 1;
    if (c->ctrl & CTRL_INT_EN) {
        qemu_irq_pulse(s->irq[i]);
    }
    ch_arm(c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void ch0_fire(void *opaque)
{
    ch_fire(opaque, 0);
}

static void ch1_fire(void *opaque)
{
    ch_fire(opaque, 1);
}

static void ch2_fire(void *opaque)
{
    ch_fire(opaque, 2);
}

static uint64_t ch_read(SStarTimerChannel *c, unsigned r)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t count;

    switch (r) {
    case TMR_CTRL:
        return c->ctrl;
    case TMR_HIT:
        return c->hit;
    case TMR_MAX_L:
        return c->max & 0xffff;
    case TMR_MAX_H:
        return c->max >> 16;
    case TMR_CNT_L:
        count = ch_count(c, now);
        c->cnt_h_latch = count >> 16;
        return count & 0xffff;
    case TMR_CNT_H:
        return c->cnt_h_latch;
    default:
        return c->div;
    }
}

static void ch_write(SStarTimerChannel *c, unsigned r, uint16_t v)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t count = ch_count(c, now);
    uint16_t ctrl, start;

    switch (r) {
    case TMR_CTRL:
        ctrl = v & (CTRL_RUN | CTRL_INT_EN);
        start = ctrl & ~c->ctrl & CTRL_RUN;
        if (start & CTRL_EN) {
            ctrl &= ~CTRL_TRIG;
        } else if (start & CTRL_TRIG) {
            ctrl &= ~CTRL_EN;
        }
        c->ctrl = ctrl;
        if (start) {
            c->hit = 0;
            ch_rebase(c, now, 0);
        }
        break;
    case TMR_HIT:
        if (v & 1) {
            c->hit = 0;
        }
        break;
    case TMR_MAX_L:
    case TMR_MAX_H:
        c->max = deposit32(c->max, r == TMR_MAX_H ? 16 : 0, 16, v);
        c->hit = 0;
        /* A count already past the new MAX starts over */
        ch_rebase(c, now, count > c->max ? 0 : count);
        break;
    case TMR_DIV:
        c->div = v;
        ch_rebase(c, now, count);
        break;
    default:
        return;
    }
    ch_arm(c, now);
}

static uint32_t wdt_count(SStarTimerState *s)
{
    if (!s->wdt_max) {
        return 0;
    }
    return ns_to_ticks(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                       s->wdt_start_ns);
}

/* Schedule the next match of the 32-bit count with the timeout */
static void wdt_arm(SStarTimerState *s)
{
    uint64_t k, n;

    if (!s->wdt_max) {
        timer_del(&s->wdt_timer);
        return;
    }
    k = ns_to_ticks(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->wdt_start_ns);
    n = deposit64(k, 0, 32, s->wdt_max);
    /* not confirmed on silicon: a timeout at or below the count waits */
    if (n <= k) {
        n += 1ULL << 32;
    }
    timer_mod(&s->wdt_timer, s->wdt_start_ns + ticks_to_ns(n));
}

static void wdt_expire(void *opaque)
{
    SStarTimerState *s = opaque;

    s->wdt_rst |= 1;
    watchdog_perform_action();
}

static uint64_t wdt_read(SStarTimerState *s, unsigned r)
{
    switch (r) {
    case WDT_DUMMY:
        return s->wdt_dummy;
    case WDT_RST_RSTLEN:
        return s->wdt_rst;
    case WDT_INTR_PERIOD:
        return s->wdt_intr_period;
    case WDT_MAX_L:
        return s->wdt_max & 0xffff;
    case WDT_MAX_H:
        return s->wdt_max >> 16;
    case WDT_CNT_L:
        return wdt_count(s) & 0xffff;
    case WDT_CNT_H:
        return wdt_count(s) >> 16;
    default:
        return 0;
    }
}

static void wdt_write(SStarTimerState *s, unsigned r, uint16_t v)
{
    uint32_t old = s->wdt_max;

    switch (r) {
    case WDT_CLR:
        if (v & 1) {
            s->wdt_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        break;
    case WDT_DUMMY:
        s->wdt_dummy = v;
        return;
    case WDT_RST_RSTLEN:
        s->wdt_rst = v;
        return;
    case WDT_INTR_PERIOD:
        s->wdt_intr_period = v;
        return;
    case WDT_MAX_L:
    case WDT_MAX_H:
        s->wdt_max = deposit32(s->wdt_max, r == WDT_MAX_H ? 16 : 0, 16, v);
        if (!old && s->wdt_max) {
            s->wdt_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        break;
    default:
        return;
    }
    wdt_arm(s);
}

/* The timer at @r, or -1 */
static int ch_index(unsigned r)
{
    for (int i = 0; i < SSTAR_TIMER_NUM; i++) {
        if (r >= TMR_BASE(i) && r < TMR_BASE(i) + TMR_NUM_REGS) {
            return i;
        }
    }
    return -1;
}

static uint16_t sstar_timer_reg_read(SStarTimerState *s, unsigned r)
{
    int i = ch_index(r);

    if (i >= 0) {
        return ch_read(&s->ch[i], r - TMR_BASE(i));
    }
    if (r <= WDT_CNT_H) {
        return wdt_read(s, r);
    }
    return s->regs[r];
}

static uint64_t sstar_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarTimerState *s = SSTAR_TIMER(opaque);

    /* The bytes past a register do not read it (or latch a count) */
    if ((addr & 3) >= 2) {
        return 0;
    }
    return sstar_riu_slot_read(sstar_timer_reg_read(s, SSTAR_RIU_REG(addr)),
                               addr, size);
}

static void sstar_timer_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    SStarTimerState *s = SSTAR_TIMER(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    int i = ch_index(r);
    bool w1c = i >= 0 && r == TMR_BASE(i) + TMR_HIT;
    uint16_t v;

    if ((addr & 3) >= 2) {
        return;
    }
    /* A byte write keeps the register's other byte */
    v = sstar_riu_slot_write(size == 1 && !w1c ? sstar_timer_reg_read(s, r) :
                             0, addr, size, value);
    if (i >= 0) {
        ch_write(&s->ch[i], r - TMR_BASE(i), v);
    } else if (r <= WDT_CNT_H) {
        wdt_write(s, r, v);
    } else {
        s->regs[r] = v;
    }
}

static const MemoryRegionOps sstar_timer_ops = {
    .read = sstar_timer_read,
    .write = sstar_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_timer_reset_hold(Object *obj, ResetType type)
{
    SStarTimerState *s = SSTAR_TIMER(obj);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int i = 0; i < SSTAR_TIMER_NUM; i++) {
        SStarTimerChannel *c = &s->ch[i];

        c->ctrl = 0;
        c->hit = 0;
        c->max = UINT32_MAX;
        c->div = 0;
        c->cnt_h_latch = 0;
        ch_rebase(c, now, 0);
        timer_del(&c->timer);
        qemu_irq_lower(s->irq[i]);
    }
    s->wdt_max = 0;
    s->wdt_start_ns = now;
    s->wdt_dummy = 0;
    s->wdt_intr_period = 0;
    timer_del(&s->wdt_timer);
    memset(s->regs, 0, sizeof(s->regs));
}

static void sstar_timer_init(Object *obj)
{
    SStarTimerState *s = SSTAR_TIMER(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    static QEMUTimerCB *const fire[SSTAR_TIMER_NUM] = {
        ch0_fire, ch1_fire, ch2_fire,
    };

    memory_region_init_io(&s->iomem, obj, &sstar_timer_ops, s,
                          TYPE_SSTAR_TIMER, SSTAR_TIMER_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int i = 0; i < ARRAY_SIZE(s->irq); i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    for (int i = 0; i < SSTAR_TIMER_NUM; i++) {
        timer_init_ns(&s->ch[i].timer, QEMU_CLOCK_VIRTUAL, fire[i], s);
    }
    timer_init_ns(&s->wdt_timer, QEMU_CLOCK_VIRTUAL, wdt_expire, s);
    /* Power-on value; a chip reset keeps it */
    s->wdt_rst = WDT_RST_POWER_ON;
}

static void sstar_timer_finalize(Object *obj)
{
    SStarTimerState *s = SSTAR_TIMER(obj);

    for (int i = 0; i < SSTAR_TIMER_NUM; i++) {
        timer_del(&s->ch[i].timer);
    }
    timer_del(&s->wdt_timer);
}

static const VMStateDescription vmstate_sstar_timer_channel = {
    .name = TYPE_SSTAR_TIMER "/channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, SStarTimerChannel),
        VMSTATE_UINT16(ctrl, SStarTimerChannel),
        VMSTATE_UINT16(hit, SStarTimerChannel),
        VMSTATE_UINT32(max, SStarTimerChannel),
        VMSTATE_UINT16(div, SStarTimerChannel),
        VMSTATE_UINT16(cnt_h_latch, SStarTimerChannel),
        VMSTATE_UINT32(start_count, SStarTimerChannel),
        VMSTATE_INT64(start_ns, SStarTimerChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_timer = {
    .name = TYPE_SSTAR_TIMER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, SStarTimerState, SSTAR_TIMER_NUM, 1,
                             vmstate_sstar_timer_channel, SStarTimerChannel),
        VMSTATE_TIMER(wdt_timer, SStarTimerState),
        VMSTATE_UINT32(wdt_max, SStarTimerState),
        VMSTATE_INT64(wdt_start_ns, SStarTimerState),
        VMSTATE_UINT16(wdt_rst, SStarTimerState),
        VMSTATE_UINT16(wdt_dummy, SStarTimerState),
        VMSTATE_UINT16(wdt_intr_period, SStarTimerState),
        VMSTATE_UINT16_ARRAY(regs, SStarTimerState, SSTAR_TIMER_BANK_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_timer_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_timer;
    rc->phases.hold = sstar_timer_reset_hold;
}

static const TypeInfo sstar_timer_type_info = {
    .name = TYPE_SSTAR_TIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarTimerState),
    .instance_init = sstar_timer_init,
    .instance_finalize = sstar_timer_finalize,
    .class_init = sstar_timer_class_init,
};

static void sstar_timer_register_types(void)
{
    type_register_static(&sstar_timer_type_info);
}

type_init(sstar_timer_register_types)
