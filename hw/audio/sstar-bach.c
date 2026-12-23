/*
 * SigmaStar Infinity6C audio codec (BACH): the capture DMA
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The codec's capture engine, WDMA1, writes interleaved S16_LE frames
 * into a ring in memory at the sample rate and counts the bytes written
 * and not yet taken; software reads the count, copies a period out and
 * tells the engine how much it took. This device covers banks 0x1502 and
 * 0x1503; every register is storage except (8-bit offsets, bank 0x1502):
 *
 *   0x02        bits 9:8: the writer's rate, 8, 16, 32 or 48 kHz
 *   0x80        bit 14 the trigger interrupt's enable, bit 11 the ring
 *               full interrupt's, bit 9 clears the ring full flag
 *   0x90        flags (read only): bit 0 the level at or below 0x9C,
 *               bit 1 the level at or above 0x9A, bit 5 the ring full;
 *               bit 6 (the local buffer full) never set; bits 4:2 as
 *               the idle reader shows them
 *   0x92        bit 15 enable, bit 14 init (level 0, writes from the
 *               base), bit 13 trigger (each toggle takes 0x98 from the
 *               level), bit 12 latch the level into 0x9E, bits 11:0 the
 *               ring's address bits 15:4
 *   0x94        bits 14:0: the ring's address bits 30:16, a MIU address
 *   0x96, 0x98  the ring's size, the bytes a trigger takes, both / 16
 *   0x9A, 0x9C  the trigger and underrun thresholds, / 16
 *   0x9E        the level count: 16-byte units, the 64-byte local
 *               buffer counted once filled
 *   0xEE        bit 14: one channel per frame instead of two
 *
 * and bank 0x1503 offset 0x0E bit 1, the DMA interrupt's top enable.
 * The interrupt is the trigger flag with its enable, or the full flag
 * with its own. The samples are the "mic" property's source: a tone, a
 * WAV file or the audiodev, the left channel first.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/audio/sstar-bach.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

/* Bank 0x1502, by 16-bit register (the vendor's 8-bit offset / 2) */
#define R_RATE          0x01
#define R_DMA_CTRL      0x40
#define R_FLAGS         0x48
#define R_WR_CTRL       0x49
#define R_WR_BASE_HI    0x4a
#define R_WR_BUF_SIZE   0x4b
#define R_WR_TRIG_SIZE  0x4c
#define R_WR_OVERRUN    0x4d
#define R_WR_UNDERRUN   0x4e
#define R_WR_LEVEL      0x4f
#define R_MONO          0x77
/* Bank 0x1503 */
#define R_INT_EN        (0x80 + 0x07)

#define CTRL_WR_TRIG_EN     BIT(14)
#define CTRL_WR_FULL_EN     BIT(11)
#define CTRL_WR_FULL_CLR    BIT(9)

#define WR_ENABLE           BIT(15)
#define WR_INIT             BIT(14)
#define WR_TRIG             BIT(13)
#define WR_LATCH            BIT(12)

#define FL_WR_UNDERRUN      BIT(0)
#define FL_WR_TRIG          BIT(1)
#define FL_WR_FULL          BIT(5)
/* The reader's underrun, overrun and empty flags, as it idles */
#define FL_RD_IDLE          0x001c      /* not confirmed on silicon */

#define MONO_WR             BIT(14)
#define INT_EN_DMA          BIT(1)

#define RATE_RESET          0x0080
#define LOCALBUF            64          /* bytes ahead of the ring */
#define CHUNK               256         /* frames written at once */

static const uint32_t bach_rates[4] = { 8000, 16000, 32000, 48000 };

static void bach_schedule(SStarBachState *s);

static uint32_t bach_rate(SStarBachState *s)
{
    /* Bits 11:10 are written the same; bits 9:8 are taken */
    return bach_rates[extract32(s->regs[R_RATE], 8, 2)];
}

static unsigned bach_frame_bytes(SStarBachState *s)
{
    /* not confirmed on silicon: a camera leaves the mono mode off */
    return s->regs[R_MONO] & MONO_WR ? 2 : 4;
}

static uint64_t bach_wdma1_ring_base(SStarBachState *s)
{
    return (uint64_t)extract32(s->regs[R_WR_BASE_HI], 0, 15) << 16 |
           extract32(s->regs[R_WR_CTRL], 0, 12) << 4;
}

static uint32_t bach_wdma1_ring_bytes(SStarBachState *s)
{
    return s->regs[R_WR_BUF_SIZE] * 16;
}

/* The level count: the ring's bytes plus the filled local buffer, / 16 */
static uint16_t bach_raw(SStarBachState *s)
{
    if (s->written < LOCALBUF) {
        return s->written / 16;
    }
    return (LOCALBUF + s->level) / 16;
}

static uint16_t bach_dma_flags_value(SStarBachState *s)
{
    uint16_t raw = bach_raw(s);
    uint16_t v = FL_RD_IDLE;

    if (raw >= s->regs[R_WR_OVERRUN]) {
        v |= FL_WR_TRIG;
    }
    if (raw <= s->regs[R_WR_UNDERRUN]) {
        v |= FL_WR_UNDERRUN;
    }
    if (s->full) {
        v |= FL_WR_FULL;
    }
    return v;
}

static void bach_irq_line_update(SStarBachState *s)
{
    uint16_t fl = bach_dma_flags_value(s);
    uint16_t ctrl = s->regs[R_DMA_CTRL];
    bool on = ((fl & FL_WR_TRIG) && (ctrl & CTRL_WR_TRIG_EN)) ||
              ((fl & FL_WR_FULL) && (ctrl & CTRL_WR_FULL_EN));

    qemu_set_irq(s->irq, on && (s->regs[R_INT_EN] & INT_EN_DMA));
}

/* Write n frames from the microphone into the ring, as far as it holds */
static void bach_capture(SStarBachState *s, uint64_t n)
{
    unsigned fb = bach_frame_bytes(s);
    uint32_t size = bach_wdma1_ring_bytes(s);
    uint64_t base = bach_wdma1_ring_base(s);
    uint8_t buf[CHUNK * 4];

    if (!size) {
        return;
    }
    if (s->wpos >= size || size - s->wpos < fb) {
        s->wpos = 0;
    }
    /* Past a full ring the frames are lost */
    n = MIN(n, size / fb + 1);
    while (n) {
        uint32_t room = s->level < size ? (size - s->level) / fb : 0;
        uint32_t k = MIN(MIN(n, room), MIN(CHUNK, (size - s->wpos) / fb));

        if (!k) {
            if (!s->full) {
                trace_sstar_bach_full(s->level);
            }
            /* not confirmed on silicon: the engine stops on a full ring */
            s->full = true;
            break;
        }
        for (uint32_t i = 0; i < k; i++) {
            int16_t f[2];

            ingenic_mic_frame(&s->mic_src, s->rate, f);
            stw_le_p(buf + i * fb, f[0]);
            if (fb == 4) {
                stw_le_p(buf + i * fb + 2, f[1]);
            }
        }
        address_space_write(&s->miu_as, base + s->wpos,
                            MEMTXATTRS_UNSPECIFIED, buf, k * fb);
        s->wpos += k * fb;
        /* the mono mode changed on the way can leave half a frame */
        if (size - s->wpos < fb) {
            s->wpos = 0;
        }
        s->level += k * fb;
        s->written = MIN(s->written + k * fb, LOCALBUF);
        n -= k;
    }
}

/* Bring the ring up to the virtual clock */
static void bach_ring_fill_to_now(SStarBachState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t due;

    if (!s->running || now < s->t0) {
        return;
    }
    due = muldiv64(now - s->t0, s->rate, NANOSECONDS_PER_SECOND);
    if (due > s->frames) {
        bach_capture(s, due - s->frames);
        s->frames = due;
    }
}

static void bach_clock_restart(SStarBachState *s)
{
    s->t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->frames = 0;
}

static void bach_ring_reset(SStarBachState *s)
{
    s->level = 0;
    s->written = 0;
    s->wpos = 0;
    s->full = false;
    if (s->running) {
        bach_clock_restart(s);
    }
}

static void bach_start(SStarBachState *s)
{
    s->running = true;
    s->rate = bach_rate(s);
    bach_clock_restart(s);
    ingenic_mic_open(&s->mic_src, s->audio_be, s->rate);
    ingenic_mic_set_active(&s->mic_src, true);
    trace_sstar_bach_start(s->rate, bach_wdma1_ring_base(s),
                           bach_wdma1_ring_bytes(s), bach_frame_bytes(s));
}

static void bach_stop(SStarBachState *s)
{
    s->running = false;
    timer_del(s->timer);
    ingenic_mic_set_active(&s->mic_src, false);
    trace_sstar_bach_stop(s->frames, s->level);
}

static void bach_wdma1_timer_cb(void *opaque)
{
    SStarBachState *s = opaque;

    bach_ring_fill_to_now(s);
    bach_irq_line_update(s);
    bach_schedule(s);
}

/*
 * Wake when the level reaches the trigger threshold or fills the ring,
 * and at least every 5 ms to keep the host microphone flowing
 */
static void bach_schedule(SStarBachState *s)
{
    unsigned fb = bach_frame_bytes(s);
    uint32_t size = bach_wdma1_ring_bytes(s);
    uint32_t thr = s->regs[R_WR_OVERRUN] * 16;
    uint64_t k = MAX(s->rate / 200, 1);

    if (!s->running) {
        return;
    }
    if (thr > LOCALBUF && s->level < thr - LOCALBUF) {
        k = MIN(k, DIV_ROUND_UP(thr - LOCALBUF - s->level, fb));
    }
    if (s->level < size) {
        k = MIN(k, DIV_ROUND_UP(size - s->level, fb));
    }
    k = MAX(k, 1);
    timer_mod(s->timer, s->t0 + muldiv64(s->frames + k,
                                         NANOSECONDS_PER_SECOND, s->rate) + 1);
}

/* @v is the register's new value, @bits what the access itself writes */
static void bach_reg_write(SStarBachState *s, unsigned reg, uint16_t v,
                           uint16_t bits)
{
    uint16_t old = s->regs[reg];

    switch (reg) {
    case R_FLAGS:
    case R_WR_LEVEL:
        return;
    case R_RATE:
        s->regs[reg] = v;
        if (s->running && bach_rate(s) != s->rate) {
            s->rate = bach_rate(s);
            bach_clock_restart(s);
            ingenic_mic_open(&s->mic_src, s->audio_be, s->rate);
        }
        return;
    case R_DMA_CTRL:
        s->regs[reg] = v;
        if (bits & CTRL_WR_FULL_CLR) {
            s->full = false;
        }
        return;
    case R_WR_CTRL:
        s->regs[reg] = v;
        if (bits & WR_INIT) {
            bach_ring_reset(s);
        }
        if ((old ^ v) & WR_TRIG) {
            uint32_t take = s->regs[R_WR_TRIG_SIZE] * 16;

            /* not confirmed on silicon: the count is taken from the level */
            s->level -= MIN(s->level, take);
            trace_sstar_bach_trig(take, s->level);
        }
        if ((v & WR_ENABLE) && !s->running) {
            bach_start(s);
        } else if (!(v & WR_ENABLE) && s->running) {
            bach_stop(s);
        }
        if (v & WR_LATCH) {
            s->latched = bach_raw(s);
        }
        return;
    default:
        s->regs[reg] = v;
    }
}

static uint64_t bach_bank_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarBachState *s = SSTAR_BACH(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v;

    switch (reg) {
    case R_FLAGS:
        bach_ring_fill_to_now(s);
        v = bach_dma_flags_value(s);
        bach_irq_line_update(s);
        break;
    case R_WR_LEVEL:
        bach_ring_fill_to_now(s);
        if (s->regs[R_WR_CTRL] & WR_LATCH) {
            s->latched = bach_raw(s);
        }
        v = s->latched;
        bach_irq_line_update(s);
        break;
    default:
        v = s->regs[reg];
    }
    return sstar_riu_slot_read(v, addr, size);
}

static void bach_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
    SStarBachState *s = SSTAR_BACH(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    /* What came before the write is written under the old settings */
    bach_ring_fill_to_now(s);
    bach_reg_write(s, reg, sstar_riu_slot_write(s->regs[reg], addr, size,
                                                value),
                   sstar_riu_slot_write(0, addr, size, value));
    bach_irq_line_update(s);
    bach_schedule(s);
}

static const MemoryRegionOps bach_ops = {
    .read = bach_bank_read,
    .write = bach_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void bach_reset_hold(Object *obj, ResetType type)
{
    SStarBachState *s = SSTAR_BACH(obj);

    if (s->running) {
        bach_stop(s);
    }
    memset(s->regs, 0, sizeof(s->regs));
    /* Read so before any driver write */
    s->regs[R_RATE] = RATE_RESET;
    bach_ring_reset(s);
    s->latched = 0;
    s->frames = 0;
}

static void bach_reset_exit(Object *obj, ResetType type)
{
    bach_irq_line_update(SSTAR_BACH(obj));
}

static void bach_init(Object *obj)
{
    SStarBachState *s = SSTAR_BACH(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &bach_ops, s, TYPE_SSTAR_BACH,
                          SSTAR_BACH_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bach_wdma1_timer_cb, s);
}

static void bach_finalize(Object *obj)
{
    timer_free(SSTAR_BACH(obj)->timer);
}

static void bach_realize(DeviceState *dev, Error **errp)
{
    SStarBachState *s = SSTAR_BACH(dev);
    Error *err = NULL;

    if (!s->miu) {
        error_setg(errp, "the 'miu' link must be set");
        return;
    }
    if (!ingenic_mic_init(&s->mic_src, TYPE_SSTAR_BACH, s->mic, errp)) {
        return;
    }
    /* An audiodev that cannot start costs only the host's microphone */
    if (!audio_be_check(&s->audio_be, &err)) {
        warn_report_err(err);
    }
    address_space_init(&s->miu_as, s->miu, "sstar-bach-miu");
}

static void bach_unrealize(DeviceState *dev)
{
    ingenic_mic_cleanup(&SSTAR_BACH(dev)->mic_src);
}

static int bach_post_load(void *opaque, int version_id)
{
    SStarBachState *s = opaque;

    if (s->written > LOCALBUF) {
        return -EINVAL;
    }
    if (!s->running) {
        return 0;
    }
    /* the rate follows its register, and the clock stays in 64 bits */
    if (s->rate != bach_rate(s) || s->t0 < 0 || s->t0 > INT64_MAX / 2 ||
        s->frames / s->rate > INT64_MAX / 4 / NANOSECONDS_PER_SECOND) {
        return -EINVAL;
    }
    ingenic_mic_open(&s->mic_src, s->audio_be, s->rate);
    ingenic_mic_set_active(&s->mic_src, true);
    if (!timer_pending(s->timer)) {
        bach_schedule(s);
    }
    return 0;
}

static const VMStateDescription vmstate_sstar_bach = {
    .name = TYPE_SSTAR_BACH,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = bach_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarBachState, SSTAR_BACH_NUM_REGS),
        VMSTATE_UINT32(level, SStarBachState),
        VMSTATE_UINT32(written, SStarBachState),
        VMSTATE_UINT32(wpos, SStarBachState),
        VMSTATE_BOOL(full, SStarBachState),
        VMSTATE_UINT16(latched, SStarBachState),
        VMSTATE_BOOL(running, SStarBachState),
        VMSTATE_UINT32(rate, SStarBachState),
        VMSTATE_INT64(t0, SStarBachState),
        VMSTATE_UINT64(frames, SStarBachState),
        VMSTATE_TIMER_PTR(timer, SStarBachState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property bach_props[] = {
    DEFINE_AUDIO_PROPERTIES(SStarBachState, audio_be),
    DEFINE_PROP_STRING("mic", SStarBachState, mic),
    DEFINE_PROP_LINK("miu", SStarBachState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void bach_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = bach_realize;
    dc->unrealize = bach_unrealize;
    dc->vmsd = &vmstate_sstar_bach;
    device_class_set_props(dc, bach_props);
    rc->phases.hold = bach_reset_hold;
    rc->phases.exit = bach_reset_exit;
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
}

static const TypeInfo bach_type_info = {
    .name = TYPE_SSTAR_BACH,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarBachState),
    .instance_init = bach_init,
    .instance_finalize = bach_finalize,
    .class_init = bach_class_init,
};

static void bach_register_types(void)
{
    type_register_static(&bach_type_info);
}

type_init(bach_register_types)
