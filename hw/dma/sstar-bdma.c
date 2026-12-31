/*
 * SigmaStar BDMA: a group of four byte DMA channels
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Each channel, 0x80 bytes apart, moves a byte count from a source to a
 * destination when its trigger bit is written, and then sets its done
 * bit, and its interrupt bit if enabled. The group has one interrupt
 * line, high while any channel's interrupt bit is set.
 *
 * The byte count is a 32-bit register, and nothing known limits it below
 * that. So the first SLICE bytes move in the write that starts the
 * transfer, and the rest a slice at a time from a timer, the channel busy
 * until the last: a short one is over at once, and a long one never holds
 * the machine. A transfer to the FSP moves only the bytes a waiting fire
 * asks for, and stays busy, with no done bit, until a fire has taken them
 * all. So a driver may start the channel before or after it triggers the
 * FSP.
 *
 * Either ends with no done bit on the channel's stop bit and on a 1 to its
 * busy bit, and starts over on a new trigger. One held for the FSP ends as
 * well when a channel of either group starts a new one to the FSP, and on
 * the FSP's reset bit.
 *
 * Endpoints: the MIU/IMI ports (DRAM, or the IMI SRAM as the port's
 * memory select says), a 32-bit pattern fill, the SPI flash read path
 * and the FSP's outside write buffer. Addresses on a port are MIU
 * addresses (DRAM offsets) or IMI offsets; on the SPI source, the flash
 * offset. Bus widths change nothing here.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/dma/sstar-bdma.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define REG_CTRL            0x00
#define REG_STATUS          0x01
#define REG_SEL             0x02
#define REG_MISC            0x03
#define REG_SRC_L           0x04
#define REG_SRC_H           0x05
#define REG_DST_L           0x06
#define REG_DST_H           0x07
#define REG_SIZE_L          0x08
#define REG_SIZE_H          0x09
#define REG_PATTERN_L       0x0a
#define REG_PATTERN_H       0x0b
#define REG_LINE_OFFSET     0x10

#define CTRL_TRIG           BIT(0)
#define CTRL_STOP           BIT(4)
#define STATUS_BUSY         BIT(1)
#define STATUS_INT          BIT(2)
#define STATUS_DONE         BIT(3)
#define STATUS_W1C          (STATUS_BUSY | STATUS_INT | STATUS_DONE)
#define MISC_DEC            BIT(0)
#define MISC_INT_EN         BIT(1)

/* Source and destination selects */
#define SEL_PORT0           0
#define SEL_PORT1           1
#define SEL_PATTERN         4
#define SEL_SPI             5
#define SEL_FSP             11

/* A port's memory, in REG_MISC bits 13:12 (port 0) and 15:14 (port 1) */
#define PORT_IMI            2

#define CHUNK               4096
/* A slice takes a few milliseconds at most; the pause lets the CPU in */
#define SLICE               (64 * KiB)
#define PAUSE_NS            (50 * SCALE_US)

static void bdma_update_irq(SStarBdmaState *s)
{
    bool level = false;

    for (int ch = 0; ch < SSTAR_BDMA_CHANNELS; ch++) {
        level |= s->regs[ch][REG_STATUS] & STATUS_INT;
    }
    qemu_set_irq(s->irq, level);
}

/*
 * The CPU address behind a port. MIU1 is taken as MIU0, the only DRAM
 * (not confirmed on silicon); an IMI address keeps its low 28 bits.
 */
static hwaddr bdma_port_addr(SStarBdmaState *s, uint16_t *r, int sel,
                             uint32_t addr)
{
    int mem = extract32(r[REG_MISC], sel == SEL_PORT0 ? 12 : 14, 2);

    if (mem == PORT_IMI) {
        return s->imi_base + (addr & 0x0fffffff);
    }
    return s->dram_base + addr;
}

/*
 * Give up a transfer that waits, for the FSP or for its next slice: idle,
 * and no done bit (not confirmed on silicon)
 */
static void bdma_drop(SStarBdmaState *s, int ch)
{
    s->held[ch] = false;
    timer_del(&s->ch[ch].timer);
    s->regs[ch][REG_STATUS] &= ~STATUS_BUSY;
}

static bool bdma_src(SStarBdmaState *s, uint16_t *r, int sel, uint32_t addr,
                     uint32_t done, uint8_t *buf, uint32_t len)
{
    uint32_t pattern;

    switch (sel) {
    case SEL_PORT0:
    case SEL_PORT1:
        dma_memory_read(&address_space_memory,
                        bdma_port_addr(s, r, sel, addr + done), buf, len,
                        MEMTXATTRS_UNSPECIFIED);
        return true;
    case SEL_PATTERN:
        pattern = r[REG_PATTERN_L] | r[REG_PATTERN_H] << 16;
        for (uint32_t i = 0; i < len; i++) {
            buf[i] = pattern >> (8 * ((done + i) & 3));
        }
        return true;
    case SEL_SPI:
        if (!s->fsp) {
            return false;
        }
        sstar_fsp_read(s->fsp, addr + done, buf, len);
        return true;
    default:
        return false;
    }
}

/* @taken is how many of the @len bytes the destination took */
static bool bdma_dst(SStarBdmaState *s, uint16_t *r, int sel, uint32_t addr,
                     uint32_t done, const uint8_t *buf, uint32_t len,
                     uint32_t *taken)
{
    *taken = len;
    switch (sel) {
    case SEL_PORT0:
    case SEL_PORT1:
        dma_memory_write(&address_space_memory,
                         bdma_port_addr(s, r, sel, addr + done), buf, len,
                         MEMTXATTRS_UNSPECIFIED);
        return true;
    case SEL_FSP:
        if (!s->fsp) {
            return false;
        }
        *taken = sstar_fsp_outside_write(s->fsp, buf, len);
        return true;
    default:
        return false;
    }
}

/* Run a channel on from where it is, for a slice */
static void bdma_run(SStarBdmaState *s, int ch)
{
    uint16_t *r = s->regs[ch];
    int src_sel = extract32(r[REG_SEL], 0, 4);
    int dst_sel = extract32(r[REG_SEL], 8, 4);
    uint32_t src = r[REG_SRC_L] | r[REG_SRC_H] << 16;
    uint32_t dst = r[REG_DST_L] | r[REG_DST_H] << 16;
    uint32_t size = r[REG_SIZE_L] | r[REG_SIZE_H] << 16;
    uint8_t buf[CHUNK];
    uint32_t start = s->pos[ch];
    bool fresh = !start;

    s->held[ch] = false;
    timer_del(&s->ch[ch].timer);
    while (s->pos[ch] < size) {
        uint32_t done = s->pos[ch];
        uint32_t len = MIN(CHUNK, size - done);
        uint32_t taken;

        if (done - start >= SLICE) {
            r[REG_STATUS] |= STATUS_BUSY;
            timer_mod(&s->ch[ch].timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PAUSE_NS);
            return;
        }
        if (!bdma_src(s, r, src_sel, src, done, buf, len)) {
            qemu_log_mask(LOG_UNIMP, "%s: channel %d: source %d\n",
                          TYPE_SSTAR_BDMA, ch, src_sel);
            break;
        }
        if (!bdma_dst(s, r, dst_sel, dst, done, buf, len, &taken)) {
            qemu_log_mask(LOG_UNIMP, "%s: channel %d: destination %d\n",
                          TYPE_SSTAR_BDMA, ch, dst_sel);
            break;
        }
        s->pos[ch] += taken;
        if (taken < len) {
            s->held[ch] = true;
            r[REG_STATUS] |= STATUS_BUSY;
            if (fresh && s->pos[ch]) {
                /* The transfer's first fire has finished without it all */
                qemu_log_mask(LOG_GUEST_ERROR, "%s: channel %d: %u of %u "
                              "bytes left after the FSP's fire\n",
                              TYPE_SSTAR_BDMA, ch, size - s->pos[ch], size);
            }
            return;
        }
    }

    r[REG_STATUS] = (r[REG_STATUS] & ~STATUS_BUSY) | STATUS_DONE;
    if (r[REG_MISC] & MISC_INT_EN) {
        r[REG_STATUS] |= STATUS_INT;
    }
    bdma_update_irq(s);
}

static void bdma_timer(void *opaque)
{
    SStarBdmaChannel *c = opaque;

    bdma_run(c->group, c - c->group->ch);
}

static void bdma_start(SStarBdmaState *s, int ch)
{
    uint16_t *r = s->regs[ch];

    if (r[REG_MISC] & MISC_DEC) {
        qemu_log_mask(LOG_UNIMP, "%s: channel %d: address decrement\n",
                      TYPE_SSTAR_BDMA, ch);
    }
    if (r[REG_LINE_OFFSET] & 1) {
        qemu_log_mask(LOG_UNIMP, "%s: channel %d: line-offset mode, "
                      "copied as one run\n", TYPE_SSTAR_BDMA, ch);
    }
    /* not confirmed on silicon: a start clears the last transfer's done bit */
    r[REG_STATUS] &= ~STATUS_DONE;
    bdma_drop(s, ch);
    s->pos[ch] = 0;
    if (s->fsp && extract32(r[REG_SEL], 8, 4) == SEL_FSP) {
        /* One channel feeds the FSP at a time (not confirmed on silicon) */
        sstar_fsp_outside_claim(s->fsp);
    }
    bdma_run(s, ch);
}

/* A fire of the FSP has come to wait for its outside bytes */
static void bdma_fsp_drq(void *opaque, int n, int level)
{
    SStarBdmaState *s = opaque;

    for (int ch = 0; level && ch < SSTAR_BDMA_CHANNELS; ch++) {
        if (s->held[ch]) {
            bdma_run(s, ch);
        }
    }
}

/* The FSP is to be fed anew: no held channel may feed it */
static void bdma_fsp_drop(void *opaque, int n, int level)
{
    SStarBdmaState *s = opaque;

    for (int ch = 0; level && ch < SSTAR_BDMA_CHANNELS; ch++) {
        if (s->held[ch]) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: channel %d: transfer to the "
                          "FSP given up by a new one, %u bytes in\n",
                          TYPE_SSTAR_BDMA, ch, s->pos[ch]);
            bdma_drop(s, ch);
        }
    }
}

static uint64_t sstar_bdma_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarBdmaState *s = SSTAR_BDMA(opaque);
    int ch = addr / SSTAR_BDMA_CH_STRIDE;
    int reg = SSTAR_RIU_REG(addr % SSTAR_BDMA_CH_STRIDE);

    return sstar_riu_slot_read(s->regs[ch][reg], addr, size);
}

static void sstar_bdma_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    SStarBdmaState *s = SSTAR_BDMA(opaque);
    int ch = addr / SSTAR_BDMA_CH_STRIDE;
    int reg = SSTAR_RIU_REG(addr % SSTAR_BDMA_CH_STRIDE);
    uint16_t *r = s->regs[ch];
    uint16_t v = sstar_riu_slot_write(reg == REG_STATUS ? 0 : r[reg], addr,
                                      size, value);

    switch (reg) {
    case REG_CTRL:
        /* not confirmed on silicon: the stop bit clears itself, as trig does */
        r[reg] = v & ~(CTRL_TRIG | CTRL_STOP);
        if (v & CTRL_STOP) {
            bdma_drop(s, ch);
        } else if (v & CTRL_TRIG) {
            bdma_start(s, ch);
        }
        break;
    case REG_STATUS:
        /* busy, interrupt and done clear on a 1 */
        r[reg] &= ~(v & STATUS_W1C);
        if (v & STATUS_BUSY) {
            /*
             * The vendor's drivers clear busy before they set a channel
             * up, and as they give one up after a timeout; never while a
             * transfer runs. Not confirmed on silicon: that ends it.
             */
            bdma_drop(s, ch);
        }
        bdma_update_irq(s);
        break;
    default:
        r[reg] = v;
    }
}

static const MemoryRegionOps sstar_bdma_ops = {
    .read = sstar_bdma_read,
    .write = sstar_bdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* Reset values are not known; idle and empty is the least surprising */
static void sstar_bdma_reset_hold(Object *obj, ResetType type)
{
    SStarBdmaState *s = SSTAR_BDMA(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->pos, 0, sizeof(s->pos));
    for (int ch = 0; ch < SSTAR_BDMA_CHANNELS; ch++) {
        bdma_drop(s, ch);
    }
    bdma_update_irq(s);
}

static void sstar_bdma_init(Object *obj)
{
    SStarBdmaState *s = SSTAR_BDMA(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_bdma_ops, s,
                          TYPE_SSTAR_BDMA, SSTAR_BDMA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), bdma_fsp_drq, "fsp-drq", 1);
    qdev_init_gpio_in_named(DEVICE(obj), bdma_fsp_drop, "fsp-drop", 1);
    for (int ch = 0; ch < SSTAR_BDMA_CHANNELS; ch++) {
        s->ch[ch].group = s;
        timer_init_ns(&s->ch[ch].timer, QEMU_CLOCK_VIRTUAL, bdma_timer,
                      &s->ch[ch]);
    }
}

static void sstar_bdma_finalize(Object *obj)
{
    SStarBdmaState *s = SSTAR_BDMA(obj);

    for (int ch = 0; ch < SSTAR_BDMA_CHANNELS; ch++) {
        timer_del(&s->ch[ch].timer);
    }
}

static const VMStateDescription vmstate_sstar_bdma_channel = {
    .name = "sstar-bdma-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, SStarBdmaChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_bdma = {
    .name = TYPE_SSTAR_BDMA,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarBdmaState, SSTAR_BDMA_CHANNELS,
                               SSTAR_BDMA_CH_REGS),
        VMSTATE_UINT32_ARRAY(pos, SStarBdmaState, SSTAR_BDMA_CHANNELS),
        VMSTATE_BOOL_ARRAY(held, SStarBdmaState, SSTAR_BDMA_CHANNELS),
        VMSTATE_STRUCT_ARRAY(ch, SStarBdmaState, SSTAR_BDMA_CHANNELS, 1,
                             vmstate_sstar_bdma_channel, SStarBdmaChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_bdma_props[] = {
    DEFINE_PROP_LINK("fsp", SStarBdmaState, fsp, TYPE_SSTAR_FSP,
                     SStarFspState *),
    DEFINE_PROP_UINT64("dram-base", SStarBdmaState, dram_base, 0x20000000),
    DEFINE_PROP_UINT64("imi-base", SStarBdmaState, imi_base, 0xa0000000),
};

static void sstar_bdma_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_bdma;
    device_class_set_props(dc, sstar_bdma_props);
    rc->phases.hold = sstar_bdma_reset_hold;
}

static const TypeInfo sstar_bdma_type_info = {
    .name = TYPE_SSTAR_BDMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarBdmaState),
    .instance_init = sstar_bdma_init,
    .instance_finalize = sstar_bdma_finalize,
    .class_init = sstar_bdma_class_init,
};

static void sstar_bdma_register_types(void)
{
    type_register_static(&sstar_bdma_type_info);
}

type_init(sstar_bdma_register_types)
