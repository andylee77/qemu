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
 * line, high while any channel's interrupt bit is set. A transfer here
 * completes at once.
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

static bool bdma_dst(SStarBdmaState *s, uint16_t *r, int sel, uint32_t addr,
                     uint32_t done, const uint8_t *buf, uint32_t len)
{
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
        sstar_fsp_outside_write(s->fsp, buf, len);
        return true;
    default:
        return false;
    }
}

static void bdma_run(SStarBdmaState *s, int ch)
{
    uint16_t *r = s->regs[ch];
    int src_sel = extract32(r[REG_SEL], 0, 4);
    int dst_sel = extract32(r[REG_SEL], 8, 4);
    uint32_t src = r[REG_SRC_L] | r[REG_SRC_H] << 16;
    uint32_t dst = r[REG_DST_L] | r[REG_DST_H] << 16;
    uint32_t size = r[REG_SIZE_L] | r[REG_SIZE_H] << 16;
    uint8_t buf[CHUNK];

    if (r[REG_MISC] & MISC_DEC) {
        qemu_log_mask(LOG_UNIMP, "%s: channel %d: address decrement\n",
                      TYPE_SSTAR_BDMA, ch);
    }
    if (r[REG_LINE_OFFSET] & 1) {
        qemu_log_mask(LOG_UNIMP, "%s: channel %d: line-offset mode, "
                      "copied as one run\n", TYPE_SSTAR_BDMA, ch);
    }
    for (uint32_t done = 0; done < size; done += CHUNK) {
        uint32_t len = MIN(CHUNK, size - done);

        if (!bdma_src(s, r, src_sel, src, done, buf, len)) {
            qemu_log_mask(LOG_UNIMP, "%s: channel %d: source %d\n",
                          TYPE_SSTAR_BDMA, ch, src_sel);
            break;
        }
        if (!bdma_dst(s, r, dst_sel, dst, done, buf, len)) {
            qemu_log_mask(LOG_UNIMP, "%s: channel %d: destination %d\n",
                          TYPE_SSTAR_BDMA, ch, dst_sel);
            break;
        }
    }

    r[REG_CTRL] &= ~CTRL_TRIG;
    r[REG_STATUS] = (r[REG_STATUS] & ~STATUS_BUSY) | STATUS_DONE;
    if (r[REG_MISC] & MISC_INT_EN) {
        r[REG_STATUS] |= STATUS_INT;
    }
    bdma_update_irq(s);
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
    uint16_t v = sstar_riu_slot_write(r[reg], addr, size, value);

    switch (reg) {
    case REG_CTRL:
        r[reg] = v;
        if (v & CTRL_TRIG) {
            bdma_run(s, ch);
        }
        break;
    case REG_STATUS:
        /* busy, interrupt and done clear on a 1 */
        r[reg] &= ~(v & STATUS_W1C);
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
    bdma_update_irq(s);
}

static void sstar_bdma_init(Object *obj)
{
    SStarBdmaState *s = SSTAR_BDMA(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_bdma_ops, s,
                          TYPE_SSTAR_BDMA, SSTAR_BDMA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_sstar_bdma = {
    .name = TYPE_SSTAR_BDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarBdmaState, SSTAR_BDMA_CHANNELS,
                               SSTAR_BDMA_CH_REGS),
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
    .class_init = sstar_bdma_class_init,
};

static void sstar_bdma_register_types(void)
{
    type_register_static(&sstar_bdma_type_info);
}

type_init(sstar_bdma_register_types)
