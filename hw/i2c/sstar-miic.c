/*
 * SigmaStar Infinity6C MIIC I2C master
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * One MIIC controller: a master that software steps through a transfer one
 * bus event at a time ("RIU mode"), and a DMA engine that moves a whole
 * message (not modelled: its registers hold what is written). 16-bit
 * registers in the RIU's 4-byte slots; the vendor driver also writes the
 * command and data bytes alone:
 *
 *   0x00  config: bit 0 master reset, 2 interrupt enable, the rest stored
 *   0x01  commands: byte +0 bit 0 START (or a repeated START), byte +1
 *         bit 0 (bit 8) STOP; they read 0
 *   0x02  bits 7:0 a byte to send; bit 8 the slave's ACK (0) or NACK (1)
 *   0x03  bits 7:0 the byte received; a write of bit 8 receives one, with
 *         bit 9 the master's ACK (0) or NACK (1) after it
 *   0x04  bit 0 the flag: a START, STOP, byte sent or byte received has
 *         completed; write 1 to clear
 *   0x05  status: bit 8 START done, 9 STOP done, 10 byte received, 11 byte
 *         sent; they clear with the flag
 *   0x08-0x12  bus timing counts, stored
 *   0x20-0x34  DMA, stored
 *
 * Each step completes during the write that starts it: the driver only
 * polls. The first byte sent after a START is the address and direction.
 * The controllers' interrupt, shared by all three, is raised by the flag
 * while bit 2 of register 0x00 is set; the vendor driver never sets it.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/i2c/sstar-miic.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "trace.h"

#define R_CONFIG        0x00
#define R_CMD           0x01
#define R_WDATA         0x02
#define R_RDATA         0x03
#define R_FLAG          0x04
#define R_STATUS        0x05
#define R_TSUTHD        0x10
#define R_DMA_CONFIG    0x20
#define R_DMA_DONE      0x24
#define R_DMA_RESERVED  0x30

#define CFG_RST         BIT(0)
#define CFG_ENINT       BIT(2)
#define CMD_START       BIT(0)
#define CMD_STOP        BIT(8)
#define WDATA_NACK      BIT(8)
#define RDATA_TRIGGER   BIT(8)
#define RDATA_NACK      BIT(9)
#define FLAG_INT        BIT(0)
#define STS_START       BIT(8)
#define STS_STOP        BIT(9)
#define STS_RXDONE      BIT(10)
#define STS_TXDONE      BIT(11)
#define DMA_CFG_INTEN   BIT(2)
#define DMA_DONE        BIT(0)

static void miic_update(SStarMiicState *s)
{
    bool level = ((s->regs[R_CONFIG] & CFG_ENINT) &&
                  (s->regs[R_FLAG] & FLAG_INT)) ||
                 ((s->regs[R_DMA_CONFIG] & DMA_CFG_INTEN) &&
                  (s->regs[R_DMA_DONE] & DMA_DONE));

    qemu_set_irq(s->irq, level);
}

/* A step is over: the flag and its status bit */
static void miic_done(SStarMiicState *s, uint16_t status)
{
    s->regs[R_STATUS] = status;
    s->regs[R_FLAG] |= FLAG_INT;
}

static void miic_end(SStarMiicState *s)
{
    if (s->open) {
        i2c_end_transfer(s->bus);
    }
    s->open = false;
    s->started = false;
}

static void miic_start(SStarMiicState *s)
{
    /* With a transfer open this is a repeated START */
    s->started = true;
    miic_done(s, STS_START);
}

static void miic_stop(SStarMiicState *s)
{
    miic_end(s);
    miic_done(s, STS_STOP);
}

static void miic_send(SStarMiicState *s, uint8_t byte)
{
    bool nack;

    if (s->started) {
        /*
         * The address byte: 7-bit address and the direction. After a
         * repeated START to another address, the device of the first one
         * still answers: QEMU's I2C core looks for the address only when
         * no transfer is open. A repeated START that turns the same device
         * around, to read what a write chose, is not affected.
         */
        s->started = false;
        nack = i2c_start_transfer(s->bus, byte >> 1, byte & 1) != 0;
        s->open = !nack;
        s->reading = byte & 1;
        if (nack) {
            i2c_end_transfer(s->bus);
        }
    } else if (s->open && !s->reading) {
        nack = i2c_send(s->bus, byte) != 0;
    } else {
        nack = true;
    }
    trace_sstar_miic_send(byte, nack);
    s->regs[R_WDATA] = byte | (nack ? WDATA_NACK : 0);
    miic_done(s, STS_TXDONE);
}

static void miic_recv(SStarMiicState *s, bool nack)
{
    uint8_t byte = 0xff;

    if (s->open && s->reading) {
        byte = i2c_recv(s->bus);
        if (nack) {
            i2c_nack(s->bus);
        }
    }
    trace_sstar_miic_recv(byte, nack);
    s->regs[R_RDATA] = byte | (nack ? RDATA_NACK : 0);
    miic_done(s, STS_RXDONE);
}

static uint64_t miic_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarMiicState *s = SSTAR_MIIC(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v = reg == R_CMD ? 0 : s->regs[reg];

    return sstar_riu_slot_read(v, addr, size);
}

static void miic_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
    SStarMiicState *s = SSTAR_MIIC(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    unsigned byte = addr & 3;
    uint16_t v = sstar_riu_slot_write(0, addr, size, value);
    /* The register's bits this access writes */
    uint16_t lanes = size == 1 ? 0xff << (byte * 8) : 0xffff;

    if (byte >= 2) {
        return;
    }
    switch (reg) {
    case R_CONFIG:
        s->regs[reg] = (s->regs[reg] & ~lanes) | (v & lanes);
        if (v & lanes & CFG_RST) {
            miic_end(s);
            s->regs[R_STATUS] = 0;
        }
        break;
    case R_CMD:
        if (v & lanes & CMD_START) {
            miic_start(s);
        }
        if (v & lanes & CMD_STOP) {
            miic_stop(s);
        }
        break;
    case R_WDATA:
        if (lanes & 0xff) {
            miic_send(s, v);
        }
        break;
    case R_RDATA:
        if (lanes & RDATA_TRIGGER && v & RDATA_TRIGGER) {
            miic_recv(s, v & RDATA_NACK);
        }
        break;
    case R_FLAG:
        if (v & lanes & FLAG_INT) {
            s->regs[R_FLAG] &= ~FLAG_INT;
            s->regs[R_STATUS] = 0;
        }
        break;
    case R_STATUS:
        break;
    case R_DMA_DONE:
        s->regs[reg] &= ~(v & lanes & DMA_DONE);
        break;
    default:
        s->regs[reg] = (s->regs[reg] & ~lanes) | (v & lanes);
        break;
    }
    miic_update(s);
}

static const MemoryRegionOps miic_ops = {
    .read = miic_read,
    .write = miic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void miic_reset_hold(Object *obj, ResetType type)
{
    SStarMiicState *s = SSTAR_MIIC(obj);

    miic_end(s);
    memset(s->regs, 0, sizeof(s->regs));
    /*
     * Fields no driver writes, as a running unit reads them: probably
     * their reset values; not confirmed on silicon
     */
    s->regs[R_TSUTHD] = 0xff00;
    s->regs[R_DMA_CONFIG] = 0x0002;
    s->regs[R_DMA_RESERVED] = 0xfd00;
    s->reading = false;
}

static void miic_reset_exit(Object *obj, ResetType type)
{
    miic_update(SSTAR_MIIC(obj));
}

static void miic_realize(DeviceState *dev, Error **errp)
{
    SStarMiicState *s = SSTAR_MIIC(dev);

    /* The SoC's child name: i2c0, i2c1, i2c2 for -device ...,bus=i2c1 */
    s->bus = i2c_init_bus(dev,
                          object_get_canonical_path_component(OBJECT(dev)));
}

static void miic_init(Object *obj)
{
    SStarMiicState *s = SSTAR_MIIC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &miic_ops, s, TYPE_SSTAR_MIIC,
                          SSTAR_MIIC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_sstar_miic = {
    .name = TYPE_SSTAR_MIIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarMiicState, SSTAR_MIIC_NUM_REGS),
        VMSTATE_BOOL(started, SStarMiicState),
        VMSTATE_BOOL(open, SStarMiicState),
        VMSTATE_BOOL(reading, SStarMiicState),
        VMSTATE_END_OF_LIST()
    }
};

static void miic_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = miic_realize;
    dc->vmsd = &vmstate_sstar_miic;
    rc->phases.hold = miic_reset_hold;
    rc->phases.exit = miic_reset_exit;
}

static const TypeInfo miic_type_info = {
    .name = TYPE_SSTAR_MIIC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarMiicState),
    .instance_init = miic_init,
    .class_init = miic_class_init,
};

static void miic_register_types(void)
{
    type_register_static(&miic_type_info);
}

type_init(miic_register_types)
