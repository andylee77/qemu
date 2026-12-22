/*
 * SigmaStar Infinity6C FCIE SD host
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * An SD host that runs one command, with or without data, per job. The
 * registers are 16 bits in the RIU's 4-byte slots, on three banks: the
 * host, the 64-byte CIFD buffer, one more. Those used here:
 *
 *   0x00  MIE_EVENT, W1C: bit 0 DATA_END, 1 CMD_END, 2 ERR_STS,
 *         4 BUSY_END, 6 CARD_CHANGE
 *   0x01  MIE_INT_EN: the events that drive the interrupt
 *   0x03, 0x04  DMA_ADDR, a bus address; 0x05, 0x06  DMA_LEN, bytes
 *   0x08  JOB_BLK_CNT; 0x09 BLK_SIZE
 *   0x0A  CMD_RSP_SIZE: bits 7:0 the response bytes (0, 5 or 16)
 *   0x0B  SD_MODE: bit 4 DEST_R2N (data through CIFD)
 *   0x0C  SD_CTL: bit 1 RSP_EN, 2 CMD_EN, 3 DTRX_EN (the job has data),
 *         4 JOB_DIR (1: to the card), 5 ADMA_EN, 6 JOB_START, 8
 *         BUSY_DET_ON
 *   0x0D  SD_STS: bits 5:0 errors (W1C), 0 DAT_RD_CERR, 2 DAT_WR_TOUT,
 *         3 CMD_NORSP, 5 DAT_RD_TOUT; bit 6 CARD_BUSY; bits 15:8 the DAT
 *         line levels
 *   0x20-0x27  CFIFO: the command token in, the response out, byte i
 *         in the low (even i) or high (odd i) half of 0x20 + i / 2
 *   0x3F  FCIE_RST: bit 0 soft reset, active low; bits 3:1 read 1 while
 *         it is held
 *
 * Setting JOB_START runs the job at once. With CMD_EN the token's
 * command (byte 0 & 0x3F, the argument in bytes 1-4, MSB first) goes to
 * the card; its response comes back in the CFIFO from byte 1, with the
 * command index (R1) or 0x3F (R2) in byte 0, and CMD_END sets; no
 * response where one was asked sets CMD_NORSP and ERR_STS and ends the
 * job. With DTRX_EN the data moves by DMA, DMA_LEN bytes at DMA_ADDR, or
 * by the ADMA table at DMA_ADDR (16-byte entries: word 0 bit 0 the last
 * entry, word 1 the segment's bus address, word 2 its length), and
 * DATA_END sets. JOB_START then reads 0 again. The interrupt is high
 * while an event and its enable are both set.
 *
 * BUSY_DET_ON watches DAT0 and sets BUSY_END once the card is not busy.
 * It works with a job, or set on its own after one: a driver sends an
 * R1b command, takes its CMD_END, and only then sets BUSY_DET_ON to wait
 * for the card. The card here is never busy, so BUSY_END sets at once.
 *
 * The CIFD path is not modelled. Card detect is the cdz output, low
 * while a card is in. Bus addresses are CPU addresses less 0x20000000.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "hw/sd/sstar-fcie.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define R_MIE_EVENT     0x00
#define R_MIE_INT_EN    0x01
#define R_DMA_ADDR_L    0x03
#define R_DMA_ADDR_H    0x04
#define R_DMA_LEN_L     0x05
#define R_DMA_LEN_H     0x06
#define R_JOB_BLK_CNT   0x08
#define R_BLK_SIZE      0x09
#define R_CMD_RSP_SIZE  0x0a
#define R_SD_MODE       0x0b
#define R_SD_CTL        0x0c
#define R_SD_STS        0x0d
#define R_CFIFO         0x20
#define R_FCIE_RST      0x3f

#define EV_DATA_END     BIT(0)
#define EV_CMD_END      BIT(1)
#define EV_ERR_STS      BIT(2)
#define EV_BUSY_END     BIT(4)
#define EV_CARD_CHANGE  BIT(6)
#define EV_ALL          0x00ff

#define MODE_DEST_R2N   BIT(4)

#define CTL_RSP_EN      BIT(1)
#define CTL_CMD_EN      BIT(2)
#define CTL_DTRX_EN     BIT(3)
#define CTL_JOB_DIR     BIT(4)
#define CTL_ADMA_EN     BIT(5)
#define CTL_JOB_START   BIT(6)
#define CTL_BUSY_DET_ON BIT(8)

#define STS_DAT_RD_CERR BIT(0)
#define STS_DAT_WR_TOUT BIT(2)
#define STS_CMD_NORSP   BIT(3)
#define STS_DAT_RD_TOUT BIT(5)
#define STS_ERRORS      0x003f
/* Not busy, every DAT line high: not confirmed on silicon */
#define STS_LINES_IDLE  0xff00

#define RST_SOFT        BIT(0)
#define RST_STS         0x000e

#define CFIFO_BYTES     16
#define R2_BYTE0        0x3f        /* not confirmed on silicon */

#define ADMA_ENTRY      16
#define ADMA_END        BIT(0)
#define ADMA_MAX        1024

static void fcie_update_irq(SStarFcieState *s)
{
    qemu_set_irq(s->irq, s->regs[R_MIE_EVENT] & s->regs[R_MIE_INT_EN]);
}

static uint8_t cfifo_get(SStarFcieState *s, int i)
{
    return s->regs[R_CFIFO + i / 2] >> ((i & 1) * 8);
}

static void cfifo_put(SStarFcieState *s, int i, uint8_t v)
{
    uint16_t *r = &s->regs[R_CFIFO + i / 2];

    *r = deposit32(*r, (i & 1) * 8, 8, v);
}

/* Returns false if the card did not answer */
static bool fcie_command(SStarFcieState *s)
{
    uint8_t resp[16];
    unsigned want = s->regs[R_CMD_RSP_SIZE] & 0xff;
    SDRequest req = {
        .cmd = cfifo_get(s, 0) & 0x3f,
        .arg = (uint32_t)cfifo_get(s, 1) << 24 | cfifo_get(s, 2) << 16 |
               cfifo_get(s, 3) << 8 | cfifo_get(s, 4),
    };
    size_t len = sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));

    if (!len && (want || (s->regs[R_SD_CTL] & CTL_RSP_EN))) {
        s->regs[R_SD_STS] |= STS_CMD_NORSP;
        return false;
    }
    cfifo_put(s, 0, len == 16 ? R2_BYTE0 : req.cmd);
    for (int i = 0; i < len && i + 1 < CFIFO_BYTES; i++) {
        cfifo_put(s, i + 1, resp[i]);
    }
    return true;
}

/* One segment between the card and DRAM; false on an error */
static bool fcie_segment(SStarFcieState *s, uint64_t addr, uint32_t len,
                         bool to_card)
{
    uint8_t buf[512];

    addr += s->dram_base;
    while (len) {
        uint32_t n = MIN(len, sizeof(buf));

        if (to_card) {
            if (!sdbus_receive_ready(&s->sdbus)) {
                s->regs[R_SD_STS] |= STS_DAT_WR_TOUT;
                return false;
            }
            dma_memory_read(&address_space_memory, addr, buf, n,
                            MEMTXATTRS_UNSPECIFIED);
            sdbus_write_data(&s->sdbus, buf, n);
        } else {
            if (!sdbus_data_ready(&s->sdbus)) {
                s->regs[R_SD_STS] |= STS_DAT_RD_TOUT;
                return false;
            }
            sdbus_read_data(&s->sdbus, buf, n);
            dma_memory_write(&address_space_memory, addr, buf, n,
                             MEMTXATTRS_UNSPECIFIED);
        }
        addr += n;
        len -= n;
    }
    return true;
}

static void fcie_data(SStarFcieState *s)
{
    bool to_card = s->regs[R_SD_CTL] & CTL_JOB_DIR;
    uint64_t addr = s->regs[R_DMA_ADDR_L] |
                    (uint32_t)s->regs[R_DMA_ADDR_H] << 16;
    uint32_t len = s->regs[R_DMA_LEN_L] |
                   (uint32_t)s->regs[R_DMA_LEN_H] << 16;

    if (s->regs[R_SD_MODE] & MODE_DEST_R2N) {
        qemu_log_mask(LOG_UNIMP, "%s: data through the CIFD buffer\n",
                      TYPE_SSTAR_FCIE);
        s->regs[R_SD_STS] |= to_card ? STS_DAT_WR_TOUT : STS_DAT_RD_TOUT;
        return;
    }
    if (!(s->regs[R_SD_CTL] & CTL_ADMA_EN)) {
        if (!len) {
            len = s->regs[R_JOB_BLK_CNT] * s->regs[R_BLK_SIZE];
        }
        fcie_segment(s, addr, len, to_card);
        return;
    }
    for (int i = 0; i < ADMA_MAX; i++) {
        uint32_t e[4];

        dma_memory_read(&address_space_memory,
                        addr + i * ADMA_ENTRY + s->dram_base, e, sizeof(e),
                        MEMTXATTRS_UNSPECIFIED);
        if (!fcie_segment(s, le32_to_cpu(e[1]), le32_to_cpu(e[2]),
                          to_card) ||
            (le32_to_cpu(e[0]) & ADMA_END)) {
            return;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: ADMA table with no last entry\n",
                  TYPE_SSTAR_FCIE);
}

static void fcie_job(SStarFcieState *s)
{
    uint16_t ctl = s->regs[R_SD_CTL];
    uint16_t ev = 0;

    if (ctl & CTL_CMD_EN) {
        if (!fcie_command(s)) {
            ev = EV_CMD_END | EV_ERR_STS;
            goto done;
        }
        ev |= EV_CMD_END;
        /* The card is never busy: not confirmed on silicon */
        if (ctl & CTL_BUSY_DET_ON) {
            ev |= EV_BUSY_END;
        }
    }
    if (ctl & CTL_DTRX_EN) {
        fcie_data(s);
        ev |= EV_DATA_END;
    }
    if (s->regs[R_SD_STS] & STS_ERRORS) {
        ev |= EV_ERR_STS;
    }
done:
    s->regs[R_SD_CTL] &= ~CTL_JOB_START;
    s->regs[R_MIE_EVENT] |= ev;
    fcie_update_irq(s);
}

static uint64_t fcie_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarFcieState *s = SSTAR_FCIE(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = s->regs[r];

    switch (r) {
    case R_SD_STS:
        v = (v & STS_ERRORS) | STS_LINES_IDLE;
        break;
    case R_FCIE_RST:
        /* The reset is taken and released at once */
        v = (v & ~RST_STS) | (v & RST_SOFT ? 0 : RST_STS);
        break;
    }
    return sstar_riu_slot_read(v, addr, size);
}

static void fcie_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
    SStarFcieState *s = SSTAR_FCIE(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[r], addr, size, value);
    uint16_t set = v & ~s->regs[r];

    switch (r) {
    case R_MIE_EVENT:
        s->regs[r] &= ~(v & EV_ALL);
        break;
    case R_SD_STS:
        s->regs[r] &= ~(v & STS_ERRORS);
        break;
    case R_SD_CTL:
        s->regs[r] = v;
        if (v & CTL_JOB_START) {
            fcie_job(s);
        } else if (set & CTL_BUSY_DET_ON) {
            /* The card is never busy: not confirmed on silicon */
            s->regs[R_MIE_EVENT] |= EV_BUSY_END;
        }
        break;
    default:
        s->regs[r] = v;
        break;
    }
    fcie_update_irq(s);
}

static const MemoryRegionOps fcie_ops = {
    .read = fcie_read,
    .write = fcie_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void fcie_set_inserted(DeviceState *dev, bool inserted)
{
    SStarFcieState *s = SSTAR_FCIE(dev);

    s->regs[R_MIE_EVENT] |= EV_CARD_CHANGE;
    fcie_update_irq(s);
    qemu_set_irq(s->cdz, !inserted);
}

static void sstar_fcie_reset_hold(Object *obj, ResetType type)
{
    SStarFcieState *s = SSTAR_FCIE(obj);

    /* not confirmed on silicon: every register resets to 0 */
    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static void sstar_fcie_reset_exit(Object *obj, ResetType type)
{
    SStarFcieState *s = SSTAR_FCIE(obj);

    qemu_set_irq(s->cdz, !sdbus_get_inserted(&s->sdbus));
}

static void sstar_fcie_realize(DeviceState *dev, Error **errp)
{
    SStarFcieState *s = SSTAR_FCIE(dev);

    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_SSTAR_FCIE_BUS, dev,
              s->bus_name ?: "sd-bus");
}

static void sstar_fcie_init(Object *obj)
{
    SStarFcieState *s = SSTAR_FCIE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &fcie_ops, s, TYPE_SSTAR_FCIE,
                          SSTAR_FCIE_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->cdz, "cdz", 1);
}

static const VMStateDescription vmstate_sstar_fcie = {
    .name = TYPE_SSTAR_FCIE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarFcieState, SSTAR_FCIE_NUM_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_fcie_props[] = {
    DEFINE_PROP_STRING("bus-name", SStarFcieState, bus_name),
    DEFINE_PROP_UINT64("dram-base", SStarFcieState, dram_base, 0x20000000),
};

static void sstar_fcie_bus_class_init(ObjectClass *oc, const void *data)
{
    SDBusClass *sbc = SD_BUS_CLASS(oc);

    sbc->set_inserted = fcie_set_inserted;
}

static void sstar_fcie_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_fcie_realize;
    dc->vmsd = &vmstate_sstar_fcie;
    device_class_set_props(dc, sstar_fcie_props);
    rc->phases.hold = sstar_fcie_reset_hold;
    rc->phases.exit = sstar_fcie_reset_exit;
}

static const TypeInfo sstar_fcie_types[] = {
    {
        .name = TYPE_SSTAR_FCIE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SStarFcieState),
        .instance_init = sstar_fcie_init,
        .class_init = sstar_fcie_class_init,
    }, {
        .name = TYPE_SSTAR_FCIE_BUS,
        .parent = TYPE_SD_BUS,
        .instance_size = sizeof(SDBus),
        .class_init = sstar_fcie_bus_class_init,
    },
};

DEFINE_TYPES(sstar_fcie_types)
