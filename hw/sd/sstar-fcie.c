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
 * Setting JOB_START runs the job. With CMD_EN the token's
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
 * The first JOB_SLICE bytes move in the write that starts the job, the
 * rest a slice at a time from a timer, JOB_START reading 1 until the last.
 * So a short job is over at once and a long one never holds the machine.
 * Two bounds on a job:
 *  - JOB_MAX, the bytes: JOB_BLK_CNT is 16 bits, and no driver's block is
 *    over 512 bytes. Linux and U-Boot ask for 1024 blocks at most.
 *  - ADMA_MAX, the table's entries: the 128 the vendor's Linux driver
 *    allocates and gives the MMC core as its segment limit.
 * A job past either, one the card has no more data or room for (its end
 * passed, or the card taken out before or while the job runs), and a table
 * with no last entry end with the data timeout of their direction, ERR_STS
 * and DATA_END. What the chip does past the two bounds is not confirmed on
 * silicon.
 *
 * The job keeps the address and length it started with. It is given up,
 * with no DATA_END, by a write of SD_CTL with JOB_START clear or by the
 * soft reset, the two steps of the vendor driver's error path (not
 * confirmed on silicon). A write that leaves JOB_START set lets it run, and
 * starts no other job.
 *
 * BUSY_DET_ON watches DAT0 and sets BUSY_END once the card is not busy.
 * It works with a job, with or without a command, or set on its own after
 * one: a driver sends an R1b command, takes its CMD_END, and only then sets
 * BUSY_DET_ON to wait for the card. The card here is never busy, so
 * BUSY_END sets as the job ends, or at once with none running. A command
 * with no response does not set it.
 *
 * The CIFD path is not modelled. Card detect is the cdz output, low
 * while a card is in. Bus addresses are CPU addresses less 0x20000000.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "hw/sd/sstar-fcie.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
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
#define ADMA_MAX        128

#define BLOCK           512
#define JOB_MAX         (0xffff * BLOCK)
/* A slice takes a few milliseconds at most; the pause lets the CPU in */
#define JOB_SLICE       (16 * KiB)
#define JOB_PAUSE_NS    (50 * SCALE_US)

#define SDSC_MAX        (2 * GiB)       /* above it, commands address blocks */
#define NO_CARD_END     UINT64_MAX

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

/*
 * The card's bytes from where a read or write command starts to its end.
 * The SD bus does not say when a transfer of several blocks runs past the
 * end: the card model goes on taking bytes and giving zeroes. The real card
 * stops, and the host times out.
 */
static uint64_t fcie_card_left(SStarFcieState *s, const SDRequest *req)
{
    BusChild *kid = QTAILQ_FIRST(&BUS(&s->sdbus)->children);
    BlockBackend *blk = kid ? blk_by_dev(kid->child) : NULL;
    int64_t size = blk ? blk_getlength(blk) : -1;
    uint64_t start = req->arg;

    switch (req->cmd) {
    case 13:    /* SEND_STATUS, which leaves a transfer as it is */
        return s->card_left;
    case 17:    /* READ_SINGLE_BLOCK */
    case 18:    /* READ_MULTIPLE_BLOCK */
    case 24:    /* WRITE_BLOCK */
    case 25:    /* WRITE_MULTIPLE_BLOCK */
        break;
    default:
        return NO_CARD_END;
    }
    if (size < 0) {
        return NO_CARD_END;
    }
    if (size > SDSC_MAX) {
        start *= BLOCK;
    }
    return start < size ? size - start : 0;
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

    s->card_left = fcie_card_left(s, &req);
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

static void fcie_data_error(SStarFcieState *s)
{
    s->regs[R_SD_STS] |= s->to_card ? STS_DAT_WR_TOUT : STS_DAT_RD_TOUT;
}

/* The job is over: its last events, and JOB_START reads 0 */
static void fcie_job_end(SStarFcieState *s, uint16_t ev)
{
    s->running = false;
    timer_del(&s->timer);
    if (s->regs[R_SD_CTL] & CTL_BUSY_DET_ON) {
        /* The card is never busy: not confirmed on silicon */
        ev |= EV_BUSY_END;
    }
    if (s->regs[R_SD_STS] & STS_ERRORS) {
        ev |= EV_ERR_STS;
    }
    s->regs[R_SD_CTL] &= ~CTL_JOB_START;
    s->regs[R_MIE_EVENT] |= ev;
    fcie_update_irq(s);
}

static void fcie_job_drop(SStarFcieState *s)
{
    s->running = false;
    timer_del(&s->timer);
}

/* On to the next segment of the table; false when there is none */
static bool fcie_adma_next(SStarFcieState *s)
{
    uint32_t e[4];

    if (s->adma_last) {
        return false;
    }
    if (s->adma_entry == ADMA_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ADMA table with no last entry\n",
                      TYPE_SSTAR_FCIE);
        fcie_data_error(s);
        return false;
    }
    dma_memory_read(&address_space_memory,
                    s->dram_base + s->adma_table +
                    s->adma_entry * ADMA_ENTRY, e, sizeof(e),
                    MEMTXATTRS_UNSPECIFIED);
    s->adma_entry++;
    s->adma_last = le32_to_cpu(e[0]) & ADMA_END;
    s->seg_addr = le32_to_cpu(e[1]);
    s->seg_len = le32_to_cpu(e[2]);
    return true;
}

/* Up to a block between the card and DRAM; false on an error */
static bool fcie_block(SStarFcieState *s, uint32_t *moved)
{
    uint8_t buf[BLOCK];
    uint64_t addr = s->dram_base + s->seg_addr;
    uint32_t n = MIN(s->seg_len, BLOCK);

    if (s->job_left < n) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: a job of over %u bytes\n",
                      TYPE_SSTAR_FCIE, JOB_MAX);
        return false;
    }
    n = MIN(n, s->card_left);
    /* A card taken out while it sent or took data still says it is ready */
    if (!n || !sdbus_get_inserted(&s->sdbus) ||
        !(s->to_card ? sdbus_receive_ready(&s->sdbus) :
                       sdbus_data_ready(&s->sdbus))) {
        return false;
    }
    s->seg_addr += n;
    s->seg_len -= n;
    s->job_left -= n;
    if (s->card_left != NO_CARD_END) {
        s->card_left -= n;
    }
    *moved = n;
    if (s->to_card) {
        dma_memory_read(&address_space_memory, addr, buf, n,
                        MEMTXATTRS_UNSPECIFIED);
        sdbus_write_data(&s->sdbus, buf, n);
    } else {
        /*
         * By the byte: after a command that a card sending blocks does not
         * expect, or SEND_STATUS, the card model has none to give and
         * sdbus_read_data() asserts that it has
         */
        for (uint32_t i = 0; i < n; i++) {
            buf[i] = sdbus_read_byte(&s->sdbus);
        }
        dma_memory_write(&address_space_memory, addr, buf, n,
                         MEMTXATTRS_UNSPECIFIED);
    }
    return true;
}

/* The job's next slice, and the timer for the one after it */
static void fcie_data_run(void *opaque)
{
    SStarFcieState *s = opaque;

    for (uint32_t done = 0, n = 0; s->running; done += n) {
        n = 0;
        if (!s->seg_len) {
            if (!s->adma || !fcie_adma_next(s)) {
                fcie_job_end(s, EV_DATA_END);
            }
        } else if (done >= JOB_SLICE) {
            timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      JOB_PAUSE_NS);
            return;
        } else if (!fcie_block(s, &n)) {
            fcie_data_error(s);
            fcie_job_end(s, EV_DATA_END);
        }
    }
}

static void fcie_data_start(SStarFcieState *s)
{
    uint32_t addr = s->regs[R_DMA_ADDR_L] |
                    (uint32_t)s->regs[R_DMA_ADDR_H] << 16;
    uint32_t len = s->regs[R_DMA_LEN_L] |
                   (uint32_t)s->regs[R_DMA_LEN_H] << 16;

    s->to_card = s->regs[R_SD_CTL] & CTL_JOB_DIR;
    if (s->regs[R_SD_MODE] & MODE_DEST_R2N) {
        qemu_log_mask(LOG_UNIMP, "%s: data through the CIFD buffer\n",
                      TYPE_SSTAR_FCIE);
        fcie_data_error(s);
        fcie_job_end(s, EV_DATA_END);
        return;
    }
    s->adma = s->regs[R_SD_CTL] & CTL_ADMA_EN;
    s->adma_table = addr;
    s->adma_entry = 0;
    s->adma_last = false;
    s->seg_addr = addr;
    s->seg_len = 0;
    if (!s->adma) {
        s->seg_len = len ?: s->regs[R_JOB_BLK_CNT] * s->regs[R_BLK_SIZE];
    }
    s->job_left = JOB_MAX;
    s->running = true;
    fcie_data_run(s);
}

static void fcie_job(SStarFcieState *s)
{
    uint16_t ctl = s->regs[R_SD_CTL];

    if (ctl & CTL_CMD_EN) {
        s->regs[R_MIE_EVENT] |= EV_CMD_END;
        if (!fcie_command(s)) {
            s->regs[R_MIE_EVENT] |= EV_ERR_STS;
            s->regs[R_SD_CTL] &= ~CTL_JOB_START;
            return;
        }
    }
    if (ctl & CTL_DTRX_EN) {
        fcie_data_start(s);
    } else {
        fcie_job_end(s, 0);
    }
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
    bool w1c = r == R_MIE_EVENT || r == R_SD_STS;
    uint16_t v = sstar_riu_slot_write(w1c ? 0 : s->regs[r], addr, size,
                                      value);
    uint16_t changed = v ^ s->regs[r];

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
            if (!s->running) {
                fcie_job(s);
            } else if ((sstar_riu_slot_write(0, addr, size, value) &
                        CTL_JOB_START) && changed != CTL_BUSY_DET_ON) {
                /* The busy detection may be set on a job that runs */
                qemu_log_mask(LOG_GUEST_ERROR, "%s: SD_CTL 0x%04x while a "
                              "job runs: no new job starts\n",
                              TYPE_SSTAR_FCIE, v);
            }
            break;
        }
        fcie_job_drop(s);
        if (v & changed & CTL_BUSY_DET_ON) {
            /* The card is never busy: not confirmed on silicon */
            s->regs[R_MIE_EVENT] |= EV_BUSY_END;
        }
        break;
    case R_FCIE_RST:
        s->regs[r] = v;
        if (!(v & RST_SOFT) && s->running) {
            fcie_job_drop(s);
            s->regs[R_SD_CTL] &= ~CTL_JOB_START;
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
    fcie_job_drop(s);
    s->card_left = NO_CARD_END;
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
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, fcie_data_run, s);
}

static void sstar_fcie_finalize(Object *obj)
{
    timer_del(&SSTAR_FCIE(obj)->timer);
}

static int sstar_fcie_post_load(void *opaque, int version_id)
{
    SStarFcieState *s = opaque;

    if (s->adma_entry > ADMA_MAX || s->job_left > JOB_MAX ||
        s->running != timer_pending(&s->timer)) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_sstar_fcie = {
    .name = TYPE_SSTAR_FCIE,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = sstar_fcie_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarFcieState, SSTAR_FCIE_NUM_REGS),
        VMSTATE_UINT64(card_left, SStarFcieState),
        VMSTATE_TIMER(timer, SStarFcieState),
        VMSTATE_BOOL(running, SStarFcieState),
        VMSTATE_BOOL(to_card, SStarFcieState),
        VMSTATE_BOOL(adma, SStarFcieState),
        VMSTATE_BOOL(adma_last, SStarFcieState),
        VMSTATE_UINT32(adma_table, SStarFcieState),
        VMSTATE_UINT32(adma_entry, SStarFcieState),
        VMSTATE_UINT32(seg_addr, SStarFcieState),
        VMSTATE_UINT32(seg_len, SStarFcieState),
        VMSTATE_UINT32(job_left, SStarFcieState),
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
        .instance_finalize = sstar_fcie_finalize,
        .class_init = sstar_fcie_class_init,
    }, {
        .name = TYPE_SSTAR_FCIE_BUS,
        .parent = TYPE_SD_BUS,
        .instance_size = sizeof(SDBus),
        .class_init = sstar_fcie_bus_class_init,
    },
};

DEFINE_TYPES(sstar_fcie_types)
