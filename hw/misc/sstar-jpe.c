/*
 * SigmaStar Infinity6C JPEG encoder (JPE)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The JPE codes one baseline JPEG picture at a time from a frame in
 * memory: 16-bit registers in bank 0x1232, written by the CPU or by a
 * CMDQ job (the MI layer's way), the last write to reg 0x00 starting the
 * picture. The vendor software writes the JPEG's headers (SOI to SOS) in
 * front of the output itself, in the room reg 0x49 leaves; the JPE writes
 * the entropy-coded scan and EOI from OUT_START on. The registers this
 * device gives meaning to (the rest are storage):
 *
 *   0x00        bit 0 start, cleared when the picture is done; bit 1 out
 *               of reset (0 drops the picture in progress and the
 *               interrupt state); bits 3:2 the input: 00 NV12, 10 NV21
 *   0x01, 0x02  the width and height, rounded up to 16 and 8
 *   0x03        bit 4: code 4:2:2 (16x8 MCUs), else 4:2:0
 *   0x08-0x0B   the luma and chroma addresses >> 4 (low, high)
 *   0x0C, 0x0D  the luma and chroma pitch >> 4, bits 9:0
 *   0x0E        bits 3:0 and 7:4: the width and height rounding
 *   0x20        IRQ_MASK, bits 5:0 (1 masks) of IRQ_STATUS
 *   0x21        IRQ_CLR: write 1s to clear IRQ_STATUS bits; reads 0
 *   0x22        IRQ_STATUS: bit 0 picture done, bit 4 output buffer full
 *   0x28        the CMDQ side's mask of 0x2A, bits 5:0
 *   0x29        its clear, as 0x21; reads 0
 *   0x2A        the CMDQ side's status: bit 0 picture done
 *   0x40-0x42   bit 0 enable, then the quantisation tables' address >> 4:
 *               64 bytes of luma, then 64 of chroma, zigzag order
 *   0x46, 0x47  the picture's cycle count, 32 bits
 *   0x51-0x54   OUT_START and OUT_END (its last 16-byte unit) >> 4
 *   0x60-0x62   bit 0 enable, then the result record's address >> 4
 *   0x63-0x68   at the picture's end: OUT_START again, the last 16-byte
 *               unit written, and the bytes written (32 bits); OUT_START
 *               twice and 0 when the buffer was too small
 *
 * At the picture's end, with reg 0x60 bit 0 set, the JPE also writes a
 * result record to memory, eight 32-bit little-endian words: +0 0x07 in
 * bits 31:24 and IRQ_STATUS below, +4 OUT_START >> 4, +8 the last unit
 * written >> 4, +12 and +16 the bytes written, the rest 0. The MI layer
 * reads the picture's end there.
 *
 * IRQ_STATUS raises the interrupt while a bit is set that IRQ_MASK leaves
 * open; a picture done pulses JPE0_TRIG on the CMDQ trigger bus when
 * reg 0x28 leaves bit 0 open. The coding is the AVPU's baseline coder
 * (ingenic-avpu-jpeg.c) with the Annex K Huffman tables, on a worker
 * thread; coding 4:2:2 from the NV12 input, each chroma row serves the
 * two luma rows it covers. Every address is a MIU address through the
 * MIU MMU.
 */

#include "qemu/osdep.h"
#include "qemu/aio-wait.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "block/thread-pool.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-jpe.h"
#include "hw/misc/ingenic-avpu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "trace.h"

#define R_CTRL          0x00
#define R_WIDTH         0x01
#define R_HEIGHT        0x02
#define R_MODE          0x03
#define R_IN_Y          0x08
#define R_IN_C          0x0a
#define R_Y_PITCH       0x0c
#define R_C_PITCH       0x0d
#define R_PAD           0x0e
#define R_IRQ_MASK      0x20
#define R_IRQ_CLR       0x21
#define R_IRQ_STATUS    0x22
#define R_IRQ_MASK2     0x28
#define R_IRQ_CLR2      0x29
#define R_IRQ_STATUS2   0x2a
#define R_QTABLE        0x40
#define R_CYCLES        0x46
#define R_OUT_START     0x51
#define R_OUT_END       0x53
#define R_RECORD        0x60
#define R_RES_START     0x63
#define R_RES_END       0x65
#define R_RES_COUNT     0x67

#define CTRL_START      BIT(0)
#define CTRL_RUN        BIT(1)
#define MODE_422        BIT(4)      /* not confirmed on silicon */

#define IRQ_BITS        0x3f
#define IRQ_DONE        BIT(0)
#define IRQ_OFLOW       BIT(4)
#define IRQ2_DONE       BIT(0)      /* not confirmed on silicon */

#define FMT_NV12        0
#define FMT_NV21        2

#define MAX_SIDE        8192
#define RECORD_WORDS    8
#define RECORD_TAG      0x07000000

/* Zigzag position k's coefficient, in natural order */
static const uint8_t zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* Annex K.1 and K.2, natural order: with the tables' address not enabled */
static const uint8_t annex_k_qt[2][64] = {
    {
        16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
        14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
        18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
        49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
    }, {
        17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
        24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    },
};

typedef struct SStarJpeJob {
    SStarJpeState *s;
    uint32_t gen;
    uint32_t width, height;
    uint64_t start, end;        /* the output buffer, past its last unit */
    uint8_t *y, *uv;            /* packed: width and width (even) a row */
    uint32_t cstride;
    bool h2v1;                  /* 4:2:2: @uv has a row for each luma row */
    uint32_t mul[2][64];
    uint8_t shift[2][64];
    GByteArray *out;
} SStarJpeJob;

static uint64_t jpe_addr(SStarJpeState *s, int reg)
{
    return ((uint64_t)s->regs[reg + 1] << 16 | s->regs[reg]) << 4;
}

static uint32_t jpe_reg32(SStarJpeState *s, int lo)
{
    return s->regs[lo] | (uint32_t)s->regs[lo + 1] << 16;
}

static void jpe_update(SStarJpeState *s)
{
    qemu_set_irq(s->irq, s->status & ~s->regs[R_IRQ_MASK] & IRQ_BITS);
}

static int jpe_work(void *opaque)
{
    SStarJpeJob *j = opaque;
    IngenicAvpuJpegHuff huff[4];
    static const uint8_t eoi[2] = { 0xff, 0xd9 };

    ingenic_avpu_jpeg_annex_k(huff);
    if (j->h2v1) {
        ingenic_avpu_jpeg_scan_422(j->y, j->width, j->uv, j->cstride,
                                   j->width, j->height, j->mul, j->shift,
                                   huff, 0, j->out);
    } else {
        ingenic_avpu_jpeg_scan(j->y, j->width, j->uv, j->cstride, j->width,
                               j->height, j->mul, j->shift, huff, 0, j->out);
    }
    g_byte_array_append(j->out, eoi, sizeof(eoi));
    return 0;
}

static void jpe_job_free(SStarJpeJob *j)
{
    g_free(j->y);
    g_free(j->uv);
    if (j->out) {
        g_byte_array_unref(j->out);
    }
    g_free(j);
}

/*
 * The record as a snapshot on a camera left it. +24 held 0x0420B5E8
 * there, a value not known: not confirmed on silicon, 0 here.
 */
static void jpe_record(SStarJpeState *s)
{
    uint32_t r[RECORD_WORDS] = {
        RECORD_TAG | s->status,
        jpe_reg32(s, R_RES_START),
        jpe_reg32(s, R_RES_END),
        jpe_reg32(s, R_RES_COUNT),
        jpe_reg32(s, R_RES_COUNT),
    };

    if (!(s->regs[R_RECORD] & 1)) {
        return;
    }
    for (int i = 0; i < RECORD_WORDS; i++) {
        r[i] = cpu_to_le32(r[i]);
    }
    address_space_write(&s->miu_as, jpe_addr(s, R_RECORD + 1),
                        MEMTXATTRS_UNSPECIFIED, r, sizeof(r));
}

static void jpe_done(void *opaque, int ret);

static void jpe_submit(SStarJpeState *s, SStarJpeJob *j)
{
    s->job = j;
    thread_pool_submit_aio(jpe_work, j, jpe_done, j);
}

static void jpe_done(void *opaque, int ret)
{
    SStarJpeJob *j = opaque;
    SStarJpeState *s = j->s;
    uint32_t len = j->out->len;
    uint32_t first, last, cycles;
    uint16_t event = 0;

    s->job = NULL;
    if (j->gen != s->gen) {
        /* dropped by a reset: the picture started since then goes on */
        jpe_job_free(j);
        if (s->next) {
            jpe_submit(s, g_steal_pointer(&s->next));
        }
        return;
    }
    s->busy = false;
    s->regs[R_CTRL] &= ~CTRL_START;
    first = j->start >> 4;
    s->regs[R_RES_START] = first;
    s->regs[R_RES_START + 1] = first >> 16;
    if (j->end < j->start || len > j->end - j->start) {
        /* not confirmed on silicon: nothing written, and so reported */
        len = 0;
        last = first;
        s->status |= IRQ_OFLOW;
        trace_sstar_jpe_done(s->pictures, 0, true);
    } else {
        sstar_miu_write(&s->miu_as, j->start, j->out->data, len);
        s->pictures++;
        /* not confirmed on silicon: the end is the last unit written */
        last = (j->start + len - 1) >> 4;
        s->status |= IRQ_DONE;
        event = IRQ2_DONE;
        trace_sstar_jpe_done(s->pictures, len, false);
    }
    s->regs[R_RES_END] = last;
    s->regs[R_RES_END + 1] = last >> 16;
    s->regs[R_RES_COUNT] = len;
    s->regs[R_RES_COUNT + 1] = len >> 16;
    /* not confirmed on silicon: a cycle a pixel */
    cycles = j->width * j->height;
    s->regs[R_CYCLES] = cycles;
    s->regs[R_CYCLES + 1] = cycles >> 16;
    jpe_record(s);
    jpe_job_free(j);
    jpe_update(s);
    s->status2 |= event;
    /* this picture's event: one not cleared since an earlier has pulsed */
    if (event & ~s->regs[R_IRQ_MASK2]) {
        qemu_irq_pulse(s->trig);
    }
}

/* The quantizer of the tables in memory, or Annex K's */
static void jpe_tables(SStarJpeState *s, SStarJpeJob *j)
{
    uint8_t qt[2][64];

    if (s->regs[R_QTABLE] & 1) {
        uint64_t a = ((uint64_t)s->regs[R_QTABLE + 2] << 16 |
                      s->regs[R_QTABLE + 1]) << 4;
        uint8_t zz[2][64];

        address_space_read(&s->miu_as, a, MEMTXATTRS_UNSPECIFIED, zz,
                           sizeof(zz));
        for (int t = 0; t < 2; t++) {
            for (int k = 0; k < 64; k++) {
                qt[t][zigzag[k]] = zz[t][k];
            }
        }
    } else {
        memcpy(qt, annex_k_qt, sizeof(qt));
    }
    /* the coder's coefficient is 8 times the DCT's: (c * mul) >> 19 */
    for (int t = 0; t < 2; t++) {
        for (int k = 0; k < 64; k++) {
            uint32_t q = MAX(qt[t][k], 1);

            j->mul[t][k] = (65536 + q / 2) / q;
            j->shift[t][k] = 19;
        }
    }
}

static void jpe_rows(SStarJpeState *s, uint64_t a, uint32_t pitch,
                     uint8_t *p, uint32_t width, uint32_t rows)
{
    for (uint32_t r = 0; r < rows; r++) {
        sstar_miu_read(&s->miu_as, a + (uint64_t)r * pitch,
                       p + (size_t)r * width, width);
    }
}

static void jpe_fire(SStarJpeState *s)
{
    uint32_t fmt = extract32(s->regs[R_CTRL], 2, 2);
    uint32_t w = s->regs[R_WIDTH], h = s->regs[R_HEIGHT];
    uint32_t ypitch = (s->regs[R_Y_PITCH] & 0x3ff) << 4;
    uint32_t cpitch = (s->regs[R_C_PITCH] & 0x3ff) << 4;
    SStarJpeJob *j;
    uint32_t crows;

    w -= MIN(w, extract32(s->regs[R_PAD], 0, 4));
    h -= MIN(h, extract32(s->regs[R_PAD], 4, 4));
    if (!runstate_is_running()) {
        s->busy = true;             /* jpe_vm_change() starts it */
        return;
    }
    trace_sstar_jpe_fire(w, h, fmt, jpe_addr(s, R_IN_Y),
                         jpe_addr(s, R_OUT_START));
    if (fmt != FMT_NV12 && fmt != FMT_NV21) {
        qemu_log_mask(LOG_UNIMP, "sstar-jpe: input format %u\n", fmt);
        s->regs[R_CTRL] &= ~CTRL_START;
        return;
    }
    if (!w || !h || w > MAX_SIDE || h > MAX_SIDE || ypitch < w ||
        cpitch < ROUND_UP(w, 2)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-jpe: bad picture %ux%u, "
                      "pitch %u/%u\n", w, h, ypitch, cpitch);
        s->regs[R_CTRL] &= ~CTRL_START;
        return;
    }
    j = g_new0(SStarJpeJob, 1);
    j->s = s;
    j->gen = s->gen;
    j->start = jpe_addr(s, R_OUT_START);
    j->end = jpe_addr(s, R_OUT_END) + 16;
    j->width = w;
    j->height = h;
    j->cstride = ROUND_UP(w, 2);
    j->h2v1 = s->regs[R_MODE] & MODE_422;
    crows = DIV_ROUND_UP(h, 2);
    j->y = g_malloc((size_t)w * h);
    j->uv = g_malloc((size_t)j->cstride * (j->h2v1 ? h : crows));
    jpe_rows(s, jpe_addr(s, R_IN_Y), ypitch, j->y, w, h);
    jpe_rows(s, jpe_addr(s, R_IN_C), cpitch, j->uv, j->cstride, crows);
    if (fmt == FMT_NV21) {
        for (size_t i = 0; i + 1 < (size_t)j->cstride * crows; i += 2) {
            uint8_t t = j->uv[i];

            j->uv[i] = j->uv[i + 1];
            j->uv[i + 1] = t;
        }
    }
    if (j->h2v1) {
        /* not confirmed on silicon: the chroma rows repeated, not filtered */
        for (uint32_t r = h; r-- > 0;) {
            memmove(j->uv + (size_t)r * j->cstride,
                    j->uv + (size_t)(r / 2) * j->cstride, j->cstride);
        }
    }
    jpe_tables(s, j);
    j->out = g_byte_array_new();
    s->busy = true;
    if (s->job) {
        s->next = j;
    } else {
        jpe_submit(s, j);
    }
}

/*
 * Reset: the picture in progress and the interrupt state go. A worker does
 * not stop, so a dropped picture stays in @job until its end, and one
 * started meanwhile waits for that in @next
 */
static void jpe_drop(SStarJpeState *s)
{
    s->gen++;
    s->busy = false;
    if (s->next) {
        jpe_job_free(s->next);
        s->next = NULL;
    }
    s->status = s->status2 = 0;
}

static void jpe_reg_write(SStarJpeState *s, unsigned reg, uint16_t v,
                          uint16_t bits)
{
    switch (reg) {
    case R_IRQ_CLR:
        s->status &= ~(bits & IRQ_BITS);
        return;
    case R_IRQ_CLR2:
        s->status2 &= ~(bits & IRQ_BITS);
        return;
    case R_IRQ_STATUS:
    case R_IRQ_STATUS2:
        return;
    case R_CTRL:
        if (!(v & CTRL_RUN)) {
            jpe_drop(s);
            s->regs[reg] = v & ~CTRL_START;
            return;
        }
        if ((v & CTRL_START) && s->busy) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-jpe: start while busy\n");
            s->regs[reg] = v;
            return;
        }
        s->regs[reg] = v;
        if (v & CTRL_START) {
            jpe_fire(s);
        }
        return;
    default:
        s->regs[reg] = v;
    }
}

static uint64_t jpe_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarJpeState *s = SSTAR_JPE(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v;

    switch (reg) {
    case R_IRQ_CLR:
    case R_IRQ_CLR2:
        v = 0;
        break;
    case R_IRQ_STATUS:
        v = s->status;
        break;
    case R_IRQ_STATUS2:
        v = s->status2;
        break;
    default:
        v = s->regs[reg];
    }
    return sstar_riu_slot_read(v, addr, size);
}

static void jpe_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarJpeState *s = SSTAR_JPE(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    jpe_reg_write(s, reg, sstar_riu_slot_write(s->regs[reg], addr, size,
                                               value),
                  sstar_riu_slot_write(0, addr, size, value));
    jpe_update(s);
}

static const MemoryRegionOps jpe_ops = {
    .read = jpe_read,
    .write = jpe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void jpe_reset_hold(Object *obj, ResetType type)
{
    SStarJpeState *s = SSTAR_JPE(obj);

    jpe_drop(s);
    memset(s->regs, 0, sizeof(s->regs));
    s->pictures = 0;
}

static void jpe_reset_exit(Object *obj, ResetType type)
{
    jpe_update(SSTAR_JPE(obj));
}

static void jpe_init(Object *obj)
{
    SStarJpeState *s = SSTAR_JPE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &jpe_ops, s, TYPE_SSTAR_JPE,
                          SSTAR_JPE_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->trig, "trig", 1);
}

/*
 * A stop waits for the picture in progress, so that it reaches RAM and its
 * end the registers before either is saved. A picture that a stream says is
 * in progress all the same is coded from its registers when the VM runs
 */
static void jpe_vm_change(void *opaque, bool running, RunState state)
{
    SStarJpeState *s = opaque;

    if (!running) {
        AIO_WAIT_WHILE(NULL, s->job);
    } else if (s->busy && !s->job) {
        s->busy = false;
        jpe_fire(s);
    }
}

static void jpe_realize(DeviceState *dev, Error **errp)
{
    SStarJpeState *s = SSTAR_JPE(dev);

    if (!s->miu) {
        error_setg(errp, "the 'miu' link must be set");
        return;
    }
    address_space_init(&s->miu_as, s->miu, "sstar-jpe-miu");
    qdev_add_vm_change_state_handler(dev, jpe_vm_change, NULL, s);
}

static int jpe_post_load(void *opaque, int version_id)
{
    SStarJpeState *s = opaque;

    return (s->status | s->status2) & ~IRQ_BITS ? -EINVAL : 0;
}

static const VMStateDescription vmstate_sstar_jpe = {
    .name = TYPE_SSTAR_JPE,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = jpe_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarJpeState, SSTAR_JPE_NUM_REGS),
        VMSTATE_UINT16(status, SStarJpeState),
        VMSTATE_UINT16(status2, SStarJpeState),
        VMSTATE_BOOL(busy, SStarJpeState),
        VMSTATE_UINT32(pictures, SStarJpeState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property jpe_props[] = {
    DEFINE_PROP_LINK("miu", SStarJpeState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void jpe_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = jpe_realize;
    dc->vmsd = &vmstate_sstar_jpe;
    device_class_set_props(dc, jpe_props);
    rc->phases.hold = jpe_reset_hold;
    rc->phases.exit = jpe_reset_exit;
}

static const TypeInfo jpe_type_info = {
    .name = TYPE_SSTAR_JPE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarJpeState),
    .instance_init = jpe_init,
    .class_init = jpe_class_init,
};

static void jpe_register_types(void)
{
    type_register_static(&jpe_type_info);
}

type_init(jpe_register_types)
