/*
 * Ingenic A1 VC8000D video decoder
 *
 * A VeriSilicon VC8000D decoder core behind a VCMD command-buffer
 * sequencer, as vdec.ko (VeriSilicon's hantro_dec/hantro_vcmd) drives it:
 * it programs a core only through command buffers in DRAM (a driver may do
 * without the sequencer: the core's own enable bit starts it too). The
 * kernel starts the sequencer with its CMDBUF address, length and an
 * interrupt mask, libimp's DWL fills the buffers with register writes, a
 * stall on the core's interrupt and reads of its status back to DRAM.
 *
 * The model runs a chain when the kernel starts the sequencer (a write of
 * the control register's start bit), decodes a picture when a command
 * buffer sets the core's enable bit, and completes the way the hardware
 * does: the sequencer waits at the last JMP, which has no next buffer yet,
 * and the core's interrupt flags are in the status the buffer read back. The
 * kernel fills that JMP in for the next job and writes the count of ready
 * buffers, and the sequencer reads it again. A stall
 * on the core's interrupt takes time, and the commands after it are read
 * when it ends: the kernel links the next jobs' buffers onto a running
 * chain and fills them while the sequencer works on the earlier ones.
 *
 * A job takes the part's own time in guest time (silicon-time). The host
 * takes longer over most: it decodes on a thread of its own, and the guest's
 * clock stands still from the moment the job's time is up until the picture
 * is there. Without that a full chain of 16 jobs takes the guest 100 ms for
 * 8, and libimp, which has the pool for one job a stream in flight, fails
 * the stream's next picture ("decode error! rv=-99").
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "exec/icount.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/ingenic-a1-vc8000d.h"
#include "hw/misc/ingenic-hold.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/qtest.h"
#include "system/runstate.h"
#include "ingenic-a1-vc8000d-codec.h"
#include "trace.h"

/* VCMD registers, in bytes */
#define VCMD_ID         0x00
#define VCMD_EXE_COUNT  0x0c        /* buffers run to their last command */
#define VCMD_EXE_CMD    0x10
#define VCMD_STATE      0x3c
#define VCMD_CTRL       0x40
#define VCMD_STATUS     0x44
#define VCMD_IRQ_EN     0x48
#define VCMD_EXE_ADDR   0x50
#define VCMD_EXE_LEN    0x58
#define VCMD_RDY_COUNT  0x60
#define VCMD_GATE       0x64
#define VCMD_EXE_ID     0x68

/*
 * VCMD_STATE [2:0]: 0 idle, 1 at work, 2 in a stall, 3 waiting at a JMP.
 * vdec.ko stops the sequencer under a killed process's job and waits for the
 * 0, a second at most: past it, it leaves the job's buffer behind and fails
 * the close. The words are an A1N's.
 */
#define VCMD_ST_IDLE    0
#define VCMD_ST_WORK    1
#define VCMD_ST_STALL   2
#define VCMD_ST_PEND    3

#define VCMD_CTRL_START BIT(0)      /* reads 1 at work and waiting */
#define VCMD_CTRL_RESET BIT(1)

/*
 * VCMD_STATUS, and the same bits in VCMD_IRQ_EN, as an A1N raises them
 */
#define VCMD_IRQ_END    BIT(0)
#define VCMD_IRQ_BUSERR BIT(1)      /* named so by VeriSilicon, not seen */
#define VCMD_IRQ_CMDERR BIT(3)
#define VCMD_IRQ_ABORT  BIT(4)      /* stopped through VCMD_CTRL */
#define VCMD_IRQ_JMP    BIT(6)      /* waits at a JMP, or took a JMP_IRQ one */

/*
 * VCMD_GATE bit 8 masks the decoder core's own interrupt, which otherwise
 * raises the line whatever VCMD_STATUS says. vdec.ko writes ones at each
 * start. The other bits' sources are not known to be there
 */
#define VCMD_GATE_CORE  BIT(8)

/* command opcodes, word 0 [31:27] */
#define OP_END          0x02
#define OP_WREG         0x01
#define OP_NOP          0x03
#define OP_STALL        0x09
#define OP_RREG         0x16
#define OP_INT          0x18
#define OP_JMP          0x19
#define OP_CLRINT       0x1a

#define JMP_READY       BIT(26)
#define JMP_IRQ         BIT(25)

#define STALL_CORE      BIT(8)      /* on the decoder core's interrupt */

#define MAX_COMMANDS    (1 << 20)

/*
 * A bench A1N waits 544 us on average (5 us to 3.5 ms) between a job's
 * stall buffer and the next buffer, decoding 640x360 H.264 and H.265: the
 * mean of its jobs' times. A job of no known time takes it.
 */
#define STALL_NS        (544 * 1000)

/*
 * The cache channel (0x2020 bit 0) of an A1N clears 1 to 20 us after the
 * core's enable bit: about 1 us in half of the jobs (it is already clear at
 * the first read), 10 to 25 us in the rest (mean 8.3 us of 12000 jobs, the
 * host-scheduling outliers past 100 us left out). A fixed time of that mean
 * keeps a chain's total as long as the silicon's on average.
 */
#define CACHE_STALL_NS  (8 * 1000)

/*
 * A job's time on a bench A1N, its enable bit set to clear (medians): the
 * larger of the picture's, in ps a coded pixel, and the stream's, in ps a
 * byte. H.264 640x368: P 498 us, an 84 KB IDR 1130 us. H.265 640x360: P
 * 460 us, a 90 KB intra 1475 us; 1920x1080: P 4104 us, intra 3558 us.
 */
#define PS_PIXEL_H264   2114
#define PS_PIXEL_HEVC_P 1996
#define PS_PIXEL_HEVC_I 1710
#define PS_BYTE_H264    13400
#define PS_BYTE_HEVC    16400

/* a status address still in the first page is waited for, 100 ms at most */
#define PATCH_MIN       0x1000
#define PATCH_WAIT_NS   (50 * 1000)
#define PATCH_WAITS     2000

/* decoder core registers */
#define DEC_ID          0
#define DEC_CTRL        1
#define DEC_MODE        3       /* [31:27] */
#define DEC_PICSIZE     4       /* width/8, height/8, references */
#define DEC_STRM_LEN    6
#define DEC_CFG_H264    50      /* 0xc8 */
#define DEC_CFG_PP      54      /* 0xd8 */
#define DEC_CFG_HEVC    56      /* 0xe0 */
#define DEC_FUSE        57      /* 0xe4 */
#define DEC_CFG_CAP     260     /* 0x410 */
#define DEC_BUILD_ID    0x135   /* 0x4d4 */

#define DEC_CTRL_E      BIT(0)
#define DEC_CTRL_IRQ    BIT(8)
#define DEC_CTRL_RDY    BIT(12)

/*
 * VCMD +0x08 to +0x38, read on a bench A1N after vdec.ko had initialised.
 * Before it they read 0 (+0x3c 0x00400000, +0x40 0x20, +0x4c 0x80008000,
 * +0x5c 0x00100000, +0x04 as here), and vdec.ko neither reads nor writes
 * them: the model latches them at the first start of the sequencer, which
 * is an assumption (the bench cannot say what sets them)
 */
static const uint32_t vcmd_caps[] = {
    0, 0, 0, 0, 5, 5, 1,
    1, 0xc9, 0xc9, 0xf, 0xf, 0xf,
};

static void vc8000d_update_irq(IngenicA1Vc8000dState *s)
{
    uint32_t st = s->vcmd[VCMD_STATUS / 4];
    uint32_t en = s->vcmd[VCMD_IRQ_EN / 4];
    bool core = (s->dec[DEC_CTRL] & DEC_CTRL_IRQ) &&
                !(s->vcmd[VCMD_GATE / 4] & VCMD_GATE_CORE);

    qemu_set_irq(s->irq, (st & en) || core);
}

static void vc8000d_set_state(IngenicA1Vc8000dState *s, unsigned state)
{
    static const uint32_t words[] = {
        [VCMD_ST_IDLE] = 0x00400000, [VCMD_ST_WORK] = 0x00400011,
        [VCMD_ST_STALL] = 0x00400082, [VCMD_ST_PEND] = 0x00400073,
    };

    s->vcmd[VCMD_STATE / 4] = words[state];
}

static unsigned vc8000d_state(IngenicA1Vc8000dState *s)
{
    return extract32(s->vcmd[VCMD_STATE / 4], 0, 3);
}

static void vc8000d_raise(IngenicA1Vc8000dState *s, uint32_t irqs)
{
    s->vcmd[VCMD_STATUS / 4] |= irqs;
    vc8000d_update_irq(s);
}

/* The sequencer stops until the next start */
static void vc8000d_stop(IngenicA1Vc8000dState *s, uint32_t irqs)
{
    s->vcmd[VCMD_CTRL / 4] &= ~VCMD_CTRL_START;
    vc8000d_set_state(s, VCMD_ST_IDLE);
    vc8000d_raise(s, irqs);
}

/*
 * The sequencer goes on from the end of a job or a stall. On a busy host the
 * due thread comes to that late: the next one counts from the end itself, so
 * that a chain of jobs does not add the delays up.
 */
static int64_t vc8000d_now(IngenicA1Vc8000dState *s)
{
    return s->at ? s->at : qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static int64_t vc8000d_job_ns(IngenicA1Vc8000dState *s)
{
    uint32_t pic = s->dec[DEC_PICSIZE];
    uint64_t px = 64 * extract32(pic, 19, 13) * extract32(pic, 6, 13);
    uint64_t len = s->dec[DEC_STRM_LEN];

    if (s->silicon_time) {
        switch (s->dec[DEC_MODE] >> 27) {
        case 0x0f:
            return MAX(px * PS_PIXEL_H264, len * PS_BYTE_H264) / 1000;
        case 0x0c:
            return MAX(px * (pic & 0x1f ? PS_PIXEL_HEVC_P : PS_PIXEL_HEVC_I),
                       len * PS_BYTE_HEVC) / 1000;
        }
    }
    return STALL_NS;
}

static void vc8000d_arm(IngenicA1Vc8000dState *s, int64_t at)
{
    s->due = at;
    qemu_mutex_lock(&s->due_lock);
    s->armed = true;
    qemu_mutex_unlock(&s->due_lock);
    timer_mod(s->timer, at);
}

/* Drop the time armed for, and the holds on the clock that are s's */
static void vc8000d_disarm(IngenicA1Vc8000dState *s)
{
    bool held;

    qemu_mutex_lock(&s->due_lock);
    held = s->held;
    s->armed = s->held = false;
    qemu_mutex_unlock(&s->due_lock);
    timer_del(s->timer);
    s->time_up = false;
    if (held) {
        ingenic_hold_release();
    }
    if (s->holding) {
        s->holding = false;
        ingenic_hold_release();
    }
}

static void vc8000d_job_end(IngenicA1Vc8000dState *s)
{
    s->dec[DEC_CTRL] &= ~DEC_CTRL_E;
    s->dec[DEC_CTRL] |= DEC_CTRL_IRQ;
    vc8000d_update_irq(s);
}

/* Start the job in the registers */
static void vc8000d_job_start(IngenicA1Vc8000dState *s)
{
    int64_t at = vc8000d_now(s) + vc8000d_job_ns(s);
    Vc8000dJob *j;

    if (s->job) {
        return;                         /* the core is at work already */
    }
    j = vc8000d_job_new(s);
    if (j && s->due_ctx) {
        ingenic_hold_cpu_waits();
        s->job = j;
        qatomic_set(&s->job_done, false);
        qemu_event_reset(&s->job_event);
        qemu_sem_post(&s->job_wake);
        vc8000d_arm(s, at);
        return;
    }
    if (j) {
        vc8000d_job_compute(j);
        vc8000d_job_finish(j);
        vc8000d_job_free(j);
    }
    vc8000d_job_end(s);
    s->due = at;
}

/*
 * The job's results to the guest, once the host is done with it. This waits
 * with the BQL held, which the decoding does not take: a register access may
 * get here, and must not let the other core in. With job_done seen it waits
 * for the event all the same, or the thread could set it under the next job.
 */
static void vc8000d_job_reap(IngenicA1Vc8000dState *s)
{
    Vc8000dJob *j = s->job;

    qemu_event_wait(&s->job_event);
    s->job = NULL;
    vc8000d_job_finish(j);
    vc8000d_job_free(j);
    vc8000d_job_end(s);
    trace_ingenic_a1_vc8000d_done(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                                  s->due);
}

/* Have the job in flight done now, whatever its time */
static void vc8000d_job_wait(IngenicA1Vc8000dState *s)
{
    if (s->job) {
        vc8000d_job_reap(s);
    }
}

static uint32_t vc8000d_dec_read(IngenicA1Vc8000dState *s, unsigned idx)
{
    return idx < VC8000D_DEC_WORDS ? s->dec[idx] : 0;
}

static void vc8000d_dec_write(IngenicA1Vc8000dState *s, unsigned idx,
                              uint32_t val)
{
    if (idx >= VC8000D_DEC_WORDS) {
        return;
    }
    switch (idx) {
    case DEC_ID:
    case DEC_CFG_H264:
    case DEC_CFG_PP:
    case DEC_CFG_HEVC:
    case DEC_FUSE:
    case DEC_CFG_CAP:
    case DEC_BUILD_ID:
        return;                         /* read-only */
    case DEC_CTRL:
        s->dec[DEC_CTRL] = val;
        vc8000d_update_irq(s);
        if (val & DEC_CTRL_E) {
            vc8000d_job_start(s);
        }
        return;
    default:
        s->dec[idx] = val;
    }
}

static uint32_t vc8000d_reg_read(IngenicA1Vc8000dState *s, uint32_t off)
{
    if (off < VC8000D_VCMD_SIZE) {
        return s->vcmd[off / 4];
    }
    if (off >= VC8000D_DEC_BASE &&
        off < VC8000D_DEC_BASE + VC8000D_DEC_WORDS * 4) {
        return vc8000d_dec_read(s, (off - VC8000D_DEC_BASE) / 4);
    }
    if (off >= VC8000D_CACHE_BASE &&
        off < VC8000D_CACHE_BASE + VC8000D_CACHE_WORDS * 4) {
        return s->cache[(off - VC8000D_CACHE_BASE) / 4];
    }
    return 0;
}

static void vc8000d_reg_write(IngenicA1Vc8000dState *s, uint32_t off,
                              uint32_t val)
{
    if (off >= VC8000D_DEC_BASE &&
        off < VC8000D_DEC_BASE + VC8000D_DEC_WORDS * 4) {
        vc8000d_dec_write(s, (off - VC8000D_DEC_BASE) / 4, val);
    } else if (off >= VC8000D_CACHE_BASE &&
               off < VC8000D_CACHE_BASE + VC8000D_CACHE_WORDS * 4) {
        s->cache[(off - VC8000D_CACHE_BASE) / 4] = val;
    } else if (off >= VC8000D_VCMD_SIZE) {
        trace_ingenic_a1_vc8000d_unimp("write", off, val);
    }
}

static bool vc8000d_fetch(IngenicA1Vc8000dState *s, uint64_t addr,
                          uint32_t *w, unsigned n)
{
    return address_space_read(s->as, addr, MEMTXATTRS_UNSPECIFIED, w,
                              n * 4) == MEMTX_OK;
}

static bool vc8000d_op_known(unsigned op)
{
    switch (op) {
    case OP_END:
    case OP_WREG:
    case OP_NOP:
    case OP_STALL:
    case OP_RREG:
    case OP_INT:
    case OP_JMP:
    case OP_CLRINT:
        return true;
    }
    return false;
}

/*
 * Whether the driver has counted a buffer beyond the ones that have run: it
 * makes a JMP ready first, and an A1N takes that only with the count raised
 */
static bool vc8000d_counted(IngenicA1Vc8000dState *s)
{
    return s->uncounted || (int32_t)(s->vcmd[VCMD_RDY_COUNT / 4] -
                                     s->vcmd[VCMD_EXE_COUNT / 4]) > 0;
}

/*
 * Run the chain at addr to a JMP not ready or its end, or to the next stall,
 * from which a timer resumes it. One that was waited at has interrupted: with
 * vdec.ko on one channel, which sets JMP_IRQ now and then, an A1N gives one
 * interrupt a job and no more.
 */
static void vc8000d_run(IngenicA1Vc8000dState *s, uint64_t addr, bool waited)
{
    unsigned n;

    for (n = 0; n < MAX_COMMANDS; n++) {
        uint32_t w[4] = { 0 };
        uint32_t op, cnt, reg, i;

        if (!vc8000d_fetch(s, addr, w, 1)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "ingenic-a1-vc8000d: cannot fetch 0x%" PRIx64 "\n",
                          addr);
            vc8000d_stop(s, VCMD_IRQ_BUSERR);
            return;
        }
        trace_ingenic_a1_vc8000d_cmd(addr, w[0]);
        op = w[0] >> 27;
        s->vcmd[VCMD_EXE_CMD / 4] = w[0];
        s->vcmd[VCMD_EXE_ADDR / 4] = addr;
        if (s->stopping) {
            /*
             * Stopped in a stall, an A1N reads the next command all the
             * same: a word 0 is its error, as ever. That one it knows is
             * left alone and gives the stop's interrupt is assumed
             */
            s->stopping = false;
            vc8000d_stop(s, vc8000d_op_known(op) ? VCMD_IRQ_ABORT :
                                                   VCMD_IRQ_CMDERR);
            return;
        }
        if (s->job && op != OP_STALL) {
            /* the core is at work: nothing reads or changes it yet */
            s->resume = addr;
            s->stalled = true;
            return;
        }
        switch (op) {
        case OP_WREG:
            cnt = extract32(w[0], 16, 11);
            reg = w[0] & 0xffff;
            for (i = 0; i < cnt; i++) {
                uint32_t v;

                if (!vc8000d_fetch(s, addr + 4 + i * 4, &v, 1)) {
                    vc8000d_stop(s, VCMD_IRQ_BUSERR);
                    return;
                }
                vc8000d_reg_write(s, reg + i * 4, v);
            }
            addr += (1 + cnt + ((1 + cnt) & 1)) * 4;
            break;
        case OP_NOP:
            addr += 8;
            break;
        case OP_STALL:
            vc8000d_set_state(s, VCMD_ST_STALL);
            if (!(w[0] & STALL_CORE) && !s->job) {
                /* The cache channel's, as each job shuts it */
                s->resume = addr + 8;
                s->stalled = true;
                vc8000d_arm(s, vc8000d_now(s) + CACHE_STALL_NS);
                return;
            }
            /*
             * The core's status register, not an edge: one left from an old
             * job ends the stall at once, and with none it goes on until a
             * job does
             */
            if (!s->job && !s->due && (s->dec[DEC_CTRL] & DEC_CTRL_IRQ)) {
                vc8000d_set_state(s, VCMD_ST_WORK);
                addr += 8;
                break;
            }
            s->resume = addr + 8;
            s->stalled = true;
            if (!s->job && s->due) {
                vc8000d_arm(s, MAX(s->due, vc8000d_now(s)));
            }
            return;
        case OP_RREG:
            if (!vc8000d_fetch(s, addr, w, 4)) {
                vc8000d_stop(s, VCMD_IRQ_BUSERR);
                return;
            }
            cnt = extract32(w[0], 16, 11);
            reg = w[0] & 0xffff;
            trace_ingenic_a1_vc8000d_rreg(addr, reg, cnt,
                                          ((uint64_t)w[2] << 32) + w[1]);
            if (w[2] == 0 && w[1] < PATCH_MIN &&
                s->patch_waits < PATCH_WAITS) {
                /*
                 * A status address in the first page is one the driver has
                 * not filled in yet. On a bench A1N its store lands before
                 * the sequencer fetches the command; a guest on a loaded
                 * host can be milliseconds behind, and the dump would land
                 * on the exception vectors at physical 0.
                 */
                s->patch_waits++;
                s->resume = addr;
                s->stalled = true;
                vc8000d_arm(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            PATCH_WAIT_NS);
                return;
            }
            s->patch_waits = 0;
            for (i = 0; i < cnt; i++) {
                uint32_t v = vc8000d_reg_read(s, reg + i * 4);

                address_space_write(s->as, ((uint64_t)w[2] << 32) + w[1] +
                                    i * 4, MEMTXATTRS_UNSPECIFIED, &v, 4);
            }
            addr += 16;
            break;
        case OP_INT:
            s->vcmd[VCMD_STATUS / 4] =
                deposit32(s->vcmd[VCMD_STATUS / 4], 16, 16, w[0] & 0xffff);
            addr += 8;
            break;
        case OP_CLRINT:
            if (!vc8000d_fetch(s, addr, w, 2)) {
                vc8000d_stop(s, VCMD_IRQ_BUSERR);
                return;
            }
            vc8000d_reg_write(s, w[0] & 0xffff, w[1]);
            addr += 8;
            break;
        case OP_JMP:
            if (!vc8000d_fetch(s, addr, w, 4)) {
                vc8000d_stop(s, VCMD_IRQ_BUSERR);
                return;
            }
            s->vcmd[VCMD_EXE_COUNT / 4]++;
            if (!(w[0] & JMP_READY) || !vc8000d_counted(s)) {
                if (s->uncounted && !(w[0] & JMP_READY)) {
                    /* all that is linked has run */
                    s->vcmd[VCMD_EXE_COUNT / 4] = s->vcmd[VCMD_RDY_COUNT / 4];
                    s->uncounted = false;
                }
                s->resume = addr;
                s->parked = true;
                vc8000d_set_state(s, VCMD_ST_PEND);
                vc8000d_raise(s, VCMD_IRQ_JMP);
                return;
            }
            if ((w[0] & JMP_IRQ) && !waited) {
                vc8000d_raise(s, VCMD_IRQ_JMP);
            }
            /* the next buffer's id, which the interrupt handler reads back */
            s->vcmd[VCMD_EXE_ID / 4] = w[3] & 0xffff;
            addr = ((uint64_t)w[2] << 32) | w[1];
            waited = false;
            break;
        case OP_END:
            s->vcmd[VCMD_EXE_COUNT / 4]++;
            vc8000d_stop(s, VCMD_IRQ_END);
            return;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "ingenic-a1-vc8000d: command 0x%08x at 0x%" PRIx64
                          "\n", w[0], addr);
            vc8000d_stop(s, VCMD_IRQ_CMDERR);
            return;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: endless chain\n");
    vc8000d_stop(s, VCMD_IRQ_CMDERR);
}

/* The sequencer stops where it is; the core's job is done */
static void vc8000d_halt(IngenicA1Vc8000dState *s)
{
    vc8000d_job_wait(s);
    vc8000d_disarm(s);
    s->stalled = false;
    s->parked = false;
    s->stopping = false;
    s->patch_waits = 0;
    s->due = 0;
}

static void vc8000d_start(IngenicA1Vc8000dState *s)
{
    uint64_t addr = s->vcmd[VCMD_EXE_ADDR / 4];
    unsigned len = extract32(s->vcmd[VCMD_EXE_LEN / 4], 0, 16);

    if (!s->vcmd_latched) {
        memcpy(&s->vcmd[2], vcmd_caps, sizeof(vcmd_caps));
        s->vcmd_latched = true;
    }
    trace_ingenic_a1_vc8000d_run(addr, len);
    vc8000d_halt(s);
    s->uncounted = false;
    vc8000d_set_state(s, VCMD_ST_WORK);
    vc8000d_run(s, addr, false);
}

/*
 * With more buffers counted than have run, the sequencer reads the JMP it
 * waits at again. Not ready even then, an A1N takes it for a command error
 */
static void vc8000d_ready(IngenicA1Vc8000dState *s)
{
    uint32_t w;

    if (!s->parked || !vc8000d_counted(s)) {
        return;
    }
    s->parked = false;
    if (vc8000d_fetch(s, s->resume, &w, 1) && !(w & JMP_READY)) {
        vc8000d_stop(s, VCMD_IRQ_CMDERR);
        return;
    }
    s->vcmd[VCMD_EXE_COUNT / 4]--;      /* counted as the wait began */
    vc8000d_set_state(s, VCMD_ST_WORK);
    vc8000d_run(s, s->resume, true);
}

/* The job's or the stall's time is up, and the host is done with the job */
static void vc8000d_advance(IngenicA1Vc8000dState *s)
{
    if (!s->time_up || (s->job && !qatomic_load_acquire(&s->job_done))) {
        return;
    }
    s->time_up = false;
    if (s->job) {
        vc8000d_job_reap(s);
    }
    s->at = s->due;
    s->due = 0;
    if (s->stalled) {
        s->stalled = false;
        vc8000d_set_state(s, VCMD_ST_WORK);
        vc8000d_run(s, s->resume, false);
    }
    s->at = 0;
    if (s->holding) {
        s->holding = false;
        ingenic_hold_release();
    }
}

static void vc8000d_time_up(void *opaque)
{
    IngenicA1Vc8000dState *s = opaque;

    s->time_up = true;
    vc8000d_advance(s);
}

/*
 * The main loop's timers come as late as the main loop is busy, or the host.
 * So a light thread with an AioContext of its own has the job's time: it
 * stops the guest's clock as the time comes, and the rest, with the BQL,
 * takes the guest no time. The timer's callback takes no BQL itself, as
 * pause_all_vcpus() waits with it for the virtual clock's callbacks.
 */
static void vc8000d_due_fire(void *opaque)
{
    IngenicA1Vc8000dState *s = opaque;

    if (s->late_us) {
        g_usleep(s->late_us);
    }
    qemu_mutex_lock(&s->due_lock);
    if (s->armed) {
        s->armed = false;
        s->held = true;
        ingenic_hold();
        qemu_bh_schedule(s->due_bh);
    }
    qemu_mutex_unlock(&s->due_lock);
}

/* On the due thread: the time is up, or the host has done the job */
static void vc8000d_due_bh(void *opaque)
{
    IngenicA1Vc8000dState *s = opaque;
    bool held;

    BQL_LOCK_GUARD();
    qemu_mutex_lock(&s->due_lock);
    held = s->held;
    s->held = false;
    qemu_mutex_unlock(&s->due_lock);
    if (held) {
        s->holding = true;
        s->time_up = true;
    }
    vc8000d_advance(s);
}

/* The device is not unrealized: the thread runs to the end */
static void *vc8000d_job_thread(void *opaque)
{
    IngenicA1Vc8000dState *s = opaque;

    for (;;) {
        qemu_sem_wait(&s->job_wake);
        if (s->host_delay_ms) {
            g_usleep(s->host_delay_ms * 1000);
        }
        vc8000d_job_compute(s->job);
        qatomic_store_release(&s->job_done, true);
        qemu_event_set(&s->job_event);
        qemu_bh_schedule(s->due_bh);
    }
    return NULL;
}

/*
 * A stop has the job in flight done, into RAM not yet saved; the chain goes
 * on when the machine does
 */
static void vc8000d_settle(IngenicA1Vc8000dState *s)
{
    bool up;

    if (!s->due_ctx) {
        return;
    }
    vc8000d_job_wait(s);
    qemu_mutex_lock(&s->due_lock);
    up = s->held;
    qemu_mutex_unlock(&s->due_lock);
    if (up || s->time_up) {
        vc8000d_disarm(s);
        vc8000d_arm(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
}

static void vc8000d_vm_change(void *opaque, bool running, RunState state)
{
    if (!running) {
        vc8000d_settle(opaque);
    }
}

static uint64_t vc8000d_read(void *opaque, hwaddr off, unsigned size)
{
    IngenicA1Vc8000dState *s = opaque;
    uint32_t val = vc8000d_reg_read(s, off);

    if (off < VC8000D_VCMD_SIZE) {
        trace_ingenic_a1_vc8000d_vcmd_read(off, val);
    }
    return val;
}

/* The sequencer's registers, the decoder core's left alone */
static void vc8000d_vcmd_reset(IngenicA1Vc8000dState *s)
{
    memset(s->vcmd, 0, sizeof(s->vcmd));
    s->vcmd[VCMD_ID / 4] = s->vcmd_version;
    s->vcmd[1] = 0x20200618;
    vc8000d_set_state(s, VCMD_ST_IDLE);
    s->vcmd[VCMD_CTRL / 4] = 0x20;
    s->vcmd[0x4c / 4] = 0x80008000;
    s->vcmd[0x5c / 4] = 0x00100000;
    s->vcmd_latched = false;
    vc8000d_update_irq(s);
}

static void vc8000d_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    IngenicA1Vc8000dState *s = opaque;

    if (off >= VC8000D_VCMD_SIZE) {
        vc8000d_reg_write(s, off, val);
        return;
    }
    trace_ingenic_a1_vc8000d_vcmd_write(off, val);
    switch (off) {
    case VCMD_EXE_COUNT:        /* vdec.ko clears it after a stop */
        break;
    case VCMD_ID ... 0x08:
    case 0x10 ... 0x3c:
        return;
    case VCMD_STATUS:
        s->vcmd[VCMD_STATUS / 4] &= ~val;
        vc8000d_update_irq(s);
        return;
    case VCMD_IRQ_EN:
        s->vcmd[VCMD_IRQ_EN / 4] = val;
        vc8000d_update_irq(s);
        return;
    case VCMD_CTRL:
        if (val & VCMD_CTRL_RESET) {
            vc8000d_halt(s);
            vc8000d_vcmd_reset(s);
            s->vcmd[off / 4] = 0;
            return;
        }
        s->vcmd[off / 4] = val;
        if (val & VCMD_CTRL_START) {
            vc8000d_start(s);
        } else if (vc8000d_state(s) == VCMD_ST_STALL) {
            s->stopping = true;         /* which does not end the stall */
        } else {
            vc8000d_halt(s);
            if (vc8000d_state(s) != VCMD_ST_IDLE) {
                vc8000d_stop(s, VCMD_IRQ_ABORT);
            }
        }
        return;
    case VCMD_RDY_COUNT:
        s->vcmd[off / 4] = val;
        vc8000d_ready(s);
        return;
    case VCMD_GATE:
        s->vcmd[off / 4] = val;
        vc8000d_update_irq(s);
        return;
    }
    s->vcmd[off / 4] = val;
}

static const MemoryRegionOps vc8000d_ops = {
    .read = vc8000d_read,
    .write = vc8000d_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void vc8000d_reset(DeviceState *dev)
{
    IngenicA1Vc8000dState *s = INGENIC_A1_VC8000D(dev);

    if (s->job) {
        qemu_event_wait(&s->job_event);
        vc8000d_job_free(s->job);
        s->job = NULL;
    }
    memset(s->dec, 0, sizeof(s->dec));
    memset(s->cache, 0, sizeof(s->cache));
    vc8000d_vcmd_reset(s);
    vc8000d_disarm(s);
    s->stalled = false;
    s->parked = false;
    s->stopping = false;
    s->uncounted = false;
    s->due = 0;
    s->dec[DEC_ID] = s->dec_id;
    s->dec[DEC_BUILD_ID] = s->build_id;
    s->dec[2] = 0x454;
    s->dec[DEC_CFG_H264] = 0x00101000;
    s->dec[DEC_CFG_PP] = 0x00020400;
    s->dec[DEC_CFG_HEVC] = 0x04801000;
    s->dec[DEC_FUSE] = 0xffffffff;
    s->dec[DEC_CFG_CAP] = 0xc8000000;
    s->cache[0] = 0x5000;
    if (s->codec) {
        vc8000d_codec_reset(s->codec);
    }
    vc8000d_update_irq(s);
}

static void vc8000d_realize(DeviceState *dev, Error **errp)
{
    IngenicA1Vc8000dState *s = INGENIC_A1_VC8000D(dev);

    s->as = &address_space_memory;
    memory_region_init_io(&s->iomem, OBJECT(s), &vc8000d_ops, s,
                          TYPE_INGENIC_A1_VC8000D,
                          INGENIC_A1_VC8000D_IOSIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    s->codec = vc8000d_codec_new(s);
    qemu_mutex_init(&s->due_lock);
    if (!s->silicon_time || qtest_enabled() || icount_enabled()) {
        /* the clock is the test's or the vCPUs', and waits for the host */
        s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vc8000d_time_up, s);
        return;
    }
    s->due_ctx = ingenic_hold_context(errp);
    if (!s->due_ctx) {
        return;
    }
    s->timer = aio_timer_new(s->due_ctx, QEMU_CLOCK_VIRTUAL, SCALE_NS,
                             vc8000d_due_fire, s);
    s->due_bh = aio_bh_new(s->due_ctx, vc8000d_due_bh, s);
    qemu_sem_init(&s->job_wake, 0);
    qemu_event_init(&s->job_event, false);
    qemu_thread_create(&s->job_thread, "a1-vdec-job", vc8000d_job_thread, s,
                       QEMU_THREAD_DETACHED);
    qdev_add_vm_change_state_handler(dev, vc8000d_vm_change, NULL, s);
}

static int vc8000d_pre_save(void *opaque)
{
    vc8000d_settle(opaque);
    return 0;
}

static int vc8000d_post_load(void *opaque, int version_id)
{
    IngenicA1Vc8000dState *s = opaque;

    if (version_id < 4) {
        /*
         * At a chain's end: see vc8000d_vmstate. In one, the buffers run so
         * far were not counted: they are at the JMP that is not ready
         */
        vc8000d_set_state(s, s->stalled ? VCMD_ST_STALL : VCMD_ST_IDLE);
        s->vcmd[VCMD_EXE_COUNT / 4] = 0;
        s->uncounted = s->stalled;
    }
    /* a job was done before the save: a stall without its end has none */
    if (s->stalled && (version_id < 4 || (s->dec[DEC_CTRL] & DEC_CTRL_IRQ) ||
                       vc8000d_state(s) != VCMD_ST_STALL)) {
        vc8000d_arm(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + STALL_NS);
    }
    return 0;
}

/*
 * Up to version 3 a chain ended with status bit 1, on which vdec.ko starts
 * the next one through VCMD_CTRL. Such a stream keeps its bit, and the
 * sequencer is idle: the driver goes that way once more. Waiting, it would
 * go on at the VCMD_RDY_COUNT written before that start, and run the job
 * twice.
 */
static const VMStateDescription vc8000d_vmstate = {
    .name = TYPE_INGENIC_A1_VC8000D,
    .version_id = 4,
    .minimum_version_id = 2,
    .pre_save = vc8000d_pre_save,
    .post_load = vc8000d_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(vcmd_latched, IngenicA1Vc8000dState),
        VMSTATE_BOOL_V(stalled, IngenicA1Vc8000dState, 3),
        VMSTATE_UINT64_V(resume, IngenicA1Vc8000dState, 3),
        VMSTATE_BOOL_V(parked, IngenicA1Vc8000dState, 4),
        VMSTATE_BOOL_V(stopping, IngenicA1Vc8000dState, 4),
        VMSTATE_BOOL_V(uncounted, IngenicA1Vc8000dState, 4),
        VMSTATE_UINT32_ARRAY(vcmd, IngenicA1Vc8000dState,
                             VC8000D_VCMD_SIZE / 4),
        VMSTATE_UINT32_ARRAY(dec, IngenicA1Vc8000dState, VC8000D_DEC_WORDS),
        VMSTATE_UINT32_ARRAY(cache, IngenicA1Vc8000dState,
                             VC8000D_CACHE_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property vc8000d_props[] = {
    DEFINE_PROP_UINT32("vcmd-version", IngenicA1Vc8000dState, vcmd_version,
                       0x43421200),
    DEFINE_PROP_UINT32("id", IngenicA1Vc8000dState, dec_id, 0x80018000),
    DEFINE_PROP_UINT32("build-id", IngenicA1Vc8000dState, build_id, 0x1f87),
    DEFINE_PROP_BOOL("silicon-time", IngenicA1Vc8000dState, silicon_time, true),
    DEFINE_PROP_UINT32("x-host-delay-ms", IngenicA1Vc8000dState,
                       host_delay_ms, 0),
    DEFINE_PROP_UINT32("x-late-us", IngenicA1Vc8000dState, late_us, 0),
};

static void vc8000d_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = vc8000d_realize;
    device_class_set_legacy_reset(dc, vc8000d_reset);
    dc->vmsd = &vc8000d_vmstate;
    device_class_set_props(dc, vc8000d_props);
}

static const TypeInfo vc8000d_info = {
    .name = TYPE_INGENIC_A1_VC8000D,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicA1Vc8000dState),
    .class_init = vc8000d_class_init,
};

static void vc8000d_register_types(void)
{
    type_register_static(&vc8000d_info);
}

type_init(vc8000d_register_types)
