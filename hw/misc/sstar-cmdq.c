/*
 * SigmaStar Infinity6C command queue engines (CMDQ)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Twelve engines, each one RIU bank, fetch 8-byte commands from a ring in
 * DRAM and run them: masked 16-bit writes anywhere on the RIU, waits for a
 * hardware event, and polls of a register. The MI layer builds its
 * per-frame register programmes for the scaler, the ISP and the encoders
 * this way. Engines 0-3, 4-7 and 8-11 are groups A, B and C, each with one
 * interrupt line and a 16-slot trigger bus held in its first engine.
 *
 * A command is two little-endian words, word0 first; the opcode is word1
 * bits 31:24:
 *
 *   0x00        NULL
 *   0x10 | n    WRITE, n = 1, 2, 4, 8 also raising run-command interrupt
 *               0-3: word1 bits 22:0 the register (CPU address 0x1F000000
 *               + field * 4), word0 the value in 31:16 and in 15:0 a mask,
 *               1 keeping a bit, except 0xFFFF, a write of every bit
 *   0x20        WAIT: word0 bits 15:0 are 0 for the slots waited on
 *   0x30, 0xB0  POLL until the register equals (not equals) the value in
 *               the bits the mask (as WRITE's) does not keep
 *
 * Registers, 16 bits in the RIU's 4-byte slots:
 *
 *   0x02        mode: ring (bit 2), incremental (bit 1), direct (0):
 *               direct mode runs the buffer from start to end once
 *   0x03        bit 1 start: run up to the write pointer
 *   0x04-0x07   start and end pointers, MIU address >> 4; end is the
 *               last 16-byte slot of the ring
 *   0x08-0x09   write pointer; 0x0A-0x0B the read pointer, live
 *   0x28-0x29   timeout: a 20-bit count; 0x29 bits 15:8 its ratio, bit 7
 *               go on after a poll times out
 *   0x31        bit 0 soft reset, active low: the read pointer to start;
 *               a start is ignored meanwhile (not confirmed on silicon)
 *   0x3C-0x3D   the command that timed out: 0x3D bits 7:0 its opcode,
 *               0x3C the low half of its word1
 *   0x44        final status (raw and not masked); 0x45 raw status:
 *               bits 4-7 run-command interrupts, 8 timeout, 11 idle (and
 *               2, seen with it on a unit); 0x47 mask; 0x48 clear (W1C)
 *   0x60-0x67   trigger bus (first engine of a group): slot n's 6-bit
 *               source in byte n mod 2 of register 0x60 + n / 2
 *   0x78        software dummy, the MI layer's fences
 *
 * Commands fetch through the bus masters' view of the MIU (its MMU).
 * An engine runs in a bottom half once started and stops at its write
 * pointer, at a WAIT whose slots have not all latched their event, or at
 * a POLL that does not match yet (tried again every 20 us). A WAIT or a
 * POLL past the timeout sets bit 8 and halts the engine until its reset;
 * a poll with 0x29 bit 7 goes on to the next command instead. An event
 * latches in every slot routed to its source, and a WAIT consumes it. A
 * slot given another source starts with nothing latched (not confirmed on
 * silicon): what its reset routing latched is not the new source's.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-cmdq.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "trace.h"

#define R_ENGINE_NUM    0x00
#define R_ENABLE        0x01
#define R_MODE          0x02
#define R_TRIGGER       0x03
#define R_START_L       0x04
#define R_START_H       0x05
#define R_END_L         0x06
#define R_END_H         0x07
#define R_WP_L          0x08
#define R_WP_H          0x09
#define R_RP_L          0x0a
#define R_RP_H          0x0b
#define R_TIMEOUT_L     0x28
#define R_TIMEOUT_H     0x29
#define R_RESET         0x31
#define R_ERR_CMD_L     0x3c
#define R_ERR_CMD_H     0x3d
#define R_FINAL         0x44
#define R_RAW           0x45
#define R_MASK          0x47
#define R_CLEAR         0x48
#define R_TIMER         0x4a
#define R_RATIO         0x4b
#define R_TRIG_BUS      0x60
#define MODE_MASK       0x0006
#define R_MASK2         0x73
#define R_SW_DUMMY      0x78

#define TRIGGER_START   BIT(1)
#define TIMEOUT_GO_ON   BIT(7)
#define RESET_N         BIT(0)
#define RATIO_HW        BIT(15)
#define STS_RUN_INT(n)  BIT(4 + (n))
#define STS_TIMEOUT     BIT(8)
#define STS_IDLE        (BIT(11) | BIT(2))

#define OP_NULL         0x00
#define OP_WRITE        0x10
#define OP_WAIT         0x20
#define OP_POLL_EQ      0x30
#define OP_POLL_NEQ     0xb0

#define CMD_BYTES       8
#define SLOT_BYTES      16
#define RIU_FIELDS      (SSTAR_RIU_NUM_REGS)
#define POLL_RETRY_NS   (20 * SCALE_US)
/*
 * What one engine runs before it gives the others and the main loop a turn:
 * this many commands or, as one that starts an encoder copies a picture,
 * this much of the host's time
 */
#define RUN_BUDGET      4096
#define RUN_NS          SCALE_MS

static const uint16_t cmdq_banks[SSTAR_CMDQ_NUM_ENGINES] = {
    0x1120, 0x1123, 0x1124, 0x1125,     /* group A */
    0x1126, 0x1127, 0x1128, 0x1129,     /* group B */
    0x1360, 0x1361, 0x1362, 0x1363,     /* group C */
};

static int cmdq_group(int engine)
{
    return engine / SSTAR_CMDQ_GROUP_SIZE;
}

static SStarCmdqEngine *cmdq_first(SStarCmdqState *s, int engine)
{
    return &s->engine[cmdq_group(engine) * SSTAR_CMDQ_GROUP_SIZE];
}

static uint64_t cmdq_ptr(SStarCmdqEngine *e, int lo)
{
    return ((uint64_t)e->regs[lo + 1] << 16 | e->regs[lo]) << 4;
}

static bool cmdq_idle(SStarCmdqEngine *e)
{
    return e->state == CMDQ_IDLE;
}

static uint16_t cmdq_raw(SStarCmdqEngine *e)
{
    return e->regs[R_RAW] | (cmdq_idle(e) ? STS_IDLE : 0);
}

static void cmdq_update(SStarCmdqState *s)
{
    for (int g = 0; g < SSTAR_CMDQ_NUM_GROUPS; g++) {
        bool level = false;

        for (int i = 0; i < SSTAR_CMDQ_GROUP_SIZE; i++) {
            SStarCmdqEngine *e = &s->engine[g * SSTAR_CMDQ_GROUP_SIZE + i];

            level |= (cmdq_raw(e) & ~e->regs[R_MASK]) != 0;
        }
        qemu_set_irq(s->irq[g], level);
    }
}

/* The timeout the engine's registers give, in ns; 0: none */
static int64_t cmdq_timeout_ns(SStarCmdqEngine *e)
{
    uint64_t count = e->regs[R_TIMEOUT_L] |
                     (uint64_t)extract32(e->regs[R_TIMEOUT_H], 0, 4) << 16;
    uint64_t ratio = extract32(e->regs[R_TIMEOUT_H], 8, 8) ?: 1;

    /* A tick is 4 cycles of the CMDQ clock, over the ratio's prescaler */
    return count * ratio * 4000 / e->cmdq->clk_mhz;
}

static void cmdq_reg_write(SStarCmdqEngine *e, unsigned reg, uint16_t v);
static uint16_t cmdq_reg_read(SStarCmdqEngine *e, unsigned reg);

/* The engine whose bank a RIU field falls in, or NULL */
static SStarCmdqEngine *cmdq_engine_at(SStarCmdqState *s, uint32_t field)
{
    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        if (field / SSTAR_RIU_BANK_REGS == cmdq_banks[i]) {
            return &s->engine[i];
        }
    }
    return NULL;
}

static uint16_t cmdq_riu_read(SStarCmdqState *s, uint32_t field)
{
    SStarCmdqEngine *t = cmdq_engine_at(s, field);

    if (t) {
        return cmdq_reg_read(t, field % SSTAR_RIU_BANK_REGS);
    }
    return address_space_lduw_le(&s->bus_as, s->riu_base + field * 4,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cmdq_riu_write(SStarCmdqState *s, uint32_t field, uint16_t v)
{
    SStarCmdqEngine *t = cmdq_engine_at(s, field);

    if (t) {
        cmdq_reg_write(t, field % SSTAR_RIU_BANK_REGS, v);
        return;
    }
    address_space_stw_le(&s->bus_as, s->riu_base + field * 4, v,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

/* The bits of a command's mask field it acts on */
static uint16_t cmdq_bits(uint16_t field)
{
    return field == 0xffff ? 0xffff : (uint16_t)~field;
}

static void cmdq_halt(SStarCmdqEngine *e, const char *why)
{
    trace_sstar_cmdq_halt(e->index, e->rp, why);
    e->state = CMDQ_HALT;
    timer_del(e->timer);
}

static void cmdq_timeout(SStarCmdqEngine *e)
{
    e->regs[R_RAW] |= STS_TIMEOUT;
    /* not confirmed on silicon: what 0x3C and 0x3D's high byte hold */
    e->regs[R_ERR_CMD_L] = e->cmd[1];
    e->regs[R_ERR_CMD_H] = e->cmd[1] >> 24;
    trace_sstar_cmdq_timeout(e->index, e->cmd[1], e->cmd[0]);
}

/* Whether a WAIT or POLL now lets the engine go on */
static bool cmdq_satisfied(SStarCmdqEngine *e)
{
    SStarCmdqState *s = e->cmdq;
    uint32_t w0 = e->cmd[0], w1 = e->cmd[1];
    uint8_t op = w1 >> 24;

    if (op == OP_WAIT) {
        int g = cmdq_group(e->index);
        uint16_t want = ~w0 & 0xffff;

        if ((s->latched[g] & want) != want) {
            return false;
        }
        s->latched[g] &= ~want;
        return true;
    } else {
        uint32_t field = w1 & 0x7fffff;
        uint16_t bits = cmdq_bits(w0);
        uint16_t got = cmdq_riu_read(s, field) & bits;
        bool eq = got == ((w0 >> 16) & bits);

        return op == OP_POLL_EQ ? eq : !eq;
    }
}

/* Run one fetched command; false if the engine must stop at it */
static bool cmdq_exec(SStarCmdqEngine *e, uint32_t w0, uint32_t w1)
{
    SStarCmdqState *s = e->cmdq;
    uint8_t op = w1 >> 24;
    uint32_t field = w1 & 0x7fffff;

    trace_sstar_cmdq_cmd(e->index, e->rp, w1, w0);
    if (op == OP_NULL) {
        return true;
    }
    if ((op & 0xf0) == OP_WRITE) {
        uint16_t bits = cmdq_bits(w0), v = w0 >> 16;

        if (field >= RIU_FIELDS) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq: engine %d writes "
                          "field 0x%x, outside the RIU\n", e->index, field);
        } else {
            if (bits != 0xffff) {
                v = (cmdq_riu_read(s, field) & ~bits) | (v & bits);
            }
            cmdq_riu_write(s, field, v);
        }
        for (int n = 0; n < 4; n++) {
            if (op & BIT(n)) {
                e->regs[R_RAW] |= STS_RUN_INT(n);
            }
        }
        return true;
    }
    if (op == OP_WAIT || op == OP_POLL_EQ || op == OP_POLL_NEQ) {
        int64_t tmo;

        if ((op != OP_WAIT && field >= RIU_FIELDS)) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq: engine %d polls "
                          "field 0x%x, outside the RIU\n", e->index, field);
            return true;
        }
        e->cmd[0] = w0;
        e->cmd[1] = w1;
        if (cmdq_satisfied(e)) {
            return true;
        }
        e->state = op == OP_WAIT ? CMDQ_WAIT : CMDQ_POLL;
        tmo = cmdq_timeout_ns(e);
        e->deadline = tmo ? qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + tmo
                          : INT64_MAX;
        trace_sstar_cmdq_block(e->index, w1, w0);
        if (op == OP_WAIT) {
            if (tmo) {
                timer_mod(e->timer, e->deadline);
            }
        } else {
            timer_mod(e->timer, MIN(e->deadline,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + POLL_RETRY_NS));
        }
        return false;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq: engine %d: opcode 0x%02x "
                  "not known\n", e->index, op);
    return true;
}

/* Direct mode runs the buffer once, start to end; the others a ring */
static bool cmdq_direct(SStarCmdqEngine *e)
{
    return !(e->regs[R_MODE] & MODE_MASK);
}

/* Where the engine stops */
static uint64_t cmdq_stop(SStarCmdqEngine *e)
{
    if (cmdq_direct(e)) {
        return cmdq_ptr(e, R_END_L) + SLOT_BYTES;
    }
    return cmdq_ptr(e, R_WP_L);
}

static void cmdq_advance(SStarCmdqEngine *e)
{
    e->rp += CMD_BYTES;
    /* Past the last slot the ring wraps */
    if (!cmdq_direct(e) && e->rp >= cmdq_ptr(e, R_END_L) + SLOT_BYTES) {
        e->rp = cmdq_ptr(e, R_START_L);
    }
}

/* Run the engine as far as it goes; true if it ran out of budget */
static bool cmdq_run(SStarCmdqEngine *e)
{
    SStarCmdqState *s = e->cmdq;
    /*
     * The host's clock, as what is bounded is the time the main loop is
     * held: the virtual clock may stand still meanwhile. The turn's end
     * loses no command, but which engine runs next, and how far this one
     * is when the guest looks, vary with the host's load. So with -icount
     * two runs may differ here, and record/replay, which does not log this
     * clock, may not follow a guest that uses the queues.
     */
    int64_t end = qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + RUN_NS;

    for (int n = 0; n < RUN_BUDGET; n++) {
        uint8_t buf[CMD_BYTES];

        if (e->state != CMDQ_RUN) {
            return false;
        }
        if (e->rp == cmdq_stop(e)) {
            e->state = CMDQ_IDLE;
            trace_sstar_cmdq_idle(e->index, e->rp);
            return false;
        }
        if (address_space_read(&s->miu_as, e->rp, MEMTXATTRS_UNSPECIFIED,
                               buf, sizeof(buf)) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq: engine %d cannot "
                          "fetch from MIU 0x%" PRIx64 "\n", e->index, e->rp);
            cmdq_halt(e, "fetch");
            return false;
        }
        if (!cmdq_exec(e, ldl_le_p(buf), ldl_le_p(buf + 4))) {
            return false;
        }
        if (e->state != CMDQ_RUN) {
            /* it reset its own engine: the ring's start stands */
            return false;
        }
        cmdq_advance(e);
        if (qemu_clock_get_ns(QEMU_CLOCK_REALTIME) >= end) {
            break;
        }
    }
    return true;
}

static void cmdq_bh(void *opaque)
{
    SStarCmdqState *s = opaque;
    bool again = false;

    if (!runstate_is_running()) {
        return;                     /* cmdq_vm_change() goes on from here */
    }
    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        again |= cmdq_run(&s->engine[i]);
    }
    cmdq_update(s);
    if (again) {
        qemu_bh_schedule(s->bh);
    }
}

/* The VM runs, after a load too: so do the engines that were running */
static void cmdq_vm_change(void *opaque, bool running, RunState state)
{
    SStarCmdqState *s = opaque;

    if (running) {
        qemu_bh_schedule(s->bh);
    }
}

/* A WAIT or POLL holding the engine is satisfied: go past it */
static void cmdq_resume(SStarCmdqEngine *e)
{
    timer_del(e->timer);
    e->state = CMDQ_RUN;
    cmdq_advance(e);
    qemu_bh_schedule(e->cmdq->bh);
}

static void cmdq_timer(void *opaque)
{
    SStarCmdqEngine *e = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (e->state != CMDQ_WAIT && e->state != CMDQ_POLL) {
        return;
    }
    if (cmdq_satisfied(e)) {
        cmdq_resume(e);
        return;
    }
    if (now < e->deadline) {
        if (e->state == CMDQ_POLL) {
            timer_mod(e->timer, MIN(e->deadline, now + POLL_RETRY_NS));
        } else {
            timer_mod(e->timer, e->deadline);
        }
        return;
    }
    cmdq_timeout(e);
    if (e->state == CMDQ_POLL && (e->regs[R_TIMEOUT_H] & TIMEOUT_GO_ON)) {
        cmdq_resume(e);
    } else {
        cmdq_halt(e, "timeout");
    }
    cmdq_update(e->cmdq);
}

/* A hardware event: it latches in every slot routed to its source */
static void cmdq_event(void *opaque, int n, int level)
{
    SStarCmdqState *s = opaque;

    if (!level) {
        return;
    }
    trace_sstar_cmdq_event(n);
    for (int g = 0; g < SSTAR_CMDQ_NUM_GROUPS; g++) {
        SStarCmdqEngine *first = &s->engine[g * SSTAR_CMDQ_GROUP_SIZE];

        for (int slot = 0; slot < SSTAR_CMDQ_NUM_SLOTS; slot++) {
            uint16_t r = first->regs[R_TRIG_BUS + slot / 2];

            if (extract32(r, (slot % 2) * 8, 6) == n) {
                s->latched[g] |= BIT(slot);
            }
        }
        for (int i = 0; i < SSTAR_CMDQ_GROUP_SIZE; i++) {
            SStarCmdqEngine *e = &s->engine[g * SSTAR_CMDQ_GROUP_SIZE + i];

            if (e->state == CMDQ_WAIT && cmdq_satisfied(e)) {
                cmdq_resume(e);
            }
        }
    }
}

static uint16_t cmdq_reg_read(SStarCmdqEngine *e, unsigned reg)
{
    switch (reg) {
    case R_TRIGGER:
        return 0;
    case R_RP_L:
        return e->rp >> 4;
    case R_RP_H:
        return e->rp >> 20;
    case R_FINAL:
        return cmdq_raw(e) & ~e->regs[R_MASK];
    case R_RAW:
        return cmdq_raw(e);
    case R_RATIO:
        return e->regs[reg] | RATIO_HW;
    default:
        return e->regs[reg];
    }
}

static void cmdq_reg_write(SStarCmdqEngine *e, unsigned reg, uint16_t v)
{
    SStarCmdqState *s = e->cmdq;
    uint16_t old = e->regs[reg];

    switch (reg) {
    case R_TRIGGER:
        if ((v & TRIGGER_START) && !(e->regs[R_RESET] & RESET_N)) {
            /* not confirmed on silicon: a start is lost while in reset */
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq: engine %d started "
                          "in reset\n", e->index);
        } else if (v & TRIGGER_START) {
            trace_sstar_cmdq_kick(e->index, e->rp, cmdq_ptr(e, R_WP_L));
            if (e->state == CMDQ_IDLE) {
                e->state = CMDQ_RUN;
                if (cmdq_direct(e)) {
                    e->rp = cmdq_ptr(e, R_START_L);
                }
            }
            qemu_bh_schedule(s->bh);
        }
        return;
    case R_RP_L:
    case R_RP_H:
    case R_FINAL:
    case R_RAW:
        return;
    case R_CLEAR:
        e->regs[R_RAW] &= ~v;
        break;
    case R_RESET:
        e->regs[reg] = v;
        if ((old & RESET_N) && !(v & RESET_N)) {
            /* Held in reset: stopped, back at the ring's start */
            timer_del(e->timer);
            e->state = CMDQ_IDLE;
            e->rp = cmdq_ptr(e, R_START_L);
            trace_sstar_cmdq_reset(e->index, e->rp);
        }
        break;
    default:
        if (reg >= R_TRIG_BUS &&
            reg < R_TRIG_BUS + SSTAR_CMDQ_NUM_SLOTS / 2 &&
            !(e->index % SSTAR_CMDQ_GROUP_SIZE)) {
            for (int i = 0; i < 2; i++) {
                if (extract32(old ^ v, i * 8, 6)) {
                    s->latched[cmdq_group(e->index)] &=
                        ~BIT((reg - R_TRIG_BUS) * 2 + i);
                }
            }
        }
        e->regs[reg] = v;
        break;
    }
    cmdq_update(s);
}

static uint64_t cmdq_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarCmdqEngine *e = opaque;

    return sstar_riu_slot_read(cmdq_reg_read(e, SSTAR_RIU_REG(addr)), addr,
                               size);
}

static void cmdq_mmio_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    SStarCmdqEngine *e = opaque;
    unsigned reg = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    /* A byte acts on its half; the register's other half is kept */
    if (size == 1) {
        value = sstar_riu_slot_write(reg == R_TRIGGER || reg == R_CLEAR ?
                                     0 : e->regs[reg], addr, size, value);
    }
    cmdq_reg_write(e, reg, value);
}

static const MemoryRegionOps cmdq_ops = {
    .read = cmdq_mmio_read,
    .write = cmdq_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cmdq_reset_hold(Object *obj, ResetType type)
{
    SStarCmdqState *s = SSTAR_CMDQ(obj);

    memset(s->latched, 0, sizeof(s->latched));
    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        SStarCmdqEngine *e = &s->engine[i];

        timer_del(e->timer);
        memset(e->regs, 0, sizeof(e->regs));
        /*
         * An engine the driver has not set up reads these on a unit; the
         * rest reset to 0. Not confirmed on silicon
         */
        e->regs[R_START_L] = 0xffff;
        e->regs[R_TIMEOUT_L] = 0xffff;
        e->regs[R_TIMEOUT_H] = 0x1080;
        e->regs[R_RESET] = RESET_N;
        e->regs[R_MASK] = 0xffff;
        e->regs[R_TIMER] = 0x0010;
        e->regs[R_RATIO] = 0x0002;
        e->regs[R_MASK2] = 0xffff;
        /* Slot n carries source n, as an unused group reads */
        if (cmdq_first(s, i) == e) {
            for (int r = 0; r < SSTAR_CMDQ_NUM_SLOTS / 2; r++) {
                e->regs[R_TRIG_BUS + r] = (2 * r + 1) << 8 | 2 * r;
            }
        }
        e->state = CMDQ_IDLE;
        e->rp = cmdq_ptr(e, R_START_L);
    }
}

static void cmdq_reset_exit(Object *obj, ResetType type)
{
    cmdq_update(SSTAR_CMDQ(obj));
}

static void cmdq_init(Object *obj)
{
    SStarCmdqState *s = SSTAR_CMDQ(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        SStarCmdqEngine *e = &s->engine[i];
        g_autofree char *name = g_strdup_printf("sstar-cmdq%d", i);

        e->cmdq = s;
        e->index = i;
        memory_region_init_io(&e->iomem, obj, &cmdq_ops, e, name,
                              SSTAR_CMDQ_IOSIZE);
        sysbus_init_mmio(sbd, &e->iomem);
    }
    for (int g = 0; g < SSTAR_CMDQ_NUM_GROUPS; g++) {
        sysbus_init_irq(sbd, &s->irq[g]);
    }
    qdev_init_gpio_in_named(DEVICE(obj), cmdq_event, "event",
                            SSTAR_CMDQ_NUM_EVENTS);
}

static void cmdq_realize(DeviceState *dev, Error **errp)
{
    SStarCmdqState *s = SSTAR_CMDQ(dev);

    if (!s->miu || !s->bus) {
        error_setg(errp, "the 'miu' and 'bus' links must be set");
        return;
    }
    if (!s->clk_mhz) {
        error_setg(errp, "clk-mhz must not be 0");
        return;
    }
    address_space_init(&s->miu_as, s->miu, "sstar-cmdq-miu");
    address_space_init(&s->bus_as, s->bus, "sstar-cmdq-riu");
    s->bh = qemu_bh_new(cmdq_bh, s);
    qdev_add_vm_change_state_handler(dev, cmdq_vm_change, NULL, s);
    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        s->engine[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cmdq_timer,
                                          &s->engine[i]);
    }
}

/* Whether the engine is held by a command that can hold it so */
static bool cmdq_held_ok(const SStarCmdqEngine *e)
{
    uint8_t op = e->cmd[1] >> 24;

    if (e->state == CMDQ_WAIT) {
        return op == OP_WAIT;
    }
    return (op == OP_POLL_EQ || op == OP_POLL_NEQ) &&
           (e->cmd[1] & 0x7fffff) < RIU_FIELDS;
}

static int cmdq_post_load(void *opaque, int version_id)
{
    SStarCmdqState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        SStarCmdqEngine *e = &s->engine[i];

        if (e->state > CMDQ_HALT) {
            return -EINVAL;
        }
        if (e->state != CMDQ_WAIT && e->state != CMDQ_POLL) {
            continue;
        }
        if (!cmdq_held_ok(e)) {
            return -EINVAL;
        }
        if (timer_pending(e->timer)) {
            continue;
        }
        /* its retry or its timeout has to come */
        if (e->state == CMDQ_POLL) {
            timer_mod(e->timer, MIN(e->deadline, now + POLL_RETRY_NS));
        } else if (e->deadline != INT64_MAX) {
            timer_mod(e->timer, e->deadline);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_cmdq_engine = {
    .name = "sstar-cmdq-engine",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarCmdqEngine, SSTAR_CMDQ_NUM_REGS),
        VMSTATE_UINT32(state, SStarCmdqEngine),
        VMSTATE_UINT64(rp, SStarCmdqEngine),
        VMSTATE_UINT32_ARRAY(cmd, SStarCmdqEngine, 2),
        VMSTATE_INT64(deadline, SStarCmdqEngine),
        VMSTATE_TIMER_PTR(timer, SStarCmdqEngine),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_cmdq = {
    .name = TYPE_SSTAR_CMDQ,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = cmdq_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(engine, SStarCmdqState, SSTAR_CMDQ_NUM_ENGINES,
                             1, vmstate_cmdq_engine, SStarCmdqEngine),
        VMSTATE_UINT16_ARRAY(latched, SStarCmdqState, SSTAR_CMDQ_NUM_GROUPS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property cmdq_props[] = {
    DEFINE_PROP_LINK("miu", SStarCmdqState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("bus", SStarCmdqState, bus, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("riu-base", SStarCmdqState, riu_base, 0x1f000000),
    /* CLK_mcu, the vendor driver's default; not confirmed on silicon */
    DEFINE_PROP_UINT32("clk-mhz", SStarCmdqState, clk_mhz, 432),
};

static void cmdq_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = cmdq_realize;
    dc->vmsd = &vmstate_sstar_cmdq;
    device_class_set_props(dc, cmdq_props);
    rc->phases.hold = cmdq_reset_hold;
    rc->phases.exit = cmdq_reset_exit;
}

static const TypeInfo cmdq_type_info = {
    .name = TYPE_SSTAR_CMDQ,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarCmdqState),
    .instance_init = cmdq_init,
    .class_init = cmdq_class_init,
};

static void cmdq_register_types(void)
{
    type_register_static(&cmdq_type_info);
}

type_init(cmdq_register_types)

/* Each engine's RIU bank, for the machine's map */
uint16_t sstar_cmdq_bank(int engine)
{
    return cmdq_banks[engine];
}
