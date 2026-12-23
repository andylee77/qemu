/*
 * SigmaStar Infinity6C IPU (DLA) engine: the registers and the job
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The engine aperture at 0x19000000. Core 0's job registers and done
 * status are in its first 4 KiB, the base registers at +0x10600, the page
 * table's at +0x340000; CoreCtrl (power, profiling timer, SR-write enable)
 * is at +0x360000. The registers here:
 *
 *   +0x00     a write with bit 0 set drops the job in progress
 *   +0x0C     the command stream's address, +0x10 its size
 *   +0x24     a write with bit 0 set starts a job
 *   +0x6C     bit 0: a job is done
 *   +0x70     bit 0: masks the done interrupt; reads back
 *   +0x74     a write with bit 0 set clears +0x6C bit 0; reads 0
 *   +0x308    the last job's cycles, +0x30C their high half
 *   +0x10600  base registers 0 to 7: section 0 of the model (weights and
 *             tables), the variable buffer twice, one not used, the input,
 *             the outputs
 *   +0x340004 the page table's address, +0x340008 its size, +0x340010
 *             bit 0 its enable
 *
 * Addresses and sizes are in units of 16 bytes, and the addresses are MIU
 * addresses through the MIU MMU. Every other word reads 0 and drops
 * writes, the swdisp status at +0x4078 among them.
 *
 * The done interrupt (SPI 85, level) is high while +0x6C bit 0 is set and
 * +0x70 bit 0 is clear.
 *
 * A start takes the registers and copies the command stream, the page
 * table, the weights and the picture; for a network not seen before, the
 * last two as soon as the stream has been read, which tells how large they
 * are. sstar-ipu-net.c reads the network out of the copies and computes
 * it, on a worker thread; the main loop never waits for that. The job is
 * done once the network is computed and the delay-us property's time has
 * passed: then its outputs are written, and the done status set. The
 * variable buffer in DRAM is neither read nor written. The network read
 * last is kept, and compared with the bytes the next job names.
 *
 * A job that can not be run (a stream of another compiler, a broken one,
 * the page table off, a buffer outside the DRAM) ends as any other, its
 * outputs as the software left them, and is logged as unimplemented: one
 * line for the network read last, whatever stands against it.
 *
 * A start, a 1 to +0x00 or a reset while a job runs drops that job: no
 * output of it is written and no done comes for it, and its worker stops
 * soon, at the next row or the next step of the reading. A start clears a
 * done that is still set, which would else be taken for its own. A stopped
 * machine's job goes on on its worker, but its outputs and its done wait
 * for the machine to run again. A saved machine has the registers its job
 * took and starts it over from them after the load.
 *
 * How long the worker takes is the host's time, so when the guest sees the
 * done, from delay-us on, varies with the host's load. So with -icount two
 * runs may differ here, and record/replay, which does not log the worker's
 * end, may not follow a guest that uses the IPU.
 */

/*
 * The bit positions are the driver's. Not known: whether the hardware
 * clears +0x6C itself at the next start, reads +0x70 back, or drops the
 * job for a write to +0x00 and for a second start
 */
/* not confirmed on silicon */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "block/thread-pool.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-ipu.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "trace.h"

#define IPU_DROP            0x00
#define IPU_START           0x24
#define IPU_DONE_STAT       0x6c
#define IPU_DONE_MASK       0x70
#define IPU_DONE_CLR        0x74
#define IPU_CYCLES          0x308
#define IPU_CYCLES_HI       0x30c

/* The registers a start takes, in regs[] and job_regs[] */
enum {
    R_STREAM, R_STREAM_SIZE, R_TABLE, R_TABLE_SIZE, R_TABLE_CTRL, R_BASE,
};

#define BASE_SECTION0       0
#define BASE_PICTURE        4
#define BASE_OUTPUT         5

/*
 * The driver divides the cycles by the clock it set to give the time of a
 * job. 400 MHz is a camera's; not confirmed on silicon
 */
#define IPU_CLOCK_MHZ       400

/* A network to read or to run, from the main loop to a worker and back */
typedef struct SStarIpuJob {
    SStarIpuState *s;
    bool drop;                  /* nobody waits for it now (atomic) */
    bool read;                  /* to read a network, else to run it */
    bool ok;                    /* run to the end */
    SStarIpuNet *net;           /* the device's, or the one read */
    uint8_t *stream, *table;    /* to read it from */
    uint32_t stream_len, table_len;
    uint8_t *section0, *picture;
    int64_t us;                 /* the worker's time */
} SStarIpuJob;

static void ipu_kick(SStarIpuState *s);

static void ipu_update(SStarIpuState *s)
{
    qemu_set_irq(s->irq, s->done && !s->mask);
}

static uint64_t ipu_addr(const SStarIpuState *s, unsigned reg)
{
    return (uint64_t)s->job_regs[reg] << 4;
}

/* @why a job that names no network can not be run; the same is said once */
static void ipu_refuse(SStarIpuState *s, const char *why)
{
    if (s->refused != why) {
        qemu_log_mask(LOG_UNIMP, "sstar-ipu: %s: the job ends with its "
                      "outputs not computed\n", why);
        s->refused = why;
    }
}

/* @why a job of the device's network can not be run: one line a network */
static void ipu_net_refuse(SStarIpuState *s, const char *why)
{
    if (!s->net_logged) {
        qemu_log_mask(LOG_UNIMP, "sstar-ipu: %s: the network is not "
                      "computed\n", why);
        s->net_logged = true;
    }
}

/* The outputs, all of them or none */
static void ipu_outputs(SStarIpuState *s)
{
    const SStarIpuRange *r;
    unsigned n;

    for (int o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        sstar_ipu_net_output(s->net, o, &r, &n);
        for (unsigned i = 0; i < n; i++) {
            if (!sstar_miu_backed(&s->miu_as, ipu_addr(s, R_BASE +
                                                       BASE_OUTPUT + o) +
                                  r[i].off, r[i].len, true)) {
                ipu_net_refuse(s, "an output that is not in the DRAM");
                return;
            }
        }
    }
    for (int o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        const uint8_t *p = sstar_ipu_net_output(s->net, o, &r, &n);

        for (unsigned i = 0; i < n; i++) {
            sstar_miu_write(&s->miu_as, ipu_addr(s, R_BASE + BASE_OUTPUT +
                                                 o) + r[i].off,
                            p + r[i].off, r[i].len);
        }
    }
}

/* The job ends when its result is there and its time has passed */
static void ipu_try_end(SStarIpuState *s)
{
    if (!s->running || !s->ready || timer_pending(s->timer) ||
        !runstate_is_running()) {
        return;
    }
    if (s->computed) {
        ipu_outputs(s);
    }
    s->running = s->ready = false;
    s->cycles = (uint64_t)s->delay_us * IPU_CLOCK_MHZ;
    s->done = true;
    trace_sstar_ipu_done(s->computed);
    ipu_update(s);
}

static void ipu_timer(void *opaque)
{
    ipu_try_end(opaque);
}

static int ipu_work(void *opaque)
{
    SStarIpuJob *j = opaque;
    int64_t t = g_get_monotonic_time();

    if (j->read) {
        j->net = sstar_ipu_net_new(g_steal_pointer(&j->stream),
                                   j->stream_len,
                                   g_steal_pointer(&j->table), j->table_len,
                                   &j->drop);
    } else {
        j->ok = sstar_ipu_net_run(j->net, g_steal_pointer(&j->section0),
                                  j->picture, &j->drop);
    }
    j->us = g_get_monotonic_time() - t;
    return 0;
}

static void ipu_worked(void *opaque, int ret);

static void ipu_submit(SStarIpuState *s, SStarIpuJob *j)
{
    j->s = s;
    s->job = j;
    thread_pool_submit_aio(ipu_work, j, ipu_worked, j);
}

/* A copy of @len bytes at MIU @addr, or NULL if the DRAM has not all */
static uint8_t *ipu_fetch(SStarIpuState *s, uint64_t addr, uint32_t len)
{
    uint8_t *p;

    if (!sstar_miu_backed(&s->miu_as, addr, len, false)) {
        return NULL;
    }
    p = g_malloc(len);
    sstar_miu_read(&s->miu_as, addr, p, len);
    return p;
}

/* The network says it can not be run: log it, once a network */
static bool ipu_net_refused(SStarIpuState *s)
{
    unsigned layer;
    const char *err = sstar_ipu_net_error(s->net, &layer);

    if (err) {
        g_autofree char *why = g_strdup_printf("layer %u: %s", layer, err);

        ipu_net_refuse(s, why);
    }
    return err != NULL;
}

/* Run the device's network. False if there is nothing to wait for */
static bool ipu_run(SStarIpuState *s)
{
    const SStarIpuRange *r;
    uint64_t base = ipu_addr(s, R_BASE + BASE_SECTION0);
    g_autofree uint8_t *section0 = NULL;
    uint8_t *picture;
    SStarIpuJob *j;
    uint32_t size;
    unsigned n;

    r = sstar_ipu_net_section0(s->net, &n, &size);
    section0 = g_malloc0(size);
    for (unsigned i = 0; i < n; i++) {
        if (!sstar_miu_backed(&s->miu_as, base + r[i].off, r[i].len, false)) {
            ipu_net_refuse(s, "weights that are not in the DRAM");
            return false;
        }
        sstar_miu_read(&s->miu_as, base + r[i].off, section0 + r[i].off,
                       r[i].len);
    }
    size = sstar_ipu_net_picture(s->net);
    picture = ipu_fetch(s, ipu_addr(s, R_BASE + BASE_PICTURE), size);
    if (!picture) {
        ipu_net_refuse(s, "a picture that is not in the DRAM");
        return false;
    }
    j = g_new0(SStarIpuJob, 1);
    j->net = s->net;
    j->section0 = g_steal_pointer(&section0);
    j->picture = picture;
    ipu_submit(s, j);
    return true;
}

/* Read the job's network, if it is another than the last, and run it */
static bool ipu_take(SStarIpuState *s)
{
    uint64_t stream_len = ipu_addr(s, R_STREAM_SIZE);
    uint64_t table_len = ipu_addr(s, R_TABLE_SIZE);
    g_autofree uint8_t *stream = NULL, *table = NULL;
    SStarIpuJob *j;

    if (!(s->job_regs[R_TABLE_CTRL] & 1)) {
        ipu_refuse(s, "the page table is off");
        return false;
    }
    if (!stream_len || stream_len > SSTAR_IPU_STREAM_MAX) {
        ipu_refuse(s, "the command stream's size");
        return false;
    }
    if (table_len < SSTAR_IPU_TABLE_MIN || table_len > SSTAR_IPU_TABLE_MAX) {
        ipu_refuse(s, "the page table's size");
        return false;
    }
    stream = ipu_fetch(s, ipu_addr(s, R_STREAM), stream_len);
    table = stream ? ipu_fetch(s, ipu_addr(s, R_TABLE), table_len) : NULL;
    if (!table) {
        ipu_refuse(s, "a command stream or page table not in the DRAM");
        return false;
    }
    if (s->net && sstar_ipu_net_matches(s->net, stream, stream_len, table,
                                        table_len)) {
        /*
         * weights that were wrong may be others now: only a run tells. A
         * broken network can be new to the log, if it was read for a job
         * that was dropped
         */
        return !(sstar_ipu_net_broken(s->net) && ipu_net_refused(s)) &&
               ipu_run(s);
    }
    /* one network at a time: they can take a few hundred MiB */
    g_clear_pointer(&s->net, sstar_ipu_net_free);
    j = g_new0(SStarIpuJob, 1);
    j->read = true;
    j->stream = g_steal_pointer(&stream);
    j->stream_len = stream_len;
    j->table = g_steal_pointer(&table);
    j->table_len = table_len;
    ipu_submit(s, j);
    return true;
}

/* The job's result: computed, or that there is none to come */
static void ipu_ready(SStarIpuState *s, bool computed)
{
    s->ready = true;
    s->computed = computed;
    ipu_try_end(s);
}

/*
 * Put the job on a worker, if none has one still: a network that was
 * dropped stops soon, and the job waits for that
 */
static void ipu_kick(SStarIpuState *s)
{
    if (s->running && !s->ready && !s->job && runstate_is_running() &&
        !ipu_take(s)) {
        ipu_ready(s, false);
    }
}

static void ipu_worked(void *opaque, int ret)
{
    SStarIpuJob *j = opaque;
    SStarIpuState *s = j->s;
    bool drop = j->drop;

    s->job = NULL;
    if (j->read && !j->net) {
        trace_sstar_ipu_net(false, 0, 0, j->us);
    } else if (j->read) {
        unsigned layers;
        uint64_t mults;

        s->net = j->net;
        s->net_logged = false;
        sstar_ipu_net_size(s->net, &layers, &mults);
        trace_sstar_ipu_net(true, layers, mults, j->us);
    } else {
        trace_sstar_ipu_run(j->ok, j->us);
    }
    if (drop) {
        /* the job after it, if there is one */
        ipu_kick(s);
    } else if (!j->read) {
        ipu_net_refused(s);
        ipu_ready(s, j->ok);
    } else if (runstate_is_running() && (ipu_net_refused(s) || !ipu_run(s))) {
        /* with the machine stopped, ipu_vm_change() goes on from here */
        ipu_ready(s, false);
    }
    g_free(j->stream);
    g_free(j->table);
    g_free(j->section0);
    g_free(j->picture);
    g_free(j);
}

static void ipu_drop(SStarIpuState *s)
{
    if (s->job) {
        qatomic_set(&s->job->drop, true);
    }
    timer_del(s->timer);
    s->running = s->ready = false;
}

static void ipu_start(SStarIpuState *s)
{
    trace_sstar_ipu_start(s->running);
    ipu_drop(s);
    s->done = false;
    ipu_update(s);
    memcpy(s->job_regs, s->regs, sizeof(s->job_regs));
    s->running = true;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)s->delay_us * SCALE_US);
    ipu_kick(s);
}

static void ipu_vm_change(void *opaque, bool running, RunState state)
{
    SStarIpuState *s = opaque;

    if (running) {
        ipu_kick(s);
        ipu_try_end(s);
    }
}

/* The word at @addr that a start takes, or NULL */
static uint32_t *ipu_reg(SStarIpuState *s, hwaddr addr)
{
    switch (addr & ~3) {
    case 0x0c:
        return &s->regs[R_STREAM];
    case 0x10:
        return &s->regs[R_STREAM_SIZE];
    case 0x10600 ... 0x1061c:
        return &s->regs[R_BASE + (addr - 0x10600) / 4];
    case 0x340004:
        return &s->regs[R_TABLE];
    case 0x340008:
        return &s->regs[R_TABLE_SIZE];
    case 0x340010:
        return &s->regs[R_TABLE_CTRL];
    }
    return NULL;
}

static uint64_t ipu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarIpuState *s = opaque;
    const uint32_t *r = ipu_reg(s, addr);
    uint32_t word = r ? *r : 0;

    switch (addr & ~3) {
    case IPU_DONE_STAT:
        word = s->done;
        break;
    case IPU_DONE_MASK:
        word = s->mask;
        break;
    case IPU_CYCLES:
        word = s->cycles;
        break;
    case IPU_CYCLES_HI:
        word = s->cycles >> 32;
        break;
    }
    return extract32(word, (addr & 3) * 8, size * 8);
}

static void ipu_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarIpuState *s = opaque;
    uint32_t *r = ipu_reg(s, addr);

    if (r) {
        *r = deposit32(*r, (addr & 3) * 8, size * 8, value);
        return;
    }
    /* bit 0 of each other register is in its word's first byte */
    if (addr & 3) {
        return;
    }
    switch (addr) {
    case IPU_DROP:
        if (value & 1) {
            ipu_drop(s);
        }
        break;
    case IPU_START:
        if (value & 1) {
            ipu_start(s);
        }
        break;
    case IPU_DONE_MASK:
        s->mask = value & 1;
        ipu_update(s);
        break;
    case IPU_DONE_CLR:
        if (value & 1) {
            trace_sstar_ipu_ack(s->done);
            s->done = false;
            ipu_update(s);
        }
        break;
    }
}

static const MemoryRegionOps ipu_ops = {
    .read = ipu_read,
    .write = ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void ipu_reset_hold(Object *obj, ResetType type)
{
    SStarIpuState *s = SSTAR_IPU(obj);

    ipu_drop(s);
    s->done = false;
    s->mask = false;
    s->cycles = 0;
    s->refused = NULL;
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->job_regs, 0, sizeof(s->job_regs));
}

static void ipu_reset_exit(Object *obj, ResetType type)
{
    ipu_update(SSTAR_IPU(obj));
}

static void ipu_init(Object *obj)
{
    SStarIpuState *s = SSTAR_IPU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ipu_ops, s, TYPE_SSTAR_IPU,
                          SSTAR_IPU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ipu_timer, s);
}

static void ipu_realize(DeviceState *dev, Error **errp)
{
    SStarIpuState *s = SSTAR_IPU(dev);

    if (!s->miu) {
        error_setg(errp, "the 'miu' link must be set");
        return;
    }
    address_space_init(&s->miu_as, s->miu, "sstar-ipu-miu");
    qdev_add_vm_change_state_handler(dev, ipu_vm_change, NULL, s);
}

static void ipu_finalize(Object *obj)
{
    SStarIpuState *s = SSTAR_IPU(obj);

    timer_free(s->timer);
    sstar_ipu_net_free(s->net);
}

/* A job in progress starts over: ipu_vm_change() puts it on a worker */
static int ipu_post_load(void *opaque, int version_id)
{
    SStarIpuState *s = opaque;

    if (s->job) {
        qatomic_set(&s->job->drop, true);
    }
    s->ready = false;
    return 0;
}

/* With a job but no timer its time has passed, and its result is awaited */
static const VMStateDescription vmstate_sstar_ipu = {
    .name = TYPE_SSTAR_IPU,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = ipu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, SStarIpuState),
        VMSTATE_BOOL(running, SStarIpuState),
        VMSTATE_BOOL(done, SStarIpuState),
        VMSTATE_BOOL(mask, SStarIpuState),
        VMSTATE_UINT32_ARRAY(regs, SStarIpuState, SSTAR_IPU_NUM_REGS),
        VMSTATE_UINT32_ARRAY(job_regs, SStarIpuState, SSTAR_IPU_NUM_REGS),
        VMSTATE_UINT64(cycles, SStarIpuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ipu_props[] = {
    /*
     * The time from start to done at the least. Cameras took 23 to 44 ms for
     * a picture, by model and unit
     */
    DEFINE_PROP_UINT32("delay-us", SStarIpuState, delay_us, 43000),
    DEFINE_PROP_LINK("miu", SStarIpuState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = ipu_realize;
    dc->vmsd = &vmstate_sstar_ipu;
    device_class_set_props(dc, ipu_props);
    rc->phases.hold = ipu_reset_hold;
    rc->phases.exit = ipu_reset_exit;
}

static const TypeInfo ipu_type_info = {
    .name = TYPE_SSTAR_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarIpuState),
    .instance_init = ipu_init,
    .instance_finalize = ipu_finalize,
    .class_init = ipu_class_init,
};

static void ipu_register_types(void)
{
    type_register_static(&ipu_type_info);
}

type_init(ipu_register_types)
