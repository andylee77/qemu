/*
 * SigmaStar Infinity6C IPU (DLA) engine: the job handshake
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The engine aperture at 0x19000000. Core 0's job registers and done
 * status are in its first 4 KiB; CoreCtrl (power, profiling timer,
 * SR-write enable) is at +0x360000. The network is not computed: a job
 * that is started ends after a fixed delay with its outputs as the
 * software left them. Only the handshake the mi_ipu driver waits on is
 * modelled:
 *
 *   +0x24  a write with bit 0 set starts a job
 *   +0x6C  bit 0: a job is done; reads 0 otherwise
 *   +0x70  bit 0: masks the done interrupt; reads back
 *   +0x74  a write with bit 0 set clears +0x6C bit 0; reads 0
 *
 * The done interrupt (SPI 85, level) is high while +0x6C bit 0 is set
 * and +0x70 bit 0 is clear. One done comes per start: a start while a
 * job runs ends after the one before it. Every other word reads 0 and
 * drops writes, the swdisp status at +0x4078 and the cycle counters at
 * +0x300 to +0x30C among them.
 */

/*
 * The bit positions are the driver's; whether the hardware clears +0x6C
 * itself at the next start, or reads +0x70 back, is not known.
 */
/* not confirmed on silicon */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-ipu.h"
#include "migration/vmstate.h"
#include "trace.h"

#define IPU_START           0x24
#define IPU_DONE_STAT       0x6c
#define IPU_DONE_MASK       0x70
#define IPU_DONE_CLR        0x74

static void ipu_update(SStarIpuState *s)
{
    qemu_set_irq(s->irq, s->done && !s->mask);
}

static void ipu_arm(SStarIpuState *s)
{
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)s->delay_us * SCALE_US);
}

static void ipu_job_end(void *opaque)
{
    SStarIpuState *s = opaque;

    if (!s->pending) {
        return;
    }
    s->pending--;
    s->done = true;
    trace_sstar_ipu_done(s->pending);
    ipu_update(s);
    if (s->pending) {
        ipu_arm(s);
    }
}

static uint64_t ipu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarIpuState *s = opaque;
    uint32_t word = 0;

    switch (addr & ~3) {
    case IPU_DONE_STAT:
        word = s->done;
        break;
    case IPU_DONE_MASK:
        word = s->mask;
        break;
    }
    return extract32(word, (addr & 3) * 8, size * 8);
}

static void ipu_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarIpuState *s = opaque;

    /* bit 0 of each register is in its word's first byte */
    if (addr & 3) {
        return;
    }
    switch (addr) {
    case IPU_START:
        if (value & 1) {
            trace_sstar_ipu_start(s->pending);
            if (s->pending++ == 0) {
                ipu_arm(s);
            }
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

    timer_del(s->timer);
    s->pending = 0;
    s->done = false;
    s->mask = false;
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
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ipu_job_end, s);
}

static void ipu_finalize(Object *obj)
{
    timer_free(SSTAR_IPU(obj)->timer);
}

/* A job in progress has a timer; without one its end would never come */
static int ipu_post_load(void *opaque, int version_id)
{
    SStarIpuState *s = opaque;

    if (s->pending && !timer_pending(s->timer)) {
        ipu_arm(s);
    }
    return 0;
}

static const VMStateDescription vmstate_sstar_ipu = {
    .name = TYPE_SSTAR_IPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ipu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, SStarIpuState),
        VMSTATE_UINT32(pending, SStarIpuState),
        VMSTATE_BOOL(done, SStarIpuState),
        VMSTATE_BOOL(mask, SStarIpuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ipu_props[] = {
    /*
     * The time from start to done. A camera gives about 13.5 jobs a
     * second, so a job takes at most about 74 ms at 400 MHz; the time
     * itself is not known.
     */
    /* not confirmed on silicon */
    DEFINE_PROP_UINT32("delay-us", SStarIpuState, delay_us, 2000),
};

static void ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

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
