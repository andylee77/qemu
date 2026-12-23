/*
 * SigmaStar Infinity6C video input front end (VIF)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The VIF takes a sensor pad's stream, crops it and hands it to the ISP.
 * Its banks 0x1308 to 0x130A hold four channels each; channel c's own
 * registers are in bank 0x1308 + c / 4. Everything is storage except the
 * interrupt the streaming path uses, a nibble per channel (c & 3) in each
 * bank:
 *
 *   0x00  bit 15 the channel's enable
 *   0x08  bit 0 a sensor mask, bit 15 reads it back as in force; 0x09 the
 *         same. The driver asks 0x0A and 0x0B for theirs at bit 0 itself
 *   0x60  mask, 1 masking a source
 *   0x6A  clear: a 1 clears that source (W1C, reads 0)
 *   0x70  final status: raw and not masked
 *   0x75  raw status
 *
 * The four sources of a nibble are 0 the frame's start, 1 a later point
 * of the frame (the end here), 2 and 3 line counts (never raised). Line 57
 * is raised while any bank has an unmasked source pending.
 *
 * The frame clock is here: video input 0's image sensor (this tree's
 * image-sensor model, on the board's I2C) sets the period, its frame rate
 * from the frame length the guest wrote, at the line rate its mode has
 * under the SigmaStar driver (IMAGE_SENSOR_PART_I6C). Each frame starts
 * with a frame boundary at the sensor, and, while channel 0 is enabled,
 * raises source 0 of channel 0 and pulses the "frame" output 0; four fifths
 * of a period later, source 1 and output 1 mark its end. The ISP takes the
 * frame from those outputs. No pixel reaches memory: the VIF feeds the ISP
 * in real time.
 *
 * Each frame is due a period after the one before was due, not after it was
 * seen to: a host that is late moves one frame and no later one. Where it
 * is a period late or more, the frames missed are left out.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-vif.h"
#include "hw/sensor/image-sensor.h"
#include "migration/vmstate.h"
#include "trace.h"

#define R_CTRL          0x00
#define R_SENSOR_MASK   0x08        /* and 0x09 */
#define R_IRQ_MASK      0x60
#define R_IRQ_CLR       0x6a
#define R_IRQ_FINAL     0x70
#define R_IRQ_RAW       0x75

#define CTRL_CH_EN      BIT(15)
#define MASK_SET        BIT(0)
#define MASK_STATUS     BIT(15)
#define SRC_FRAME_START BIT(0)
#define SRC_FRAME_LATE  BIT(1)

/* When no sensor answers, look again this much later */
#define NO_SENSOR_NS    (100 * SCALE_MS)

static void vif_update(SStarVifState *s)
{
    bool level = false;

    for (int b = 0; b < SSTAR_VIF_NUM_BANKS; b++) {
        level |= (s->pending[b] & ~s->regs[b][R_IRQ_MASK]) != 0;
    }
    qemu_set_irq(s->irq, level);
}

static bool vif_ch0_enabled(SStarVifState *s)
{
    return s->regs[0][R_CTRL] & CTRL_CH_EN;
}

static void vif_raise(SStarVifState *s, uint16_t src, int out)
{
    s->pending[0] |= src;
    vif_update(s);
    qemu_irq_pulse(s->frame[out]);
}

/* No frame to come now: look for a sensor, and begin with one found */
static void vif_look_again(SStarVifState *s, int64_t now)
{
    s->frame_due = now + NO_SENSOR_NS;
    timer_mod(s->timer, s->frame_due);
}

static void vif_frame(void *opaque)
{
    SStarVifState *s = opaque;
    ImageSensorState *sensor = image_sensor_find(0);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period, late;

    if (s->mid_frame) {
        s->mid_frame = false;
        if (vif_ch0_enabled(s)) {
            trace_sstar_vif_frame(s->frame_no, "end");
            vif_raise(s, SRC_FRAME_LATE, SSTAR_VIF_FRAME_END);
        }
        period = sensor ? image_sensor_frame_ns(sensor, IMAGE_SENSOR_PART_I6C)
                        : NO_SENSOR_NS;
        s->frame_due += period;
        timer_mod(s->timer, MAX(now, s->frame_due));
        return;
    }
    if (!sensor || !image_sensor_streaming(sensor)) {
        vif_look_again(s, now);
        return;
    }
    period = image_sensor_frame_ns(sensor, IMAGE_SENSOR_PART_I6C);
    late = MAX(now - s->frame_due, 0);
    s->frame_due = now - late % period;
    if (!image_sensor_frame_start(sensor, s->frame_no + 1)) {
        s->frame_no++;
        trace_sstar_vif_frame(s->frame_no, "skipped");
        s->frame_due += period;
        timer_mod(s->timer, s->frame_due);
        return;
    }
    s->frame_no++;
    s->mid_frame = true;
    if (vif_ch0_enabled(s)) {
        trace_sstar_vif_frame(s->frame_no, "start");
        vif_raise(s, SRC_FRAME_START, SSTAR_VIF_FRAME_START);
    }
    /*
     * not confirmed on silicon: where in the frame source 1 comes. After a
     * late start the guest still gets some time for the start alone
     */
    timer_mod(s->timer, MAX(s->frame_due + period * 4 / 5, now + period / 5));
}

static uint16_t vif_reg_read(SStarVifState *s, int b, unsigned reg)
{
    uint16_t v = s->regs[b][reg];

    switch (reg) {
    case R_SENSOR_MASK:
    case R_SENSOR_MASK + 1:
        return (v & ~MASK_STATUS) | (v & MASK_SET ? MASK_STATUS : 0);
    case R_IRQ_CLR:
        return 0;
    case R_IRQ_FINAL:
        return s->pending[b] & ~s->regs[b][R_IRQ_MASK];
    case R_IRQ_RAW:
        return s->pending[b];
    default:
        return v;
    }
}

static uint64_t vif_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarVifState *s = SSTAR_VIF(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);

    return sstar_riu_slot_read(vif_reg_read(s, idx / SSTAR_VIF_NUM_REGS,
                                            idx % SSTAR_VIF_NUM_REGS),
                               addr, size);
}

static void vif_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarVifState *s = SSTAR_VIF(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);
    int b = idx / SSTAR_VIF_NUM_REGS;
    unsigned reg = idx % SSTAR_VIF_NUM_REGS;

    switch (reg) {
    case R_IRQ_CLR:
        s->pending[b] &= ~sstar_riu_slot_write(0, addr, size, value);
        break;
    case R_IRQ_FINAL:
    case R_IRQ_RAW:
        break;
    default:
        s->regs[b][reg] = sstar_riu_slot_write(s->regs[b][reg], addr, size,
                                               value);
        break;
    }
    vif_update(s);
}

static const MemoryRegionOps vif_ops = {
    .read = vif_read,
    .write = vif_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void vif_reset_hold(Object *obj, ResetType type)
{
    SStarVifState *s = SSTAR_VIF(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->pending, 0, sizeof(s->pending));
    /* not confirmed on silicon: every source masked */
    for (int b = 0; b < SSTAR_VIF_NUM_BANKS; b++) {
        s->regs[b][R_IRQ_MASK] = 0xffff;
    }
    s->mid_frame = false;
}

static void vif_reset_exit(Object *obj, ResetType type)
{
    SStarVifState *s = SSTAR_VIF(obj);

    vif_update(s);
    vif_look_again(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void vif_init(Object *obj)
{
    SStarVifState *s = SSTAR_VIF(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &vif_ops, s, TYPE_SSTAR_VIF,
                          SSTAR_VIF_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->frame, "frame", 2);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vif_frame, s);
}

static void vif_finalize(Object *obj)
{
    timer_free(SSTAR_VIF(obj)->timer);
}

static int vif_post_load(void *opaque, int version_id)
{
    SStarVifState *s = opaque;

    /* a frame's period is added to it */
    if (s->frame_due < 0 || s->frame_due > INT64_MAX / 2) {
        return -EINVAL;
    }
    /* the frame clock never stops */
    if (!timer_pending(s->timer)) {
        vif_look_again(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    return 0;
}

static const VMStateDescription vmstate_sstar_vif = {
    .name = TYPE_SSTAR_VIF,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = vif_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarVifState, SSTAR_VIF_NUM_BANKS,
                               SSTAR_VIF_NUM_REGS),
        VMSTATE_UINT16_ARRAY(pending, SStarVifState, SSTAR_VIF_NUM_BANKS),
        VMSTATE_UINT64(frame_no, SStarVifState),
        VMSTATE_BOOL(mid_frame, SStarVifState),
        VMSTATE_INT64(frame_due, SStarVifState),
        VMSTATE_TIMER_PTR(timer, SStarVifState),
        VMSTATE_END_OF_LIST()
    }
};

static void vif_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_vif;
    rc->phases.hold = vif_reset_hold;
    rc->phases.exit = vif_reset_exit;
}

static const TypeInfo vif_type_info = {
    .name = TYPE_SSTAR_VIF,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarVifState),
    .instance_init = vif_init,
    .instance_finalize = vif_finalize,
    .class_init = vif_class_init,
};

static void vif_register_types(void)
{
    type_register_static(&vif_type_info);
}

type_init(vif_register_types)
