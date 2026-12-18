/*
 * SigmaStar Infinity6C scaler (SCL): its top and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The scaler takes the ISP's output in real time. The HAL runs four
 * instances (0 for MI device 0, which takes the ISP; 1, 2 and 3 for
 * devices 2 and 1) and programs them through CMDQ jobs that wait for an
 * instance's frame done on the CMDQ trigger bus (SC_LV_TRIG0 to 3). Its
 * other banks (the DMA, size and output address banks, the job banks
 * with the fence and done flags the jobs write) are RIU storage. This
 * device is the top bank 0x1210 and the interrupt bank 0x1211, storage
 * except:
 *
 *   0x1210 0x20, 0x22, 0x28, 0x2A   instance 0-3's CMDQ trigger mask: bit 2
 *                                   clear lets its frame done reach CMDQ
 *   0x1210 0x21, 0x23, 0x29, 0x2B   instance 0-3's status in bits 7:0 (bit
 *                                   0 frame start, bit 2 frame done); a
 *                                   write clears the bits its bits 15:8 name
 *   0x1211 0x40-0x42                clear: 48 bits, W1C, read 0
 *   0x1211 0x43-0x45, 0x4C-0x4E,    instance 0-3's masks of the 48 sources
 *          0x57-0x59, 0x60-0x62     (1 masks)
 *   0x1211 0x49-0x4B, 0x52-0x54,    the sources pending, as instance 0-3
 *          0x5D-0x5F, 0x66-0x68     read them: every instance sees all 48
 *   0x1211 0x10                     the VENC and JPE ring locks
 *
 * Each instance has a line (instance 0 on main intc IRQ 20), raised while
 * a source is pending that its mask leaves open. The sources of a frame
 * are type 0 (start) and type 1 (done): bits 0 and 2 for instance 0, 1
 * and 3 for instance 1, 24 and 4 for instance 2, 25 and 5 for instance 3.
 *
 * Only instance 0 is fed: its frames are the ISP's, from the "frame"
 * inputs. At a frame's end it sets source 2 and status bit 2 and pulses
 * SC_LV_TRIG0, which completes the waiting job. No pixel is written yet.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-scl.h"
#include "migration/vmstate.h"
#include "trace.h"

#define BANK_TOP        0
#define BANK_IRQ        1

#define TOP_STS_START   BIT(0)
#define TOP_STS_DONE    BIT(2)
#define TOP_TRIG_MASK   BIT(2)

#define R_LOCK          0x10
#define R_CLEAR         0x40

static const uint8_t top_mask_reg[SSTAR_SCL_INSTANCES] = {
    0x20, 0x22, 0x28, 0x2a,
};
static const uint8_t irq_mask_reg[SSTAR_SCL_INSTANCES] = {
    0x43, 0x4c, 0x57, 0x60,
};
static const uint8_t irq_status_reg[SSTAR_SCL_INSTANCES] = {
    0x49, 0x52, 0x5d, 0x66,
};
static const uint8_t src_start[SSTAR_SCL_INSTANCES] = { 0, 1, 24, 25 };
static const uint8_t src_done[SSTAR_SCL_INSTANCES] = { 2, 3, 4, 5 };

static uint64_t scl_get48(SStarSclState *s, uint8_t reg)
{
    uint16_t *r = &s->regs[BANK_IRQ][reg];

    return r[0] | (uint64_t)r[1] << 16 | (uint64_t)r[2] << 32;
}

static void scl_update(SStarSclState *s)
{
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        qemu_set_irq(s->irq[i],
                     (s->pending & ~scl_get48(s, irq_mask_reg[i])) != 0);
    }
}

static void scl_frame(void *opaque, int n, int level)
{
    SStarSclState *s = opaque;
    const int inst = 0;
    uint16_t *top = &s->regs[BANK_TOP][top_mask_reg[inst] + 1];

    if (!level) {
        return;
    }
    if (n == 0) {
        trace_sstar_scl_frame(inst, s->frames + 1, "start");
        s->pending |= BIT_ULL(src_start[inst]);
        *top |= TOP_STS_START;
        scl_update(s);
        return;
    }
    s->frames++;
    trace_sstar_scl_frame(inst, s->frames, "done");
    s->pending |= BIT_ULL(src_done[inst]);
    *top |= TOP_STS_DONE;
    scl_update(s);
    if (!(s->regs[BANK_TOP][top_mask_reg[inst]] & TOP_TRIG_MASK)) {
        qemu_irq_pulse(s->trig[inst]);
    }
}

/* Register @reg's place in the 48-bit sets: the set's first register */
static int scl_set_of(unsigned reg, const uint8_t *first, int n)
{
    for (int i = 0; i < n; i++) {
        if (reg >= first[i] && reg < first[i] + 3) {
            return i;
        }
    }
    return -1;
}

static bool scl_is_top_status(unsigned reg)
{
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        if (reg == top_mask_reg[i] + 1u) {
            return true;
        }
    }
    return false;
}

static uint16_t scl_reg_read(SStarSclState *s, int b, unsigned reg)
{
    if (b == BANK_TOP) {
        return s->regs[b][reg];
    }
    if (reg >= R_CLEAR && reg < R_CLEAR + 3) {
        return 0;
    }
    if (scl_set_of(reg, irq_status_reg, SSTAR_SCL_INSTANCES) >= 0) {
        int k = (reg - irq_status_reg[scl_set_of(reg, irq_status_reg,
                                                 SSTAR_SCL_INSTANCES)]);

        return s->pending >> (16 * k);
    }
    return s->regs[b][reg];
}

static void scl_reg_write(SStarSclState *s, int b, unsigned reg,
                          hwaddr addr, unsigned size, uint64_t value)
{
    uint16_t v = sstar_riu_slot_write(s->regs[b][reg], addr, size, value);
    uint16_t bits = sstar_riu_slot_write(0, addr, size, value);

    if (b == BANK_TOP) {
        if (scl_is_top_status(reg)) {
            s->regs[b][reg] &= ~(bits >> 8) & 0xff;
        } else {
            s->regs[b][reg] = v;
        }
        return;
    }
    if (reg >= R_CLEAR && reg < R_CLEAR + 3) {
        s->pending &= ~((uint64_t)bits << (16 * (reg - R_CLEAR)));
        return;
    }
    if (scl_set_of(reg, irq_status_reg, SSTAR_SCL_INSTANCES) >= 0) {
        return;
    }
    s->regs[b][reg] = v;
}

static uint64_t scl_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarSclState *s = SSTAR_SCL(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);

    return sstar_riu_slot_read(scl_reg_read(s, idx / SSTAR_SCL_NUM_REGS,
                                            idx % SSTAR_SCL_NUM_REGS),
                               addr, size);
}

static void scl_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarSclState *s = SSTAR_SCL(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    scl_reg_write(s, idx / SSTAR_SCL_NUM_REGS, idx % SSTAR_SCL_NUM_REGS,
                  addr, size, value);
    scl_update(s);
}

static const MemoryRegionOps scl_ops = {
    .read = scl_read,
    .write = scl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void scl_reset_hold(Object *obj, ResetType type)
{
    SStarSclState *s = SSTAR_SCL(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->pending = 0;
    s->frames = 0;
    /* not confirmed on silicon: everything masked, the locks all ones */
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        s->regs[BANK_TOP][top_mask_reg[i]] = 0x00ff;
        for (int k = 0; k < 3; k++) {
            s->regs[BANK_IRQ][irq_mask_reg[i] + k] = 0xffff;
        }
    }
    s->regs[BANK_IRQ][R_LOCK] = 0xffff;
}

static void scl_reset_exit(Object *obj, ResetType type)
{
    scl_update(SSTAR_SCL(obj));
}

static void scl_init(Object *obj)
{
    SStarSclState *s = SSTAR_SCL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &scl_ops, s, TYPE_SSTAR_SCL,
                          SSTAR_SCL_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    qdev_init_gpio_in_named(DEVICE(obj), scl_frame, "frame", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->trig, "trig",
                             SSTAR_SCL_INSTANCES);
}

static const VMStateDescription vmstate_sstar_scl = {
    .name = TYPE_SSTAR_SCL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarSclState, SSTAR_SCL_NUM_BANKS,
                               SSTAR_SCL_NUM_REGS),
        VMSTATE_UINT64(pending, SStarSclState),
        VMSTATE_UINT64(frames, SStarSclState),
        VMSTATE_END_OF_LIST()
    }
};

static void scl_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_scl;
    rc->phases.hold = scl_reset_hold;
    rc->phases.exit = scl_reset_exit;
}

static const TypeInfo scl_type_info = {
    .name = TYPE_SSTAR_SCL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarSclState),
    .instance_init = scl_init,
    .class_init = scl_class_init,
};

static void scl_register_types(void)
{
    type_register_static(&scl_type_info);
}

type_init(scl_register_types)
