/*
 * SigmaStar Infinity6C ISP: its control and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The ISP takes the VIF's frames in real time and passes YUV on to the
 * scaler. Its pipeline banks (0x1305 up) are RIU storage. This device is
 * banks isp0, isp1 and isp2 (0x1302 to 0x1304), storage except in isp0:
 *
 *   0x00     bit 0 en_isp: frames pass only while it is set
 *   0x03     bit 0 isp2sc_en: frames go on to the scaler
 *   0x0E     bit 8 reads bit 0 (the input mask's status); 0x0F the same
 *   0x26     frame counters: bits 6:0 frames begun, 14:8 frames done;
 *            writing bit 15 zeroes them
 *   0x28 + 4 (N - 1), N = 1 to 8: group N's mask (1 masks), force, clear
 *            (W1C, reads 0) and final status
 *   0x48 + N - 1  group N's raw status
 *
 * Final status latches every source, masked or not; the line (main intc
 * IRQ 25) is raised while a group has a source that is latched and not
 * masked, and a clear write drops it. Raw status is final status, with
 * group 1 bits 9 and 10 instead the busy state as a level: bit 9 while a
 * frame passes, bit 10 between frames.
 *
 * A frame, from the VIF's "frame" outputs:
 *
 *   start   group 1 bit 12 (P0_ISPIF_VSYNC, the frame start the driver
 *           acts on) and bit 9 (busy rising); frames begun + 1; then the
 *           scaler's start
 *   end     group 2 bit 14 (P0_SW_INT_OUTPUT_DONE, at the output line of
 *           register 0x1D: the last) and group 1 bit 10 (busy falling);
 *           frames done + 1; each of the ISP's CMDQ trigger-bus sources
 *           (ISP_CMDQ_DONE, ISP0_GP_INT0 to 4, CMDQ_ISP0_INT2) once; then
 *           the scaler's end
 *
 * At a frame's end the ISP also writes its AE statistics, when the sta
 * bank (0x131B, RIU storage) enables them (reg 0x02 bit 0), at the base
 * of regs 0x08 and 0x09 (address bits 19:4, then bits 31:20 in 11:0),
 * through the MIU MMU's view: 0x1000 bytes of a mid-grey scene, every
 * byte 0x80. The model's picture does not follow the exposure, so the
 * vendor AE finds the scene exposed and leaves the frame length be;
 * with the zeros it found otherwise it lengthens the exposure, and the
 * sensor's frame with it, as far as it goes. The AWB and histogram
 * buffers are not written.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-isp.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define R_EN            0x00
#define R_ISP2SC        0x03
#define R_P0_MASK       0x0e
#define R_P1_MASK       0x0f
#define R_FRM_CNT       0x26
#define R_GROUP(n)      (0x28 + 4 * ((n) - 1))
#define R_RAW(n)        (0x48 + (n) - 1)
#define G_MASK          0
#define G_FORCE         1
#define G_CLR           2
#define G_FINAL         3

#define EN_ISP          BIT(0)
#define ISP2SC_EN       BIT(0)
#define MASK_STATUS     BIT(8)
#define MASK_FRAME      BIT(0)
#define FRM_CLR         BIT(15)

/* The statistics bank */
#define STA_BANK        0x131b
#define STA_EN          0x02
#define STA_AE_EN       BIT(0)
#define STA_AE_LO       0x08
#define STA_AE_HI       0x09
#define AE_STATS_SIZE   0x1000
#define AE_STATS_LEVEL  0x80        /* not confirmed on silicon */

#define G1_BUSY_RISE    BIT(9)
#define G1_BUSY_FALL    BIT(10)
#define G1_VSYNC        BIT(12)
#define G2_OUTPUT_DONE  BIT(14)

static void isp_update(SStarIspState *s)
{
    bool level = false;

    for (int n = 1; n <= SSTAR_ISP_NUM_GROUPS; n++) {
        level |= (s->status[n - 1] & ~s->regs[0][R_GROUP(n) + G_MASK]) != 0;
    }
    qemu_set_irq(s->irq, level);
}

static void isp_count(SStarIspState *s, int shift)
{
    uint16_t *r = &s->regs[0][R_FRM_CNT];

    *r = deposit32(*r, shift, 7, extract32(*r, shift, 7) + 1);
}

static uint16_t isp_sta(SStarIspState *s, int reg)
{
    return address_space_lduw_le(&s->bus_as,
                                 s->riu_base + STA_BANK * 0x200 + reg * 4,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
}

static void isp_statistics(SStarIspState *s)
{
    uint8_t ae[AE_STATS_SIZE];
    uint16_t hi;
    uint64_t addr;

    if (!s->miu || !(isp_sta(s, STA_EN) & STA_AE_EN)) {
        return;
    }
    hi = isp_sta(s, STA_AE_HI);
    addr = (uint64_t)isp_sta(s, STA_AE_LO) << 4 | (uint64_t)(hi & 0xfff) << 20;
    if (!addr) {
        return;
    }
    memset(ae, AE_STATS_LEVEL, sizeof(ae));
    address_space_write(&s->miu_as, addr, MEMTXATTRS_UNSPECIFIED, ae,
                        sizeof(ae));
}

static void isp_frame(void *opaque, int n, int level)
{
    SStarIspState *s = opaque;
    bool to_scl;

    if (!level) {
        return;
    }
    if (n == 0) {
        s->in_frame = s->regs[0][R_EN] & EN_ISP;
        if (!s->in_frame) {
            return;
        }
        trace_sstar_isp_frame("start");
        s->busy = true;
        s->status[0] |= G1_VSYNC | G1_BUSY_RISE;
        isp_count(s, 0);
        isp_update(s);
        if (s->regs[0][R_ISP2SC] & ISP2SC_EN) {
            qemu_irq_pulse(s->out[0]);
        }
        return;
    }
    if (!s->in_frame) {
        return;
    }
    s->in_frame = false;
    trace_sstar_isp_frame("end");
    to_scl = s->regs[0][R_ISP2SC] & ISP2SC_EN;
    s->busy = false;
    s->status[0] |= G1_BUSY_FALL;
    s->status[1] |= G2_OUTPUT_DONE;
    isp_count(s, 8);
    isp_statistics(s);
    isp_update(s);
    /* not confirmed on silicon: which of these come at the frame's end */
    for (int i = 0; i < SSTAR_ISP_NUM_CMDQ_EV; i++) {
        qemu_irq_pulse(s->cmdq[i]);
    }
    if (to_scl) {
        qemu_irq_pulse(s->out[1]);
    }
}

static uint16_t isp0_read(SStarIspState *s, unsigned reg)
{
    uint16_t v = s->regs[0][reg];

    switch (reg) {
    case R_P0_MASK:
    case R_P1_MASK:
        return deposit32(v, 8, 1, v & MASK_FRAME);
    }
    if (reg >= R_GROUP(1) && reg < R_GROUP(SSTAR_ISP_NUM_GROUPS + 1)) {
        int g = (reg - R_GROUP(1)) / 4;

        switch ((reg - R_GROUP(1)) % 4) {
        case G_CLR:
            return 0;
        case G_FINAL:
            return s->status[g];
        }
    } else if (reg >= R_RAW(1) && reg <= R_RAW(SSTAR_ISP_NUM_GROUPS)) {
        int g = reg - R_RAW(1);

        v = s->status[g];
        if (g == 0) {
            v &= ~(G1_BUSY_RISE | G1_BUSY_FALL);
            v |= s->busy ? G1_BUSY_RISE : G1_BUSY_FALL;
        }
    }
    return v;
}

static void isp0_write(SStarIspState *s, hwaddr addr, unsigned size,
                       uint64_t value)
{
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[0][reg], addr, size, value);

    if (reg == R_FRM_CNT) {
        s->regs[0][reg] = v & FRM_CLR ? 0 : s->regs[0][reg];
        return;
    }
    if (reg >= R_GROUP(1) && reg < R_GROUP(SSTAR_ISP_NUM_GROUPS + 1)) {
        int g = (reg - R_GROUP(1)) / 4;

        switch ((reg - R_GROUP(1)) % 4) {
        case G_CLR:
            /* Either byte clears the bits it holds */
            s->status[g] &= ~sstar_riu_slot_write(0, addr, size, value);
            return;
        case G_FINAL:
            return;
        }
    } else if (reg >= R_RAW(1) && reg <= R_RAW(SSTAR_ISP_NUM_GROUPS)) {
        return;
    }
    s->regs[0][reg] = v;
}

static uint64_t isp_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarIspState *s = SSTAR_ISP(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);
    int b = idx / SSTAR_ISP_NUM_REGS;
    unsigned reg = idx % SSTAR_ISP_NUM_REGS;
    uint16_t v = b == 0 ? isp0_read(s, reg) : s->regs[b][reg];

    return sstar_riu_slot_read(v, addr, size);
}

static void isp_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarIspState *s = SSTAR_ISP(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);
    int b = idx / SSTAR_ISP_NUM_REGS;
    unsigned reg = idx % SSTAR_ISP_NUM_REGS;

    if (b == 0) {
        isp0_write(s, addr % (SSTAR_ISP_NUM_REGS * 4), size, value);
        isp_update(s);
    } else {
        s->regs[b][reg] = sstar_riu_slot_write(s->regs[b][reg], addr, size,
                                               value);
    }
}

static const MemoryRegionOps isp_ops = {
    .read = isp_read,
    .write = isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void isp_reset_hold(Object *obj, ResetType type)
{
    SStarIspState *s = SSTAR_ISP(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->status, 0, sizeof(s->status));
    /* not confirmed on silicon: every source masked */
    for (int n = 1; n <= SSTAR_ISP_NUM_GROUPS; n++) {
        s->regs[0][R_GROUP(n) + G_MASK] = 0xffff;
    }
    s->busy = false;
    s->in_frame = false;
}

static void isp_reset_exit(Object *obj, ResetType type)
{
    isp_update(SSTAR_ISP(obj));
}

static void isp_realize(DeviceState *dev, Error **errp)
{
    SStarIspState *s = SSTAR_ISP(dev);

    if (!s->miu != !s->bus) {
        error_setg(errp, "the 'miu' and 'bus' links go together");
        return;
    }
    if (s->miu) {
        address_space_init(&s->miu_as, s->miu, "sstar-isp-miu");
        address_space_init(&s->bus_as, s->bus, "sstar-isp-riu");
    }
}

static void isp_init(Object *obj)
{
    SStarIspState *s = SSTAR_ISP(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &isp_ops, s, TYPE_SSTAR_ISP,
                          SSTAR_ISP_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), isp_frame, "frame", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->out, "out", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->cmdq, "cmdq",
                             SSTAR_ISP_NUM_CMDQ_EV);
}

static const VMStateDescription vmstate_sstar_isp = {
    .name = TYPE_SSTAR_ISP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarIspState, SSTAR_ISP_NUM_BANKS,
                               SSTAR_ISP_NUM_REGS),
        VMSTATE_UINT16_ARRAY(status, SStarIspState, SSTAR_ISP_NUM_GROUPS),
        VMSTATE_BOOL(busy, SStarIspState),
        VMSTATE_BOOL(in_frame, SStarIspState),
        VMSTATE_END_OF_LIST()
    }
};

/* Without the links (a bare device) no statistics are written */
static const Property isp_props[] = {
    DEFINE_PROP_LINK("miu", SStarIspState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("bus", SStarIspState, bus, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("riu-base", SStarIspState, riu_base, 0x1f000000),
};

static void isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = isp_realize;
    device_class_set_props(dc, isp_props);
    dc->vmsd = &vmstate_sstar_isp;
    rc->phases.hold = isp_reset_hold;
    rc->phases.exit = isp_reset_exit;
}

static const TypeInfo isp_type_info = {
    .name = TYPE_SSTAR_ISP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarIspState),
    .instance_init = isp_init,
    .class_init = isp_class_init,
};

static void isp_register_types(void)
{
    type_register_static(&isp_type_info);
}

type_init(isp_register_types)
