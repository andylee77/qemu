/*
 * SigmaStar main interrupt controller (Infinity6C, RIU bank 0x1009)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Every peripheral line passes through this block on its way to the GIC.
 * Bit n of a register controls line 16 * (reg - base) + n of its group.
 *
 * IRQ group, lines 0 to 127, to GIC SPI 32 + k: level pass-through. A
 * line drives its SPI while its input, inverted where the polarity bit
 * is set, is high and its mask bit is clear.
 *   0x54-0x57  mask, lines 0-63 (1 = masked)
 *   0x58-0x5B  polarity, lines 0-63 (1 = active low)
 * Lines 64 to 127 have no mask register of their own here; they never
 * drive their SPI.
 *
 * FIQ group, lines 0 to 31, to GIC SPI 160 + k: latched. A rising edge of
 * the input (a falling one where the polarity bit is set) sets a request
 * that holds until a 1 is written to its clear bit. A request drives its
 * SPI while the line's mask bit is clear.
 *   0x44-0x45  mask (1 = masked)
 *   0x48-0x49  polarity (1 = falling edge)
 *   0x4C-0x4D  clear (write 1; reads 0)
 *
 * The other registers of 0x40 to 0x7F hold what is written; 0x64, 0x65
 * and 0x74 to 0x77 reset to 0xFFFF, the rest to 0.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/intc/sstar-intc.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"

#define R(r)                ((r) - SSTAR_INTC_REG_FIRST)

#define REG_FIQ_MASK        0x44
#define REG_FIQ_POL         0x48
#define REG_FIQ_CLR         0x4C
#define REG_IRQ_MASK        0x54
#define REG_IRQ_POL         0x58

/* Lines 0 to 63 have mask and polarity registers */
#define IRQ_LINES_MAPPED    64

static uint32_t intc_reg32(SStarIntcState *s, unsigned reg)
{
    return s->regs[R(reg)] | (uint32_t)s->regs[R(reg + 1)] << 16;
}

static uint64_t intc_reg64(SStarIntcState *s, unsigned reg)
{
    return intc_reg32(s, reg) | (uint64_t)intc_reg32(s, reg + 2) << 32;
}

/* The FIQ inputs as the edge detector sees them, polarity applied */
static uint32_t intc_fiq_active(SStarIntcState *s)
{
    return s->fiq_level ^ intc_reg32(s, REG_FIQ_POL);
}

static void intc_update(SStarIntcState *s)
{
    uint64_t irq = (s->irq_level[0] ^ intc_reg64(s, REG_IRQ_POL)) &
                   ~intc_reg64(s, REG_IRQ_MASK);
    uint32_t fiq = s->fiq_latch & ~intc_reg32(s, REG_FIQ_MASK);

    for (int k = 0; k < SSTAR_INTC_NUM_IRQ; k++) {
        qemu_set_irq(s->out[k], k < IRQ_LINES_MAPPED && extract64(irq, k, 1));
    }
    for (int k = 0; k < SSTAR_INTC_NUM_FIQ; k++) {
        qemu_set_irq(s->out[SSTAR_INTC_FIQ_BASE + k], extract32(fiq, k, 1));
    }
}

/* Latch the FIQ lines that went active since @before */
static void intc_fiq_edges(SStarIntcState *s, uint32_t before)
{
    s->fiq_latch |= intc_fiq_active(s) & ~before;
}

static void sstar_intc_set_irq(void *opaque, int n, int level)
{
    SStarIntcState *s = SSTAR_INTC(opaque);

    if (n < SSTAR_INTC_FIQ_BASE) {
        uint64_t *w = &s->irq_level[n / 64];

        *w = deposit64(*w, n % 64, 1, !!level);
    } else {
        uint32_t before = intc_fiq_active(s);

        n -= SSTAR_INTC_FIQ_BASE;
        s->fiq_level = deposit32(s->fiq_level, n, 1, !!level);
        intc_fiq_edges(s, before);
    }
    intc_update(s);
}

static bool intc_is_clear_reg(unsigned reg)
{
    return reg == REG_FIQ_CLR || reg == REG_FIQ_CLR + 1;
}

static uint64_t sstar_intc_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarIntcState *s = SSTAR_INTC(opaque);
    unsigned reg = SSTAR_INTC_REG_FIRST + SSTAR_RIU_REG(addr);

    if (intc_is_clear_reg(reg)) {
        return 0;
    }
    return sstar_riu_slot_read(s->regs[R(reg)], addr, size);
}

static void sstar_intc_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    SStarIntcState *s = SSTAR_INTC(opaque);
    unsigned reg = SSTAR_INTC_REG_FIRST + SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(intc_is_clear_reg(reg) ? 0 :
                                      s->regs[R(reg)], addr, size, value);
    uint32_t before = intc_fiq_active(s);

    if (intc_is_clear_reg(reg)) {
        s->fiq_latch &= ~((uint32_t)v << ((reg - REG_FIQ_CLR) * 16));
    } else {
        s->regs[R(reg)] = v;
        if (reg == REG_FIQ_POL || reg == REG_FIQ_POL + 1) {
            intc_fiq_edges(s, before);
        }
    }
    intc_update(s);
}

static const MemoryRegionOps sstar_intc_ops = {
    .read = sstar_intc_read,
    .write = sstar_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_intc_reset_hold(Object *obj, ResetType type)
{
    SStarIntcState *s = SSTAR_INTC(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R(REG_FIQ_MASK)] = 0xffff;
    s->regs[R(REG_FIQ_MASK + 1)] = 0xffff;
    for (unsigned r = REG_IRQ_MASK; r < REG_IRQ_MASK + 4; r++) {
        s->regs[R(r)] = 0xffff;
    }
    /* Read as all ones on silicon; meaning not known */
    s->regs[R(0x64)] = 0xffff;
    s->regs[R(0x65)] = 0xffff;
    for (unsigned r = 0x74; r <= 0x77; r++) {
        s->regs[R(r)] = 0xffff;
    }
    s->fiq_latch = 0;
}

static void sstar_intc_reset_exit(Object *obj, ResetType type)
{
    intc_update(SSTAR_INTC(obj));
}

static void sstar_intc_init(Object *obj)
{
    SStarIntcState *s = SSTAR_INTC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_intc_ops, s,
                          TYPE_SSTAR_INTC, SSTAR_INTC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    qdev_init_gpio_in(DEVICE(obj), sstar_intc_set_irq,
                      SSTAR_INTC_NUM_IRQ + SSTAR_INTC_NUM_FIQ);
    for (int i = 0; i < ARRAY_SIZE(s->out); i++) {
        sysbus_init_irq(sbd, &s->out[i]);
    }
}

static const VMStateDescription vmstate_sstar_intc = {
    .name = TYPE_SSTAR_INTC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarIntcState, SSTAR_INTC_NUM_REGS),
        VMSTATE_UINT64_ARRAY(irq_level, SStarIntcState,
                             SSTAR_INTC_NUM_IRQ / 64),
        VMSTATE_UINT32(fiq_level, SStarIntcState),
        VMSTATE_UINT32(fiq_latch, SStarIntcState),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_intc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_intc;
    rc->phases.hold = sstar_intc_reset_hold;
    rc->phases.exit = sstar_intc_reset_exit;
}

static const TypeInfo sstar_intc_type_info = {
    .name = TYPE_SSTAR_INTC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarIntcState),
    .instance_init = sstar_intc_init,
    .class_init = sstar_intc_class_init,
};

static void sstar_intc_register_types(void)
{
    type_register_static(&sstar_intc_type_info);
}

type_init(sstar_intc_register_types)
