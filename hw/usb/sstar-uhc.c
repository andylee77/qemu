/*
 * SigmaStar Infinity6C USB host: its EHCI on the RIU and the UTMI PHY
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The host controller (UHC) is a Faraday-style EHCI with one port: the
 * operational registers at 0x10, PORTSC at 0x30 with no CONFIGFLAG, a
 * misc register at 0x34 and the bus monitor, which reports the port's
 * speed, at 0x40. QEMU's FUSBH200 EHCI has that layout and runs the
 * schedules. The SigmaStar part is how the CPU reaches it, on a RIU
 * bank of 16-bit registers: EHCI offset X has its bits 15:0 in RIU
 * register X / 2 and its bits 31:16 in register X / 2 + 1. A write to
 * the low half is held until the high half is written, which writes
 * the whole register, as the vendor driver writes the low half first.
 * A low half written as two bytes is put together while it is held.
 * Offsets 0x80 to 0xFF are the glue's ECO and MIU settings, kept as
 * written.
 *
 * The UTMI PHY's bank holds what is written, except its calibration
 * register 0x1E: setting bit 0 (CA_START) ends a calibration at once,
 * with bit 1 (CA_END) set and the result in bits 15:4.
 *
 * The controller's addresses are bus addresses, CPU addresses less
 * 0x20000000; its interrupt is level, high while USBSTS & USBINTR.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "hw/usb/ehci-regs.h"
#include "hw/usb/sstar-uhc.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

/* The controller's operational registers, and its port's */
#define EHCI_OPREG      0x10
#define EHCI_PORTSC     0x30

#define UTMI_CAL        0x1e
#define UTMI_CA_START   BIT(0)
#define UTMI_CA_END     BIT(1)
#define UTMI_CA_RESULT  0xfff0
/* A result other than 0x000 and 0xFFF, read on a running unit */
#define UTMI_CA_VALUE   0x69a0

static uint32_t uhc_ehci_read(SStarUhcState *s, hwaddr x)
{
    if (x >= SSTAR_UHC_EXT_BASE) {
        return s->ext[(x - SSTAR_UHC_EXT_BASE) / 4];
    }
    return address_space_ldl_le(&s->regs_as, x, MEMTXATTRS_UNSPECIFIED,
                                NULL);
}

/* The EHCI offset and half (0 low, 1 high) of a RIU slot */
static hwaddr uhc_offset(hwaddr addr, int *half)
{
    unsigned r = SSTAR_RIU_REG(addr);

    *half = r & 1;
    return (r & ~1) * 2;
}

static uint64_t uhc_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarUhcState *s = SSTAR_UHC(opaque);
    int half;
    hwaddr x = uhc_offset(addr, &half);
    uint32_t v = uhc_ehci_read(s, x);

    return sstar_riu_slot_read(half ? v >> 16 : v, addr, size);
}

static void uhc_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarUhcState *s = SSTAR_UHC(opaque);
    int half;
    hwaddr x = uhc_offset(addr, &half);
    uint32_t cur = uhc_ehci_read(s, x);
    /* What a byte write leaves in its other byte */
    uint16_t rest = half ? cur >> 16 : cur;
    /* The status bits of this low half, which a guest ends by writing 1 */
    uint16_t events = 0;

    if (x >= SSTAR_UHC_EXT_BASE) {
        s->ext[(x - SSTAR_UHC_EXT_BASE) / 4] =
            deposit32(cur, 16 * half, 16,
                      sstar_riu_slot_write(rest, addr, size, value));
        return;
    }

    /* EHCI 2.3.2 and 2.3.9: the interrupts, the port's three changes */
    if (x == EHCI_OPREG + USBSTS) {
        events = USBSTS_RO_MASK;
    } else if (x == EHCI_PORTSC) {
        events = PORTSC_RWC_MASK;
    }

    if (!half) {
        /*
         * Held for the high half. A second byte joins what is held. A
         * first one takes the other byte as it reads, less the events:
         * one that reads 1 is not one the guest ends.
         */
        rest = s->held & BIT(x / 4) ? s->low[x / 4] : rest & ~events;
        s->low[x / 4] = sstar_riu_slot_write(rest, addr, size, value);
        s->held |= BIT(x / 4);
        return;
    }

    /* not confirmed on silicon: the high half's write commits */
    rest = sstar_riu_slot_write(rest, addr, size, value);
    address_space_stl_le(&s->regs_as, x, s->low[x / 4] | rest << 16,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    /* The next high half alone ends no event that came since */
    s->low[x / 4] &= ~events;
    s->held &= ~BIT(x / 4);
}

static const MemoryRegionOps uhc_ops = {
    .read = uhc_read,
    .write = uhc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t utmi_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarUhcState *s = SSTAR_UHC(opaque);

    return sstar_riu_slot_read(s->utmi_regs[SSTAR_RIU_REG(addr)], addr,
                               size);
}

static void utmi_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
    SStarUhcState *s = SSTAR_UHC(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t old = s->utmi_regs[r];
    uint16_t v = sstar_riu_slot_write(old, addr, size, value);

    if (r == UTMI_CAL) {
        /* CA_END and the result are the PHY's to set */
        v = (v & ~(UTMI_CA_END | UTMI_CA_RESULT)) |
            (old & (UTMI_CA_END | UTMI_CA_RESULT));
        if ((v & UTMI_CA_START) && !(old & UTMI_CA_START)) {
            v |= UTMI_CA_END | UTMI_CA_VALUE;
        }
    }
    s->utmi_regs[r] = v;
}

static const MemoryRegionOps utmi_ops = {
    .read = utmi_read,
    .write = utmi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_uhc_reset_hold(Object *obj, ResetType type)
{
    SStarUhcState *s = SSTAR_UHC(obj);

    /* not confirmed on silicon: the PHY and the glue reset to 0 */
    memset(s->low, 0, sizeof(s->low));
    s->held = 0;
    memset(s->ext, 0, sizeof(s->ext));
    memset(s->utmi_regs, 0, sizeof(s->utmi_regs));
}

static void sstar_uhc_realize(DeviceState *dev, Error **errp)
{
    SStarUhcState *s = SSTAR_UHC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    SysBusDevice *ehci = SYS_BUS_DEVICE(&s->ehci);

    memory_region_init_alias(&s->dma_mr, OBJECT(dev), "sstar-uhc.dma",
                             get_system_memory(), s->dram_base,
                             0x100000000ULL);
    address_space_init(&s->dma_as, &s->dma_mr, "sstar-uhc.dma");
    s->ehci.parent_obj.ehci.as = &s->dma_as;
    if (!sysbus_realize(ehci, errp)) {
        return;
    }
    address_space_init(&s->regs_as, sysbus_mmio_get_region(ehci, 0),
                       "sstar-uhc.regs");
    sysbus_init_mmio(sbd, &s->uhc);
    sysbus_init_mmio(sbd, &s->utmi);
    sysbus_pass_irq(sbd, ehci);
}

static void sstar_uhc_init(Object *obj)
{
    SStarUhcState *s = SSTAR_UHC(obj);

    object_initialize_child(obj, "ehci", &s->ehci, TYPE_FUSBH200_EHCI);
    memory_region_init_io(&s->uhc, obj, &uhc_ops, s, "sstar-uhc",
                          SSTAR_UHC_IOSIZE);
    memory_region_init_io(&s->utmi, obj, &utmi_ops, s, "sstar-uhc.utmi",
                          SSTAR_UHC_IOSIZE);
}

static const VMStateDescription vmstate_sstar_uhc = {
    .name = TYPE_SSTAR_UHC,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(low, SStarUhcState, SSTAR_UHC_EHCI_SIZE / 4),
        VMSTATE_UINT32(held, SStarUhcState),
        VMSTATE_UINT32_ARRAY(ext, SStarUhcState,
                             (SSTAR_UHC_EHCI_SIZE - SSTAR_UHC_EXT_BASE) / 4),
        VMSTATE_UINT16_ARRAY(utmi_regs, SStarUhcState, SSTAR_UHC_BANK_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_uhc_props[] = {
    DEFINE_PROP_UINT64("dram-base", SStarUhcState, dram_base, 0x20000000),
};

static void sstar_uhc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_uhc_realize;
    dc->vmsd = &vmstate_sstar_uhc;
    device_class_set_props(dc, sstar_uhc_props);
    rc->phases.hold = sstar_uhc_reset_hold;
    set_bit(DEVICE_CATEGORY_USB, dc->categories);
}

static const TypeInfo sstar_uhc_types[] = {
    {
        .name = TYPE_SSTAR_UHC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SStarUhcState),
        .instance_init = sstar_uhc_init,
        .class_init = sstar_uhc_class_init,
    },
};

DEFINE_TYPES(sstar_uhc_types)
