/*
 * SigmaStar Infinity6C MIU MMU: the bus masters' page table
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The memory controller translates the bus masters' DRAM addresses ("MIU
 * addresses", the CPU's physical address less 0x20000000) through a
 * table of 4096 pages. The MI media layer turns it on and hands its
 * engines addresses in a window of the MIU space (MIU 0x40000000 and up,
 * 128 MiB of 32 KiB pages on a 128 MiB part); the CPU's own accesses do
 * not pass through it.
 *
 * With page size P = 32 KiB << code, a MIU address splits into a region
 * (its bits above the 4096 pages), an entry and an offset in the page.
 * While the MMU is on, an address whose region is VPA_PASS goes to the
 * region VPA_REPLACE, the page the entry holds, and the same offset. An
 * entry of 0xFFF is not mapped: the access is refused, and the invalid
 * access flag set. Every other address passes unchanged.
 *
 * Registers, 16 bits in the RIU's 4-byte slots, bank 0x1659:
 *
 *   0x00  CTRL: bit 0 enable, bits 2:1 page size (0 32 KiB, 1 64 KiB,
 *         2 128 KiB), bit 4 reset, bit 5 reset to the initial value;
 *         bits 9 and 8 read 1 once a reset has run
 *   0x02  RW_ENTRY: bit 15 a write, bits 11:0 the entry
 *   0x03  W_DATA: bits 11:0 the page an entry is given
 *   0x04  R_DATA: the page an entry holds, after a read
 *   0x05  VPA_PASS, 0x06 VPA_REPLACE: the regions
 *   0x08  IRQ_CTRL: bit 0 clear the collision flag, 1 mask it, 2 clear
 *         the invalid access flag, 3 mask it
 *   0x09  IRQ_FLAG: bit 0 collision, bit 8 invalid access
 *   0x0A  ACCESS: 3 runs the entry read or write RW_ENTRY names
 *   0x0B  the client of the last invalid access (not known here: 0)
 *
 * The rest of the bank (MIU protect, the DRAM size) stays plain storage.
 * The MMU's interrupt (main intc IRQ 14) follows the unmasked flags.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "trace.h"

#define R_CTRL          0x00
#define R_RW_ENTRY      0x02
#define R_W_DATA        0x03
#define R_R_DATA        0x04
#define R_VPA_PASS      0x05
#define R_VPA_REPLACE   0x06
#define R_IRQ_CTRL      0x08
#define R_IRQ_FLAG      0x09
#define R_ACCESS        0x0a
#define R_INVALID_ID    0x0b

#define CTRL_ENABLE     BIT(0)
#define CTRL_RESET      BIT(4)
#define CTRL_STATUS     (BIT(9) | BIT(8))
#define RW_WRITE        BIT(15)
#define ENTRY_MASK      0xfff
#define ENTRY_INVALID   0xfff
#define IRQ_CLR_COLL    BIT(0)
#define IRQ_MSK_COLL    BIT(1)
#define IRQ_CLR_INV     BIT(2)
#define IRQ_MSK_INV     BIT(3)
#define FLAG_COLL       BIT(0)
#define FLAG_INV        BIT(8)
#define ACCESS_RUN      3

#define MIU_SIZE        (1ULL << 32)

static unsigned mmu_page_shift(SStarMiuMmuState *s)
{
    unsigned code = extract32(s->regs[R_CTRL], 1, 2);

    /* Code 3 is not a page size: taken as 128 KiB, not confirmed */
    return 15 + MIN(code, 2);
}

static void mmu_update(SStarMiuMmuState *s)
{
    uint16_t flag = s->regs[R_IRQ_FLAG], ctl = s->regs[R_IRQ_CTRL];
    bool level = ((flag & FLAG_COLL) && !(ctl & IRQ_MSK_COLL)) ||
                 ((flag & FLAG_INV) && !(ctl & IRQ_MSK_INV));

    qemu_set_irq(s->irq, level);
}

/* Drop whatever a user of the translation kept: it changed */
static void mmu_flush(SStarMiuMmuState *s, hwaddr iova, hwaddr mask)
{
    IOMMUTLBEvent event = {
        .type = IOMMU_NOTIFIER_UNMAP,
        .entry = {
            .target_as = &s->downstream_as,
            .iova = iova,
            .translated_addr = 0,
            .addr_mask = mask,
            .perm = IOMMU_NONE,
        },
    };

    memory_region_notify_iommu(&s->miu, 0, event);
}

static void mmu_flush_all(SStarMiuMmuState *s)
{
    mmu_flush(s, 0, MIU_SIZE - 1);
}

static IOMMUTLBEntry mmu_translate(IOMMUMemoryRegion *iommu, hwaddr addr,
                                   IOMMUAccessFlags flag, int iommu_idx)
{
    SStarMiuMmuState *s = container_of(iommu, SStarMiuMmuState, miu);
    unsigned shift = mmu_page_shift(s);
    hwaddr mask = (1ULL << shift) - 1;
    hwaddr miu = addr & ~mask;
    IOMMUTLBEntry ret = {
        .target_as = &s->downstream_as,
        .iova = addr & ~mask,
        .addr_mask = mask,
        .perm = IOMMU_RW,
    };

    if ((s->regs[R_CTRL] & CTRL_ENABLE) &&
        addr >> (shift + 12) == s->regs[R_VPA_PASS]) {
        uint16_t page = s->entry[(addr >> shift) & ENTRY_MASK];

        if (page == ENTRY_INVALID) {
            trace_sstar_miu_mmu_invalid(addr);
            s->regs[R_IRQ_FLAG] |= FLAG_INV;
            mmu_update(s);
            ret.perm = IOMMU_NONE;
            ret.translated_addr = 0;
            return ret;
        }
        miu = ((hwaddr)s->regs[R_VPA_REPLACE] << (shift + 12)) |
              ((hwaddr)page << shift);
    }
    ret.translated_addr = s->dram_base + miu;
    return ret;
}

static uint64_t mmu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v = s->regs[reg];

    switch (reg) {
    case R_CTRL:
        v = (v & ~CTRL_STATUS) | (s->init_done ? CTRL_STATUS : 0);
        break;
    case R_ACCESS:
        v = 0;
        break;
    }
    return sstar_riu_slot_read(v, addr, size);
}

/* Bits of the register the access writes */
static uint16_t mmu_lanes(hwaddr addr, unsigned size)
{
    if ((addr & 3) >= 2) {
        return 0;
    }
    return size == 1 ? 0xff << ((addr & 1) * 8) : 0xffff;
}

static void mmu_access(SStarMiuMmuState *s)
{
    unsigned e = s->regs[R_RW_ENTRY] & ENTRY_MASK;

    if (s->regs[R_RW_ENTRY] & RW_WRITE) {
        s->entry[e] = s->regs[R_W_DATA] & ENTRY_MASK;
        trace_sstar_miu_mmu_map(e, s->entry[e]);
        mmu_flush(s, ((hwaddr)s->regs[R_VPA_PASS] << (mmu_page_shift(s) +
                      12)) | ((hwaddr)e << mmu_page_shift(s)),
                  (1ULL << mmu_page_shift(s)) - 1);
    } else {
        s->regs[R_R_DATA] = s->entry[e];
    }
}

/* Every page unmapped; not confirmed on silicon */
static void mmu_reset_table(SStarMiuMmuState *s)
{
    for (int i = 0; i < SSTAR_MIU_MMU_ENTRIES; i++) {
        s->entry[i] = ENTRY_INVALID;
    }
}

static void mmu_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(opaque);
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t lanes = mmu_lanes(addr, size);
    uint16_t v = sstar_riu_slot_write(0, addr, size, value) & lanes;
    uint16_t old = s->regs[reg];

    if (!lanes) {
        return;
    }
    switch (reg) {
    case R_CTRL:
        s->regs[reg] = ((old & ~lanes) | v) & ~CTRL_STATUS;
        if (v & CTRL_RESET) {
            mmu_reset_table(s);
            s->regs[R_IRQ_FLAG] = 0;
            s->init_done = true;
        }
        trace_sstar_miu_mmu_ctrl(s->regs[reg]);
        mmu_flush_all(s);
        break;
    case R_VPA_PASS:
    case R_VPA_REPLACE:
        s->regs[reg] = (old & ~lanes) | v;
        mmu_flush_all(s);
        break;
    case R_R_DATA:
    case R_IRQ_FLAG:
    case R_INVALID_ID:
        break;
    case R_IRQ_CTRL:
        if (v & IRQ_CLR_COLL) {
            s->regs[R_IRQ_FLAG] &= ~FLAG_COLL;
        }
        if (v & IRQ_CLR_INV) {
            s->regs[R_IRQ_FLAG] &= ~FLAG_INV;
        }
        /* The clear bits act once; the masks are kept */
        s->regs[reg] = ((old & ~lanes) | v) & (IRQ_MSK_COLL | IRQ_MSK_INV);
        break;
    case R_ACCESS:
        if ((v & lanes & 0xff) == ACCESS_RUN) {
            mmu_access(s);
        }
        break;
    default:
        s->regs[reg] = (old & ~lanes) | v;
        break;
    }
    mmu_update(s);
}

static const MemoryRegionOps mmu_ops = {
    .read = mmu_read,
    .write = mmu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void mmu_reset_hold(Object *obj, ResetType type)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(obj);

    /* Reset values are not known: off, 32 KiB pages, nothing mapped */
    memset(s->regs, 0, sizeof(s->regs));
    s->init_done = false;
    mmu_reset_table(s);
}

static void mmu_reset_exit(Object *obj, ResetType type)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(obj);

    mmu_flush_all(s);
    mmu_update(s);
}

static void mmu_init(Object *obj)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &mmu_ops, s, TYPE_SSTAR_MIU_MMU,
                          SSTAR_MIU_MMU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static void mmu_realize(DeviceState *dev, Error **errp)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(dev);

    if (!s->downstream) {
        error_setg(errp, "the 'downstream' link (the CPU's map) is not set");
        return;
    }
    address_space_init(&s->downstream_as, s->downstream,
                       "sigmastar.miu-downstream");
    memory_region_init_iommu(&s->miu, sizeof(s->miu),
                             TYPE_SSTAR_MIU_MMU_IOMMU_MEMORY_REGION,
                             OBJECT(dev), "sigmastar.miu", MIU_SIZE);
    /* The bus masters' view, for their "miu" links */
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), MEMORY_REGION(&s->miu));
}

static int mmu_post_load(void *opaque, int version_id)
{
    mmu_flush_all(opaque);
    return 0;
}

static const VMStateDescription vmstate_sstar_miu_mmu = {
    .name = TYPE_SSTAR_MIU_MMU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = mmu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarMiuMmuState, SSTAR_MIU_MMU_NUM_REGS),
        VMSTATE_BOOL(init_done, SStarMiuMmuState),
        VMSTATE_UINT16_ARRAY(entry, SStarMiuMmuState, SSTAR_MIU_MMU_ENTRIES),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mmu_props[] = {
    DEFINE_PROP_LINK("downstream", SStarMiuMmuState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_UINT64("dram-base", SStarMiuMmuState, dram_base, 0x20000000),
};

static void mmu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = mmu_realize;
    dc->vmsd = &vmstate_sstar_miu_mmu;
    device_class_set_props(dc, mmu_props);
    rc->phases.hold = mmu_reset_hold;
    rc->phases.exit = mmu_reset_exit;
}

static void mmu_iommu_class_init(ObjectClass *oc, const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(oc);

    imrc->translate = mmu_translate;
}

static const TypeInfo mmu_types[] = {
    {
        .name = TYPE_SSTAR_MIU_MMU,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SStarMiuMmuState),
        .instance_init = mmu_init,
        .class_init = mmu_class_init,
    },
    {
        .name = TYPE_SSTAR_MIU_MMU_IOMMU_MEMORY_REGION,
        .parent = TYPE_IOMMU_MEMORY_REGION,
        .class_init = mmu_iommu_class_init,
    },
};

DEFINE_TYPES(mmu_types)
