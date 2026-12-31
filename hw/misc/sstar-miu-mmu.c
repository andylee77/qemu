/*
 * SigmaStar Infinity6C MIU MMU: the bus masters' page table
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The memory controller translates DRAM addresses ("MIU addresses", the
 * CPU's physical address less 0x20000000) through a table of 4096 pages.
 * The MI media layer turns it on and hands its engines addresses in a
 * window of the MIU space (MIU 0x40000000 and up, 128 MiB of 32 KiB
 * pages on a 128 MiB part). It writes the same buffers from the CPU at
 * that window's CPU address (0x60000000 and up), so the CPU's accesses
 * above the DRAM's own range pass through the table too.
 *
 * With page size P = 32 KiB << code, a MIU address splits into a region
 * (its bits above the 4096 pages), an entry and an offset in the page.
 * While the MMU is on, an address whose region is VPA_PASS goes to the
 * region VPA_REPLACE, the page the entry holds, and the same offset. An
 * entry of 0xFFF is not mapped: the access reads 0 and its write is
 * lost, and the invalid access flag is set. The first such access while
 * the flag is clear latches its entry and whether it was a write. Every
 * other address passes unchanged, to the DRAM, which repeats up to the
 * dram-window property; above that nothing answers (reads 0).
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
 *   0x0B  the latched invalid access: bit 8 a write, bits 7:0 its client
 *         (not known here: 0)
 *   0x14  the latched invalid access's entry, bits 12:0 (a region of its
 *         own, the device's third)
 *
 * The rest of the bank (MIU protect, the DRAM size, the collision entry
 * at 0x10: collisions are not modelled) stays plain storage. The MMU's
 * interrupt (main intc IRQ 14) follows the unmasked flags.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/rcu.h"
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
#define INVALID_WRITE   BIT(8)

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
            .target_as = &s->phys_as,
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
        .target_as = &s->phys_as,
        .iova = addr & ~mask,
        .addr_mask = mask,
        .perm = IOMMU_RW,
    };

    if ((s->regs[R_CTRL] & CTRL_ENABLE) &&
        addr >> (shift + 12) == s->regs[R_VPA_PASS]) {
        uint16_t page = s->entry[(addr >> shift) & ENTRY_MASK];

        if (page == ENTRY_INVALID) {
            trace_sstar_miu_mmu_invalid(addr);
            /*
             * One access latched per flag; not confirmed on silicon. The
             * CPU's translations do not say read or write: taken as reads
             */
            if (!(s->regs[R_IRQ_FLAG] & FLAG_INV)) {
                s->inv_entry = (addr >> shift) & ENTRY_MASK;
                s->regs[R_INVALID_ID] = flag & IOMMU_WO ? INVALID_WRITE : 0;
            }
            s->regs[R_IRQ_FLAG] |= FLAG_INV;
            /* The CPU may translate without the BQL */
            qemu_bh_schedule(s->irq_bh);
            ret.target_as = &s->none_as;
            ret.translated_addr = 0;
            return ret;
        }
        miu = ((hwaddr)s->regs[R_VPA_REPLACE] << (shift + 12)) |
              ((hwaddr)page << shift);
    }
    ret.translated_addr = miu;
    return ret;
}

/*
 * How many of the @len bytes at @addr one translation covers, and whether
 * the DRAM is behind them. A miss is latched here, as any access's
 */
static bool miu_span(AddressSpace *as, hwaddr addr, hwaddr *len, bool write)
{
    hwaddr xlat;
    MemoryRegion *mr = address_space_translate(as, addr, &xlat, len, write,
                                               MEMTXATTRS_UNSPECIFIED);

    return memory_access_is_direct(mr, write, MEMTXATTRS_UNSPECIFIED);
}

void sstar_miu_read(AddressSpace *as, hwaddr addr, void *buf, hwaddr len)
{
    uint8_t *p = buf;

    RCU_READ_LOCK_GUARD();
    while (len) {
        hwaddr n = len;

        if (miu_span(as, addr, &n, false)) {
            address_space_read(as, addr, MEMTXATTRS_UNSPECIFIED, p, n);
        } else {
            memset(p, 0, n);
        }
        addr += n;
        p += n;
        len -= n;
    }
}

void sstar_miu_write(AddressSpace *as, hwaddr addr, const void *buf,
                     hwaddr len)
{
    const uint8_t *p = buf;

    RCU_READ_LOCK_GUARD();
    while (len) {
        hwaddr n = len;

        if (miu_span(as, addr, &n, true)) {
            address_space_write(as, addr, MEMTXATTRS_UNSPECIFIED, p, n);
        }
        addr += n;
        p += n;
        len -= n;
    }
}

bool sstar_miu_backed(AddressSpace *as, hwaddr addr, hwaddr len, bool write)
{
    RCU_READ_LOCK_GUARD();
    while (len) {
        hwaddr n = len;

        if (!miu_span(as, addr, &n, write)) {
            return false;
        }
        addr += n;
        len -= n;
    }
    return true;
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
            /* not confirmed on silicon: a reset clears the latch */
            s->regs[R_INVALID_ID] = 0;
            s->inv_entry = 0;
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
        if ((v & IRQ_CLR_INV) && (s->regs[R_IRQ_FLAG] & FLAG_INV)) {
            s->regs[R_IRQ_FLAG] &= ~FLAG_INV;
            /* the CPU's next access to the same page is to be seen again */
            mmu_flush_all(s);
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
    s->inv_entry = 0;
    s->init_done = false;
    mmu_reset_table(s);
}

/* Register 0x14: read only */
static uint64_t mmu_inv_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(opaque);

    return sstar_riu_slot_read(s->inv_entry, addr, size);
}

static void mmu_inv_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
}

static const MemoryRegionOps mmu_inv_ops = {
    .read = mmu_inv_read,
    .write = mmu_inv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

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
    memory_region_init_io(&s->inv_iomem, obj, &mmu_inv_ops, s,
                          TYPE_SSTAR_MIU_MMU "-inv", 4);
    sysbus_init_irq(sbd, &s->irq);
}

static uint64_t none_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void none_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
}

static const MemoryRegionOps none_ops = {
    .read = none_read,
    .write = none_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

static void mmu_bh(void *opaque)
{
    mmu_update(opaque);
}

static void mmu_realize(DeviceState *dev, Error **errp)
{
    SStarMiuMmuState *s = SSTAR_MIU_MMU(dev);
    uint64_t size;
    int n;

    if (!s->dram) {
        error_setg(errp, "the 'dram' link is not set");
        return;
    }
    size = memory_region_size(s->dram);
    if (s->dram_window < size || s->dram_window > MIU_SIZE) {
        error_setg(errp, "dram-window must hold the DRAM and fit in 4 GiB");
        return;
    }
    memory_region_init_io(&s->none, OBJECT(dev), &none_ops, s,
                          "sigmastar.miu-none", MIU_SIZE);
    memory_region_init(&s->phys, OBJECT(dev), "sigmastar.miu-phys",
                       MIU_SIZE);
    memory_region_add_subregion_overlap(&s->phys, 0, &s->none, -1);
    n = s->dram_window / size;
    s->repeat = g_new0(MemoryRegion, n);
    for (int i = 0; i < n; i++) {
        memory_region_init_alias(&s->repeat[i], OBJECT(dev),
                                 "sigmastar.miu-dram[*]", s->dram, 0, size);
        memory_region_add_subregion(&s->phys, i * size, &s->repeat[i]);
    }
    address_space_init(&s->phys_as, &s->phys, "sigmastar.miu-phys");
    address_space_init(&s->none_as, &s->none, "sigmastar.miu-none");
    s->irq_bh = qemu_bh_new(mmu_bh, s);
    memory_region_init_iommu(&s->miu, sizeof(s->miu),
                             TYPE_SSTAR_MIU_MMU_IOMMU_MEMORY_REGION,
                             OBJECT(dev), "sigmastar.miu", MIU_SIZE);
    /* The bus masters' view, for their "miu" links */
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), MEMORY_REGION(&s->miu));
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->inv_iomem);
}

static int mmu_post_load(void *opaque, int version_id)
{
    mmu_flush_all(opaque);
    return 0;
}

static const VMStateDescription vmstate_sstar_miu_mmu = {
    .name = TYPE_SSTAR_MIU_MMU,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = mmu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarMiuMmuState, SSTAR_MIU_MMU_NUM_REGS),
        VMSTATE_UINT16(inv_entry, SStarMiuMmuState),
        VMSTATE_BOOL(init_done, SStarMiuMmuState),
        VMSTATE_UINT16_ARRAY(entry, SStarMiuMmuState, SSTAR_MIU_MMU_ENTRIES),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mmu_props[] = {
    DEFINE_PROP_LINK("dram", SStarMiuMmuState, dram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("dram-window", SStarMiuMmuState, dram_window,
                       0x30000000),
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

/* One table for every master, the CPU included */
static int mmu_attrs_to_index(IOMMUMemoryRegion *iommu, MemTxAttrs attrs)
{
    return 0;
}

static void mmu_iommu_class_init(ObjectClass *oc, const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(oc);

    imrc->translate = mmu_translate;
    imrc->attrs_to_index = mmu_attrs_to_index;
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
