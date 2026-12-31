/*
 * SigmaStar Infinity6C RIU: register storage, chip identity, boot polls
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The RIU is a 4 MiB window of 16-bit registers at 0x1F000000. It has
 * two halves of 2 MiB:
 *
 *   PM half       0x1F000000-0x1F1FFFFF, banks 0x0000 to 0x0FFF
 *   non-PM half   0x1F200000-0x1F3FFFFF, banks 0x1000 to 0x1FFF
 *
 * A bank is 128 registers. Register r of bank B occupies the 4-byte slot
 * at 0x1F000000 + B * 0x200 + r * 4, its data in the slot's low half.
 *
 * This device backs every bank of both halves. Where a block has a model
 * of its own (the interrupt controller, the timers), the machine maps that
 * model on top, and accesses there never reach this device. Registers here
 * hold what is written, reset to 0 except:
 *
 *   PMTOP (0x001E) 0x00     device ID 0xF9
 *   DIDKEY (0x0038) 0x70    boot strap: SPI NOR, skip SD (0x0A02)
 *   MAILBOX (0x1004) 0x0F   package in bits 12:11
 *   ATOP (0x1010), MIUPLL (0x1031), MIU_DIG (0x1012), MIU protect
 *   (0x1659): the DRAM set-up the IPL leaves
 *   OTP2 (0x101F) 0x0A, 0x0B   trim values
 *   CPU PLL (0x1032) 0x19, 0x60, 0x61   the post divider and the boot
 *   frequency word the boot chain leaves
 *
 * and these behave:
 *   L3 bridge (0x1022) 0x10   MIU pipe flush status; bit 12 (done) always
 *                             reads 1, as a model's stores land in order
 *   CPU PLL (0x1032) 0x5D     bit 0 (LPF done) always reads 1
 *   PM_SLEEP (0x000E) 0x2E    a write whose low byte is 0x79 resets the
 *                             chip
 *   FCIE0 (0x1413) 0x3F       the first SD host's soft reset: bits 3:1
 *                             (MIU, MIE, MCU in reset) read 1 while bit 0
 *                             (active low) is 0, and 0 once it is 1
 *   PADGPIO (0x103E) 0x00-0x17, 0x19-0x2A  pads 0 to 23, then the PM
 *                             pads 24 to 41 (PM_UART_RX to PM_LED1): bit 0
 *                             reads the level on the device's "pad-in"
 *                             input n, high when nothing drives it
 *   PADGPIO 0x31-0x58         pads 42 to 81 (FUART_RX to SAR_GPIO0): bit 0
 *                             reads high once software has set bit 2
 *                             (output off), as nothing drives these pads
 *                             here (on a camera some read low), and else
 *                             the output level, bit 1; the registers
 *                             start at 0
 *   PM ISP (0x0008) 0x15, 0x05  the serial-flash side port: read data
 *                             always ready (0x15 bit 0 reads 1), and the
 *                             flash never busy (0x05 bit 0, WIP, reads 0)
 *   MIU_DIG (0x1012) 0x70     DRAM self-test (BIST): a write of bit 0
 *                             (start) ends it at once, bit 15 (done) set
 *                             and bits 14:13 (fail) clear
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/runstate.h"

#define IDX(bank, reg)          ((bank) * SSTAR_RIU_BANK_REGS + (reg))

#define BANK_PMPOR              0x0006
#define BANK_PM_ISP             0x0008
#define BANK_PM_SLEEP           0x000e
#define BANK_PMTOP              0x001e
#define BANK_DIDKEY             0x0038
#define BANK_MAILBOX            0x1004
#define BANK_ATOP               0x1010
#define BANK_MIU_DIG            0x1012
#define BANK_OTP2               0x101f
#define BANK_L3BRIDGE           0x1022
#define BANK_MIUPLL             0x1031
#define BANK_CPUPLL             0x1032
#define BANK_PADGPIO            0x103e
#define BANK_FCIE0              0x1413
#define BANK_MIU_PROTECT        0x1659

/* PMPOR registers that a chip reset leaves alone; 1 holds the reboot reason */
#define PMPOR_KEPT              6
#define PM_ISP_RDATA            IDX(BANK_PM_ISP, 0x05)
#define PM_ISP_RDATA_WIP        0x0001
#define PM_ISP_RD_DATARDY       IDX(BANK_PM_ISP, 0x15)
#define PM_ISP_RD_DATARDY_BIT   0x0001
#define PM_SLEEP_RESET          IDX(BANK_PM_SLEEP, 0x2e)
#define PM_SLEEP_RESET_KEY      0x79
#define L3_FLUSH_STATUS         IDX(BANK_L3BRIDGE, 0x10)
#define L3_FLUSH_STATUS_VAL     0x7f00      /* bit 12: done */
#define CPUPLL_LPF_STATUS       IDX(BANK_CPUPLL, 0x5d)
#define CPUPLL_LPF_DONE         0x0001
#define MAILBOX_PARTNAME        IDX(BANK_MAILBOX, 0x0f)
#define MIU_PROTECT_DDR_SIZE    IDX(BANK_MIU_PROTECT, 0x0d)
#define FCIE0_RST               IDX(BANK_FCIE0, 0x3f)
#define FCIE_SOFT_RST           0x0001      /* active low */
#define FCIE_RST_STS            0x000e
#define MIU_BIST_CTRL           IDX(BANK_MIU_DIG, 0x70)
#define MIU_BIST_START          0x0001
#define MIU_BIST_FAIL           0x6000
#define MIU_BIST_DONE           0x8000

/* PADGPIO: pads 0 to 23 at registers 0 to 23, pads 24 to 41 one further */
#define PAD_LOW_NUM             24
#define PAD_PM_FIRST_REG        0x19
/* pads 42 to 81 at registers 0x31 to 0x58, with no input line here */
#define PAD_HIGH_FIRST          IDX(BANK_PADGPIO, 0x31)
#define PAD_HIGH_LAST           IDX(BANK_PADGPIO, 0x58)
#define PAD_IN                  0x0001
#define PAD_OUT                 0x0002
#define PAD_OEN                 0x0004      /* 1: output off */

/* The pad whose input bit register @idx holds, or -1 */
static int riu_pad_of(uint32_t idx)
{
    uint32_t r;

    if (idx < IDX(BANK_PADGPIO, 0) ||
        idx >= IDX(BANK_PADGPIO, SSTAR_RIU_BANK_REGS)) {
        return -1;
    }
    r = idx - IDX(BANK_PADGPIO, 0);
    if (r < PAD_LOW_NUM) {
        return r;
    }
    if (r >= PAD_PM_FIRST_REG &&
        r < PAD_PM_FIRST_REG + SSTAR_RIU_NUM_PAD_IN - PAD_LOW_NUM) {
        return r - PAD_PM_FIRST_REG + PAD_LOW_NUM;
    }
    return -1;
}

static const struct {
    uint32_t idx;
    uint16_t value;
} riu_presets[] = {
    { IDX(BANK_PMTOP, 0x00), 0x00f9 },          /* soc_id 249 */
    { IDX(BANK_PMTOP, 0x01), 0x0000 },          /* chip version U01 */
    { IDX(BANK_PMTOP, 0x67), 0x0000 },          /* revision 1 */
    { IDX(BANK_DIDKEY, 0x70), 0x0a02 },
    /* One unit's trim values; they differ from part to part */
    { IDX(BANK_OTP2, 0x0a), 0x011e },
    { IDX(BANK_OTP2, 0x0b), 0x00e4 },
    /* DDR frequency set, spread spectrum off: nonzero, the MI divides */
    { IDX(BANK_ATOP, 0x14), 0x8000 },
    { IDX(BANK_ATOP, 0x18), 0x71dc },
    { IDX(BANK_ATOP, 0x19), 0x001a },
    { IDX(BANK_MIUPLL, 0x03), 0x022c },
    { IDX(BANK_MIU_DIG, 0x01), 0x02a3 },
    /* 800 MHz at post divider 2; not confirmed on silicon at boot */
    { IDX(BANK_CPUPLL, 0x19), 0x0001 },
    { IDX(BANK_CPUPLL, 0x60), 0x1eb8 },
    { IDX(BANK_CPUPLL, 0x61), 0x0045 },
};

static uint16_t riu_reg_read(SStarRiuState *s, uint32_t idx)
{
    int pad;

    switch (idx) {
    case L3_FLUSH_STATUS:
        return L3_FLUSH_STATUS_VAL;
    case CPUPLL_LPF_STATUS:
        return s->regs[idx] | CPUPLL_LPF_DONE;
    case FCIE0_RST:
        /* The status bits show the reset held by bit 0, at once */
        return (s->regs[idx] & ~FCIE_RST_STS) |
               (s->regs[idx] & FCIE_SOFT_RST ? 0 : FCIE_RST_STS);
    case PM_ISP_RD_DATARDY:
        /* not confirmed on silicon: ready at once, after any request */
        return s->regs[idx] | PM_ISP_RD_DATARDY_BIT;
    case PM_ISP_RDATA:
        return s->regs[idx] & ~PM_ISP_RDATA_WIP;
    default:
        pad = riu_pad_of(idx);
        if (pad >= 0) {
            return deposit32(s->regs[idx], 0, 1, extract64(s->pad_in, pad, 1));
        }
        if (idx >= PAD_HIGH_FIRST && idx <= PAD_HIGH_LAST) {
            /* not confirmed on silicon: an undriven pad reads high */
            return (s->regs[idx] & ~PAD_IN) |
                   (s->regs[idx] & (PAD_OEN | PAD_OUT) ? PAD_IN : 0);
        }
        return s->regs[idx];
    }
}

static uint64_t sstar_riu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarRiuState *s = SSTAR_RIU(opaque);

    return sstar_riu_slot_read(riu_reg_read(s, SSTAR_RIU_REG(addr)), addr,
                               size);
}

static void sstar_riu_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    SStarRiuState *s = SSTAR_RIU(opaque);
    uint32_t idx = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[idx], addr, size, value);

    switch (idx) {
    case L3_FLUSH_STATUS:
        return;
    case MIU_BIST_CTRL:
        /* A DRAM self-test finds no fault and ends at once */
        if (v & MIU_BIST_START) {
            v = (v & ~MIU_BIST_FAIL) | MIU_BIST_DONE;
        }
        s->regs[idx] = v;
        return;
    case PM_SLEEP_RESET:
        s->regs[idx] = v;
        if ((addr & 3) == 0 && (v & 0xff) == PM_SLEEP_RESET_KEY) {
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        }
        return;
    default:
        s->regs[idx] = v;
    }
}

static const MemoryRegionOps sstar_riu_ops = {
    .read = sstar_riu_read,
    .write = sstar_riu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_riu_reset_hold(Object *obj, ResetType type)
{
    SStarRiuState *s = SSTAR_RIU(obj);
    uint16_t kept[PMPOR_KEPT];

    /* 2 to 5 seen on a camera to survive a reboot, 0 and 1 taken as the same */
    memcpy(kept, &s->regs[IDX(BANK_PMPOR, 0)], sizeof(kept));
    memset(s->regs, 0, sizeof(s->regs));
    memcpy(&s->regs[IDX(BANK_PMPOR, 0)], kept, sizeof(kept));
    for (int i = 0; i < ARRAY_SIZE(riu_presets); i++) {
        s->regs[riu_presets[i].idx] = riu_presets[i].value;
    }
    s->regs[MAILBOX_PARTNAME] = deposit32(0, 11, 2, s->package);
    /* DRAM size = 2^(20 + n) bytes */
    s->regs[MIU_PROTECT_DDR_SIZE] = ctz64(s->dram_size) - 20;
}

static void sstar_riu_set_pad(void *opaque, int n, int level)
{
    SStarRiuState *s = SSTAR_RIU(opaque);

    s->pad_in = deposit64(s->pad_in, n, 1, level);
}

static void sstar_riu_init(Object *obj)
{
    SStarRiuState *s = SSTAR_RIU(obj);

    /* not confirmed on silicon: an undriven pad reads high */
    s->pad_in = MAKE_64BIT_MASK(0, SSTAR_RIU_NUM_PAD_IN);
    qdev_init_gpio_in_named(DEVICE(obj), sstar_riu_set_pad, "pad-in",
                            SSTAR_RIU_NUM_PAD_IN);
}

static void sstar_riu_realize(DeviceState *dev, Error **errp)
{
    SStarRiuState *s = SSTAR_RIU(dev);

    if (s->dram_size < MiB || !is_power_of_2(s->dram_size)) {
        error_setg(errp, "dram-size must be a power of two of 1 MiB or more");
        return;
    }
    if (s->package > 3) {
        error_setg(errp, "package must be 0 to 3");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &sstar_riu_ops, s,
                          TYPE_SSTAR_RIU, SSTAR_RIU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const VMStateDescription vmstate_sstar_riu = {
    .name = TYPE_SSTAR_RIU,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarRiuState, SSTAR_RIU_NUM_REGS),
        VMSTATE_UINT64(pad_in, SStarRiuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_riu_props[] = {
    DEFINE_PROP_UINT64("dram-size", SStarRiuState, dram_size, 128 * MiB),
    DEFINE_PROP_UINT32("package", SStarRiuState, package, 0),
};

static void sstar_riu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_riu_realize;
    dc->vmsd = &vmstate_sstar_riu;
    device_class_set_props(dc, sstar_riu_props);
    rc->phases.hold = sstar_riu_reset_hold;
}

static const TypeInfo sstar_riu_type_info = {
    .name = TYPE_SSTAR_RIU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarRiuState),
    .instance_init = sstar_riu_init,
    .class_init = sstar_riu_class_init,
};

static void sstar_riu_register_types(void)
{
    type_register_static(&sstar_riu_type_info);
}

type_init(sstar_riu_register_types)
