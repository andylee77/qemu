/*
 * Ingenic T40/T41 System on Chip emulation
 *
 * The T40 and T41 are MIPS32r2 XBurst2 SoCs targeting IP cameras.
 * They share the same CPM register layout, Innophy DDR PHY (with
 * T40-specific offsets), Synopsys GMAC, and peripheral addresses.
 * T41 lacks the EPLL that T40 has.
 *
 * Key differences from the A1:
 *  - CPM register offsets are reshuffled (EPLL=0x58, VPLL=0xE0, etc.)
 *  - Synopsys GMAC at 0x134b0000 (not XGMAC)
 *  - Single USB OTG at 0x13500000
 *  - INTC APB at 0x10001000
 *  - DDR Innophy with T40-specific PHY offsets
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/main-loop.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/char/ingenic-uart.h"
#include "hw/misc/unimp.h"
#include "hw/misc/ingenic-busregs.h"
#include "hw/misc/ingenic-nemc.h"
#include "system/watchdog.h"
#include "system/runstate.h"
#include "system/reset.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/mips/ingenic-boot.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "net/net.h"
#include "system/physmem.h"
#include "hw/mips/ingenic-t40.h"
#include "hw/mips/ingenic-xburst2-l2.h"
#include "hw/misc/ingenic-efuse-id.h"
#include "hw/mips/ingenic-dwc2.h"
#include "hw/misc/ingenic-cpm-clk.h"


/* HARB0 stub - SoC CPU ID at offset 0x2C */
#define HARB0_SOC_ID    0x2C

static uint64_t t40_harb0_read(void *opaque, hwaddr offset, unsigned size)
{
    IngenicT40State *s = opaque;
    /* The chip ID at 0x2c of every 0x40, as the part reads its HARB0 */
    if (offset % 0x40 == HARB0_SOC_ID) {
        return s->harb0_cpuid;
    }
    return 0;
}

static void t40_harb0_write(void *opaque, hwaddr offset,
                            uint64_t value, unsigned size)
{
}

static const MemoryRegionOps t40_harb0_ops = {
    .read = t40_harb0_read,
    .write = t40_harb0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Global OST - same register layout as A1.
 * G_OSTCCR(0x00), G_OSTER(0x04), G_OSTCR(0x08),
 * G_OSTCNTH(0x0C), G_OSTCNTL(0x10), G_OSTCNTB(0x14).
 *
 * The kernel ingenic_core_ost driver registers both the Global OST
 * clocksource and the Core OST clockevent at the same rate:
 * ext_clk / CLK_DIV = 24 MHz / 1 = 24 MHz (it writes CSRDIV(1)=0 to
 * G_OSTCCR for divide-by-1). The Global OST must run at 24 MHz to
 * match COST_FREQ - any mismatch makes the clockevent fire early
 * relative to clocksource time, causing a timer re-arm storm that
 * only shows up under SMP (UP uses the per-CPU CP0 Count clocksource).
 * U-Boot divides by 4 and times its delays at 6 MHz.
 */
#define G_OST_FREQ  24000000ULL

/* G_OSTCCR divides EXTCLK by 1, 4 or 16 */
static uint64_t t40_gost_count(IngenicT40State *s)
{
    unsigned seq;
    uint64_t count;

    do {
        int64_t elapsed;

        seq = seqlock_read_begin(&s->gost_lock);
        elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                  s->gost_state.base_ns;
        count = s->gost_state.base_count +
                muldiv64(elapsed, G_OST_FREQ >> (2 * (s->gost_state.ccr & 3)),
                         NANOSECONDS_PER_SECOND);
    } while (seqlock_read_retry(&s->gost_lock, seq));
    return count;
}

/* Reads take no BQL: the kernels read the time from here all the time */
static uint64_t t40_gost_read(void *opaque, hwaddr offset, unsigned size)
{
    IngenicT40State *s = opaque;
    uint64_t cnt;

    switch (offset) {
    case 0x00:
        return s->gost_state.ccr;
    case 0x04:
        return s->gost_state.enabled;
    case 0x0C:
        return (uint32_t)(t40_gost_count(s) >> 32);
    case 0x10:
        cnt = t40_gost_count(s);
        s->gost_state.high_buf = (uint32_t)(cnt >> 32);
        return (uint32_t)cnt;
    case 0x14:
        return s->gost_state.high_buf;
    default:
        return 0;
    }
}

static void t40_gost_write(void *opaque, hwaddr offset,
                           uint64_t value, unsigned size)
{
    IngenicT40State *s = opaque;
    uint64_t count;

    BQL_LOCK_GUARD();
    count = t40_gost_count(s);
    seqlock_write_begin(&s->gost_lock);
    switch (offset) {
    case 0x00:
        s->gost_state.base_count = count;
        s->gost_state.base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->gost_state.ccr = (uint32_t)value;
        break;
    case 0x04:
        if ((value & 1) && !s->gost_state.enabled) {
            s->gost_state.base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            s->gost_state.base_count = 0;
        }
        s->gost_state.enabled = (uint32_t)value;
        break;
    case 0x08:
        if (value & 1) {
            s->gost_state.base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            s->gost_state.base_count = 0;
        }
        break;
    }
    seqlock_write_end(&s->gost_lock);
}

static const MemoryRegionOps t40_gost_ops = {
    .read = t40_gost_read,
    .write = t40_gost_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

static void t40_gost_reset(void *opaque)
{
    IngenicT40State *s = opaque;

    s->gost_state.base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->gost_state.base_count = 0;
    s->gost_state.high_buf = 0;
    s->gost_state.ccr = 0;
    s->gost_state.enabled = 1;
}

/*
 * A store to an address nothing decodes completes on a T40, a load does
 * not. The T40N demo SPL (SDK 1.3.1) needs that: its skew setting hands
 * ddr_writel() absolute PHY addresses, which adds the DDRC base again, and
 * with ERL set the stores land at 0x66501400. Measured on a T40N: the SPL
 * carries on, and from U-Boot such a store neither faults nor shows up in
 * DRAM at 0x06501400.
 */
static MemTxResult t40_unmapped_read(void *opaque, hwaddr addr,
                                     uint64_t *data, unsigned size,
                                     MemTxAttrs attrs)
{
    return MEMTX_DECODE_ERROR;
}

static MemTxResult t40_unmapped_write(void *opaque, hwaddr addr,
                                      uint64_t data, unsigned size,
                                      MemTxAttrs attrs)
{
    qemu_log_mask(LOG_GUEST_ERROR, "ingenic-t40: write to unmapped 0x%08"
                  HWADDR_PRIx ", dropped\n", addr);
    return MEMTX_OK;
}

static const MemoryRegionOps t40_unmapped_ops = {
    .read_with_attrs = t40_unmapped_read,
    .write_with_attrs = t40_unmapped_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/*
 * The 256 bytes below GPIO port A read 0 and drop stores on a T40XP and a
 * T41NQ, no fault (mainline U-Boot read it and stored 0x80000000,
 * 0xffffffff and 0x5a5a5a5a at 0x18, 0x24, 0x38, 0x44); the eufy T40 SPL
 * stores there.
 */
static uint64_t t40_gap_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void t40_gap_write(void *opaque, hwaddr addr, uint64_t data,
                          unsigned size)
{
}

static const MemoryRegionOps t40_gap_ops = {
    .read = t40_gap_read,
    .write = t40_gap_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * Core OST - per-CPU clockevent timer at 0x12100000.
 * Same register layout as A1: OSTDFR compare, OSTER enable, IRQ to IP4.
 */
#define COST_FREQ       24000000ULL
#define COST_OSTCCR     0x00
#define COST_OSTER      0x04
#define COST_OSTCR      0x08
#define COST_OSTFR      0x0C
#define COST_OSTMR      0x10
#define COST_OSTDFR     0x14
#define COST_OSTCNT     0x18

/*
 * Per-CPU Core OST state. CPU0 at N_OST+0x000, CPU1 at N_OST+0x100.
 */
#define T40_MAX_CPUS 2

typedef struct {
    IngenicT40State *soc;
    int cpu_id;
} T40CostCtx;

static T40CostCtx t40_cost_ctx[T40_MAX_CPUS];

/*
 * OSTMR (masked) and OSTDFR (all ones) come out of reset as the firmware
 * found them on a T40NN, T40XP, T41NQ and T41LQ at the U-Boot prompt,
 * neither of which touches the core OST.
 */
static void t40_cost_reset(void *opaque)
{
    IngenicT40State *s = opaque;

    for (int i = 0; i < T40_MAX_CPUS; i++) {
        s->cost_state[i].base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->cost_state[i].dfr = 0xffffffff;
        s->cost_state[i].enabled = 0;
        s->cost_state[i].flag = 0;
        s->cost_state[i].mask = 1;
        if (s && s->cost_timer[i]) {
            timer_del(s->cost_timer[i]);
        }
        if (s && s->cost_irq[i]) {
            qemu_irq_lower(s->cost_irq[i]);
        }
    }
}

static void t40_cost_fire(void *opaque)
{
    T40CostCtx *ctx = opaque;
    IngenicT40State *s = ctx->soc;
    int id = ctx->cpu_id;
    s->cost_state[id].flag = 1;
    if (!s->cost_state[id].mask && s->cost_irq[id]) {
        qemu_irq_raise(s->cost_irq[id]);
    }
}

static void t40_cost_arm(IngenicT40State *s, int id)
{
    if (!s->cost_state[id].enabled || !s->cost_state[id].dfr) {
        timer_del(s->cost_timer[id]);
        return;
    }
    int64_t period_ns = (int64_t)s->cost_state[id].dfr *
                        NANOSECONDS_PER_SECOND / COST_FREQ;
    int64_t fire = s->cost_state[id].base_ns + period_ns;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (fire <= now) {
        fire = now + 1;
    }
    timer_mod(s->cost_timer[id], fire);
}

static uint64_t t40_cost_read(void *opaque, hwaddr offset, unsigned size)
{
    IngenicT40State *s = opaque;
    int id = (offset >> 8) & 1;

    switch (offset & 0xFF) {
    case COST_OSTER:
        return s->cost_state[id].enabled;
    case COST_OSTFR:
        return s->cost_state[id].flag;
    case COST_OSTMR:
        return s->cost_state[id].mask;
    case COST_OSTDFR:
        return s->cost_state[id].dfr;
    case COST_OSTCNT: {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        int64_t elapsed = now - s->cost_state[id].base_ns;
        return (uint32_t)(elapsed * COST_FREQ / NANOSECONDS_PER_SECOND);
    }
    default:
        return 0;
    }
}

static void t40_cost_write(void *opaque, hwaddr offset,
                           uint64_t value, unsigned size)
{
    IngenicT40State *s = opaque;
    int id = (offset >> 8) & 1;

    switch (offset & 0xFF) {
    case COST_OSTCCR:
        break;
    case COST_OSTER:
        if ((value & 1) && !s->cost_state[id].enabled) {
            s->cost_state[id].base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        s->cost_state[id].enabled = (uint32_t)value & 1;
        t40_cost_arm(s, id);
        break;
    case COST_OSTCR:
        if (value & 1) {
            s->cost_state[id].base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            t40_cost_arm(s, id);
        }
        break;
    case COST_OSTFR:
        if (!(value & 1)) {
            s->cost_state[id].flag = 0;
            if (s->cost_irq[id]) {
                qemu_irq_lower(s->cost_irq[id]);
            }
        }
        s->cost_state[id].base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        t40_cost_arm(s, id);
        break;
    case COST_OSTMR:
        s->cost_state[id].mask = (uint32_t)value & 1;
        /*
         * A fire during a masked window only sets the flag. Deliver it
         * on unmask, or the guest's oneshot clockevent chain breaks and
         * that CPU sleeps forever in wait-irqoff.
         */
        if (!s->cost_state[id].mask && s->cost_state[id].flag &&
            s->cost_irq[id]) {
            qemu_irq_raise(s->cost_irq[id]);
        }
        break;
    case COST_OSTDFR:
        s->cost_state[id].dfr = (uint32_t)value;
        s->cost_state[id].base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        t40_cost_arm(s, id);
        break;
    }
}

static const MemoryRegionOps t40_cost_ops = {
    .read = t40_cost_read,
    .write = t40_cost_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * eFuse, as a T40N, T40XP, T41NQ and T41LQ read with the read protocol
 * driven from U-Boot: clear the state at 0x008, latch the word index in
 * bits [26:21] of 0x000 and set bit 0, wait for bit 0 of 0x008, read
 * 0x00c. Word n is the one mirrored at 0x200 + 4n.
 */
#define T40_EFUSE_CTRL        0x000
#define T40_EFUSE_STATE       0x008
#define T40_EFUSE_DATA        0x00C
#define T40_EFUSE_SERIAL0     0x200
#define T40_EFUSE_SERIAL1     0x204
#define T40_EFUSE_SERIAL2     0x208
#define T40_EFUSE_SECURITY    0x224
#define T40_EFUSE_BOOTCFG     0x22C
#define T40_EFUSE_SUBSOCTYPE1 0x238
#define T40_EFUSE_CHIPID3     0x23C
#define T40_EFUSE_WORD19      0x24C   /* hash of 0x200-0x208; SPLs halt on 0 */
#define T40_EFUSE_SUBSOCTYPE2 0x250

static uint32_t t40_efuse_word(IngenicT40State *s, hwaddr offset)
{
    if (s->efuse_dump_words && offset >= 0x200 && !(offset & 3) &&
        (offset - 0x200) / 4 < s->efuse_dump_words) {
        return s->efuse_dump[(offset - 0x200) / 4];
    }
    switch (offset) {
    case T40_EFUSE_SERIAL0:
    case T40_EFUSE_SERIAL1:
    case T40_EFUSE_SERIAL2:
        return s->efuse_chipid[(offset - T40_EFUSE_SERIAL0) / 4];
    case T40_EFUSE_SERIAL0 + 12:    /* words 3-5 repeat the chip ID */
    case T40_EFUSE_SERIAL1 + 12:
    case T40_EFUSE_SERIAL2 + 12:
        return s->efuse_chipid[(offset - T40_EFUSE_SERIAL0 - 12) / 4];
    case T40_EFUSE_SECURITY:
        return s->efuse_security;
    case T40_EFUSE_BOOTCFG:
        return s->efuse_bootcfg;
    case T40_EFUSE_CHIPID3:
        return 0x00000000;
    case T40_EFUSE_SUBSOCTYPE1:
        return 0x00000000;
    case T40_EFUSE_WORD19:
        /*
         * The chip ID's signature, which Zeratul libimp checks (a T41NQ's
         * word reads so); libimp asks for it as word 0x93
         */
        return ingenic_efuse_chip_sign(s->efuse_chipid);
    case T40_EFUSE_SUBSOCTYPE2:
        return s->efuse_subsoctype2;
    default:
        /* Key hash at 0x280-0x29F (8 words) */
        if (offset >= 0x280 && offset < 0x2A0) {
            unsigned idx = (offset - 0x280) / 4;
            return s->efuse_keyhash[idx];
        }
        return 0;
    }
}

static uint64_t t40_efuse_read(void *opaque, hwaddr offset, unsigned size)
{
    IngenicT40State *s = opaque;

    switch (offset) {
    case T40_EFUSE_CTRL:
        return s->efuse_ctrl;
    case T40_EFUSE_STATE:
        /* Bits 15:8 show the top byte of the security word */
        return s->efuse_state | (s->efuse_security >> 16 & 0xff00);
    case T40_EFUSE_DATA:
        return s->efuse_data;
    default:
        return t40_efuse_word(s, offset);
    }
}

static void t40_efuse_write(void *opaque, hwaddr offset,
                            uint64_t value, unsigned size)
{
    IngenicT40State *s = opaque;

    switch (offset) {
    case T40_EFUSE_CTRL:
        /* Bit 0 starts a read, done at once; bit 1 would blow fuses */
        if (value & 2) {
            qemu_log_mask(LOG_UNIMP, "%s: fuse programming\n", __func__);
        }
        s->efuse_ctrl = value & 0x07e00000;
        if (value & 1) {
            s->efuse_data = t40_efuse_word(s, 0x200 + 4 *
                                           extract32(value, 21, 6));
            s->efuse_state |= 1;
        }
        break;
    case T40_EFUSE_STATE:
        /* Writing 0 clears done; nothing sets it but a read */
        s->efuse_state &= value;
        break;
    }
}

static const MemoryRegionOps t40_efuse_ops = {
    .read = t40_efuse_read,
    .write = t40_efuse_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 1, .max_access_size = 4 },
};

/* Variant table */
#define PLL_ON_EN  ((1 << 3) | (1 << 0))
#define MNOD(nf, nr, od1, od0)  (((nf) << 20) | ((nr) << 14) | \
                                 ((od1) << 11) | ((od0) << 8) | PLL_ON_EN)

/*
 * The dividers thingino's U-Boot leaves besides the PLLs and CPCCR, as read
 * back at its prompt: the DDR's, the MAC's, the SFC0's and the MSC0's, per
 * plan. The A and the other T41 grades are built with the NQ's U-Boot, the
 * ZL with the LQ's (the A on NAND has no U-Boot of its own here), as
 * thingino maps them.
 */
typedef struct {
    uint32_t ddrcdr, maccdr, sfc0cdr, msc0cdr;
} T40UbootClocks;

/* measured on a T40N: APLL 912 MPLL 1000 */
static const T40UbootClocks t40n_uboot = {
    0xa0000001, 0x60000013, 0x60000013, 0x20108008
};
/* measured on a T40XP: APLL 1008 MPLL 1200; the T40A takes it too */
static const T40UbootClocks t40xp_uboot = {
    0xa0000001, 0x60000017, 0x60000017, 0x20108009
};
/* measured on a T41NQ: APLL 1104 MPLL 1400 */
static const T40UbootClocks t41nq_uboot = {
    0xa0000001, 0x6000001b, 0x6000011b, 0x2010800a
};
/* measured on a T41LQ: APLL 1104 MPLL 1200 */
static const T40UbootClocks t41lq_uboot = {
    0xa0000001, 0x60000017, 0x60000117, 0x2010800a
};

/*
 * The PLL words and CPCCR the vendor U-Boot programs, which the CPM starts
 * from outside -bios. T41 encodes its PLLs as INGENIC_PLL_PLLREG.
 */
typedef struct {
    const char *name;
    uint32_t cpuid;
    uint32_t type2;
    uint32_t apll;
    uint32_t mpll;
    uint32_t ram_mb;
    bool has_epll;
    uint32_t l2_kib;     /* the CPUs' L2 cache, as Config2 reports it */
    uint32_t cpccr;
    IngenicPllFormat pll;
    bool t41;            /* T41 address map */
    const T40UbootClocks *uboot;
} T40Variant;

static const T40Variant t40_variants[] = {
    /*
     * The T40 and the T41 both read cpuid 0x10040003 (family 0x0040); the
     * grade is the upper half of SUBSOCTYPE2, with the codes the vendor
     * libimp names (T40 1.3.1, T41 1.2.6). Whole words as measured on a
     * T40N, T40NN, T40XP, T41NQ and T41LQ. The PLLs and CPCCR are those
     * thingino's U-Boot leaves, as a T40N (APLL 912, MPLL 1000), T40XP (1008,
     * 1200), T41NQ (1104, 1400) and T41LQ (1104, 1200) read them.
     * The lower half names the part to a Zeratul SPL, which prints "error
     * ddr_check" for one it does not know: the ZL's SPL takes 0x1111 and
     * the ZM's 0x4444, as read from their code.
     */
    { "t40n", 0x10040003, 0x11111111, MNOD(76, 1, 2, 1), MNOD(125, 1, 3, 1),
      128, true, 512, 0x9a0b5510, INGENIC_PLL_MNOD, false, &t40n_uboot },
    { "t40nn", 0x10040003, 0x88881111, MNOD(76, 1, 2, 1), MNOD(125, 1, 3, 1),
      128, true, 512, 0x9a0b5510, INGENIC_PLL_MNOD, false, &t40n_uboot },
    { "t40xp", 0x10040003, 0x77772222, MNOD(84, 1, 2, 1), MNOD(100, 1, 2, 1),
      256, true, 512, 0x9a0b5510, INGENIC_PLL_MNOD, false, &t40xp_uboot },
    { "t40a", 0x10040003, 0x44440000, MNOD(84, 1, 2, 1), MNOD(100, 1, 2, 1),
      512, true, 512, 0x9a0b5510, INGENIC_PLL_MNOD, false, &t40xp_uboot },
    /*
     * T41 family: no EPLL. The PLLs thingino's U-Boot sets per plan: APLL
     * 1104, MPLL 1400 for the NQ's and every grade built with it, 1200 for
     * the LQ's (L, LC, ZL); the RAM in package per Ingenic's version notes,
     * the A's external, 256 MiB in the vendor's bootargs
     */
    { "t41nq", 0x10040003, 0xAAAA2222, 0x05b008bd, 0x15d0889d, 128, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41lq", 0x10040003, 0x99991111, 0x05b008bd, 0x063008bd, 64, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41lq_uboot },
    { "t41zn", 0x10040003, 0x77772222, 0x05b008bd, 0x15d0889d, 128, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41xq", 0x10040003, 0x22220000, 0x05b008bd, 0x15d0889d, 256, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41zx", 0x10040003, 0x66660000, 0x05b008bd, 0x15d0889d, 256, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41n", 0x10040003, 0x11110000, 0x05b008bd, 0x15d0889d, 128, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    /*
     * The LC's grade code 0x8888 is the vendor SPL's (common/spl/spl.c of
     * the T41 U-Boot prints "Board info: T41LC" for it); the T40NN carries
     * 0x8888 too. The datasheet gives it 512 Mbit of DDR (64 MiB) and a
     * 1.0 to 1.4 GHz clock, so it takes the L's PLLs; its lower half is
     * not known and stays 0. No board here is an LC: not measured.
     */
    { "t41lc", 0x10040003, 0x88880000, 0x05b008bd, 0x063008bd, 64, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41lq_uboot },
    { "t41l", 0x10040003, 0x33330000, 0x05b008bd, 0x063008bd, 64, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41lq_uboot },
    { "t41zl", 0x10040003, 0x55551111, 0x05b008bd, 0x063008bd, 64, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41lq_uboot },
    { "t41zm", 0x10040003, 0xBBBB4444, 0x05b008bd, 0x15d0889d, 128, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41zg", 0x10040003, 0xCCCC0000, 0x05b008bd, 0x15d0889d, 256, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { "t41a", 0x10040003, 0x44440000, 0x05b008bd, 0x15d0889d, 256, false, 256,
      0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    /* Default */
    { "qemu", 0x10040003, 0xEE000000, MNOD(76, 1, 2, 1), MNOD(125, 1, 3, 1),
      256, true, 512, 0x9a0b5510, INGENIC_PLL_MNOD, false, &t40n_uboot },
    { "qemu-t41", 0x10040003, 0xEE010000, 0x05b008bd, 0x15d0889d, 256, false,
      256, 0x9a0b5520, INGENIC_PLL_PLLREG, true, &t41nq_uboot },
    { NULL, 0, 0, 0, 0, 0, false, 0 }
};

static const T40Variant *ingenic_t40_find_variant(const char *name)
{
    if (name && name[0]) {
        for (int i = 0; t40_variants[i].name; i++) {
            if (g_ascii_strcasecmp(name, t40_variants[i].name) == 0) {
                return &t40_variants[i];
            }
        }
    }
    return &t40_variants[ARRAY_SIZE(t40_variants) - 2];
}

/*
 * The default, "" or no property, is the last row; a name that is not in
 * the table is an error that lists the ones that are
 */
bool ingenic_t40_check_variant(const char *name, Error **errp)
{
    g_autoptr(GString) known = g_string_new(NULL);

    if (!name || !name[0]) {
        return true;
    }
    for (int i = 0; t40_variants[i].name; i++) {
        if (g_ascii_strcasecmp(name, t40_variants[i].name) == 0) {
            return true;
        }
        g_string_append_printf(known, "%s%s", i ? ", " : "",
                               t40_variants[i].name);
    }
    error_setg(errp, "ingenic-t40: unknown soc-variant '%s', the known ones "
               "are: %s", name, known->str);
    return false;
}

uint32_t ingenic_t40_l2_cache_size(IngenicT40State *s)
{
    return ingenic_t40_find_variant(s->soc_variant)->l2_kib * KiB;
}

bool ingenic_t40_cpu1_has_cop2(IngenicT40State *s)
{
    return ingenic_t40_find_variant(s->soc_variant)->t41;
}

const char *ingenic_t40_variant_name(IngenicT40State *s)
{
    const T40Variant *v = ingenic_t40_find_variant(s->soc_variant);

    if (!g_str_has_prefix(v->name, "qemu")) {
        return v->name;
    }
    /* their CPU IDs are the same */
    return v->t41 ? "t41" : "t40";
}

void ingenic_t40_check_ram(IngenicT40State *s, uint64_t ram_size)
{
    const T40Variant *v = ingenic_t40_find_variant(s->soc_variant);

    if (ram_size < (uint64_t)v->ram_mb * MiB) {
        warn_report("the %s has %" PRIu32 " MiB of RAM but -m gives %" PRIu64
                    " MiB: firmware built for it may not start",
                    v->name, v->ram_mb, ram_size / MiB);
    }
}

const IngenicRomGpio *ingenic_t40_rom_gpio(IngenicT40State *s)
{
    return ingenic_t40_find_variant(s->soc_variant)->t41 ? ingenic_rom_gpio_t31
                                                          : NULL;
}

Clock *ingenic_t40_cpu_clock(IngenicT40State *s)
{
    const T40Variant *v = ingenic_t40_find_variant(s->soc_variant);
    IngenicT40CpmState *cpm = &s->cpm;

    qdev_prop_set_bit(DEVICE(cpm), "has-epll", v->has_epll);
    qdev_prop_set_uint8(DEVICE(cpm), "pll-format", v->pll);
    /* The T40's three sensor clocks, CIM0CDR to CIM2CDR; the T41's one */
    qdev_prop_set_uint8(DEVICE(cpm), "cims", v->t41 ? 1 : 3);
    qdev_prop_set_bit(DEVICE(cpm), "msc-busy", v->t41);
    /* The RADIX's stop ack reads 1 on a T40N and T40XP, no stop asked */
    if (!v->t41) {
        qdev_prop_set_uint32(DEVICE(cpm), "srbc-held", 0x04000000);
    }
    cpm->regs[0x10 / 4] = v->apll;
    cpm->regs[0x14 / 4] = v->mpll;
    if (v->has_epll) {
        /* U-Boot leaves the EPLL off */
        cpm->regs[0x58 / 4] = 0x010049c0;
    }
    /*
     * The VPLL off at power-on and from the bootrom, the T40's left so by
     * U-Boot; a -kernel boot gets the T41's as its SPL sets it
     */
    {
        MachineState *ms = MACHINE(qdev_get_machine());

        if (!v->t41) {
            cpm->regs[0xE0 / 4] = 0x010049c0;
        } else if (ms->kernel_filename && !ms->firmware) {
            cpm->regs[0xE0 / 4] = 0x059008bd;
        } else {
            cpm->regs[0xE0 / 4] = 0x08105020;
        }
        /*
         * Every PLL off and DDRCDR at power-on, as the bootrom finds them and
         * leaves them for an SPL from flash (only its USB boot starts the
         * APLL, and only if it finds it off, as the T31's does): with -bios
         * and on flash boots alike; a -kernel boot gets the variant's
         */
        if (!(ms->kernel_filename && !ms->firmware)) {
            cpm->regs[0x2c / 4] = 0x40000000;           /* DDRCDR */
            cpm->regs[0x10 / 4] = v->t41 ? 0x08105020 : 0x010049c0;
            cpm->regs[0x14 / 4] = v->t41 ? 0x08105020 : 0x010049c0;
            if (v->has_epll) {
                cpm->regs[0x58 / 4] = v->t41 ? 0x08105020 : 0x010049c0;
            }
        }
    }
    /* The T41's DDR, ISP and EL200 dividers are four bits, as a T41NQ reads */
    if (v->t41) {
        static const uint32_t t41[] = { 0x2c, 0xff00000f, 0x80, 0xff00000f,
                                        0xa8, 0xff00000f, 0xac, 0xff00000f,
                                        0xbc, 0xff00000f };
        QList *l = qlist_new();

        for (int i = 0; i < ARRAY_SIZE(t41); i++) {
            qlist_append_int(l, t41[i]);
        }
        qdev_prop_set_array(DEVICE(cpm), "wmasks", l);
    }
    /* CLKGR, CLKGR1 as the bootrom leaves them, read in USB boot */
    cpm->regs[0x20 / 4] = v->t41 ? 0x1f9fffc4 : 0x1fdfff80;
    cpm->regs[0x28 / 4] = v->t41 ? 0x000263ff : 0x000033ff;
    /* OSC_CTRL, as a T40XP and a T41LQ read it */
    cpm->regs[0x8c / 4] = v->t41 ? 0x8c : 0x06;
    if (v->t41) {
        /* SFC0CDR, SFC1CDR: bits 9:8 read 1, which Zeratul SPLs require */
        cpm->regs[0x60 / 4] = 0x00000100;
        cpm->regs[0x7c / 4] = 0x00000100;
    }
    /* With CPCCR still 0, the bootrom and an SPL from flash run from EXTCLK */
    if (MACHINE(qdev_get_machine())->kernel_filename &&
        !MACHINE(qdev_get_machine())->firmware) {
        cpm->regs[0x00 / 4] = v->cpccr;
        cpm->regs[0x2c / 4] = v->uboot->ddrcdr;
        cpm->regs[0x54 / 4] = v->uboot->maccdr;
        cpm->regs[0x60 / 4] = v->uboot->sfc0cdr;
        cpm->regs[0x68 / 4] = v->uboot->msc0cdr;
        /* U-Boot opens UART1's gate, and no other, on a T40XP and T41LQ */
        cpm->regs[0x20 / 4] &= ~(1u << 15);
    }
    memcpy(cpm->boot_regs, cpm->regs, sizeof(cpm->regs));
    cpm->boot_saved = true;
    return ingenic_t40_cpm_cpu_clock(cpm);
}

/* T40/T41 physical memory map */
const hwaddr ingenic_t40_memmap[] = {
    /* APB bus */
    [INGENIC_T40_DEV_CPM]        = 0x10000000,
    [INGENIC_T40_DEV_INTC]       = 0x10001000,
    [INGENIC_T40_DEV_TCU]        = 0x10002000,
    [INGENIC_T40_DEV_RTC]        = 0x132a0000,
    [INGENIC_T40_DEV_GPIO]       = 0x10010000,
    [INGENIC_T40_DEV_UART0]      = 0x10030000,
    [INGENIC_T40_DEV_UART1]      = 0x10031000,
    [INGENIC_T40_DEV_UART2]      = 0x10032000,
    [INGENIC_T40_DEV_UART3]      = 0x10033000,
    [INGENIC_T40_DEV_SSI_SLV]    = 0x10040000,
    [INGENIC_T40_DEV_SSI0]       = 0x10043000,
    [INGENIC_T40_DEV_I2C0]       = 0x10050000,
    [INGENIC_T40_DEV_I2C1]       = 0x10051000,
    [INGENIC_T40_DEV_I2C2]       = 0x10052000,
    [INGENIC_T40_DEV_I2C3]       = 0x10053000,
    [INGENIC_T40_DEV_USBPHY]     = 0x10060000,
    [INGENIC_T40_DEV_SADC]       = 0x10070000,
    [INGENIC_T40_DEV_DMIC]       = 0x10034000,
    [INGENIC_T40_DEV_MIPI_PHY]   = 0x10022000,
    [INGENIC_T40_DEV_MIPI]       = 0x10023000,

    /* Core region */
    [INGENIC_T40_DEV_G_OST]      = 0x12000000,
    [INGENIC_T40_DEV_N_OST]      = 0x12100000,
    [INGENIC_T40_DEV_CCU]        = 0x12200000,
    [INGENIC_T40_DEV_INTCN]      = 0x12300000,
    [INGENIC_T40_DEV_SRAM]       = 0x12400000,
    [INGENIC_T40_DEV_NNDMA]      = 0x12500000,
    [INGENIC_T40_DEV_RISCV]      = 0x12210000,

    /* AHB bus */
    [INGENIC_T40_DEV_HARB0]      = 0x13000000,
    [INGENIC_T40_DEV_DDR_PHY]    = 0x13011000,
    [INGENIC_T40_DEV_DDRC]       = 0x134f0000,
    [INGENIC_T40_DEV_LCDC]       = 0x13050000,
    [INGENIC_T40_DEV_MSC0]       = 0x13060000,
    [INGENIC_T40_DEV_MSC1]       = 0x13070000,
    [INGENIC_T40_DEV_IPU]        = 0x13080000,
    [INGENIC_T40_DEV_BSCALER]    = 0x13090000,
    [INGENIC_T40_DEV_MONITOR]    = 0x130a0000,
    [INGENIC_T40_DEV_I2D]        = 0x130b0000,
    [INGENIC_T40_DEV_VO]         = 0x130c0000,
    [INGENIC_T40_DEV_DRAWBOX]    = 0x130d0000,
    [INGENIC_T40_DEV_RADIX]      = 0x13100000,
    [INGENIC_T40_DEV_EL150]      = 0x13200000,
    [INGENIC_T40_DEV_ISP]        = 0x13300000,
    [INGENIC_T40_DEV_NEMC]       = 0x13410000,
    [INGENIC_T40_DEV_PDMA]       = 0x13420000,
    [INGENIC_T40_DEV_AES]        = 0x13430000,
    [INGENIC_T40_DEV_SFC]        = 0x13440000,
    [INGENIC_T40_DEV_GMAC]       = 0x134b0000,
    [INGENIC_T40_DEV_RSA]        = 0x134c0000,
    [INGENIC_T40_DEV_HASH]       = 0x13480000,
    [INGENIC_T40_DEV_OTG]        = 0x13500000,
    [INGENIC_T40_DEV_EFUSE]      = 0x13540000,

    /* Memory */
    [INGENIC_T40_DEV_SDRAM]      = 0x00000000,
};

typedef struct {
    const char *name;
    hwaddr base;
    hwaddr size;
} T40Unimp;

/* Address windows as the vendor kernels' soc/base.h and device trees say */
static const T40Unimp ingenic_t40_unimp[] = {
    { "ingenic-t40-aic",       0x10020000, 4 * KiB },
    { "ingenic-t40-codec",     0x10021000, 4 * KiB },
    { "ingenic-t40-ipu",       0x13080000, 64 * KiB },
    { "ingenic-t40-isp",       0x13300000, 1024 * KiB },
    /* HASH and RSA are real device models */
};

static const T40Unimp ingenic_t40_only_unimp[] = {
    { "ingenic-t40-dmic",      0x10034000, 4 * KiB },
    { "ingenic-t40-ldc",       0x13040000, 4 * KiB },
};

static const T40Unimp ingenic_t41_only_unimp[] = {
    /* RISCV_BASE: SRAM-like noise that differs each power-up on a T41NQ */
    { "ingenic-t41-riscv-base", 0x12210000, 64 * KiB },
    { "ingenic-t41-lepccu",    0x12a00000, 64 * KiB },
    { "ingenic-t41-ivdc",      0x13200000, 512 * KiB },
    { "ingenic-t41-dmic",      0x134d0000, 64 * KiB },
};

static void ingenic_t40_init(Object *obj)
{
    IngenicT40State *s = INGENIC_T40(obj);

    s->memmap = ingenic_t40_memmap;

    object_initialize_child(obj, "cpm", &s->cpm, TYPE_INGENIC_T40_CPM);
    object_initialize_child(obj, "ddrc", &s->ddrc, TYPE_INGENIC_DDRC);
    object_initialize_child(obj, "sfc", &s->sfc, TYPE_INGENIC_A1_SFC);
    object_initialize_child(obj, "sfc1", &s->sfc1, TYPE_INGENIC_A1_SFC);
    object_initialize_child(obj, "gmac", &s->gmac, TYPE_INGENIC_GMAC);
    object_initialize_child(obj, "tcu", &s->tcu, TYPE_INGENIC_TCU);
    object_initialize_child(obj, "dtrng", &s->dtrng, TYPE_INGENIC_DTRNG);
    object_initialize_child(obj, "drawbox", &s->drawbox, TYPE_INGENIC_DRAWBOX);
    object_initialize_child(obj, "i2d", &s->i2d, TYPE_INGENIC_I2D);
    object_initialize_child(obj, "ldc", &s->ldc, TYPE_INGENIC_LDC);
    object_initialize_child(obj, "usbphy", &s->usbphy, TYPE_INGENIC_USBPHY);
    object_initialize_child(obj, "dphy", &s->dphy, TYPE_INGENIC_DPHY);
    object_initialize_child(obj, "pwm", &s->pwm, TYPE_INGENIC_PWM);
    object_initialize_child(obj, "vo", &s->vo, TYPE_INGENIC_VO);
    object_initialize_child(obj, "l2sram", &s->l2sram,
                            TYPE_INGENIC_XBURST2_SRAM);
    object_initialize_child(obj, "nna", &s->nna, TYPE_INGENIC_NNA);
    object_initialize_child(obj, "aip", &s->aip, TYPE_INGENIC_AIP);
    object_initialize_child(obj, "jpeg", &s->jpeg, TYPE_INGENIC_T41_HELIX);
    object_initialize_child(obj, "rtc", &s->rtc, TYPE_INGENIC_RTC);
    object_initialize_child(obj, "gpio", &s->gpio, TYPE_INGENIC_GPIO);
    object_initialize_child(obj, "sadc", &s->sadc, TYPE_INGENIC_SADC);
    object_initialize_child(obj, "intc", &s->intc, TYPE_INGENIC_INTC);
    object_initialize_child(obj, "ccu", &s->ccu, TYPE_INGENIC_XBURST2_CCU);
    object_initialize_child(obj, "riscv", &s->riscv, TYPE_INGENIC_RISCV);
    object_initialize_child(obj, "i2c0", &s->i2c[0], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "i2c1", &s->i2c[1], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "i2c2", &s->i2c[2], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "i2c3", &s->i2c[3], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "ssi0", &s->ssi[0], TYPE_INGENIC_SSI);
    object_initialize_child(obj, "ssi1", &s->ssi[1], TYPE_INGENIC_SSI);
    object_initialize_child(obj, "aes", &s->aes, TYPE_INGENIC_AES);
    object_initialize_child(obj, "des", &s->des, TYPE_INGENIC_DES);
    object_initialize_child(obj, "sdhci0", &s->sdhci[0], TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "sdhci1", &s->sdhci[1], TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "dwc2", &s->dwc2, TYPE_DWC2_USB);
    object_initialize_child(obj, "pdma", &s->pdma, TYPE_INGENIC_PDMA);
    object_initialize_child(obj, "hash", &s->hash, TYPE_INGENIC_HASH);
    object_initialize_child(obj, "rsa", &s->rsa, TYPE_INGENIC_RSA);
    object_initialize_child(obj, "lzma0", &s->lzma[0], TYPE_INGENIC_LZMA);
    object_initialize_child(obj, "lzma1", &s->lzma[1], TYPE_INGENIC_LZMA);
    object_initialize_child(obj, "bscaler", &s->bscaler, TYPE_INGENIC_BSCALER);
    object_initialize_child(obj, "aic", &s->aic, TYPE_INGENIC_AIC);
    object_initialize_child(obj, "dmic", &s->dmic, TYPE_INGENIC_DMIC);
    object_initialize_child(obj, "as-dmic", &s->as_dmic, TYPE_INGENIC_AS_DMIC);
    object_initialize_child(obj, "ipu", &s->ipu, TYPE_INGENIC_IPU);
    object_property_add_const_link(OBJECT(&s->dwc2), "dma-mr",
                                   OBJECT(get_system_memory()));
}

/*
 * The SFCs' DMA sees the low window of memory as the SPL's while the boot
 * SRAM alias is armed: the SPL runs from cache lines that take its DMA
 * writes there, which a T41 Zeratul SPL relies on to read its rootfs
 * header into its own data. Uncached CPU accesses still reach DRAM.
 */
static hwaddr t40_boot_window_addr(IngenicT40State *s, hwaddr addr)
{
    return addr < s->cpu[0]->env.sram_alias_size ?
           s->memmap[INGENIC_T40_DEV_SRAM] + addr : addr;
}

static MemTxResult t40_boot_window_read(void *opaque, hwaddr addr,
                                        uint64_t *data, unsigned size,
                                        MemTxAttrs attrs)
{
    uint8_t buf[8];
    MemTxResult r = address_space_read(&address_space_memory,
                                       t40_boot_window_addr(opaque, addr),
                                       attrs, buf, size);

    *data = ldn_le_p(buf, size);
    return r;
}

static MemTxResult t40_boot_window_write(void *opaque, hwaddr addr,
                                         uint64_t data, unsigned size,
                                         MemTxAttrs attrs)
{
    uint8_t buf[8];

    stn_le_p(buf, size, data);
    return address_space_write(&address_space_memory,
                               t40_boot_window_addr(opaque, addr),
                               attrs, buf, size);
}

static const MemoryRegionOps t40_boot_window_ops = {
    .read_with_attrs = t40_boot_window_read,
    .write_with_attrs = t40_boot_window_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

/* MSCR: the L2's share of the SRAM, in each core's Config2 and the window */
static void ingenic_t40_mscr_changed(void *opaque, uint32_t mscr)
{
    IngenicT40State *s = opaque;

    ingenic_xburst2_l2_split(s->cpu, s->num_cpus, &s->l2sram, mscr);
}

static void ingenic_t40_realize(DeviceState *dev, Error **errp)
{
    IngenicT40State *s = INGENIC_T40(dev);
    bool t41;

    if (!ingenic_t40_check_variant(s->soc_variant, errp)) {
        return;
    }
    t41 = ingenic_t40_find_variant(s->soc_variant)->t41;

    /* The model's chip ID unless given; a dump overrides every word */
    s->efuse_chipid[0] = 0x40401234;
    s->efuse_chipid[1] = 0x56780000;
    s->efuse_chipid[2] = 0x12100080;
    if (s->efuse_chipid_hex &&
        !ingenic_efuse_parse_id(s->efuse_chipid_hex, s->efuse_chipid, errp)) {
        return;
    }
    if (s->efuse_file &&
        !ingenic_efuse_load(s->efuse_file, s->efuse_dump,
                            ARRAY_SIZE(s->efuse_dump), &s->efuse_dump_words,
                            errp)) {
        return;
    }
    unsigned i;

    {
        const T40Variant *v = ingenic_t40_find_variant(s->soc_variant);
        s->efuse_subsoctype2 = s->efuse_subsoctype2_prop >= 0 ?
                               s->efuse_subsoctype2_prop : v->type2;
        s->harb0_cpuid = v->cpuid;
        s->variant = v;
        /*
         * As a T40N, T40XP, T41NQ and T41LQ read them: the bootrom stays
         * off the UART with bit 14 of the boot config set
         */
        if (!s->efuse_security && !v->t41) {
            s->efuse_security = 0x01010000;
        }
        if (!s->efuse_bootcfg) {
            s->efuse_bootcfg = 0x00004000;
        }
        /* As the bootrom leaves it, after its own reads */
        s->efuse_state = 1;
    }
    /* The key hash at 0x280, eight words, as the bootrom compares them */
    if (s->efuse_keyhash_hex) {
        if (strlen(s->efuse_keyhash_hex) != 64 ||
            strspn(s->efuse_keyhash_hex, "0123456789abcdefABCDEF") != 64) {
            error_setg(errp, "efuse-keyhash: 64 hex digits, not '%s'",
                       s->efuse_keyhash_hex);
            return;
        }
        for (i = 0; i < 8; i++) {
            char word[9];
            unsigned long v;

            memcpy(word, s->efuse_keyhash_hex + i * 8, 8);
            word[8] = 0;
            qemu_strtoul(word, NULL, 16, &v);
            s->efuse_keyhash[i] = v;
        }
    }

    /* CPM */
    sysbus_realize(SYS_BUS_DEVICE(&s->cpm), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpm), 0,
                    s->memmap[INGENIC_T40_DEV_CPM]);

    /* DDR controller, PHY, the APB page over its second half, DDRC1 */
    qdev_prop_set_string(DEVICE(&s->ddrc), "apb",
        ingenic_t40_find_variant(s->soc_variant)->t41 ? "t41" : "t40");
    sysbus_realize(SYS_BUS_DEVICE(&s->ddrc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 0,
                    s->memmap[INGENIC_T40_DEV_DDRC]);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 1,
                    s->memmap[INGENIC_T40_DEV_DDR_PHY]);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->ddrc), 2, 0x13012000, 1);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 3, 0x13010000);

    memory_region_init(&s->sfc_dma, OBJECT(s), "sfc-dma", UINT64_MAX);
    memory_region_init_alias(&s->sfc_dma_sys, OBJECT(s), "sfc-dma-system",
                             get_system_memory(), 0, UINT64_MAX);
    memory_region_add_subregion(&s->sfc_dma, 0, &s->sfc_dma_sys);
    memory_region_init_io(&s->boot_window, OBJECT(s), &t40_boot_window_ops,
                          s, "sfc-dma-boot-window", INGENIC_T40_SRAM_SIZE);
    memory_region_add_subregion_overlap(&s->sfc_dma, 0, &s->boot_window, 1);
    object_property_set_link(OBJECT(&s->sfc), "dma-memory",
                             OBJECT(&s->sfc_dma), &error_abort);
    object_property_set_link(OBJECT(&s->sfc1), "dma-memory",
                             OBJECT(&s->sfc_dma), &error_abort);

    /* SFC V2 (same IP as A1), IRQ -> INTC source 7 */
    sysbus_realize(SYS_BUS_DEVICE(&s->sfc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sfc), 0,
                    s->memmap[INGENIC_T40_DEV_SFC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sfc), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 7));

    /* T41 SFC1: the flash given as -drive if=mtd,index=1; IRQ -> 19 */
    qdev_prop_set_uint8(DEVICE(&s->sfc1), "unit", 1);
    sysbus_realize(SYS_BUS_DEVICE(&s->sfc1), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->sfc1), 0, 0x13450000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->sfc1), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 19));
    }

    /*
     * Synopsys GMAC (same IP as T31). Bind it to the host network
     * backend: a -nic via qemu_configure_nic_device, otherwise a bare
     * -netdev id=n0 (the convention used by this board's run scripts).
     */
    qdev_prop_set_uint32(DEVICE(&s->gmac), "hw-feature", 0x490d0935);
    if (!qemu_configure_nic_device(DEVICE(&s->gmac), true, NULL)) {
        NetClientState *nc = qemu_find_netdev("n0");
        if (nc) {
            qdev_prop_set_netdev(DEVICE(&s->gmac), "netdev", nc);
        }
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->gmac), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gmac), 0,
                    s->memmap[INGENIC_T40_DEV_GMAC]);
    /* GMAC IRQ -> INTC source 55 (IRQ_GMAC0 = 32 + 23, bank 1 bit 23) */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->gmac), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 55));
    qdev_connect_gpio_out_named(DEVICE(&s->gmac), "speed-100", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->cpm),
                                                       "mac-speed", 0));

    /*
     * TCU - 8 timer/PWM channels + the global registers + the embedded
     * OST, all on one page. The watchdog overlaps the low 16 bytes at
     * higher priority. IRQ -> INTC source 27.
     */
    if (t41) {
        /* As a T41LQ reads TMR (and TSR, bit 23 and the divisors) */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "flags", 0x01ff80ff);
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tdfr-reset", 0);
        /*
         * a T41NQ's is reset as soon as TDR is written below its count, its
         * clear lands at the next count, as a T32's
         */
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-reset-above", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-clear-at-tick", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-tdr-resumes", true);
        /* a T41NQ's channels count only with TCSR's extra enable bits */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tcsr-mask", 0x00fffffc);
        qdev_prop_set_bit(DEVICE(&s->tcu), "tcsr-gated", true);
        /* and stand at 0xffff with TCSR bit 23 */
        qdev_prop_set_bit(DEVICE(&s->tcu), "chn-hold", true);
        /* and drop a write to TCNT while its channel is stopped */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "stop-drops", 0x4);
    } else if (!strcmp(ingenic_t40_find_variant(s->soc_variant)->name,
                       "t40xp")) {
        /* a T40XP's TCSR holds bits 0 to 9 and 11, and bit 11 stops it */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tcsr-mask", 0x00000bff);
        qdev_prop_set_bit(DEVICE(&s->tcu), "tcsr-bit11-stops", true);
        /* and drops every write to a stopped channel */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "stop-drops", 0xf);
    }
    /*
     * TSR out of reset has only WDTS set: read at a U-Boot prompt after two
     * cold boots on a T40XP, a T41NQ and a T41LQ. The
     * T40N is unmeasured and keeps 0.
     */
    if (t41 || !strcmp(ingenic_t40_find_variant(s->soc_variant)->name,
                       "t40xp")) {
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tsr-reset", 1u << 16);
    }
    /* a T40N's and T41NQ's watchdog counts on with TCER clear */
    qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-tcer-runs", true);
    sysbus_realize(SYS_BUS_DEVICE(&s->tcu), &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(&s->tcu), "wdt-reset", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->cpm),
                                                       "wdt-reset", 0));
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->tcu), 0,
                    s->memmap[INGENIC_T40_DEV_TCU]);
    /*
     * The T40 kernel chains the channel demux from tcu_int2 (INTC 25,
     * IRQ_TCU2) alone, as a T31's does; the T41 kernel's DT names tcu_int0
     * (INTC 27). Not measured on a T40.
     */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->tcu), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), t41 ? 27 : 25));

    /* DRAW_BOX, IRQ -> INTC source 42 (IRQ_DRAW_BOX, 32 + 10) */
    sysbus_realize(SYS_BUS_DEVICE(&s->drawbox), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->drawbox), 0,
                    s->memmap[INGENIC_T40_DEV_DRAWBOX]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->drawbox), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 42));

    /* I2D, IRQ -> INTC source 45 (IRQ_I2D, 32 + 13) */
    sysbus_realize(SYS_BUS_DEVICE(&s->i2d), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2d), 0, s->memmap[INGENIC_T40_DEV_I2D]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2d), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 45));

    /* The T41's LDC (IRQ_LDC, INTC 35), the T32's engine */
    qdev_prop_set_string(DEVICE(&s->ldc), "model", "t41");
    sysbus_realize(SYS_BUS_DEVICE(&s->ldc), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ldc), 0, 0x13040000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->ldc), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 35));
    }

    qdev_prop_set_string(DEVICE(&s->usbphy), "model", t41 ? "t41" : "t40");
    sysbus_realize(SYS_BUS_DEVICE(&s->usbphy), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->usbphy), 0,
                    s->memmap[INGENIC_T40_DEV_USBPHY]);

    /* The bus monitor; the T40's AXI arbiters (a T41NQ's read 0) */
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "monitor-gate", 0,
        qdev_get_gpio_in_named(
            ingenic_busregs_create(t41 ? "monitor-t41" : "monitor-t40",
                                   0x130a0000, 0), "gate", 0));
    ingenic_busregs_create(t41 ? "harb2-t41" : "harb2-t40", 0x13400000, 0);
    ingenic_busregs_create("ssi-slv", 0x10040000, 0);
    if (t41) {
        /* Reads 0 and drops writes on a T41NQ */
        ingenic_busregs_create("zero4k", 0x10004000, 0);
    } else {
        /* Reads 0 and drops writes on a T40NN */
        ingenic_busregs_create("zero4k", 0x10003000, 0);
        ingenic_busregs_create("zero4k", 0x10004000, 0);
        ingenic_busregs_create("zero64k", 0x12210000, 0);
        ingenic_busregs_create("zero64k", 0x12700000, 0);
    }
    ingenic_nemc_create(s->memmap[INGENIC_T40_DEV_NEMC]);
    if (!t41) {
        ingenic_busregs_create("axiarb1-t40", 0x13013000, 0);
        ingenic_busregs_create("axiarb2-t40", 0x13014000, 0);
    } else {
        ingenic_busregs_create("zero4k", 0x13013000, 0);
        ingenic_busregs_create("zero4k", 0x13014000, 0);
    }

    /* The D-PHY, held in reset by the CSI host's DPHY_RSTZ (below) */
    qdev_prop_set_string(DEVICE(&s->dphy), "model", t41 ? "t41" : "t40");
    sysbus_realize(SYS_BUS_DEVICE(&s->dphy), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dphy), 0,
                    s->memmap[INGENIC_T40_DEV_MIPI_PHY]);

    /* DTRNG - true random number generator, IRQ -> INTC source 34 */
    sysbus_realize(SYS_BUS_DEVICE(&s->dtrng), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dtrng), 0, 0x10072000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dtrng), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 34));

    /* VO, IRQ -> INTC source 43 (IRQ_VO, 32 + 11); the T41's is newer */
    qdev_prop_set_bit(DEVICE(&s->vo), "t41", t41);
    qdev_connect_clock_in(DEVICE(&s->vo), "clk",
                          qdev_get_clock_out(DEVICE(&s->cpm), "vo-clk"));
    sysbus_realize(SYS_BUS_DEVICE(&s->vo), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->vo), 0, s->memmap[INGENIC_T40_DEV_VO]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vo), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 43));

    /*
     * The LCD controller, IRQ -> INTC source 20 (IRQ_LCD), its pixel clock
     * LPCDR and its gate CLKGR bit 24: the T40's DPU, the T41's LCDC tiny;
     * "lcd" names its console
     */
    {
        SysBusDevice *lcd;

        if (t41) {
            object_initialize_child(OBJECT(s), "lcdc", &s->lcdc,
                                    TYPE_INGENIC_LCDC);
            lcd = SYS_BUS_DEVICE(&s->lcdc);
        } else {
            object_initialize_child(OBJECT(s), "dpu", &s->dpu,
                                    TYPE_INGENIC_DPU);
            lcd = SYS_BUS_DEVICE(&s->dpu);
        }
        DEVICE(lcd)->id = g_strdup("lcd");
        qdev_connect_clock_in(DEVICE(lcd), "clk",
                              qdev_get_clock_out(DEVICE(&s->cpm), "lcd-clk"));
        sysbus_realize(lcd, &error_fatal);
        sysbus_mmio_map(lcd, 0, s->memmap[INGENIC_T40_DEV_LCDC]);
        sysbus_connect_irq(lcd, 0, qdev_get_gpio_in(DEVICE(&s->intc), 20));
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "lcd-gate", 0,
                                    qdev_get_gpio_in_named(DEVICE(lcd),
                                                           "gate", 0));
    }

    /*
     * The SRAM the L2 cache shares with the NNA (1 MiB on a T40, 512 KiB
     * on a T41), split by CCU MSCR; the SPL parks CPU1 on a stub it
     * copies to 0x12660000, in it. Then the NNA: NNDMA and its
     * descriptors at 0x12500000, and MXU3's NN instructions.
     */
    qdev_prop_set_uint32(DEVICE(&s->l2sram), "size", t41 ? 512 * KiB : 1 * MiB);
    sysbus_realize(SYS_BUS_DEVICE(&s->l2sram), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->l2sram), 0, INGENIC_XBURST2_SRAM_BASE);
    object_property_set_link(OBJECT(&s->nna), "sram", OBJECT(&s->l2sram),
                             &error_abort);
    if (!t41) {
        qdev_prop_set_uint64(DEVICE(&s->nna), "desc-mask",
                             0xfff03fffffffffc7ULL);
        qdev_prop_set_bit(DEVICE(&s->nna), "t40", true);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->nna), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->nna), 0, 0x12500000);
    /*
     * A T41NQ's core 1 takes Reserved Instruction on every NN instruction
     * (NNRWR, NNRRD, NNDWR, NNDRD, NNMAC, NNCMD) while the rest of MXU3
     * runs there; under thingino's kernel a T40XP's core 1 refuses all of
     * MXU3, so which of the two its NN instructions do is not known
     */
    for (i = 0; i < s->num_cpus; i++) {
        if (t41 && i) {
            continue;
        }
        s->cpu[i]->nna_op = ingenic_nna_op;
        s->cpu[i]->nna_opaque = &s->nna;
    }

    /* T41 AIP: T, F and P -> INTC sources 40, 39 and 38 (IRQ_AIP0-2) */
    sysbus_realize(SYS_BUS_DEVICE(&s->aip), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->aip), 0, 0x12b00000);
        for (i = 0; i < INGENIC_AIP_UNITS; i++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->aip), i,
                               qdev_get_gpio_in(DEVICE(&s->intc), 40 - i));
        }
    }

    /* PWM controller, T41 only: IRQ -> INTC source 63 */
    qdev_connect_clock_in(DEVICE(&s->pwm), "clk",
                          qdev_get_clock_out(DEVICE(&s->cpm), "pwm-clk"));
    sysbus_realize(SYS_BUS_DEVICE(&s->pwm), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->pwm), 0, 0x13460000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->pwm), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 63));
    }

    /*
     * The T41's RTC at 0x10003000, IRQ -> INTC source 3, WKUPPINCR as a
     * T41NQ and T41LQ read it. The T40 has none to see: a T40XP and a T40NN
     * read 0 at 0x10003000 and at its kernel's RTC_IOBASE (0x132a0000),
     * and bind no RTC driver.
     */
    if (t41) {
        qdev_prop_set_uint32(DEVICE(&s->rtc), "wkuppincr", 0x00a30064);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->rtc), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->rtc), 0, 0x10003000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->rtc), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 3));
    }

    /*
     * GPIO: four ports 0x1000 apart (the driver's PxOFFSET; the device
     * tree's regs-offset of 0x100 goes unused), port N interrupting on
     * INTC 17 - N
     */
    qdev_prop_set_uint32(DEVICE(&s->gpio), "nr-ports", 4);
    qdev_prop_set_string(DEVICE(&s->gpio), "family",
                         ingenic_t40_find_variant(s->soc_variant)->t41 ?
                         "t41" : "t40");
    sysbus_realize(SYS_BUS_DEVICE(&s->gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gpio), 0,
                    s->memmap[INGENIC_T40_DEV_GPIO]);
    /* The T41 has no PWM in its timer unit; the T40 has no PWM block */
    if (t41) {
        ingenic_gpio_set_pwm(&s->gpio, ingenic_pwm_level, &s->pwm);
    } else {
        ingenic_gpio_set_pwm(&s->gpio, ingenic_tcu_pwm_level, &s->tcu);
    }

    /* INTC - one register window per core, and the APB one */
    qdev_prop_set_uint32(DEVICE(&s->intc), "num-cpus", s->num_cpus);
    qdev_prop_set_bit(DEVICE(&s->intc), "apb-window", true);
    sysbus_realize(SYS_BUS_DEVICE(&s->intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->intc), 0,
                    s->memmap[INGENIC_T40_DEV_INTCN]);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->intc), 1,
                    s->memmap[INGENIC_T40_DEV_INTC]);
    for (unsigned n = 0; n < 4; n++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->gpio), n,
                           qdev_get_gpio_in(DEVICE(&s->intc), 17 - n));
    }

    sysbus_realize(SYS_BUS_DEVICE(&s->sadc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sadc), 0, 0x10070000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sadc), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 18));

    /* I2C: four channels on the T40, three on the T41; IRQ 60 down */
    for (i = 0; i < 4; i++) {
        sysbus_realize(SYS_BUS_DEVICE(&s->i2c[i]), &error_fatal);
        if (t41 && i == 3) {
            break;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                        s->memmap[INGENIC_T40_DEV_I2C0] + i * 0x1000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 60 - i));
    }
    /*
     * I2C0's pads are PA12 (SDA) and PA13 (SCL), as on the T31, and
     * vendor factory sensor probes bit-bang them as GPIOs.
     */
    qdev_connect_gpio_out_named(DEVICE(&s->gpio), "pad", 12,
                                qdev_get_gpio_in_named(DEVICE(&s->i2c[0]),
                                                       "pads",
                                                       BITBANG_I2C_SDA));
    qdev_connect_gpio_out_named(DEVICE(&s->gpio), "pad", 13,
                                qdev_get_gpio_in_named(DEVICE(&s->i2c[0]),
                                                       "pads",
                                                       BITBANG_I2C_SCL));
    if (!ingenic_gmac_wire_phy_reset(&s->gmac, DEVICE(&s->gpio),
                                     s->gpio.nr_ports * 32, errp)) {
        return;
    }
    qdev_connect_gpio_out_named(DEVICE(&s->i2c[0]), "sda", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->gpio),
                                                       "pull", 12));
    /*
     * A T41's I2C1 on PC19 (SDA) and PC20 (SCL): the RISC-V core of a
     * eufy T8160C bit-bangs its OPT3001 there
     */
    if (t41) {
        qdev_connect_gpio_out_named(DEVICE(&s->gpio), "pad", 83,
                                    qdev_get_gpio_in_named(DEVICE(&s->i2c[1]),
                                                           "pads",
                                                           BITBANG_I2C_SDA));
        qdev_connect_gpio_out_named(DEVICE(&s->gpio), "pad", 84,
                                    qdev_get_gpio_in_named(DEVICE(&s->i2c[1]),
                                                           "pads",
                                                           BITBANG_I2C_SCL));
        qdev_connect_gpio_out_named(DEVICE(&s->i2c[1]), "sda", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->gpio),
                                                           "pull", 83));
    }

    /* AES = IRQ 23; DES has no interrupt */
    sysbus_realize(SYS_BUS_DEVICE(&s->aes), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->aes), 0, s->memmap[INGENIC_T40_DEV_AES]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->aes), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 23));
    sysbus_realize(SYS_BUS_DEVICE(&s->des), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->des), 0, 0x10061000);

    /* SSI0 = IRQ 9, SSI1 = IRQ 8 */
    for (i = 0; i < 2; i++) {
        DeviceState *d = DEVICE(&s->ssi[i]);

        qdev_prop_set_string(d, "bus-name", i ? "ssi1" : "ssi0");
        qdev_prop_set_bit(d, "dreq-status", t41);
        qdev_prop_set_bit(d, "spcnt", true);
        sysbus_realize(SYS_BUS_DEVICE(d), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(d), 0,
                        s->memmap[INGENIC_T40_DEV_SSI0] + i * 0x1000);
        sysbus_connect_irq(SYS_BUS_DEVICE(d), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 9 - i));
    }

    /*
     * MSC0/MSC1: standard SDHCI blocks, which the bootrom drives too;
     * IRQ -> INTC source 37 (MSC0), 36 (MSC1)
     */
    for (i = 0; i < 2; i++) {
        g_autofree char *name = g_strdup_printf("msc%d", i);

        object_property_set_uint(OBJECT(&s->sdhci[i]),
                                 "sd-spec-version", 3, &error_abort);
        /* The 4.4 drivers read write-protect inverted */
        object_property_set_bool(OBJECT(&s->sdhci[i]),
                                 "wp-inverted", true, &error_abort);
        /*
         * No pin carries the controller's card-detect input: both slots
         * read a card from power-on, as a T40XP, T41LQ and T32LQ do, and
         * only the board's card-detect GPIO follows the card
         */
        object_property_set_bool(OBJECT(&s->sdhci[i]),
                                 "cd-tied", true, &error_abort);
        /* no kernel has a DMA buffer in the exception vectors' page */
        object_property_set_uint(OBJECT(&s->sdhci[i]), "dma-floor",
                                 0x1000, &error_abort);
        /*
         * As the parts read them: a DesignWare MSHC of SDHCI 4.20, with
         * SDMA, ADMA2 and the UHS modes. The kernels replace the caps
         */
        object_property_set_uint(OBJECT(&s->sdhci[i]), "capareg",
                                 0x080020772769fa98ULL, &error_abort);
        object_property_set_uint(OBJECT(&s->sdhci[i]), "preset-lo",
                                 0x00040002000401f4ULL, &error_abort);
        object_property_set_uint(OBJECT(&s->sdhci[i]), "preset-hi",
                                 0x0002000000010002ULL, &error_abort);
        object_property_set_uint(OBJECT(&s->sdhci[i]), "host-version",
                                 0x0005, &error_abort);
        object_property_set_str(OBJECT(&s->sdhci[i]), "bus-name", name,
                                &error_abort);
        sysbus_realize(SYS_BUS_DEVICE(&s->sdhci[i]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdhci[i]), 0,
                        s->memmap[INGENIC_T40_DEV_MSC0 + i]);
        /* Its DesignWare MSHC areas */
        ingenic_busregs_create("mshc-ptr",
                               s->memmap[INGENIC_T40_DEV_MSC0 + i] + 0xe0, 0);
        ingenic_busregs_create("mshc",
                               s->memmap[INGENIC_T40_DEV_MSC0 + i] + 0x100, 0);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdhci[i]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 37 - i));
    }

    /*
     * The board's card-detect GPIO, held low while the first slot has a
     * card: a card inserted or ejected (-drive if=sd, the monitor's eject
     * and change) moves it, as a socket's switch does. The vendor kernels'
     * reference boards: PC6 on Shark (T40), PB27 on Marmot (T41); Tomcat
     * has it on PB26, where the T41 cameras seen put it
     */
    if (!ingenic_sd_cd_connect(DEVICE(&s->sdhci[0]), DEVICE(&s->gpio),
            s->sd_cd,
            ingenic_t40_find_variant(s->soc_variant)->t41 ? 59 : 70, errp)) {
        return;
    }

    /*
     * USB DWC2 OTG (single) -> INTC source 21. The T40 reads as the T31
     * does (T40NN, T40XP), the T41 as the T32 (T41NQ, T41LQ); the other
     * grades take their family's.
     */
    ingenic_dwc2_config(OBJECT(&s->dwc2),
                        t41 ? INGENIC_DWC2_GHWCFG3_T32 :
                        INGENIC_DWC2_GHWCFG3_T31);
    sysbus_realize(SYS_BUS_DEVICE(&s->dwc2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dwc2), 0,
                    s->memmap[INGENIC_T40_DEV_OTG]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dwc2), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 21));
    /* usb-role overrides the PHY ID through CPM_USBRDT (IDDIG_REG). */
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "otg-id-change", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->dwc2),
                                                       "otg-id-change", 0));

    /* PDMA, IRQ -> INTC source 10 */
    sysbus_realize(SYS_BUS_DEVICE(&s->pdma), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pdma), 0,
                    s->memmap[INGENIC_T40_DEV_PDMA]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->pdma), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 10));

    /* HASH engine, IRQ -> INTC source 22 */
    sysbus_realize(SYS_BUS_DEVICE(&s->hash), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->hash), 0,
                    s->memmap[INGENIC_T40_DEV_HASH]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->hash), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 22));

    /* RSA accelerator */
    sysbus_realize(SYS_BUS_DEVICE(&s->rsa), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->rsa), 0,
                    s->memmap[INGENIC_T40_DEV_RSA]);

    /*
     * LZMA decompressors: the T40's is a mode of its BSCALER block, the
     * T41 has two of its own.
     */
    for (i = 0; i < 2; i++) {
        qdev_prop_set_string(DEVICE(&s->lzma[i]), "model", t41 ? "t41" : "t40");
        sysbus_realize(SYS_BUS_DEVICE(&s->lzma[i]), &error_fatal);
    }
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->lzma[0]), 0, 0x132c0000);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->lzma[1]), 0, 0x132e0000);
    } else {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->lzma[0]), 0, 0x13090000);
    }
    /*
     * The T40's BSCALER over its LZMA (the same block): FRMC's interrupt
     * is INTC source 39, FRMT's 40
     */
    object_property_set_link(OBJECT(&s->bscaler), "lzma", OBJECT(&s->lzma[0]),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->bscaler), &error_fatal);
    if (!t41) {
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->bscaler), 0,
                                s->memmap[INGENIC_T40_DEV_BSCALER], 1);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->bscaler), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 39));
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->bscaler), 1,
                           qdev_get_gpio_in(DEVICE(&s->intc), 40));
    }

    /*
     * The AIC (INTC source 1) and the internal codec. DMA requests as the
     * PDMA numbers them: TX 0x06, RX 0x07, the TFIFO loop 0x05.
     */
    qdev_prop_set_string(DEVICE(&s->aic), "codec", t41 ? "t41" : "t40");
    object_property_set_link(OBJECT(&s->aic), "pdma", OBJECT(&s->pdma),
                             &error_abort);
    /* The AIC is the I2S master, playing and recording at the CPM's clocks */
    qdev_connect_clock_in(DEVICE(&s->aic), "i2s-tx",
                          qdev_get_clock_out(DEVICE(&s->cpm), "i2s-tx"));
    qdev_connect_clock_in(DEVICE(&s->aic), "i2s-rx",
                          qdev_get_clock_out(DEVICE(&s->cpm), "i2s-rx"));
    sysbus_realize(SYS_BUS_DEVICE(&s->aic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->aic), 0, 0x10020000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->aic), 1, 0x10021000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->aic), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 1));
    {
        static const uint8_t aic_drt[INGENIC_AIC_NR_DREQ] = {
            [INGENIC_AIC_DREQ_TX] = 0x06,
            [INGENIC_AIC_DREQ_RX] = 0x07,
            [INGENIC_AIC_DREQ_LOOP] = 0x05,
        };

        for (i = 0; i < INGENIC_AIC_NR_DREQ; i++) {
            qdev_connect_gpio_out_named(DEVICE(&s->aic), "dreq", i,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq", aic_drt[i]));
        }
    }

    /*
     * The T40's DMIC at 0x10034000 (INTC source 12, DMA request 0x0d); the
     * T41 puts UART4 there and has the AudioSystem's (INTC source 33)
     */
    object_property_set_link(OBJECT(&s->dmic), "pdma", OBJECT(&s->pdma),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->dmic), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(&s->as_dmic), &error_fatal);
    if (!t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->dmic), 0,
                        s->memmap[INGENIC_T40_DEV_DMIC]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dmic), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 12));
        qdev_connect_gpio_out_named(DEVICE(&s->dmic), "dreq", 0,
            qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq", 0x0d));
    } else {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->as_dmic), 0, 0x134d0000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->as_dmic), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 33));
    }

    /*
     * The ISP (INTC source 31) and its VICs (the T40's at 30, 29 and 28, the
     * T41's one at 30): frames from the image sensor out to tx-isp's
     * buffers. The AVPU, the Allegro encoder (62: the T40's EL150, the
     * T41's EL200), and the IPU that libimp draws the OSD with (6).
     */
    object_initialize_child(OBJECT(s), "isp", &s->isp,
                            t41 ? TYPE_INGENIC_T41_ISP : TYPE_INGENIC_T40_ISP);
    object_property_set_link(OBJECT(&s->isp), "cpm", OBJECT(&s->cpm),
                             &error_abort);
    if (!strcmp(ingenic_t40_find_variant(s->soc_variant)->name, "t41lq")) {
        qdev_prop_set_bit(DEVICE(&s->isp), "lq-limits", true);
    }
    if (!strcmp(ingenic_t40_find_variant(s->soc_variant)->name, "t40nn") ||
        !strcmp(ingenic_t40_find_variant(s->soc_variant)->name, "t40n")) {
        qdev_prop_set_bit(DEVICE(&s->isp), "nn-limits", true);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->isp), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->isp), 0, s->memmap[INGENIC_T40_DEV_ISP]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->isp), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 31));
    for (i = 0; i < (t41 ? 1 : 3); i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->isp), 1 + i,
                           qdev_get_gpio_in(DEVICE(&s->intc), 30 - i));
    }
    /*
     * CLKGR bit 23 gates it, SRBC 22 resets it, and the sensor's MCLK, which
     * tx-isp stops as it closes, stops its frames
     */
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-clock", 0,
        qdev_get_gpio_in_named(DEVICE(&s->isp), "clock", 0));
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-reset", 0,
        qdev_get_gpio_in_named(DEVICE(&s->isp), "reset", 0));
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "cim-clock", 0,
        qdev_get_gpio_in_named(DEVICE(&s->isp), "mclk", 0));
    /*
     * The CSI receivers: the T40's four-lane host at 0x10054000, which holds
     * the D-PHY and the VIC, and a two-lane one at 0x10023000 its tx-isp
     * leaves in reset; the T41's one at 0x10023000
     */
    object_initialize_child(OBJECT(s), "csi", &s->csi, TYPE_INGENIC_MIPI_CSI);
    qdev_prop_set_string(DEVICE(&s->csi), "model", t41 ? "x2" : "x4");
    sysbus_realize(SYS_BUS_DEVICE(&s->csi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->csi), 0, t41 ? 0x10023000 : 0x10054000);
    qdev_connect_gpio_out_named(DEVICE(&s->csi), "reset", 0,
        qdev_get_gpio_in_named(DEVICE(&s->isp), "csi-reset", 0));
    qdev_connect_gpio_out_named(DEVICE(&s->csi), "phy-reset", 0,
        qdev_get_gpio_in_named(DEVICE(&s->dphy), "reset", 0));
    if (!t41) {
        object_initialize_child(OBJECT(s), "csi2", &s->csi2,
                                TYPE_INGENIC_MIPI_CSI);
        qdev_prop_set_string(DEVICE(&s->csi2), "model", "x2-t40");
        sysbus_realize(SYS_BUS_DEVICE(&s->csi2), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->csi2), 0, 0x10023000);
    }
    /* The AVPU's identity, as a T40NN and a T41NQ read it */
    object_initialize_child(OBJECT(s), "avpu", &s->avpu,
                            t41 ? TYPE_INGENIC_T41_AVPU : TYPE_INGENIC_AVPU);
    qdev_prop_set_uint32(DEVICE(&s->avpu), "hw-id",
                         t41 ? 0x71000260 : 0x72000760);
    qdev_prop_set_uint32(DEVICE(&s->avpu), "date",
                         t41 ? 0x20211214 : 0x20200311);
    qdev_prop_set_uint32(DEVICE(&s->avpu), "rev",
                         t41 ? 0x62d42e77 : 0xa8a57397);
    qdev_prop_set_uint32(DEVICE(&s->avpu), "axi-id", 0x41584930);
    qdev_prop_set_bit(DEVICE(&s->avpu), "zone-mirror", true);
    object_property_set_link(OBJECT(&s->avpu), "isp", OBJECT(&s->isp),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->avpu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->avpu), 0,
                    t41 ? 0x13100000 : s->memmap[INGENIC_T40_DEV_EL150]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->avpu), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 62));
    /*
     * The AVPU's 64 KiB repeats through the 1 MiB its vendor kernels give it
     * (a T41NQ's EL200 at 0x13100000) and, on a T40NN, through the 2 MiB
     * from 0x13100000, where the same registers answer at the RADIX's and
     * the RTC's addresses
     */
    for (i = 0; i < (t41 ? 16 : 32); i++) {
        hwaddr own = t41 ? 0x13100000 : s->memmap[INGENIC_T40_DEV_EL150];
        hwaddr at = 0x13100000 + i * 0x10000;

        if (at == own) {
            continue;
        }
        g_autofree char *mname = g_strdup_printf("ingenic-t%d-avpu-mirror%u",
                                                 t41 ? 41 : 40, i);
        memory_region_init_alias(&s->avpu_mirror[i], OBJECT(s), mname,
                                 sysbus_mmio_get_region(
                                     SYS_BUS_DEVICE(&s->avpu), 0),
                                 0, INGENIC_AVPU_IOSIZE);
        memory_region_add_subregion(get_system_memory(), at,
                                    &s->avpu_mirror[i]);
    }

    /*
     * T41: HELIX's JPEG engine (IRQ_JPEG, INTC source 0), reset by the
     * CPM's SRBC bit 28; after the ISP, whose IVDC pictures it codes
     */
    if (t41) {
        object_property_set_link(OBJECT(&s->jpeg), "isp", OBJECT(&s->isp),
                                 &error_abort);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->jpeg), &error_fatal);
    if (t41) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->jpeg), 0, 0x13280000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->jpeg), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 0));
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "helix-reset", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->jpeg),
                                                           "reset", 0));
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->ipu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ipu), 0, s->memmap[INGENIC_T40_DEV_IPU]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->ipu), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 6));
    /*
     * The T41's IVDC (13), which in direct mode passes the ISP's channel 0
     * straight to the EL200, over the start of the window the vendor
     * kernels give it
     */
    if (t41) {
        object_initialize_child(OBJECT(s), "ivdc", &s->ivdc,
                                TYPE_INGENIC_IVDC);
        sysbus_realize(SYS_BUS_DEVICE(&s->ivdc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ivdc), 0, 0x13200000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->ivdc), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 13));
        for (i = 0; i < INGENIC_IVDC_SENSORS; i++) {
            qdev_connect_gpio_out_named(DEVICE(&s->isp), "ivdc-frame", i,
                qdev_get_gpio_in_named(DEVICE(&s->ivdc), "frame", i));
        }
        for (i = 0; i < 2 * INGENIC_IVDC_SENSORS; i++) {
            qdev_connect_gpio_out_named(DEVICE(&s->ivdc), "taken", i,
                qdev_get_gpio_in_named(DEVICE(&s->isp), "ivdc-taken", i));
        }
        /* Its clock is ISPA's, which a write without CE leaves stopped */
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ivdc-clock", 0,
            qdev_get_gpio_in_named(DEVICE(&s->ivdc), "clock", 0));
    }

    /*
     * UARTs (4 channels, IRQs: UART0=51, UART1=50, UART2=49, UART3=48); the
     * T41 adds UART4 and UART5 where the T40 has its DMIC (IRQ 57, 56)
     */
    for (i = 0; i < (t41 ? 6 : 4); i++) {
        g_autofree char *name = g_strdup_printf("ingenic-t%d-uart%u",
                                                i < 4 ? 40 : 41, i);
        DeviceState *uart = ingenic_uart_create(get_system_memory(),
                            s->memmap[INGENIC_T40_DEV_UART0] + i * 0x1000,
                            qdev_get_gpio_in(DEVICE(&s->intc),
                                             i < 4 ? 51 - i : 61 - i),
                            serial_hd(i), name, DEVICE(&s->pdma), i);

        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "uart-clock", i,
                                    qdev_get_gpio_in_named(uart, "clock", 0));
    }

    /* HARB0 (inline, SoC ID at offset 0x2C) */
    memory_region_init_io(&s->harb0, OBJECT(s), &t40_harb0_ops, s,
                          "ingenic-t40-harb0", 4 * KiB);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T40_DEV_HARB0], &s->harb0);

    /* EFUSE (inline) */
    memory_region_init_io(&s->efuse, OBJECT(s), &t40_efuse_ops, s,
                          "ingenic-t40-efuse", 4 * KiB);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T40_DEV_EFUSE], &s->efuse);

    /*
     * As a T40N and T41LQ read it, repeating every 32 KiB over NEMC bank 0.
     * With Linux's gates a T40XP and T40NN read these words all over it, the
     * T40N's ROM has the T40XP's; the T41's is not measured
     */
    if (!ingenic_bootrom_init(&s->bootrom, OBJECT(dev), "ingenic-t40.bootrom",
                              32 * KiB, true, 0x1c, t41 ? 0 :
                              strcmp(ingenic_t40_find_variant(
                                     s->soc_variant)->name, "t40nn") ?
                              0x24020003 : 0x344200c4, errp)) {
        return;
    }
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "nemc-gate", 0,
                                ingenic_nemc_gate());

    /* Global OST (inline) */
    memory_region_init_io(&s->gost, OBJECT(s), &t40_gost_ops, s,
                          "ingenic-t40-gost", 0x20);
    memory_region_enable_lockless_io(&s->gost);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T40_DEV_G_OST], &s->gost);
    qemu_register_reset(t40_gost_reset, s);
    qemu_register_reset(t40_cost_reset, s);

    /* Core OST (per-CPU: CPU0 at +0x000, CPU1 at +0x100) */
    for (i = 0; i < T40_MAX_CPUS; i++) {
        t40_cost_ctx[i].soc = s;
        t40_cost_ctx[i].cpu_id = i;
        s->cost_timer[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                        t40_cost_fire, &t40_cost_ctx[i]);
    }
    memory_region_init_io(&s->cost, OBJECT(s), &t40_cost_ops, s,
                          "ingenic-t40-cost", 0x200);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T40_DEV_N_OST], &s->cost);

    /* CCU - XBurst2 SMP control unit */
    qdev_prop_set_uint32(DEVICE(&s->ccu), "num-cpus", s->num_cpus);
    /* A T40XP holds its RISC-V core from reset, a T41NQ runs it */
    qdev_prop_set_uint32(DEVICE(&s->ccu), "cfcr-reset",
                         t41 ? 0x00000038 : 0x80000018);
    /*
     * A T41NQ's MSCR from reset: 256 KiB of L2 (so the ORAM starts at
     * 0x12640000, where venus puts its buffers) and the AIP's clock on
     */
    if (t41) {
        qdev_prop_set_uint32(DEVICE(&s->ccu), "mscr-reset", 0x02000800);
        qdev_prop_set_uint32(DEVICE(&s->ccu), "msir", 0x00002100);
    } else {
        /*
         * A T40XP's: 512 KiB of L2, left so by a U-Boot that never writes
         * it (Ingenic's SPL writes 0x400 for 128 KiB, the ORAM then 896 KiB
         * from 0x12620000, as soc-nna and venus take it; Ingenic's T41 SPL
         * writes 128 KiB and bit 4 likewise)
         */
        qdev_prop_set_uint32(DEVICE(&s->ccu), "mscr-reset", 0x00000c00);
    }
    s->ccu.mscr_changed = ingenic_t40_mscr_changed;
    s->ccu.mscr_opaque = s;
    sysbus_realize(SYS_BUS_DEVICE(&s->ccu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ccu), 0,
                    s->memmap[INGENIC_T40_DEV_CCU]);

    /* The RISC-V core: its block, released by the CCU's CFCR, IRQ 2 */
    qdev_prop_set_string(DEVICE(&s->riscv), "model", t41 ? "t41" : "t40");
    sysbus_realize(SYS_BUS_DEVICE(&s->riscv), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->riscv), 1, 0x12a00000);
    qdev_connect_gpio_out_named(DEVICE(&s->ccu), "riscv-hold", 0,
        qdev_get_gpio_in_named(DEVICE(&s->riscv), "hold", 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->riscv), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 2));

    /* SRAM */
    memory_region_init_ram(&s->sram, OBJECT(s), "ingenic-t40.sram",
                           INGENIC_T40_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T40_DEV_SRAM], &s->sram);

    /*
     * DMA requests as the PDMA numbers them: SSI0 TX/RX 0x16/0x17, SSI1
     * 0x18/0x19, I2Cn 0x24 + 2n/0x25 + 2n, DES 0x2e/0x2f. The PDMA tells
     * each SSI when a channel serves it.
     */
    for (i = 0; i < ARRAY_SIZE(s->i2c); i++) {
        for (int d = 0; d < INGENIC_I2C_NR_DREQ; d++) {
            qdev_connect_gpio_out_named(DEVICE(&s->i2c[i]), "dreq", d,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                       0x24 + 2 * i + d));
        }
    }
    for (i = 0; i < 2; i++) {
        for (int d = 0; d < 2; d++) {
            qdev_connect_gpio_out_named(DEVICE(&s->ssi[i]), "dreq", d,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                       0x16 + 2 * i + d));
            qdev_connect_gpio_out_named(DEVICE(&s->pdma), "dack",
                                        0x16 + 2 * i + d,
                qdev_get_gpio_in_named(DEVICE(&s->ssi[i]), "dma", d));
        }
    }
    for (int d = 0; d < 2; d++) {
        qdev_connect_gpio_out_named(DEVICE(&s->des), "dreq", d,
            qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq", 0x2e + d));
    }

    memory_region_init_io(&s->unmapped, OBJECT(s), &t40_unmapped_ops, s,
                          "ingenic-t40-unmapped", 4 * GiB);
    memory_region_add_subregion_overlap(get_system_memory(), 0, &s->unmapped,
                                        -2000);

    memory_region_init_io(&s->gap, OBJECT(s), &t40_gap_ops, s,
                          "ingenic-t40-gap", 0x100);
    memory_region_add_subregion(get_system_memory(), 0x1000f000, &s->gap);

    /* Unimplemented peripherals */
    for (i = 0; i < ARRAY_SIZE(ingenic_t40_unimp); i++) {
        create_unimplemented_device(ingenic_t40_unimp[i].name,
                                    ingenic_t40_unimp[i].base,
                                    ingenic_t40_unimp[i].size);
    }
    if (t41) {
        for (i = 0; i < ARRAY_SIZE(ingenic_t41_only_unimp); i++) {
            create_unimplemented_device(ingenic_t41_only_unimp[i].name,
                                        ingenic_t41_only_unimp[i].base,
                                        ingenic_t41_only_unimp[i].size);
        }
    } else {
        for (i = 0; i < ARRAY_SIZE(ingenic_t40_only_unimp); i++) {
            create_unimplemented_device(ingenic_t40_only_unimp[i].name,
                                        ingenic_t40_only_unimp[i].base,
                                        ingenic_t40_only_unimp[i].size);
        }
    }
}

static const Property ingenic_t40_properties[] = {
    DEFINE_PROP_STRING("soc-variant", IngenicT40State, soc_variant),
    DEFINE_PROP_UINT32("efuse-security", IngenicT40State, efuse_security, 0),
    DEFINE_PROP_UINT32("efuse-bootcfg", IngenicT40State, efuse_bootcfg, 0),
    DEFINE_PROP_STRING("efuse-keyhash", IngenicT40State, efuse_keyhash_hex),
    DEFINE_PROP_STRING("efuse-chipid", IngenicT40State, efuse_chipid_hex),
    DEFINE_PROP_STRING("efuse-file", IngenicT40State, efuse_file),
    DEFINE_PROP_INT64("efuse-subsoctype2", IngenicT40State,
                      efuse_subsoctype2_prop, -1),
    DEFINE_PROP_STRING("sd-cd", IngenicT40State, sd_cd),
};

static const VMStateDescription vmstate_t40_gost = {
    .name = "ingenic-t40/gost",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(base_ns, IngenicT40Gost),
        VMSTATE_UINT64(base_count, IngenicT40Gost),
        VMSTATE_UINT32(high_buf, IngenicT40Gost),
        VMSTATE_UINT32(ccr, IngenicT40Gost),
        VMSTATE_UINT32(enabled, IngenicT40Gost),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_t40_cost = {
    .name = "ingenic-t40/cost",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(base_ns, IngenicT40Cost),
        VMSTATE_UINT32(dfr, IngenicT40Cost),
        VMSTATE_UINT32(enabled, IngenicT40Cost),
        VMSTATE_UINT32(flag, IngenicT40Cost),
        VMSTATE_UINT32(mask, IngenicT40Cost),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ingenic_t40 = {
    .name = TYPE_INGENIC_T40,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(gost_state, IngenicT40State, 1, vmstate_t40_gost,
                       IngenicT40Gost),
        VMSTATE_STRUCT_ARRAY(cost_state, IngenicT40State, 2, 1,
                             vmstate_t40_cost, IngenicT40Cost),
        VMSTATE_TIMER_PTR_ARRAY(cost_timer, IngenicT40State, 2),
        VMSTATE_UINT32(efuse_ctrl, IngenicT40State),
        VMSTATE_UINT32(efuse_state, IngenicT40State),
        VMSTATE_UINT32(efuse_data, IngenicT40State),
        VMSTATE_END_OF_LIST()
    }
};

static void ingenic_t40_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ingenic_t40_realize;
    dc->vmsd = &vmstate_ingenic_t40;
    device_class_set_props(dc, ingenic_t40_properties);
    dc->user_creatable = false;
}

static const TypeInfo ingenic_t40_type_info = {
    .name = TYPE_INGENIC_T40,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(IngenicT40State),
    .instance_init = ingenic_t40_init,
    .class_init = ingenic_t40_class_init,
};

static void ingenic_t40_register_types(void)
{
    type_register_static(&ingenic_t40_type_info);
}

type_init(ingenic_t40_register_types)
