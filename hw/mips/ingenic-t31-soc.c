/*
 * Ingenic T31 System on Chip emulation
 *
 * The Ingenic T31 is a MIPS32r2 XBurst1 SoC used in IP cameras and IoT
 * devices. It features DDR2/DDR3 memory, SPI flash, SD/MMC, USB OTG,
 * Ethernet, and hardware video encoding.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/char/ingenic-uart.h"
#include "hw/misc/unimp.h"
#include "hw/misc/ingenic-busregs.h"
#include "hw/misc/ingenic-nemc.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "trace.h"
#include "system/watchdog.h"
#include "system/runstate.h"
#include "system/reset.h"
#include "hw/core/loader.h"
#include "hw/mips/ingenic-boot.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "net/net.h"
#include "hw/core/boards.h"
#include "hw/mips/ingenic-t31.h"
#include "hw/misc/ingenic-efuse-id.h"
#include "hw/mips/ingenic-dwc2.h"
#include "hw/misc/ingenic-cpm-clk.h"

/*
 * HARB0 (AHB bus controller) stub - returns SoC ID at offset 0x2C.
 * The cpu_id field encodes the SoC variant: (soc_id >> 12) & 0xFFFF.
 * T31X = 0x00031000.
 */
#define HARB0_SOC_ID    0x2C

static uint64_t ingenic_t31_harb0_read(void *opaque, hwaddr offset,
                                       unsigned size)
{
    IngenicT31State *s = opaque;

    /* The chip ID at 0x2c of every 0x40, as the part reads its HARB0 */
    if (offset % 0x40 == HARB0_SOC_ID) {
        return s->harb0_cpuid;
    }
    return 0;
}

static void ingenic_t31_harb0_write(void *opaque, hwaddr offset,
                                    uint64_t value, unsigned size)
{
}

static const MemoryRegionOps ingenic_t31_harb0_ops = {
    .read = ingenic_t31_harb0_read,
    .write = ingenic_t31_harb0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

#define T32PRO_CPUID    0x10032005      /* the CW080's too */

/*
 * eFuse: the window at 0x200 mirrors the fuse array word by word, and
 * registers 0x000-0x00c read it (see ingenic_t31_efuse_fetch()).
 */
#define EFUSE_SERIAL0       0x200
#define EFUSE_SERIAL1       0x204
#define EFUSE_SERIAL2       0x208
#define EFUSE_T33_VARIANT   0x21C
#define EFUSE_SUBREMARK     0x231
#define EFUSE_WORD12        0x230
#define EFUSE_WORD13        0x234   /* Zeratul SPLs power off on a zero */
#define EFUSE_SUBSOCTYPE1   0x238
#define EFUSE_MXU_WORD      0x23C   /* word 15 */

/*
 * Map SoC variant names to EFUSE SUBSOCTYPE1 values (upper 16 bits).
 * libimp's get_cpu_id() and thingino's /usr/sbin/soc both read this
 * register at 0x13540238 to identify the exact chip variant.
 */
/*
 * T31 variant table: maps sub-model name to EFUSE id, PLL register
 * values, and RAM size. PLL MNOD encoding from U-Boot isvp_common.h:
 *   (nf << 20) | (nr << 14) | (od1 << 11) | (od0 << 8)
 * T10 and T20 add a fraction of nf; T21 and T30 encode their PLLs
 * differently (INGENIC_PLL_PLLREG), so their words are raw. The CPU
 * runs from the APLL. VPLL is always 1200 MHz on T31.
 */
#define PLL_ON_EN  ((1 << 3) | (1 << 0))
#define MNOD(nf, nr, od1, od0)  (((nf) << 20) | ((nr) << 14) | \
                                 ((od1) << 11) | ((od0) << 8) | PLL_ON_EN)

typedef enum {
    T31_MXU2,            /* the MXU2 unit works */
    T31_MXU2_FUSED,      /* Status.CU2 works, MXU2 is reserved (T21N) */
    T31_NO_COP2,         /* Status.CU2 reads 0, MXU2 traps on it (T23N) */
} T31Mxu;

typedef struct {
    const char *name;
    uint32_t cpuid;      /* HARB0+0x2C: bits[27:12]=family, bit28=1 */
    uint32_t type1;      /* EFUSE SUBSOCTYPE1 */
    uint32_t t33var;     /* EFUSE T33 variant word at 0x21C, in byte 3 */
    uint32_t apll;       /* CPAPCR register value */
    uint32_t mpll;       /* CPMPCR register value */
    uint32_t ram_mb;
    uint16_t l1_kib;     /* each of the CPU's L1 caches; 0: CPU model's */
    uint16_t l2_kib;     /* the CPU's L2 cache; 0: CPU model's */
    T31Mxu mxu;
    uint32_t prid;       /* the CPU's PRId; 0: CPU model's */
    uint32_t apll_frac;  /* T10/T20 APLL fraction of nf, in 2^-24 */
} T31Variant;

static const T31Variant t31_variants[] = {
    /*
     * T10 family (cpuid bits[27:12] = 0x0005; 0x10005003 measured on a
     * T10L). T10 has no grade fuse, so the models look alike to software.
     */
    { "t10", 0x10005003, 0x00000000, 0, MNOD(71, 2, 1, 1), MNOD(100, 1, 2, 1),
      64, 32, 128, T31_MXU2, 0, 0x00ae147a }, /* 860.16/1200 */
    { "t10n", 0x10005003, 0x00000000, 0, MNOD(71, 2, 1, 1), MNOD(100, 1, 2, 1),
      64, 32, 128, T31_MXU2, 0, 0x00ae147a }, /* 860.16/1200 */
    { "t10a", 0x10005003, 0x00000000, 0, MNOD(71, 2, 1, 1), MNOD(100, 1, 2, 1),
      64, 32, 128, T31_MXU2, 0, 0x00ae147a }, /* 860.16/1200 */
    { "t10l", 0x10005003, 0x00000000, 0, MNOD(59, 2, 1, 1), MNOD(100, 1, 2, 1),
      64, 32, 128, T31_MXU2, 0, 0x00645a1c }, /* 712.70/1200 */
    /* T20 family (cpuid bits[27:12] = 0x2000; 0x12000002 measured on a T20X) */
    { "t20n", 0x12000002, 0x11110000, 0, MNOD(71, 2, 1, 1), MNOD(125, 3, 1, 1),
      64, 32, 128, T31_MXU2, 0x00d00101, 0x00ae147a }, /* 860.16/1000 */
    { "t20x", 0x12000002, 0x22220000, 0, MNOD(71, 2, 1, 1), MNOD(125, 3, 1, 1),
      128, 32, 128, T31_MXU2, 0x00d00101, 0x00ae147a }, /* 860.16/1000 */
    { "t20l", 0x12000002, 0x33330000, 0, MNOD(59, 2, 1, 1), MNOD(125, 3, 1, 1),
      64, 32, 128, T31_MXU2, 0x00d00101, 0x00645a1c }, /* 712.70/1000 */
    /*
     * The T20Z. Read from a board: soc_id, the grade, 128 MiB of DDR2 at
     * 400 MHz (MPLL 1200 / 3), and the CPU's 909 MHz from its stock
     * kernel. The PLLs are its stock SPL's, traced in this model from the
     * flash, and our U-Boot's, which agree. The caches and PRId are taken
     * from the T20X, whose bootrom it shares byte for byte.
     */
    { "t20z", 0x12000002, 0x66660000, 0, MNOD(75, 2, 1, 1), MNOD(50, 1, 1, 1),
      128, 32, 128, T31_MXU2, 0x00d00101, 0x00c6a7ef }, /* 909.31/1200 */
    /* T21 family (cpuid 0x10021003 on a T21N, InnoSilicon DDR PHY like T31) */
    { "t21n", 0x10021003, 0x11110000, 0, 0x0470484d, 0x04a0484d, 64, 16, 64,
      T31_MXU2_FUSED }, /* 864/900 */
    { "t21l", 0x10021003, 0x33330000, 0, 0x0470484d, 0x04a0484d, 64, 16, 64,
      T31_MXU2_FUSED }, /* 864/900 */
    { "t21z", 0x10021003, 0x55550000, 0, 0x0470484d, 0x04a0484d, 64, 16, 64,
      T31_MXU2_FUSED }, /* 864/900 */
    /* libimp names any other grade T21-X; the vendor's is a 128 MiB build */
    { "t21x", 0x10021003, 0x22220000, 0, 0x0470484d, 0x04a0484d, 128, 16, 64,
      T31_MXU2_FUSED }, /* 864/900 */
    /*
     * T30 family (cpuid 0x10030005, type1 0x22221111 on a T30X, InnoSilicon
     * DDR PHY, PLL od0 at bit 5 not bit 8 - use raw MNOD values from
     * isvp_common.h)
     */
    { "t30n", 0x10030005, 0x11110000, 0,
      ((74 << 20) | (1 << 14) | (1 << 11) | (2 << 5)) | PLL_ON_EN, 0x07c0882d,
      64, 32, 128 }, /*  900/1000 */
    { "t30x", 0x10030005, 0x22221111, 0,
      ((74 << 20) | (1 << 14) | (1 << 11) | (2 << 5)) | PLL_ON_EN, 0x07c0882d,
      128, 32, 128 }, /*  900/1000 */
    { "t30l", 0x10030005, 0x33330000, 0,
      ((124 << 20) | (1 << 14) | (2 << 11) | (2 << 5)) | PLL_ON_EN, 0x07c0882d,
      64, 32, 128 }, /*  750/1000 */
    { "t30a", 0x10030005, 0x44440000, 0,
      ((149 << 20) | (2 << 14) | (1 << 11) | (1 << 5)) | PLL_ON_EN, 0x0950882d,
      128, 32, 128 }, /* 1200/1200 */
    { "t30z", 0x10030005, 0x55550000, 0,
      ((74 << 20) | (1 << 14) | (1 << 11) | (2 << 5)) | PLL_ON_EN, 0x07c0882d,
      64, 32, 128 }, /*  900/1000 */
    /*
     * T23 family (cpuid 0x10023003, type1 0x11111111 on a T23N,
     * 0x33331111 on a T23DL and 0x77771111 on a T23ZN, InnoSilicon DDR PHY
     * like T31)
     */
    { "t23n", 0x10023003, 0x11111111, 0, MNOD(297, 3, 2, 1), MNOD(100, 1, 2, 1),
      64, 16, 64, T31_NO_COP2 }, /* 1188/600 */
    { "t23x", 0x10023003, 0x22220000, 0, MNOD(297, 3, 2, 1), MNOD(100, 1, 2, 1),
      128, 16, 64, T31_NO_COP2 }, /* 1188/600 */
    { "t23dl", 0x10023003, 0x33331111, 0, MNOD(297, 3, 2, 1),
      MNOD(100, 1, 2, 1), 32, 16, 64, T31_NO_COP2 }, /* 1188/600 */
    { "t23zn", 0x10023003, 0x77771111, 0, MNOD(125, 1, 3, 1),
      MNOD(125, 1, 3, 1), 64, 16, 64, T31_NO_COP2 }, /* 1000/500 */
    { "t23dn", 0x10023003, 0x55550000, 0, MNOD(125, 1, 3, 1),
      MNOD(125, 1, 3, 1), 64, 16, 64, T31_NO_COP2 }, /* 1000/500 */
    { "t23zx", 0x10023003, 0x66660000, 0, MNOD(125, 1, 3, 1),
      MNOD(125, 1, 3, 1), 128, 16, 64, T31_NO_COP2 }, /* 1000/500 */
    /* T31 family (cpuid 0x10031003, type1 0x22221111 on a T31X) */
    { "t31n", 0x10031003, 0x11110000, 0, MNOD(117, 1, 2, 1), MNOD(125, 1, 3, 1),
      64, 32, 128 }, /* 1404/500 */
    { "t31x", 0x10031003, 0x22221111, 0, MNOD(116, 1, 2, 1), MNOD(100, 1, 2, 1),
      128, 32, 128 }, /* 1392/600 */
    { "t31l", 0x10031003, 0x33330000, 0, MNOD(84, 1, 2, 1), MNOD(125, 1, 3, 1),
      64, 32, 128 }, /* 1008/500 */
    { "t31a", 0x10031003, 0x44440000, 0, MNOD(125, 1, 2, 1), MNOD(125, 1, 2, 1),
      128, 32, 128 }, /* 1500/750 */
    { "t31zl", 0x10031003, 0x55550000, 0, MNOD(116, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 1392/600 */
    { "t31zx", 0x10031003, 0x66661111, 0, MNOD(116, 1, 2, 1),
      MNOD(100, 1, 2, 1), 128, 32, 128 }, /* 1392/600 */
    { "t31al", 0x10031003, 0xCCCC0000, 0, MNOD(116, 1, 2, 1),
      MNOD(100, 1, 2, 1), 128, 32, 128 }, /* 1392/600 */
    { "t31zc", 0x10031003, 0xDDDD0000, 0, MNOD(116, 1, 2, 1),
      MNOD(100, 1, 2, 1), 128, 32, 128 }, /* 1392/600 */
    { "t31lc", 0x10031003, 0xEEEE0000, 0, MNOD(92, 1, 2, 1), MNOD(125, 1, 3, 1),
      64, 32, 128 }, /* 1104/500 */
    /*
     * C100: a die-shrunk T31 that reads the T31A's IDs, 1 Gbit DDR3L in
     * package
     */
    { "c100", 0x10031003, 0x44440000, 0, MNOD(125, 1, 2, 1), MNOD(125, 1, 2, 1),
      128, 32, 128 }, /* 1500/750 */
    /*
     * T32 family (cpuid bits[27:12] = 0x0032, same DDR/GPIO as T31,
     * low nibble = 4 is the revision code expected by vendor SPL;
     * type1 0x99991111 on a T32LQ, 0xaaaa2222 on a T32NQ). The PLLs the
     * vendor U-Boot 2022.10 sets per grade (PRJ007), as a T32LQ reads them;
     * the RAM as libimp gives it, the A's 512 MiB more than the board maps.
     * No vendor U-Boot names the A, DL or LQH: they take the XQ's and the
     * LQ's clocks.
     */
    { "t32nq", 0x10032004, 0xAAAA2222, 0, MNOD(100, 1, 2, 1),
      MNOD(75, 1, 2, 1), 128, 32, 128 }, /* 1200/900 */
    { "t32lq", 0x10032004, 0x99991111, 0, MNOD(75, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 900/600 */
    { "t32xq", 0x10032004, 0x22220000, 0, MNOD(100, 1, 2, 1),
      MNOD(75, 1, 2, 1), 256, 32, 128 }, /* 1200/900 */
    { "t32zl", 0x10032004, 0x55550000, 0, MNOD(75, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 900/600 */
    { "t32zn", 0x10032004, 0x77770000, 0, MNOD(75, 1, 2, 1),
      MNOD(175, 1, 3, 1), 128, 32, 128 }, /* 900/700 */
    { "t32zx", 0x10032004, 0x66660000, 0, MNOD(75, 1, 2, 1),
      MNOD(175, 1, 3, 1), 256, 32, 128 }, /* 900/700 */
    { "t32vl", 0x10032004, 0xCCCC0000, 0, MNOD(75, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 900/600 */
    { "t32vn", 0x10032004, 0xDDDD0000, 0, MNOD(75, 1, 2, 1),
      MNOD(175, 1, 3, 1), 128, 32, 128 }, /* 900/700 */
    { "t32vnp", 0x10032004, 0xBBBB0000, 0, MNOD(75, 1, 2, 1),
      MNOD(175, 1, 3, 1), 128, 32, 128 }, /* 900/700 */
    { "t32vx", 0x10032004, 0xFFFF0000, 0, MNOD(75, 1, 2, 1),
      MNOD(175, 1, 3, 1), 256, 32, 128 }, /* 900/700 */
    { "t32a", 0x10032004, 0x44440000, 0, MNOD(100, 1, 2, 1),
      MNOD(75, 1, 2, 1), 512, 32, 128 }, /* 1200/900 */
    { "t32dl", 0x10032004, 0x11110000, 0, MNOD(75, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 900/600 */
    { "t32lqh", 0x10032004, 0x88880000, 0, MNOD(75, 1, 2, 1),
      MNOD(100, 1, 2, 1), 64, 32, 128 }, /* 900/600 */
    /*
     * T32Pro and CW080 (cpuid revision 5, the CW080's type1 top byte below
     * 0x10), with the PLLs the PRJ009 demo's U-Boot sets; their MPLL
     * dividers are stored less one. libimp gives the T32Pro-A no DDR size.
     */
    { "t32prozl", 0x10032005, 0x55550000, 0, MNOD(100, 1, 2, 1),
      MNOD(667, 6, 1, 0), 64, 32, 128 }, /* 1200/1334 */
    { "t32prozn", 0x10032005, 0x77770000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 128, 32, 128 }, /* 1200/1066 */
    { "t32prozx", 0x10032005, 0x66660000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 256, 32, 128 }, /* 1200/1066 */
    { "t32provl", 0x10032005, 0xCCCC0000, 0, MNOD(100, 1, 2, 1),
      MNOD(667, 6, 1, 0), 64, 32, 128 }, /* 1200/1334 */
    { "t32provn", 0x10032005, 0xDDDD0000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 128, 32, 128 }, /* 1200/1066 */
    { "t32provx", 0x10032005, 0xFFFF0000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 256, 32, 128 }, /* 1200/1066 */
    { "t32provnp", 0x10032005, 0xBBBB0000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 128, 32, 128 }, /* 1200/1066 */
    { "t32proa", 0x10032005, 0x44440000, 0, MNOD(100, 1, 2, 1),
      MNOD(667, 6, 1, 0), 128, 32, 128 }, /* 1200/1334 */
    { "cw080sn", 0x10032005, 0x01110000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 128, 32, 128 }, /* 1200/1066 */
    { "cw080snp", 0x10032005, 0x02220000, 0, MNOD(100, 1, 2, 1),
      MNOD(533, 6, 1, 0), 128, 32, 128 }, /* 1200/1066 */
    /*
     * T33 family (cpuid bits[27:12] = 0x0033, variant byte at efuse
     * 0x21C >> 24), with the PLLs the vendor U-Boot 2022.10 sets per grade
     * (PRJ008) and the RAM libimp gives; none names the A, which takes the
     * N's clocks
     */
    { "t33n", 0x10033004, 0x00000000, 0xAA000000, MNOD(475, 3, 4, 1),
      MNOD(75, 1, 2, 1), 128, 0, 0 }, /* 950/900 */
    { "t33l", 0x10033004, 0x00000000, 0x99000000, MNOD(475, 3, 4, 1),
      MNOD(325, 2, 3, 1), 64, 0, 0 }, /* 950/650 */
    { "t33dl", 0x10033004, 0x00000000, 0x11000000, MNOD(475, 3, 4, 1),
      MNOD(325, 2, 3, 1), 64, 0, 0 }, /* 950/650 */
    { "t33zl", 0x10033004, 0x00000000, 0x55000000, MNOD(297, 2, 4, 1),
      MNOD(275, 2, 3, 1), 64, 0, 0 }, /* 891/550 */
    { "t33zn", 0x10033004, 0x00000000, 0x77000000, MNOD(297, 2, 4, 1),
      MNOD(175, 1, 3, 1), 128, 0, 0 }, /* 891/700 */
    { "t33vl", 0x10033004, 0x00000000, 0xCC000000, MNOD(297, 2, 4, 1),
      MNOD(275, 2, 3, 1), 64, 0, 0 }, /* 891/550 */
    { "t33vn", 0x10033004, 0x00000000, 0xDD000000, MNOD(297, 2, 4, 1),
      MNOD(175, 1, 3, 1), 128, 0, 0 }, /* 891/700 */
    { "t33a", 0x10033004, 0x00000000, 0x44000000, MNOD(475, 3, 4, 1),
      MNOD(75, 1, 2, 1), 256, 0, 0 }, /* 950/900 */
    { "qemu-t33", 0x10033004, 0x00000000, 0xEE000000, MNOD(72, 1, 2, 1),
      MNOD(100, 1, 2, 1), 128, 0, 0 },
    /* Default */
    { "qemu", 0x10031003, 0xEE000000, 0, MNOD(116, 1, 2, 1), MNOD(100, 1, 2, 1),
      128, 32, 128 }, /* 1392/600 */
    { NULL }
};

static const T31Variant *ingenic_t31_find_variant(const char *name)
{
    if (name && name[0]) {
        for (int i = 0; t31_variants[i].name; i++) {
            if (g_ascii_strcasecmp(name, t31_variants[i].name) == 0) {
                return &t31_variants[i];
            }
        }
    }
    /* default: last entry before NULL sentinel = "qemu" */
    return &t31_variants[ARRAY_SIZE(t31_variants) - 2];
}

/*
 * The default, "" or no property, is the last row; a name that is not in
 * the table is an error that lists the ones that are
 */
bool ingenic_t31_check_variant(const char *name, Error **errp)
{
    g_autoptr(GString) known = g_string_new(NULL);

    if (!name || !name[0]) {
        return true;
    }
    for (int i = 0; t31_variants[i].name; i++) {
        if (g_ascii_strcasecmp(name, t31_variants[i].name) == 0) {
            return true;
        }
        g_string_append_printf(known, "%s%s", i ? ", " : "",
                               t31_variants[i].name);
    }
    error_setg(errp, "ingenic-t31: unknown soc-variant '%s', the known ones "
               "are: %s", name, known->str);
    return false;
}

const char *ingenic_t31_variant_name(IngenicT31State *s)
{
    const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);

    if (!g_str_has_prefix(v->name, "qemu")) {
        return v->name;
    }
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0031:
        return "t31";
    case 0x0033:
        return "t33";
    default:
        return NULL;
    }
}

void ingenic_t31_check_ram(IngenicT31State *s, uint64_t ram_size)
{
    const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);

    if (ram_size < (uint64_t)v->ram_mb * MiB) {
        warn_report("the %s has %" PRIu32 " MiB of RAM but -m gives %" PRIu64
                    " MiB: firmware built for it may not start",
                    v->name, v->ram_mb, ram_size / MiB);
    }
}

static IngenicPllFormat ingenic_t31_pll_format(const T31Variant *v)
{
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
    case 0x2000:        /* T20 */
        return INGENIC_PLL_MNOD_FRAC;
    case 0x0021:        /* T21 */
    case 0x0030:        /* T30 */
        return INGENIC_PLL_PLLREG;
    default:
        return INGENIC_PLL_MNOD;
    }
}

/*
 * CLKGR0 and CLKGR1 as the bootrom leaves them, read in USB boot (it has
 * started the SFC by then); the T33 is taken to match the T32
 */
static void ingenic_t31_clock_gates(const T31Variant *v, uint32_t *gr)
{
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
    case 0x2000:        /* T20 */
        gr[0] = 0x1fefff80;
        gr[1] = 0x000023ff;
        break;
    case 0x0023:        /* T23 */
        gr[0] = 0x1befff80;
        gr[1] = 0x000033ff;
        break;
    case 0x0032:        /* T32 */
    case 0x0033:        /* T33 */
        gr[0] = 0xf1b9ffe0;
        gr[1] = 0x0000eb3b;
        break;
    default:            /* T21, T30, T31 */
        gr[0] = 0x1fefff80;
        gr[1] = 0x000033ff;
        break;
    }
}

/*
 * The CPM as thingino's U-Boot leaves it, for a -kernel boot: the PLLs
 * (CPAPCR and CPMPCR, lock bit apart), CPCCR and the dividers U-Boot sets,
 * the I2S, LCD and the like keeping the reset values. A row is named by its
 * variants, else it is the one whose PLLs the variant's table gives; a
 * variant with no row keeps the reset values. Where thingino builds one
 * U-Boot for several parts, they share its row.
 *
 * Measured at the U-Boot prompt: T10L, T20X, T21N, T30X and T31X (the
 * 2013.07 builds), T23N, T23 dual and T23DL, T32LQ (the 2026.10 build). The
 * rows marked "source" were not read on a part: they are the 2026.10 U-Boot's
 * DTS and clock code, the dividers worked out by the rule the measured parts
 * of the family follow (the MAC and SFC clocks 50 MHz off the MPLL, the T32's
 * MSC0 25 MHz).
 */
typedef struct {
    const char *names;      /* space separated, NULL: matched by PLLs */
    uint32_t apll, mpll;
    uint32_t cpccr, ddrcdr, maccdr, msc0cdr, ssicdr;
    uint32_t extra[8];      /* offset and value, 0 ends */
} T31UbootClocks;

/* The VPU, CIM and ISP dividers, as the 2026.10 U-Boot parks them */
#define T23_PARKS   { 0x30, 0x60000000, 0x7c, 0x20000000, 0x80, 0x20000000 }
#define T32_PARKS(sfc0)  { 0x30, 0x60000000, 0x58, (sfc0), 0x7c, 0x60000000, \
                           0x80, 0x60000000 }

static const T31UbootClocks t31_uboot_clocks[] = {
    { NULL, 0x03b08909, 0x06405109, 0x9a7b5510, 0xa0000002,
      0xa0000017, 0x2000000e, 0xe0000017 },     /* T10L */
    { NULL, 0x04708909, 0x06405109, 0x9a7b5510, 0xa0000002,
      0xa0000017, 0x20000011, 0xe0000017 },     /* T10N */
    { NULL, 0x03b08909, 0x07d0c909, 0x9a794410, 0xa0000001,
      0x60000013, 0x2000000e, 0xa000000e },     /* T20L */
    { "t20n", 0x04708909, 0x07d0c909, 0x9a794410, 0xa0000001,
      0x60000013, 0x20000011, 0xa0000011 },
    /*
     * The T20X as the stock thingino U-Boot leaves it, read on a Wyze Cam
     * v2: its MPLL 1000 MHz (not the 1200 of its old table), MSC0 from the
     * MPLL, SSI from the MPLL too; the MAC's is the 2013.07 build's
     */
    { "t20x", 0x04708909, 0x07d0c909, 0x9a794410, 0xa0000001,
      0x60000013, 0x80000014, 0xa0000013 },
    /*
     * The T20Z, as our U-Boot leaves it when it flash-boots in this model
     * (its stock SPL sets the same PLLs and CPCCR): APLL 909.31 MHz, MPLL
     * 1200 and the DDR at a third of it. The MAC's clock stays parked, the
     * MSC0 24 MHz and the SFC 100 MHz off the MPLL. No board's U-Boot
     * prompt was read.
     */
    { "t20z", 0x04b08909, 0x03204909, 0x9a7b5510, 0xa0000002,
      0x60000000, 0xa0000031, 0xa000000b },
    { NULL, 0x04704849, 0x04a04849, 0x9a773310, 0xa0000001,
      0x60000023, 0x20000007, 0x50000010 },     /* T21N */
    /* The T23's MAC clock is left parked unless U-Boot brings the MAC up */
    { "t23n t23x", 0x1290d109, 0x06405109, 0x9a7b5510, 0xa0000001,
      0x60000000, 0x60000031, 0x50000017, T23_PARKS },
    { "t23dl", 0x1290d109, 0x06405109, 0x9a7b5510, 0xa0000001,
      0x60000017, 0x60000031, 0x50000017, T23_PARKS },
    /* source: APLL 1400 MPLL 1200, the DDR at MPLL/3; the ZX takes the ZN's */
    { "t23zn t23zx", 0x15e0d109, 0x06405109, 0x9a7b5510, 0xa0000002,
      0x60000000, 0x60000031, 0x50000017, T23_PARKS },
    { "t23dn", 0x15e0d109, 0x06405109, 0x9a7b5510, 0xa0000001,
      0x60000000, 0x60000031, 0x50000017, T23_PARKS },
    { NULL, 0x07c05049, 0x07c08829, 0x9a773310, 0xa0000001,
      0x60000013, 0x2000000e, 0x5000000e },     /* T30L */
    { NULL, 0x04a04849, 0x07c08829, 0x9a773310, 0xa0000001,
      0x60000013, 0x20000012, 0x50000011 },     /* T30N, T30X */
    { NULL, 0x09508829, 0x09508829, 0x9a7b5510, 0xa0000001,
      0x60000017, 0x20000018, 0x50000017 },     /* T30A */
    { NULL, 0x05405109, 0x07d05909, 0x9a773310, 0xa0000001,
      0x60000013, 0x20000014, 0x50000013 },     /* T31L */
    /* thingino builds the ZL with the N's U-Boot */
    { "t31n t31zl", 0x07505109, 0x07d05909, 0x9a773310, 0xa0000001,
      0x60000013, 0x2000001c, 0x50000013 },
    /* thingino builds the ZX and ZC with the X's U-Boot */
    { "t31x t31zx t31al t31zc", 0x07405109, 0x06405109, 0x9a7b5510,
      0xa0000001, 0x60000017, 0x2000001c, 0x50000017 },
    /* source: APLL 1512 MPLL 1500, the DDR at MPLL/2 */
    { "t31a", 0x07e05109, 0x07d05109, 0x9a7b5510, 0xa0000001,
      0x6000001d, 0x2000001e, 0x5000001d },
    /* source: APLL 1104 MPLL 1000 as the L's tree */
    { "t31lc", 0x05c05109, 0x07d05909, 0x9a773310, 0xa0000001,
      0x60000013, 0x20000016, 0x50000013 },
    /*
     * T32LQ: measured (APLL 900 MPLL 1200, the DDR 300 MHz). The SFC0's own
     * divider, 50 MHz, and the MSC0's 25 MHz, off the MPLL; the SSI has none
     */
    { NULL, 0x04b05109, 0x06405109, 0x9a7b5510, 0xa0000003,
      0x20000000, 0x6000c02f, 0, T32_PARKS(0x60000117) },
    /* source: T32NQ, XQ and A, APLL 1200 MPLL 900, the DDR 450 MHz */
    { NULL, 0x06405109, 0x04b05109, 0x9a052210, 0xa0000001,
      0x20000000, 0x6000c023, 0, T32_PARKS(0x60000111) },
    /* source: T32VN, VX, ZN, ZX and the like, APLL 900 MPLL 1400, DDR 350 */
    { NULL, 0x04b05109, 0x0af05909, 0x9a094410, 0xa0000003,
      0x20000000, 0x6000c037, 0, T32_PARKS(0x6000011b) },
    /*
     * T33, source: the PLL words, CPCCR and the DDR divider the SPL writes
     * (its bit 7 and 6 set), by the DDR bin of the grade
     */
    /*
     * T32 Pro and CW080 (PRJ009, PRJ010), source: the SDK 2.1.0
     * uboot-2022.10 PRJ tree (configs/PRJ009_*_goat_sfcnor_defconfig,
     * include/configs/PRJ.h lines 12-23, tools/ingenic-tools/
     * pll_params_creator and arch/mips/mach-xburst/PRJ/pllsetting.c), which
     * the legacy uboot/ pll.c agrees with: APLL 1200 drives the CPU (CDIV 1,
     * L2 /2), the MPLL the buses and the DDR, whose clock is half the MT/s.
     * AHB0 and AHB2 stay at or under 200 MHz and PCLK is their /2. The
     * MSC0 and SFC0 dividers were not read from a U-Boot: they follow the
     * 25 MHz rule of the T32 rows above.
     * The ZN, ZX, VN, VX, VNP (1066 MT/s DDR3) and CW080 take MPLL 1066
     */
    { "t32prozn t32prozx t32provn t32provx t32provnp cw080sn cw080snp",
      0, 0, 0x9a0b5510, 0xa0000001,
      0x20000000, 0x6000c02a, 0, T32_PARKS(0x60000114) },
    /*
     * The ZL and VL (DDR2 667 MT/s) and the A (its defconfig's 667) take
     * MPLL 1334: AHB 190.6, PCLK 95.3 and the DDR 333.5 MHz
     */
    { "t32prozl t32provl t32proa", 0, 0, 0x9a0d6610, 0xa0000003,
      0x20000000, 0x6000c035, 0, T32_PARKS(0x6000011a) },
    { "t33n t33a", 0x1db0e1c9, 0x04b051c9, 0x9a052210, 0xa0000001 },
    { "t33l t33dl", 0x1db0e1c9, 0x145099c9, 0x9a094410, 0xa0000003 },
    { "t33zl t33vl", 0x1290a1c9, 0x113099c9, 0x9a073310, 0xa0000003 },
    { "t33zn t33vn", 0x1290a1c9, 0x0af099c9, 0x9a094410, 0xa0000001 },
};

static bool t31_name_in(const char *names, const char *name)
{
    gchar **v = g_strsplit(names, " ", -1);
    bool found = false;

    for (int i = 0; v[i]; i++) {
        found |= !g_ascii_strcasecmp(v[i], name);
    }
    g_strfreev(v);
    return found;
}

static const T31UbootClocks *ingenic_t31_uboot_clocks(const T31Variant *v)
{
    for (int i = 0; i < ARRAY_SIZE(t31_uboot_clocks); i++) {
        if (t31_uboot_clocks[i].names &&
            t31_name_in(t31_uboot_clocks[i].names, v->name)) {
            return &t31_uboot_clocks[i];
        }
    }
    /* The PLL lock bit (2) reads 1 on silicon, 0 in the variant table */
    for (int i = 0; i < ARRAY_SIZE(t31_uboot_clocks); i++) {
        if (!t31_uboot_clocks[i].names &&
            (v->apll & ~4u) == t31_uboot_clocks[i].apll &&
            (v->mpll & ~4u) == t31_uboot_clocks[i].mpll) {
            return &t31_uboot_clocks[i];
        }
    }
    return NULL;
}

/* The T21's Ethernet PHY is inside the SoC; the others' is on the board */
static bool ingenic_t31_has_ephy(IngenicT31State *s)
{
    const T31Variant *v = (const T31Variant *)s->variant;

    return v && extract32(v->cpuid, 12, 16) == 0x0021;
}

/*
 * The CPM registers that read differently per family, as a T10L, T20X, T21N,
 * T23N, T30X, T31X and T32LQ read them out of reset: the I2S dividers (up to
 * the T30 at 0x60; the duty registers follow them), the T21's and T30's
 * memory power controls at 0xf0 to 0xf8, the T30's EPLL (0x58, off, as the
 * T21 manual resets a PLL), EXCLK_DS at 0x8c and the MAC PHY's speed at 0xe8
 * (the T21's with MAC_PHY_MD set). USBPCR (0x3c), USBVBFIL (0x44), USBPCR1
 * (0x48), and USBRDT (0x40) from the T21 on, are the T21 manual's: every
 * part reads them so at its bootrom, or once the kernel has set its own bits
 * in them; the T10's and T20's USBRDT reads 0x02000096 (the T20's bootrom
 * sets only its bit 27). INTR (0xb0) is read-only. DRCG (0xd0) reads 1 on
 * every part at its bootrom; the T32's SFC dividers and second MSC divider
 * read as the T32LQ's, and its first MSC divider as it reads under the
 * vendor U-Boot, which sets only its source (its bootrom's USB boot tries
 * the SD card with it).
 */
static void ingenic_t31_cpm_resets(DeviceState *cpm, const T31Variant *v,
                                   const uint32_t *extra, int nextra)
{
    static const uint32_t t10[] = { 0x40, 0x02000096, 0x3c, 0x409919b8,
                                    0x44, 0x00ff0080, 0xd0, 0x00000001,
                                    0x60, 0x00002002, 0x48, 0x8a800090,
                                    0xe8, 0x40000000, 0xb0, 0x00000003,
                                    0xb8, 0xffffffff };
    static const uint32_t t20[] = { 0x40, 0x02000096, 0x3c, 0x409919b8,
                                    0x44, 0x00ff0080, 0xd0, 0x00000001,
                                    0x60, 0x00002002, 0x48, 0x8a800090,
                                    0xe8, 0x40000000, 0xb0, 0x00000001 };
    static const uint32_t t21[] = { 0x3c, 0x409919b8, 0x44, 0x00ff0080,
                                    0xd0, 0x00000001, 0x60, 0x00100002,
                                    0xf0, 0x01041041, 0xf4, 0x01041041,
                                    0xf8, 0xffffffff, 0x40, 0x00000004,
                                    0x48, 0x8a800090, 0x8c, 0x00000002,
                                    0xe8, 0x40c00000, 0xb0, 0x00000001 };
    static const uint32_t t30[] = { 0x3c, 0x409919b8, 0x44, 0x00ff0080,
                                    0xd0, 0x00000001, 0x60, 0x00100002,
                                    0x58, 0x06305040, 0xf0, 0x01041041,
                                    0xf4, 0x01041041, 0xf8, 0xffffffff,
                                    0x40, 0x00000004, 0x48, 0x8a800090,
                                    0x8c, 0x00000002, 0xe8, 0x40000000,
                                    0xb0, 0x00000001 };
    static const uint32_t t31[] = { 0x3c, 0x409919b8, 0x44, 0x00ff0080,
                                    0xd0, 0x00000001, 0x70, 0x00100002,
                                    0x84, 0x00100002, 0x40, 0x00000004,
                                    0x48, 0x8a800090, 0x8c, 0x00000020,
                                    0xe8, 0x40000000, 0xb0, 0x00000001 };
    static const uint32_t t32[] = { 0x3c, 0x409919b8, 0x44, 0x00ff0080,
                                    0x70, 0x00100002, 0x84, 0x00100002,
                                    0x40, 0x00000004, 0x48, 0x8a800090,
                                    0x8c, 0x00000020, 0xe8, 0x80000000,
                                    0x58, 0x00000100, 0xa4, 0x00108000,
                                    0xac, 0x00000100, 0xd0, 0x00000001,
                                    0xb0, 0x00000001, 0x68, 0x0010c000 };
    const uint32_t *r;
    int n;
    QList *l;

    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
        r = t10;
        n = ARRAY_SIZE(t10);
        break;
    case 0x2000:        /* T20 */
        r = t20;
        n = ARRAY_SIZE(t20);
        break;
    case 0x0021:
        r = t21;
        n = ARRAY_SIZE(t21);
        break;
    case 0x0030:
        r = t30;
        n = ARRAY_SIZE(t30);
        break;
    case 0x0032:
        if (v->cpuid == T32PRO_CPUID) {
            /* its reset values are not measured, only U-Boot's writes */
            r = t32;
            n = 0;
            break;
        }
        r = t32;
        n = ARRAY_SIZE(t32);
        break;
    case 0x0033:
        return;
    default:
        r = t31;
        n = ARRAY_SIZE(t31);
        break;
    }
    l = qlist_new();
    for (int i = 0; i < n; i++) {
        qlist_append_int(l, r[i]);
    }
    for (int i = 0; i < nextra; i++) {
        qlist_append_int(l, extra[i]);
    }
    qdev_prop_set_array(cpm, "resets", l);
}

/*
 * The CPM registers that keep only some bits of a write, as each family's
 * part reads back what the vendor U-Boot writes: the DDR, VPU, RSA and ISP
 * dividers are four bits (it writes 0xff), the T32's ISP divider keeps
 * bits 6 and 3:0 of its low byte, and the T10's and T20's I2S divider drops
 * bit 27. The T33's are unmeasured.
 */
static void ingenic_t31_cpm_wmasks(DeviceState *cpm, const T31Variant *v)
{
    static const uint32_t t10[] = { 0x2c, 0xff00000f, 0x30, 0xff00000f,
                                    0x80, 0xff00000f, 0x60, 0xf7ffffff };
    static const uint32_t t21[] = { 0x2c, 0xff00000f, 0x30, 0xff00000f,
                                    0x64, 0xd40000ff, 0x80, 0xff00000f };
    static const uint32_t t30[] = { 0x2c, 0xff00000f, 0x30, 0xff00000f,
                                    0x80, 0xff00000f };
    static const uint32_t t31[] = { 0x2c, 0xff00000f, 0x30, 0xff00000f,
                                    0x4c, 0xff00000f, 0x64, 0xd40000ff,
                                    0x80, 0xff00000f };
    static const uint32_t t32[] = { 0x2c, 0xff00000f, 0x30, 0xff00000f,
                                    0x80, 0xffffff4f };
    const uint32_t *r;
    int n;
    QList *l;

    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:
    case 0x2000:
        r = t10;
        n = ARRAY_SIZE(t10);
        break;
    case 0x0021:
        r = t21;
        n = ARRAY_SIZE(t21);
        break;
    case 0x0030:
        r = t30;
        n = ARRAY_SIZE(t30);
        break;
    case 0x0032:
        if (v->cpuid == T32PRO_CPUID) {
            return;
        }
        r = t32;
        n = ARRAY_SIZE(t32);
        break;
    case 0x0033:
        return;
    default:
        r = t31;
        n = ARRAY_SIZE(t31);
        break;
    }
    l = qlist_new();
    for (int i = 0; i < n; i++) {
        qlist_append_int(l, r[i]);
    }
    qdev_prop_set_array(cpm, "wmasks", l);
}

Clock *ingenic_t31_cpu_clock(IngenicT31State *s)
{
    const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);
    DeviceState *cpm = DEVICE(&s->cpm);
    uint32_t gr[2];
    uint32_t uboot_regs[6 + 8];
    int nuboot = 0;
    const T31UbootClocks *u = NULL;

    ingenic_t31_clock_gates(v, gr);
    qdev_prop_set_uint32(cpm, "clkgr0", gr[0]);
    qdev_prop_set_uint32(cpm, "clkgr1", gr[1]);
    qdev_prop_set_uint8(cpm, "pll-format", ingenic_t31_pll_format(v));
    /* The T32Pro and CW080 keep their MPLL's dividers less one */
    qdev_prop_set_uint8(cpm, "mpll-format", v->cpuid == T32PRO_CPUID
                        ? INGENIC_PLL_MNOD_OD1 : ingenic_t31_pll_format(v));
    qdev_prop_set_bit(cpm, "srbc1", extract32(v->cpuid, 12, 16) == 0x0030);
    qdev_prop_set_bit(cpm, "epll", extract32(v->cpuid, 12, 16) == 0x0030);
    /* The T10's and T20's USBRDT hold any write; a T10L and T20X read so */
    if (extract32(v->cpuid, 12, 16) != 0x0005 &&
        extract32(v->cpuid, 12, 16) != 0x2000) {
        qdev_prop_set_uint32(cpm, "usbrdt-mask", 0x88000007);
    }
    /*
     * The VPLL is off at power-on, and so the bootrom leaves it (the T10 has
     * none); the firmware starts it, our U-Boot on the T20, T21 and T30 only
     * if it finds it off. A -kernel boot gets it as U-Boot leaves it.
     */
    {
        MachineState *ms = MACHINE(qdev_get_machine());
        bool kernel = ms->kernel_filename && !ms->firmware;

        switch (extract32(v->cpuid, 12, 16)) {
        case 0x0005:
            qdev_prop_set_uint32(cpm, "vpll", 0);
            break;
        case 0x2000:
            qdev_prop_set_uint32(cpm, "vpll", kernel ? 0x0320490d : 0x010049c0);
            break;
        case 0x0021:
        case 0x0030:
            qdev_prop_set_uint32(cpm, "vpll", kernel ? 0x0310086d : 0x06305040);
            break;
        case 0x0023:
            qdev_prop_set_uint32(cpm, "vpll", 0x010049c4);
            break;
        case 0x0031:
            qdev_prop_set_uint32(cpm, "vpll", kernel ? 0x0640510d : 0x010049c0);
            break;
        case 0x0032:
            if (v->cpuid != T32PRO_CPUID) {
                qdev_prop_set_uint32(cpm, "vpll",
                                     kernel ? 0x0c60910d : 0x010049c0);
            } else if (kernel) {
                /* VPLL 1080 MHz: M 90, N 1, OD1 2, OD0 1 */
                qdev_prop_set_uint32(cpm, "vpll", 0x05a0510d);
            }
            break;
        default:
            break;
        }
    }
    /* SRBC's acks that read 1 with no stop asked, at U-Boot as under Linux */
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:
        qdev_prop_set_uint32(cpm, "srbc-held", 0x00900000);
        break;
    case 0x2000:
        qdev_prop_set_uint32(cpm, "srbc-held", 0x00820000);
        break;
    case 0x0021:
        qdev_prop_set_uint32(cpm, "srbc-held", 0x00000200);
        break;
    case 0x0030:
        qdev_prop_set_uint32(cpm, "srbc-held", 0x00820200);
        break;
    default:
        break;
    }
    /* The I2S clock's place and mux routes, as the vendor kernels' cgu_i2s */
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:        /* T10: bit 31 picks SCLK_A or the MPLL */
        qdev_prop_set_uint8(cpm, "i2s-cdr", INGENIC_T31_I2S_CDR_ONE_M13);
        qdev_prop_set_uint32(cpm, "i2s-mux", 0x1100);
        break;
    case 0x2000:        /* T20: SCLK_A, MPLL, VPLL, VPLL */
        qdev_prop_set_uint8(cpm, "i2s-cdr", INGENIC_T31_I2S_CDR_ONE_M13);
        qdev_prop_set_uint32(cpm, "i2s-mux", 0x2210);
        break;
    case 0x0021:
        qdev_prop_set_uint8(cpm, "i2s-cdr", INGENIC_T31_I2S_CDR_ONE);
        break;
    case 0x0030:        /* T30: SCLK_A, MPLL, VPLL, EPLL */
        qdev_prop_set_uint8(cpm, "i2s-cdr", INGENIC_T31_I2S_CDR_ONE);
        qdev_prop_set_uint32(cpm, "i2s-mux", 0x3210);
        break;
    }
    qdev_prop_set_bit(cpm, "isp-mux", extract32(v->cpuid, 12, 16) == 0x0032);
    if (extract32(v->cpuid, 12, 16) == 0x0021) {
        qdev_prop_set_uint8(cpm, "i2s-duty", INGENIC_T31_I2S_DUTY_T21);
    } else if (extract32(v->cpuid, 12, 16) == 0x0032 &&
               v->cpuid != T32PRO_CPUID) {
        qdev_prop_set_uint8(cpm, "i2s-duty", INGENIC_T31_I2S_DUTY_T32);
    }
    /*
     * The T23's IVDC gate, which reads 1 shut; its LZMA engine needs that
     * and the VPU's, bit 0, open
     */
    if (extract32(v->cpuid, 12, 16) == 0x0023) {
        qdev_prop_set_uint8(cpm, "ivdc-gate", 3);
        qdev_prop_set_uint32(cpm, "lzma-gates", BIT(3) | BIT(0));
    }
    /*
     * A -kernel boot gets the dividers as U-Boot leaves them, which the
     * kernel's clock tree reads: the AHB and APB buses at 200 MHz on a
     * T31X, not the CPU's. Firmware boots set their own.
     */
    {
        MachineState *ms = MACHINE(qdev_get_machine());

        u = ms->kernel_filename && !ms->firmware ?
            ingenic_t31_uboot_clocks(v) : NULL;
        if (u) {
            uboot_regs[nuboot++] = 0x54;
            uboot_regs[nuboot++] = u->maccdr;
            uboot_regs[nuboot++] = 0x68;
            uboot_regs[nuboot++] = u->msc0cdr;
            uboot_regs[nuboot++] = 0x74;
            uboot_regs[nuboot++] = u->ssicdr;
            for (int i = 0; u->extra[i]; i += 2) {
                uboot_regs[nuboot++] = u->extra[i];
                uboot_regs[nuboot++] = u->extra[i + 1];
            }
            qdev_prop_set_uint32(cpm, "cpccr", u->cpccr);
            qdev_prop_set_uint32(cpm, "ddrcdr", u->ddrcdr);
        }
    }
    ingenic_t31_cpm_resets(cpm, v, uboot_regs, nuboot);
    ingenic_t31_cpm_wmasks(cpm, v);
    /* A T32LQ keeps every bit of a write to 0x74, bit 27 too */
    if (extract32(v->cpuid, 12, 16) == 0x0032 ||
        extract32(v->cpuid, 12, 16) == 0x0033) {
        qdev_prop_set_bit(cpm, "ssicdr-ce28", false);
    }
    if (extract32(v->cpuid, 12, 16) == 0x0032 ||
        extract32(v->cpuid, 12, 16) == 0x0033) {
        qdev_prop_set_uint8(cpm, "riscv-gate", 22);
        qdev_prop_set_uint8(cpm, "isp-gate", 19);
    }
    /* The LCD controller's gate, CLKGR0 bit 24 on a T21N, T23N and T31X */
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:
    case 0x0030:
    case 0x0032:
    case 0x0033:
        break;
    default:
        qdev_prop_set_uint8(cpm, "lcd-gate", 24);
        break;
    }
    qdev_prop_set_bit(cpm, "ephy", extract32(v->cpuid, 12, 16) == 0x0021);
    /* A T31X's HASH engine reads 0x00108001 with CLKGR0 bit 18 set */
    if (extract32(v->cpuid, 12, 16) == 0x0031) {
        qdev_prop_set_uint8(cpm, "hash-gate", 18);
    }
    /* CIMCDR's CE and source PLL gate the MCLK as measured on a T31X */
    qdev_prop_set_bit(cpm, "cim-pll-check",
                      extract32(v->cpuid, 12, 16) == 0x0031);
    /*
     * A gated UART reads 0: CLKGR0 bits 11 to 13 on a T32LQ, 14 to 16 on
     * a T10L, T21N, T23DL and T31X (the T20's and T30's by their kernels)
     */
    qdev_prop_set_uint8(cpm, "uart-gate",
                        extract32(v->cpuid, 12, 16) == 0x0032 ||
                        extract32(v->cpuid, 12, 16) == 0x0033 ? 11 : 14);
    /*
     * The clocks as the bootrom leaves them for an SPL, which on a flash
     * boot the stand-in for it hands on: SCLK_A from EXTCLK, every PLL off
     * as at power-on (the bootrom's USB boot alone starts the APLL, and
     * only if it finds it off, as a T31's does at 0xbfc00624), DDRCDR the
     * T21 manual's with, on the T21, T23 and T31, the change enable their
     * bootroms set. With -bios the bootrom does that last itself. A -kernel
     * boot gets the PLLs as the variant's firmware leaves them; the T32 Pro
     * and T33 are unmeasured and keep those too.
     */
    {
        MachineState *ms = MACHINE(qdev_get_machine());
        bool kernel = ms->kernel_filename && !ms->firmware;
        uint32_t fam = extract32(v->cpuid, 12, 16);

        if (kernel && (fam == 0x0032 || fam == 0x0033)) {
            /* The gates as a T32LQ's U-Boot leaves them */
            qdev_prop_set_uint32(cpm, "clkgr0", 0xf1b9ef60);
        } else if (kernel) {
            /* U-Boot opens UART1's gate, and no other, on a T10L to T31X */
            qdev_prop_set_uint32(cpm, "clkgr0", gr[0] & ~(1u << 15));
        }
        if (kernel || fam == 0x0033 || v->cpuid == T32PRO_CPUID) {
            qdev_prop_set_uint32(cpm, "apll", u && u->apll ? u->apll : v->apll);
            qdev_prop_set_uint32(cpm, "apll-frac", v->apll_frac);
            qdev_prop_set_uint32(cpm, "mpll", u && u->mpll ? u->mpll : v->mpll);
            if (ms->firmware) {
                qdev_prop_set_uint32(cpm, "cpccr", 0x55800000);
            }
        } else {
            uint32_t off = fam == 0x0021 || fam == 0x0030 ? 0x06305040
                                                           : 0x010049c0;

            qdev_prop_set_uint32(cpm, "cpccr", 0x55800000);
            qdev_prop_set_uint32(cpm, "apll", off);
            qdev_prop_set_uint32(cpm, "apll-frac", 0);
            qdev_prop_set_uint32(cpm, "mpll", off);
            qdev_prop_set_uint32(cpm, "ddrcdr",
                                 !ms->firmware && (fam == 0x0021 ||
                                                   fam == 0x0023 ||
                                                   fam == 0x0031)
                                 ? 0x60000000 : 0x40000000);
        }
    }
    return ingenic_t31_cpm_cpu_clock(&s->cpm);
}

void ingenic_t31_cpu_props(IngenicT31State *s, DeviceState *cpu)
{
    const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);
    uint32_t fam;

    qdev_prop_set_uint32(cpu, "prid", v->prid);
    qdev_prop_set_uint32(cpu, "l1i-cache-size", v->l1_kib * KiB);
    qdev_prop_set_uint32(cpu, "l1d-cache-size", v->l1_kib * KiB);
    qdev_prop_set_uint32(cpu, "l2-cache-size", v->l2_kib * KiB);
    qdev_prop_set_bit(cpu, "mxu", v->mxu == T31_MXU2);
    qdev_prop_set_bit(cpu, "cop2", v->mxu != T31_NO_COP2);
    /* Only the T32 and T33 bootroms and SPLs write CP0 $9 select 4 */
    fam = extract32(v->cpuid, 12, 16);
    qdev_prop_set_bit(cpu, "btbctl", fam == 0x0032 || fam == 0x0033);
}

/*
 * The eFuse controller and fuse contents by family, as a T10L, T20X,
 * T21N, T23N, T23DL, T30X, T31X, T32LQ and T33L read when their read
 * protocol is driven from U-Boot. The T33's controller is taken to match
 * the T32's.
 */
typedef struct {
    uint32_t ctrl_mask;     /* the bits of reg 0x000 that read back */
    uint8_t addr_bits;      /* the fuse address at bit 21 */
    uint8_t len_bits;       /* by byte: the length less one at bit 16 */
    hwaddr mirror;          /* the first window word that mirrors its fuse */
    uint8_t words;          /* the array's size, mirrored from 0x200 */
    uint8_t period;         /* the array repeats every this many words */
    bool blank;             /* no fuse is blown */
    bool tail;              /* 0x200 + 4 * words up to 0x2ff reads word 4 */
    bool zkey_twice;        /* the zkey also fills word 4 byte 2 (0x212) */
    uint32_t word[16];      /* the fuses no property or variant sets */
} IngenicT31Efuse;

/* T10 and T20 address the array by byte: an address and a length */
static const IngenicT31Efuse ingenic_t10_efuse = {
    .ctrl_mask = 0x8fe30000, .addr_bits = 7, .len_bits = 2,
    .mirror = 0x200, .words = 24, .blank = true,
};

/*
 * Word 15 is the MXU licence: the first four MD5 state words XORed, from
 * the IV a5e95a16 b4f84b07 c3073cf8 d2162de9 over four copies of words
 * 0-2 and (~h << 16 | h), h the low half of word 4, zero-padded to 512
 * bytes. The vendor kernels deny unkeyed threads the MXU when it is
 * neither 0 nor that; 0x5f8040b7 is the model's chip ID's. A T20X, T30X
 * and T31X match theirs, a T21N misses by bit 24, T23 and T32 read 0.
 */
#define EFUSE_MXU_LICENCE   0x5f8040b7
#define EFUSE_T23N_TYPE1    0x11111111

/* The T20's window shows its grade and licence but not its chip ID */
static const IngenicT31Efuse ingenic_t20_efuse = {
    .ctrl_mask = 0x0fe70000, .addr_bits = 7, .len_bits = 3,
    .mirror = 0x238, .words = 24, .word = { [15] = EFUSE_MXU_LICENCE },
};

/*
 * A T20Z's window also shows word 13 (0x234), at the offset the T20X's
 * reads 0; read from a board with the grade (0x238) and the licence.
 */
static const IngenicT31Efuse ingenic_t20z_efuse = {
    .ctrl_mask = 0x0fe70000, .addr_bits = 7, .len_bits = 3,
    .mirror = 0x234, .words = 24, .word = { [15] = EFUSE_MXU_LICENCE },
};

/* From the T21 on, the address is a word index */
static const IngenicT31Efuse ingenic_t21_efuse = {
    .ctrl_mask = 0x07e00000, .addr_bits = 6,
    .mirror = 0x200, .words = 32, .tail = true,
    .word = { [4] = 0x01000000, [15] = EFUSE_MXU_LICENCE ^ BIT(24) },
};

/*
 * Word 5 is 0x40000000 on a T23DL and 0xc0000000 on a T23N (both read
 * on silicon); the other grades are taken to read the DL's
 */
static const IngenicT31Efuse ingenic_t23_efuse = {
    .ctrl_mask = 0x03e00000, .addr_bits = 5,
    .mirror = 0x200, .words = 32, .tail = true,
    .word = { [4] = 0x01000000, [5] = 0x40000000 },
};

/* A T30X's window shows its 32 words twice; words 24 to 31 read 0 */
static const IngenicT31Efuse ingenic_t30_efuse = {
    .ctrl_mask = 0x03e00000, .addr_bits = 5,
    .mirror = 0x200, .words = 64, .period = 32,
    .word = { [4] = 0x01000000, [15] = EFUSE_MXU_LICENCE },
};

/*
 * The window reads 32 words (1024 bits), 0x200-0x27f; the key hash is words
 * 16-23 and the bootrom touches nothing above. Words 24-31 hold fused data
 * on a locked T31 (the model has none to give: efuse-file fills them), and
 * 0x280-0x2ff read word 4 in all 32 words. A locked T31 showed this over
 * the whole tail, a T21N, T23N and T23DL over 0x280-0x28f with word 4 =
 * 0x01000000; it is not the last window word (word 31 reads 0 on those),
 * and whether it is the last word the controller read is unknown.
 */
static const IngenicT31Efuse ingenic_t31_efuse_part = {
    .ctrl_mask = 0x03e00000, .addr_bits = 5,
    .mirror = 0x200, .words = 32, .tail = true,
    .word = { [4] = 0x01000000, [15] = EFUSE_MXU_LICENCE },
};

/*
 * The T32 SPL clears 0x008, writes the word index, sets bit 0 and polls
 * 0x008 bit 0. A T32NQ read word 4 as 0x21030000 (secure boot on; with
 * 0x21000000 stock firmware prints "WARNING: scboot disabled"), words
 * 16-23 as the SHA-256 of its RSA public modulus and words 40-47 as the
 * key its vendor's dm-crypt reads as T32_OTP_FDEKEY; 0x200-0x2ff mirror
 * all 64. Device-specific fuses come from efuse-security=, efuse-keyhash=
 * and efuse-fdekey=, never from here.
 */
/*
 * A T33L reads a 32-word array, twice over the window (words 32-63 repeat
 * 0-31): words 3 and 4 as 0x00802100 and 0x00002000, word 7 as its type
 * byte over 0xdd (0x99dd0000), and 0 at 0x238 and everywhere else. The 0xdd
 * is taken to be the family's.
 */
static const IngenicT31Efuse ingenic_t33_efuse = {
    .ctrl_mask = 0x0fe00000, .addr_bits = 7,
    .mirror = 0x200, .words = 64, .period = 32,
    .word = { [3] = 0x00802100, [4] = 0x00002000, [7] = 0x00dd0000 },
};

/*
 * A T33ZN, from the one dump of it: words 3, 4 and 7 as 0x00932100,
 * 0x0e00 under the ID's check byte twice (bytes 0x213 and 0x212 alike) and
 * 0x77ff0000, the rest 0, the 32 words twice over the window, word 13
 * included, secure boot off. Word 3 is bootcfg 0x93 on the T33L's bootrom
 * (ROM UART off, quad SFC read, poll-count reader) over seccfg 0x2100.
 * Which of words 3, 4 and 7 belong to the part and which to the one
 * camera's production is unknown (two dumps in all). The vendor's libimp
 * and SPLs read byte 0x213 alone, so the other Z and V parts and the DL
 * keep the T33L's words with that byte and no copy in 0x212.
 */
static const IngenicT31Efuse ingenic_t33zn_efuse = {
    .ctrl_mask = 0x0fe00000, .addr_bits = 7,
    .mirror = 0x200, .words = 64, .period = 32, .zkey_twice = true,
    .word = { [3] = 0x00932100, [4] = 0x00000e00, [7] = 0x00ff0000 },
};

static const IngenicT31Efuse ingenic_t32_efuse = {
    .ctrl_mask = 0x0fe00000, .addr_bits = 7,
    .mirror = 0x200, .words = 64,
    .word = { [4] = 0x21000000, [5] = 0x40000000, [6] = 0x00000006,
              [12] = 0x00008888 },
};

static const IngenicT31Efuse *ingenic_t31_efuse(IngenicT31State *s)
{
    switch (extract32(s->harb0_cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
        return &ingenic_t10_efuse;
    case 0x2000:        /* T20 */
        if (s->variant &&
            !strcmp(((const T31Variant *)s->variant)->name, "t20z")) {
            return &ingenic_t20z_efuse;
        }
        return &ingenic_t20_efuse;
    case 0x0021:        /* T21 */
        return &ingenic_t21_efuse;
    case 0x0023:        /* T23 */
        return &ingenic_t23_efuse;
    case 0x0030:        /* T30 */
        return &ingenic_t30_efuse;
    case 0x0031:        /* T31 */
        return &ingenic_t31_efuse_part;
    case 0x0033:        /* T33 */
        if (s->variant &&
            !strcmp(((const T31Variant *)s->variant)->name, "t33zn")) {
            return &ingenic_t33zn_efuse;
        }
        return &ingenic_t33_efuse;
    default:
        return &ingenic_t32_efuse;
    }
}

/* The fuse word mirrored at window offset @offset */
static uint32_t ingenic_t31_efuse_fuse(IngenicT31State *s, hwaddr offset)
{
    const IngenicT31Efuse *e = ingenic_t31_efuse(s);

    if (e->period && offset >= 0x200) {
        offset = 0x200 + (offset - 0x200) % (4 * e->period);
    }
    if (s->efuse_dump_words && offset >= 0x200 && !(offset & 3) &&
        (offset - 0x200) / 4 < s->efuse_dump_words) {
        return s->efuse_dump[(offset - 0x200) / 4];
    }
    if (e->blank) {
        return 0;
    }

    switch (offset) {
    case EFUSE_SERIAL0:
    case EFUSE_SERIAL1:
    case EFUSE_SERIAL2:
        return s->efuse_chipid[(offset - EFUSE_SERIAL0) / 4];
    case EFUSE_MXU_WORD:
        /* From the chip ID, with the part's own difference (a T21N's) */
        return e->word[15] ?
               ingenic_efuse_mxu_licence(s->efuse_chipid,
                                         ingenic_t31_efuse_fuse(s, 0x210)) ^
               e->word[15] ^ EFUSE_MXU_LICENCE : 0;
    case EFUSE_WORD12:
        return e->word[12] | s->efuse_word12_check;
    case EFUSE_WORD13:
        return s->efuse_word13;
    case 0x210:
        if (s->efuse_security) {
            return s->efuse_security;
        }
        if (s->efuse_zkey) {
            uint32_t w = deposit32(e->word[4], 24, 8, s->efuse_zkey);

            return e->zkey_twice ? deposit32(w, 16, 8, s->efuse_zkey) : w;
        }
        return e->word[4];
    case 0x214:
        /* word 5: the T23N's differs from the rest of the family's */
        if (e == &ingenic_t23_efuse &&
            s->efuse_subsoctype1 == EFUSE_T23N_TYPE1) {
            return 0xc0000000;
        }
        return e->word[5];
    case EFUSE_SUBREMARK:
        return 0x00000000;
    case EFUSE_T33_VARIANT: /* 0x21C */
        return s->efuse_t33_variant | e->word[7];
    case 0x21F:
        return 0x00000000;
    case EFUSE_SUBSOCTYPE1: /* 0x238 */
        if (s->efuse_subsoctype1 || e == &ingenic_t33_efuse ||
            e == &ingenic_t33zn_efuse) {
            return s->efuse_subsoctype1;
        }
        return 0x99991111;
    default:
        if (offset >= 0x240 && offset < 0x260) {
            return s->efuse_keyhash[(offset - 0x240) / 4];
        }
        if (offset >= 0x2a0 && offset < 0x2c0) {
            return s->efuse_fdekey[(offset - 0x2a0) / 4];
        }
        if (offset & 3 || offset >= 0x200 + 4 * ARRAY_SIZE(e->word)) {
            return 0;
        }
        return e->word[(offset - 0x200) / 4];
    }
}

/* Fuse word @idx */
static uint32_t ingenic_t31_efuse_word(IngenicT31State *s, uint32_t idx)
{
    return idx < ingenic_t31_efuse(s)->words ?
           ingenic_t31_efuse_fuse(s, 0x200 + 4 * idx) : 0;
}

/*
 * What a read started from reg 0x000 puts in the data register: the word
 * indexed, or by byte the bytes from the address, little-endian; a read
 * of more than four leaves the first four.
 */
static uint32_t ingenic_t31_efuse_fetch(IngenicT31State *s)
{
    const IngenicT31Efuse *e = ingenic_t31_efuse(s);
    uint32_t addr = extract32(s->efuse_ctrl, 21, e->addr_bits);
    uint32_t len, data = 0;

    if (!e->len_bits) {
        return ingenic_t31_efuse_word(s, addr);
    }
    len = MIN(extract32(s->efuse_ctrl, 16, e->len_bits) + 1, 4);
    for (uint32_t i = 0; i < len; i++) {
        uint32_t a = addr + i;

        data |= extract32(ingenic_t31_efuse_word(s, a / 4), 8 * (a % 4), 8)
                << (8 * i);
    }
    return data;
}

static uint32_t ingenic_t31_efuse_value(IngenicT31State *s, hwaddr offset)
{
    const IngenicT31Efuse *e = ingenic_t31_efuse(s);

    if (offset >= 0x200 && offset < 0x200 + 4 * e->words) {
        return offset >= e->mirror ? ingenic_t31_efuse_fuse(s, offset) : 0;
    }
    if (e->tail && offset >= 0x200 + 4 * e->words && offset < 0x300) {
        return ingenic_t31_efuse_fuse(s, 0x210);
    }

    switch (offset) {
    case 0x000:
        return s->efuse_ctrl;
    case 0x008:
        /* Bits 15:8 show the top byte of the security word */
        return s->efuse_state |
               (ingenic_t31_efuse_fuse(s, 0x210) >> 16 & 0xff00);
    case 0x00c:
        return s->efuse_data;
    case 0x014:
        return 0;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: unhandled read at 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }
}

static uint64_t ingenic_t31_efuse_read(void *opaque, hwaddr offset,
                                       unsigned size)
{
    IngenicT31State *s = opaque;
    const IngenicT31Efuse *e = ingenic_t31_efuse(s);
    uint32_t value = ingenic_t31_efuse_value(s, offset);

    /*
     * A window read goes through the controller: the data register keeps
     * the word, and done clears, as a T31X reads them after one
     */
    if (offset >= e->mirror && offset < 0x200 + 4 * e->words) {
        s->efuse_data = ingenic_t31_efuse_value(s, offset & ~3);
        s->efuse_state &= ~1;
    }
    trace_ingenic_t31_efuse_read(offset, value);
    return value;
}

static void ingenic_t31_efuse_write(void *opaque, hwaddr offset,
                                    uint64_t value, unsigned size)
{
    IngenicT31State *s = opaque;

    trace_ingenic_t31_efuse_write(offset, value);
    switch (offset) {
    case 0x000:
        /* Bit 0 starts a read, done at once; bit 1 would blow fuses */
        if (value & 2) {
            qemu_log_mask(LOG_UNIMP, "%s: fuse programming\n", __func__);
        }
        s->efuse_ctrl = value & ingenic_t31_efuse(s)->ctrl_mask;
        if (value & 1) {
            s->efuse_data = ingenic_t31_efuse_fetch(s);
            s->efuse_state |= 1;
        }
        break;
    case 0x008:
        /* Writing 0 clears done; nothing sets it but a read */
        s->efuse_state &= value;
        break;
    }
}

static const MemoryRegionOps ingenic_t31_efuse_ops = {
    .read = ingenic_t31_efuse_read,
    .write = ingenic_t31_efuse_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 1, .max_access_size = 4 },
};

/* Memory map - physical addresses (KSEG1 = phys | 0xA0000000) */
const hwaddr ingenic_t31_memmap[] = {
    /* APB bus */
    [INGENIC_T31_DEV_CPM]       = 0x10000000,
    [INGENIC_T31_DEV_INTC]      = 0x10001000,
    [INGENIC_T31_DEV_TCU]       = 0x10002000,
    [INGENIC_T31_DEV_RTC]       = 0x10003000,
    [INGENIC_T31_DEV_GPIO]      = 0x10010000,
    [INGENIC_T31_DEV_AIC]       = 0x10020000,
    [INGENIC_T31_DEV_CODEC]     = 0x10021000,
    [INGENIC_T31_DEV_UART0]     = 0x10030000,
    [INGENIC_T31_DEV_UART1]     = 0x10031000,
    [INGENIC_T31_DEV_UART2]     = 0x10032000,
    [INGENIC_T31_DEV_DMIC]      = 0x10034000,
    [INGENIC_T31_DEV_SSI0]      = 0x10043000,
    [INGENIC_T31_DEV_SSI1]      = 0x10044000,
    [INGENIC_T31_DEV_I2C0]      = 0x10050000,
    [INGENIC_T31_DEV_I2C1]      = 0x10051000,
    [INGENIC_T31_DEV_I2C2]      = 0x10052000,
    [INGENIC_T31_DEV_USBPHY]    = 0x10060000,
    [INGENIC_T31_DEV_DES]       = 0x10061000,
    [INGENIC_T31_DEV_SADC]      = 0x10070000,
    [INGENIC_T31_DEV_DTRNG]     = 0x10072000,

    /* Standalone */
    [INGENIC_T31_DEV_OST]       = 0x12000000,

    /* AHB0 bus */
    [INGENIC_T31_DEV_HARB0]     = 0x13000000,
    [INGENIC_T31_DEV_DDR_PHY]   = 0x13011000,
    [INGENIC_T31_DEV_LCDC]      = 0x13050000,
    [INGENIC_T31_DEV_IPU]       = 0x13080000,
    [INGENIC_T31_DEV_DDRC]      = 0x134f0000,

    /* AHB1 bus (video) */
    [INGENIC_T31_DEV_SCH]       = 0x13200000,
    [INGENIC_T31_DEV_VDMA]      = 0x13210000,
    [INGENIC_T31_DEV_EFE]       = 0x13240000,
    [INGENIC_T31_DEV_MCE]       = 0x13250000,
    [INGENIC_T31_DEV_DBLK]      = 0x13270000,
    [INGENIC_T31_DEV_VMAU]      = 0x13280000,
    [INGENIC_T31_DEV_SDE]       = 0x13290000,
    [INGENIC_T31_DEV_AUX]       = 0x132a0000,
    [INGENIC_T31_DEV_TCSM]      = 0x132c0000,
    [INGENIC_T31_DEV_JPGC]      = 0x132e0000,
    [INGENIC_T31_DEV_SRAM]      = 0x132f0000,
    [INGENIC_T31_DEV_ISP]       = 0x13300000,

    /* AHB2 bus */
    [INGENIC_T31_DEV_HARB2]     = 0x13400000,
    [INGENIC_T31_DEV_NEMC]      = 0x13410000,
    [INGENIC_T31_DEV_PDMA]      = 0x13420000,
    [INGENIC_T31_DEV_AES]       = 0x13430000,
    [INGENIC_T31_DEV_SFC]       = 0x13440000,
    [INGENIC_T31_DEV_MSC0]      = 0x13450000,
    [INGENIC_T31_DEV_MSC1]      = 0x13460000,
    [INGENIC_T31_DEV_HASH]      = 0x13480000,
    [INGENIC_T31_DEV_RSA]       = 0x134c0000,
    [INGENIC_T31_DEV_GMAC]      = 0x134b0000,
    [INGENIC_T31_DEV_OTG]       = 0x13500000,
    [INGENIC_T31_DEV_EFUSE]     = 0x13540000,

    /* Memory */
    [INGENIC_T31_DEV_SDRAM]     = 0x00000000,
};

/* Unimplemented devices - stubbed with LOG_UNIMP on access */
static const struct {
    const char *name;
    hwaddr base;
    hwaddr size;
} ingenic_t31_unimp[] = {
    /* CPM is a real device model, not stubbed */
    /* INTC is a real device model, not stubbed */
    /* GPIO is a real device model, not stubbed */
    { "ingenic-t31-aic",    0x10020000, 4 * KiB },
    { "ingenic-t31-codec",  0x10021000, 4 * KiB },
    { "ingenic-t31-dmic",   0x10034000, 4 * KiB },
    /* SSI0/SSI1 are real device models, not stubbed */
    /* I2C0-I2C2 are real device models, not stubbed */
    /* DES is a real device model, but for the T33 */
    /* SADC is a real device model, not stubbed */
    /* OST is a real device model, not stubbed */
    /* HARB0 uses SoC ID stub */
    /* DDR PHY is a real device model, not stubbed */
    { "ingenic-t31-i2d",    0x13030000, 4 * KiB },
    /*
     * The T23 4.4 kernel's vinit initcall stores a magic word at
     * 0x12221010 (outside every DT node) before registering the VPU;
     * a bus error there panics init. Nothing else lives in this 1 MiB.
     */
    { "ingenic-t23-vpu-ctl", 0x12200000, 1 * MiB },
    /*
     * T32 NPU register windows. tnpu_core_init touches 0x12700000 and
     * 0x12608000; unmapped, those raise a data bus error that oopses the
     * module's init and takes a userspace process down with it.
     */
    { "ingenic-t32-tnpu0",  0x12600000, 64 * KiB },
    { "ingenic-t32-tnpu1",  0x12700000, 64 * KiB },
    { "ingenic-t31-ipu",    0x13080000, 4 * KiB },
    /* DDRC is a real device model, not stubbed */
    { "ingenic-t31-isp",    0x13300000, 1024 * KiB },
    /* NEMC (NFI) is a real device model, not stubbed */
    /* PDMA is a real device now, not unimplemented */
    /* AES is a real device model, not stubbed */
    /* SFC is a real device model, not stubbed */
    /* MSC0/MSC1 are real device models, not stubbed */
    /* HASH and RSA are real device models */
    /* GMAC is a real device model, not stubbed */
    { "ingenic-t31-otg",    0x13500000, 68 * KiB },
    /* EFUSE uses SoC variant stub */
};

/*
 * The families, by cpuid bits 27:12. The T32Pro and CW080, a T32's family
 * at revision 5, count as T33s: the vendor trees build them with its
 * peripherals.
 */
#define FAM_T10     (1 << 0)
#define FAM_T20     (1 << 1)
#define FAM_T21     (1 << 2)
#define FAM_T23     (1 << 3)
#define FAM_T30     (1 << 4)
#define FAM_T31     (1 << 5)
#define FAM_T32     (1 << 6)
#define FAM_T33     (1 << 7)
#define FAM_ALL     0xff

/* Windows only some families have, from the vendor kernels' soc/base.h */
static const struct {
    const char *name;
    hwaddr base;
    hwaddr size;
    uint32_t fams;
} ingenic_t31_family_unimp[] = {
    /* The video encoder (VPU, HELIX, AVPU or RADIX); TCSM and SRAM are RAM */
    { "ingenic-xb1-vpu",       0x13200000, 1 * MiB,    FAM_ALL },
    { "ingenic-xb1-radix",     0x13600000, 1 * MiB,    FAM_T30 },
    { "ingenic-t32-ivdc",      0x13100000, 960 * KiB,  FAM_T32 | FAM_T33 },
    /* The bus monitors, which a T20X, T30X and T32LQ read as 0 */
    { "ingenic-t32-monitor",   0x13090000, 64 * KiB,   FAM_T32 | FAM_T33 },
    { "ingenic-t30-monitor",   0x130f0000, 64 * KiB,   FAM_T20 | FAM_T30 },
    { "ingenic-t32-tnpu",      0x12500000, 64 * KiB,   FAM_T32 | FAM_T33 },
    { "ingenic-t32-fstram",    0x10004000, 4 * KiB,    FAM_T32 | FAM_T33 },
    /* The T10's receiver window, which reads 0 */
    { "ingenic-xb1-mipi-csi",  0x10040000, 4 * KiB,    FAM_T10 },
    /* DMIC */
    { "ingenic-xb1-dmic",      0x10022000, 4 * KiB,    FAM_T20 },
    { "ingenic-xb1-dmic",      0x10023000, 4 * KiB,    FAM_T21 | FAM_T30 },
    { "ingenic-t32-dmic",      0x134d0000, 64 * KiB,   FAM_T32 | FAM_T33 },
    { "ingenic-t33-des",       0x10061000, 4 * KiB,    FAM_T33 },
    /*
     * Past the T32's three UARTs (the T33 has a fourth there): a T32LQ
     * reads 0 and drops writes with every clock gate open
     */
    { "ingenic-t32-uart3",     0x10033000, 4 * KiB,    FAM_T32 },
    /*
     * The rest of the OTG's 256 KiB (the vendor trees' window), past the
     * DWC2's registers and FIFOs: a T32LQ reads 0 and drops writes there,
     * its OTG clock on
     */
    { "ingenic-t32-otg-rest",  0x13511000, 188 * KiB,  FAM_T32 | FAM_T33 },
    /* The T10L's, with CLKGR0 bit 16 clear too; a T30X's the same */
    { "ingenic-t10-uart2",     0x10032000, 4 * KiB,    FAM_T10 | FAM_T30 },
    /* A T30X reads 0 with every CLKGR1 gate open (it has no DTRNG gate) */
    { "ingenic-t30-dtrng",     0x10072000, 4 * KiB,    FAM_T30 },
    /*
     * The LCD controller of the T20, T21, T23 and T31 is a real device; a
     * T30X's is another, a smaller DPU, a register window of its own, and a
     * T10L's reads 0 everywhere with its CLKGR0 bit 24 set or clear (the
     * vendor clock tree has no LCD gate); the rest are unmeasured
     */
    { "ingenic-t31-lcdc",      0x13050000, 4 * KiB,
      FAM_T10 | FAM_T32 | FAM_T33 },
};

/*
 * A CW080 has the T32Pro's cpuid but the T33's ISP: the SDK 2.1.0's
 * libPRJ010-firmware.hex (kernel-5.10.260/arch/mips/xburst/lib/isp/PRJ010)
 * reads the list triggers at 0x22010 and 0x22014 and calls
 * tisp_rcfg_t33_write_all_reg (tisp_rcfg_cfg_end_interrupt), where the
 * PRJ009's firmware (tisp_rcfg.o in libPRJ009-firmware.hex) writes 0x1c010.
 * The SDK U-Boot tells the part by a soc_version under 0x10 (ddr_innophy.c:
 * not zero and no high nibble is a PRJ010; SN is 0x01, DDR3, in
 * ddr_innophy.h's SOC_CONFIG_LIST), the type1 top byte here. The CW080
 * datasheet lists no Ethernet MAC pins and the SDK's PRJ010.dtsi leaves
 * its MAC node disabled; whether the block is fused off is unmeasured, so
 * it stays.
 */
static bool ingenic_t31_cw080(const T31Variant *v)
{
    uint8_t ver = v->type1 >> 24;

    return v->cpuid == T32PRO_CPUID && ver && ver < 0x10;
}

const IngenicRomGpio *ingenic_t31_rom_gpio(IngenicT31State *s,
                                           uint32_t *stride)
{
    const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);

    *stride = 0x1000;
    switch (extract32(v->cpuid, 12, 16)) {
    case 0x0005:
    case 0x2000:
        *stride = 0x100;
        return ingenic_rom_gpio_t10;
    case 0x0021:
        return ingenic_rom_gpio_t21;
    case 0x0023:
        return ingenic_rom_gpio_t23;
    case 0x0030:
        return ingenic_rom_gpio_t30;
    case 0x0032:
        return v->cpuid == T32PRO_CPUID ? NULL : ingenic_rom_gpio_t32;
    case 0x0033:
        return NULL;
    default:
        return ingenic_rom_gpio_t31;
    }
}

static uint32_t ingenic_t31_family_bit(uint32_t cpuid)
{
    switch (extract32(cpuid, 12, 16)) {
    case 0x0005: return FAM_T10;
    case 0x2000: return FAM_T20;
    case 0x0021: return FAM_T21;
    case 0x0023: return FAM_T23;
    case 0x0030: return FAM_T30;
    case 0x0032:
        return cpuid == T32PRO_CPUID ? FAM_T33 : FAM_T32;
    case 0x0033: return FAM_T33;
    default:     return FAM_T31;
    }
}

static void ingenic_t31_init(Object *obj)
{
    IngenicT31State *s = INGENIC_T31(obj);

    s->memmap = ingenic_t31_memmap;

    object_initialize_child(obj, "cpm", &s->cpm, TYPE_INGENIC_T31_CPM);
    object_initialize_child(obj, "ddrc", &s->ddrc, TYPE_INGENIC_DDRC);
    object_initialize_child(obj, "sfc", &s->sfc, TYPE_INGENIC_T31_SFC);
    object_initialize_child(obj, "sfc1", &s->sfc1, TYPE_INGENIC_T31_SFC);
    object_initialize_child(obj, "gmac", &s->gmac, TYPE_INGENIC_GMAC);
    object_initialize_child(obj, "tcu", &s->tcu, TYPE_INGENIC_TCU);
    object_initialize_child(obj, "sysost", &s->sysost, TYPE_INGENIC_SYSOST);
    object_initialize_child(obj, "sysost1", &s->sysost1, TYPE_INGENIC_SYSOST);
    object_initialize_child(obj, "gpio", &s->gpio, TYPE_INGENIC_GPIO);
    object_initialize_child(obj, "sadc", &s->sadc, TYPE_INGENIC_SADC);
    object_initialize_child(obj, "intc", &s->intc, TYPE_INGENIC_INTC);
    object_initialize_child(obj, "i2c0", &s->i2c[0], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "i2c1", &s->i2c[1], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "i2c2", &s->i2c[2], TYPE_INGENIC_I2C);
    object_initialize_child(obj, "ssi0", &s->ssi[0], TYPE_INGENIC_SSI);
    object_initialize_child(obj, "ssi1", &s->ssi[1], TYPE_INGENIC_SSI);
    object_initialize_child(obj, "ssi-slv", &s->ssi_slv,
                            TYPE_INGENIC_SSI_SLV);
    object_initialize_child(obj, "sslv", &s->sslv, TYPE_INGENIC_SSLV);
    object_initialize_child(obj, "aes", &s->aes, TYPE_INGENIC_AES);
    object_initialize_child(obj, "des", &s->des, TYPE_INGENIC_DES);
    object_initialize_child(obj, "i2d", &s->i2d, TYPE_INGENIC_I2D);
    object_initialize_child(obj, "ldc", &s->ldc, TYPE_INGENIC_LDC);
    object_initialize_child(obj, "ldc-irq", &s->ldc_irq, TYPE_OR_IRQ);
    object_initialize_child(obj, "usbphy", &s->usbphy, TYPE_INGENIC_USBPHY);
    object_initialize_child(obj, "dphy", &s->dphy, TYPE_INGENIC_DPHY);
    object_initialize_child(obj, "msc0", &s->msc[0], TYPE_INGENIC_MSC);
    object_initialize_child(obj, "msc1", &s->msc[1], TYPE_INGENIC_MSC);
    object_initialize_child(obj, "sdhci0", &s->sdhci[0], TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "sdhci1", &s->sdhci[1], TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "dwc2", &s->dwc2, TYPE_DWC2_USB);
    object_initialize_child(obj, "pdma", &s->pdma, TYPE_INGENIC_PDMA);
    object_initialize_child(obj, "rtc", &s->rtc, TYPE_INGENIC_RTC);
    object_initialize_child(obj, "dtrng", &s->dtrng, TYPE_INGENIC_DTRNG);
    object_initialize_child(obj, "riscv", &s->riscv, TYPE_INGENIC_RISCV);
    object_initialize_child(obj, "pwm", &s->pwm, TYPE_INGENIC_PWM);
    object_initialize_child(obj, "tnpu", &s->tnpu, TYPE_INGENIC_TNPU);
    object_initialize_child(obj, "tnna", &s->tnna, TYPE_INGENIC_TNNA);
    object_initialize_child(obj, "hash", &s->hash, TYPE_INGENIC_HASH);
    object_initialize_child(obj, "rsa", &s->rsa, TYPE_INGENIC_RSA);
    object_initialize_child(obj, "lzma0", &s->lzma[0], TYPE_INGENIC_LZMA);
    object_initialize_child(obj, "lzma1", &s->lzma[1], TYPE_INGENIC_LZMA);
    object_initialize_child(obj, "aic", &s->aic, TYPE_INGENIC_AIC);
    object_initialize_child(obj, "dmic", &s->dmic, TYPE_INGENIC_DMIC);
    object_initialize_child(obj, "as-dmic", &s->as_dmic, TYPE_INGENIC_AS_DMIC);
    object_initialize_child(obj, "avpu", &s->avpu, TYPE_INGENIC_AVPU);
    object_initialize_child(obj, "ipu", &s->ipu, TYPE_INGENIC_IPU);
    object_property_add_const_link(OBJECT(&s->dwc2), "dma-mr",
                                   OBJECT(get_system_memory()));
}

/* Eight fuse words from 64 hex digits, each most significant first */
static void ingenic_t31_efuse_hex(const char *p, uint32_t *w)
{
    for (unsigned i = 0; i < 8 && *p; i++) {
        unsigned long v = 0;
        for (int j = 0; j < 8 && *p; j++, p++) {
            unsigned d = (*p >= 'a') ? *p - 'a' + 10 :
                         (*p >= 'A') ? *p - 'A' + 10 : *p - '0';
            v = (v << 4) | (d & 0xf);
        }
        w[i] = (uint32_t)v;
    }
}

/* What a T33's OTG window reads around its RAM: all ones, writes dropped */
static uint64_t ingenic_t31_ones_read(void *opaque, hwaddr addr, unsigned size)
{
    return MAKE_64BIT_MASK(0, size * 8);
}

static void ingenic_t31_ones_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
}

static const MemoryRegionOps ingenic_t31_ones_ops = {
    .read = ingenic_t31_ones_read,
    .write = ingenic_t31_ones_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void ingenic_t31_otg_ram(void *opaque, int n, int level)
{
    IngenicT31State *s = opaque;

    memory_region_set_enabled(&s->otg_window, level);
}

static void ingenic_t31_realize(DeviceState *dev, Error **errp)
{
    IngenicT31State *s = INGENIC_T31(dev);
    unsigned i;

    if (!ingenic_t31_check_variant(s->soc_variant, errp)) {
        return;
    }
    /* The model's chip ID unless given; a dump overrides every word */
    s->efuse_chipid[0] = 0x725C2516;
    s->efuse_chipid[1] = 0x94FE0281;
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

    {
        const T31Variant *v = ingenic_t31_find_variant(s->soc_variant);
        s->efuse_subsoctype1 = v->type1;
        s->efuse_t33_variant = v->t33var;
        s->harb0_cpuid = v->cpuid;
        s->variant = v;
        /*
         * As the bootrom leaves them after its own reads, the second of
         * which a T31X's controller shows (the T20's, T21's and T30's
         * bootroms make the same); with -bios, the bootrom does them
         */
        if (!MACHINE(qdev_get_machine())->firmware) {
            s->efuse_state = 1;
            switch (extract32(v->cpuid, 12, 16)) {
            case 0x2000:
                s->efuse_ctrl = 0x02c10000;
                break;
            case 0x0021:
            case 0x0030:
            case 0x0031:
                s->efuse_ctrl = 0x00a00000;
                break;
            default:
                break;
            }
        }
        /*
         * What the fast-boot SDKs' libimp and SPLs check, each computed
         * from the chip ID as Ingenic fuses it. The Zeratul and Tassadar
         * parts sign it in word 13 (a T30Z's, a T31ZX's): the SPLs stop on
         * a zero there and libimp exits "Invalid chip type" unless it is
         * the signature. The DL and DN parts carry a crc8 of word 0 in
         * word 12 (a T23DL's), and a T33's Z, V and DL parts a key of the
         * ID in byte 0x213, class 2, which its libimp and SPL take. Word
         * 13 reads 0 on the others, a T31X's and a T23DL's as well. A
         * T20Z's word 13 is non-zero on a board, but that chip's ID is not
         * visible in the T20's window: the rule is assumed to be the
         * others'.
         */
        static const char *const signed_parts[] = {
            "t20z", "t30z", "t31zl", "t31zx", "t31zc", "t31a", "t23zn",
            "t23zx", "t32zl", "t32zn", "t32zx", "t32vl", "t32vn", "t32vnp",
            "t32vx", "t32prozl", "t32prozn", "t32prozx", "t32provl", "t32provn",
            "t32provx", "t32provnp",
        };
        static const char *const crc_parts[] = { "t23dl", "t23dn", "t32dl" };
        static const char *const zkey_parts[] = {
            "t33zl", "t33zn", "t33vl", "t33vn", "t33dl",
        };

        for (i = 0; i < ARRAY_SIZE(signed_parts); i++) {
            if (!s->efuse_word13 && !strcmp(v->name, signed_parts[i])) {
                s->efuse_word13 = ingenic_efuse_chip_sign(s->efuse_chipid);
            }
        }
        for (i = 0; i < ARRAY_SIZE(crc_parts); i++) {
            if (!strcmp(v->name, crc_parts[i])) {
                uint8_t c = ingenic_efuse_crc8(s->efuse_chipid[0]);

                /* The SPLs of a T23DL and a T32DL take a zero as 0x5a */
                if (!c && (!strcmp(v->name, "t23dl") ||
                           !strcmp(v->name, "t32dl"))) {
                    c = 0x5a;
                }
                s->efuse_word12_check = c << 16;
            }
        }
        for (i = 0; i < ARRAY_SIZE(zkey_parts); i++) {
            if (!strcmp(v->name, zkey_parts[i])) {
                s->efuse_zkey = 0x80 | ingenic_efuse_key6(s->efuse_chipid);
            }
        }
        /* A T33ZL's SPL also passes a non-zero word 13 (a T33ZN reads 0) */
        if (!s->efuse_word13 && !strcmp(v->name, "t33zl")) {
            s->efuse_word13 = 1;
        }
    }

    if (s->efuse_keyhash_hex) {
        ingenic_t31_efuse_hex(s->efuse_keyhash_hex, s->efuse_keyhash);
    }
    if (s->efuse_fdekey_hex) {
        ingenic_t31_efuse_hex(s->efuse_fdekey_hex, s->efuse_fdekey);
    }

    /* CPM */
    sysbus_realize(SYS_BUS_DEVICE(&s->cpm), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpm), 0,
                    s->memmap[INGENIC_T31_DEV_CPM]);

    /*
     * DDR controller at 0x134f0000, its PHY at 0x13011000, the APB page
     * over the PHY window's second half (the T32 and T33 have their
     * controller's own registers there instead), and the empty DDRC1 page
     * at 0x13010000, also at 0x13020000 on the T10 and T20.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        const char *apb = fam & FAM_T10 ? "t10" : fam & FAM_T20 ? "t20"
                          : fam & FAM_T21 ? "t21" : fam & FAM_T23 ? "t23"
                          : fam & FAM_T30 ? "t30" : fam & FAM_T31 ? "t31"
                          : NULL;

        if (apb) {
            qdev_prop_set_string(DEVICE(&s->ddrc), "apb", apb);
        }
        sysbus_realize(SYS_BUS_DEVICE(&s->ddrc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 0,
                        s->memmap[INGENIC_T31_DEV_DDRC]);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 1,
                        s->memmap[INGENIC_T31_DEV_DDR_PHY]);
        if (apb) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->ddrc), 2,
                                    0x13012000, 1);
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ddrc), 3, 0x13010000);
        if (fam & (FAM_T10 | FAM_T20)) {
            static MemoryRegion ddrc1_t20;

            memory_region_init_alias(&ddrc1_t20, OBJECT(dev), "ddrc1-t20",
                                     &s->ddrc.ddrc1_iomem, 0, 4 * KiB);
            memory_region_add_subregion(get_system_memory(), 0x13020000,
                                        &ddrc1_t20);
        }
    }

    /* SFC: IRQ -> INTC source 7 (IRQ_SFC). */
    if (extract32(s->harb0_cpuid, 12, 16) == 0x0032 ||
        extract32(s->harb0_cpuid, 12, 16) == 0x0033) {
        qdev_prop_set_uint32(DEVICE(&s->sfc), "fsm-idle", 0x00010111);
        qdev_prop_set_uint32(DEVICE(&s->sfc1), "fsm-idle", 0x00010111);
        qdev_prop_set_bit(DEVICE(&s->sfc), "des-alias", true);
        qdev_prop_set_bit(DEVICE(&s->sfc1), "des-alias", true);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->sfc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sfc), 0,
                    s->memmap[INGENIC_T31_DEV_SFC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sfc), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 7));

    /* T32/T33 SFC1: the flash given as -drive if=mtd,index=1; IRQ -> 13 */
    qdev_prop_set_uint8(DEVICE(&s->sfc1), "unit", 1);
    sysbus_realize(SYS_BUS_DEVICE(&s->sfc1), &error_fatal);
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;

        if (cpufam == 0x0032 || cpufam == 0x0033) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->sfc1), 0, 0x13490000);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->sfc1), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 13));
        }
    }

    /*
     * GMAC: a -nic, else a bare -netdev id=n0 (the run scripts' convention).
     * Only one of them may set the netdev property.
     */
    if (!qemu_configure_nic_device(DEVICE(&s->gmac), true, NULL) &&
        !qemu_configure_nic_device(DEVICE(&s->gmac), false, "ingenic-gmac")) {
        NetClientState *nc = qemu_find_netdev("n0");

        if (nc) {
            qdev_prop_set_netdev(DEVICE(&s->gmac), "netdev", nc);
        }
    }
    qdev_prop_set_bit(DEVICE(&s->gmac), "ephy", ingenic_t31_has_ephy(s));
    /*
     * A T20 silicon's MAC reports the interface its CPM selects as the
     * active PHY interface (RMII read back after U-Boot had selected it)
     */
    if (s->variant &&
        extract32(((const T31Variant *)s->variant)->cpuid, 12, 16) == 0x2000) {
        qdev_prop_set_bit(DEVICE(&s->gmac), "intf-cpm", true);
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "mac-intf", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->gmac),
                                                           "phy-intf", 0));
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->gmac), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gmac), 0,
                    s->memmap[INGENIC_T31_DEV_GMAC]);
    if (ingenic_t31_has_ephy(s)) {
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ephy-up", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->gmac),
                                                           "ephy-up", 0));
    }
    /* GMAC IRQ -> INTC source 55 (bank 1 bit 23) */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->gmac), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 55));
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;

        /* The T32's MACPHYC has its own layout, unmeasured with a MAC on */
        if (cpufam != 0x0032 && cpufam != 0x0033) {
            qdev_connect_gpio_out_named(DEVICE(&s->gmac), "speed-100", 0,
                                        qdev_get_gpio_in_named(DEVICE(&s->cpm),
                                                               "mac-speed",
                                                               0));
        }
    }

    /*
     * USB OTG (DWC2) at 0x13500000 -> INTC source 21 (IRQ_OTG).
     * In bootrom-analysis mode (-bios), enable the deterministic
     * gadget-boot enumeration so the bootrom's USB-boot path can
     * enumerate and receive an SPL. The DWC2 model still gates this on
     * "no USB host device attached", so normal host-mode use is intact.
     */
    {
        MachineState *ms = MACHINE(qdev_get_machine());
        if (ms && ms->firmware) {
            object_property_set_bool(OBJECT(&s->dwc2), "gadget-boot", true,
                                     &error_abort);
        }
    }
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        /*
         * The T32 Pro was not on the bench: it takes the T32LQ's GHWCFG3,
         * the nearest part measured. A T33L's core is its own: OTG mode 2
         * (neither HNP nor SRP), 2488 words of FIFO RAM, no input filters,
         * and smaller FIFO sizes out of reset, read in host mode; its device
         * FIFOs (unmeasured) are laid out as every other part's
         */
        ingenic_dwc2_config(OBJECT(&s->dwc2),
                            fam & (FAM_T32 | FAM_T33) ?
                            INGENIC_DWC2_GHWCFG3_T32 :
                            INGENIC_DWC2_GHWCFG3_T31);
        if (v && extract32(v->cpuid, 12, 16) == 0x0033) {
            Object *o = OBJECT(&s->dwc2);

            object_property_set_uint(o, "ghwcfg2", INGENIC_DWC2_GHWCFG2_T33,
                                     &error_abort);
            object_property_set_uint(o, "ghwcfg3", INGENIC_DWC2_GHWCFG3_T33,
                                     &error_abort);
            object_property_set_uint(o, "ghwcfg4", INGENIC_DWC2_GHWCFG4_T33,
                                     &error_abort);
            object_property_set_uint(o, "grxfsiz", 0x00000a00, &error_abort);
            object_property_set_uint(o, "gnptxfsiz", 0x0a000a00, &error_abort);
            object_property_set_uint(o, "hptxfsiz", 0x0a001400, &error_abort);
            object_property_set_uint(o, "dieptxf-depth", 0xa00, &error_abort);
        }
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->dwc2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dwc2), 0,
                    s->memmap[INGENIC_T31_DEV_OTG]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dwc2), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 21));
    /*
     * Thingino's userspace usb-role tool toggles the OTG role by
     * writing CPM_USBRDT (0x10000040). Wire CPM's otg-id-change pin
     * to the DWC2 otg-id-change input so role changes update GOTGCTL
     * and fire CONIDSTSCHNG into the kernel.
     */
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "otg-id-change", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->dwc2),
                                                       "otg-id-change", 0));

    /* PDMA at 0x13420000, IRQ -> INTC source 10 (IRQ_PDMA) */
    sysbus_realize(SYS_BUS_DEVICE(&s->pdma), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pdma), 0,
                    s->memmap[INGENIC_T31_DEV_PDMA]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->pdma), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 10));

    /*
     * TCU - 8 timer/PWM channels + the global registers + the embedded
     * OST (U-Boot's clocksource), all on one page. The watchdog overlaps
     * the low 16 bytes at higher priority.
     */
    /*
     * TMR's reset as a T10L, T20X, T23N, T31X and T32LQ read it: the first
     * four have channels 0 to 3 only and TMR has no bits for the rest. The
     * T33's is unmeasured.
     */
    switch (extract32(s->harb0_cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
    case 0x2000:        /* T20 */
    case 0x0023:
        qdev_prop_set_uint32(DEVICE(&s->tcu), "flags", 0x000f800f);
        break;
    case 0x0031:
        qdev_prop_set_uint32(DEVICE(&s->tcu), "flags", 0x000f800f);
        /* a T31X's TCSR holds bits 0 to 9 and 11, and bit 11 stops it */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tcsr-mask", 0x00000bff);
        qdev_prop_set_bit(DEVICE(&s->tcu), "tcsr-bit11-stops", true);
        /* a stopped channel drops every write */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "stop-drops", 0xf);
        break;
    case 0x0032:
        /*
         * A T32LQ has channels 0 to 3 only: 4 to 7 read 0, drop writes and
         * their TSR bits cannot be set. Its TMR still reads 0x01ff80ff
         * out of reset and TMSR/TMCR move all eight channels' bits and
         * bit 24, TFSR sets the eight channels' flags, but TFR and TMR
         * take no direct write and TFSR does not set bit 24 (read at a
         * U-Boot prompt). The other revision 4 grades are taken to share
         * its die. The T32 Pro (revision 5) is unmeasured: it has four
         * channels because the vendor T32 kernel it runs names channels
         * 0 to 3 only (devicetree and PWM), as it does on every part
         * measured so far (T10, T20, T21, T31, T32LQ, T40, T41, A1: the
         * driver's count is the silicon's). Its other T32LQ behaviour
         * stays unmeasured.
         */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "flags", 0x01ff80ff);
        qdev_prop_set_uint32(DEVICE(&s->tcu), "channels", 4);
        if ((s->harb0_cpuid & 0xf) != 5) {
            qdev_prop_set_bit(DEVICE(&s->tcu), "flags-set-only", true);
            /* and stands at 0xffff with TCSR bit 23 (U-Boot, 1.2 s) */
            qdev_prop_set_bit(DEVICE(&s->tcu), "chn-hold", true);
        }
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tdfr-reset", 0);
        /* a T32LQ's channels count only with TCSR's extra enable bits */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tcsr-mask", 0x00fffffc);
        qdev_prop_set_bit(DEVICE(&s->tcu), "tcsr-gated", true);
        /* and drops a write to TCNT while its channel is stopped */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "stop-drops", 0x4);
        /*
         * A T32LQ's is reset as soon as TDR is written below its count, a
         * clear then too late
         */
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-reset-above", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-clear-at-tick", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-tcnt-ro", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-no-ext", true);
        /* and WDTS does not stop it: a T32LQ counts on and resets */
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-wdts-runs", true);
        break;
    case 0x0033:
        /*
         * Four channels: the vendor T33 kernel names channels 0 to 3
         * only (devicetree and PWM), as the T32's does; TMR is unmeasured
         */
        qdev_prop_set_uint32(DEVICE(&s->tcu), "channels", 4);
        /*
         * WDTS taken to stop nothing, as on a T32LQ: the T33's vendor kernel
         * has the same restart, which leaves it set
         */
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-wdts-runs", true);
        /* a T33L's at U-Boot: as a T32's, but its clear lands at once */
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-reset-above", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-tcnt-ro", true);
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-no-ext", true);
        break;
    default:
        break;
    }
    /*
     * TSR out of reset has only WDTS set, so the watchdog's clock is off
     * until a TSCR write: read at a U-Boot prompt after two cold boots on
     * a T10L, T20X, T21N, T23N, T30X, T31X and T32LQ. The T33 is unmeasured
     * and keeps 0.
     */
    if (ingenic_t31_family_bit(s->harb0_cpuid) &
        (FAM_T10 | FAM_T20 | FAM_T21 | FAM_T23 | FAM_T30 | FAM_T31 |
         FAM_T32)) {
        qdev_prop_set_uint32(DEVICE(&s->tcu), "tsr-reset", 1u << 16);
    }
    /*
     * With WDTS set a T21N's, T23N's, T30X's and T31X's watchdog drops
     * writes to TDR, TCSR and TCER, which read what they held: tried at a
     * U-Boot prompt, the clock never cleared (TCER not on the T30X). The
     * others are unmeasured
     */
    if (ingenic_t31_family_bit(s->harb0_cpuid) &
        (FAM_T21 | FAM_T23 | FAM_T30 | FAM_T31)) {
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-wdts-drops", true);
    }
    /*
     * A T20X's, T21N's, T23N's, T30X's and T31X's watchdog counts on with
     * TCER clear; a T32LQ's and T33L's stands (the T10's is unmeasured)
     */
    if (ingenic_t31_family_bit(s->harb0_cpuid) &
        (FAM_T20 | FAM_T21 | FAM_T23 | FAM_T30 | FAM_T31)) {
        qdev_prop_set_bit(DEVICE(&s->tcu), "wdt-tcer-runs", true);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->tcu), &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(&s->tcu), "wdt-reset", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->cpm),
                                                       "wdt-reset", 0));
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->tcu), 0,
                    s->memmap[INGENIC_T31_DEV_TCU]);
    /*
     * A T31X raises INTC 25 (IRQ_TCU2) for every channel, full and half
     * match, and nothing on 26 or 27; the 3.10 kernels of the T10 to T31
     * chain the channel demux from it. The 4.4 kernels of the T32 and T33
     * chain from IRQ_TCU0 (27): not measured on silicon.
     */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->tcu), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc),
                           ingenic_t31_family_bit(s->harb0_cpuid) &
                           (FAM_T32 | FAM_T33) ? 27 : 25));

    /*
     * Standalone System OS Timer at 0x12000000 - BSP 3.10.14 kernel
     * uses this for the tick (T1, IRQ to MIPS IP4) and clocksource
     * (T2 64-bit free counter). IRQ wiring deferred until after the
     * kernel reaches a point where the tick is actually required. A
     * T21N's repeats over 1 MiB.
     */
    if (extract32(s->harb0_cpuid, 12, 16) == 0x0021) {
        qdev_prop_set_uint32(DEVICE(&s->sysost), "size", 1 * MiB);
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->sysost), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sysost), 0,
                    s->memmap[INGENIC_T31_DEV_OST]);

    /* RTC at 0x10003000, IRQ -> INTC source 32 */
    switch (extract32(s->harb0_cpuid, 12, 16)) {
    case 0x0005:        /* T10, as a T10L reads it; the rest as the T21 */
        qdev_prop_set_uint32(DEVICE(&s->rtc), "wkuppincr", 0x00000064);
        qdev_prop_set_uint32(DEVICE(&s->rtc), "hrcr", 0x1000);
        break;
    case 0x0032:        /* as a T32LQ reads it, HRCR's upper half aside */
        qdev_prop_set_uint32(DEVICE(&s->rtc), "wkuppincr", 0x00210064);
        break;
    default:
        break;
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->rtc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->rtc), 0,
                    s->memmap[INGENIC_T31_DEV_RTC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->rtc), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 32));

    /*
     * DTRNG at 0x10072000, IRQ -> INTC source 34; the T30 has none, so its
     * model stays off the bus
     */
    sysbus_realize(SYS_BUS_DEVICE(&s->dtrng), &error_fatal);
    if (!(ingenic_t31_family_bit(s->harb0_cpuid) & FAM_T30)) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->dtrng), 0,
                        s->memmap[INGENIC_T31_DEV_DTRNG]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dtrng), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 34));
    }

    /*
     * The RISC-V core: the T31's and T32's SRAM and control pages, the
     * T23's one control page over the VPU stub's. The T23's and T32's
     * cores interrupt the host on INTC source 4; the T32's counts at its
     * clock. The T21 has no core: its clock gates an empty window where
     * the T31's SRAM is, and a second System OST, repeating over 64 KiB,
     * stands where the T31's control pages are. The T31's first control
     * page is that OST, over 4 KiB, counting L2CLK through the core's gate;
     * it is the core's timer.
     */
    {
        uint32_t fam_id = extract32(s->harb0_cpuid, 12, 16);
        bool t32 = fam_id == 0x0032 || fam_id == 0x0033;

        if (fam_id == 0x0031) {
            qdev_prop_set_uint32(DEVICE(&s->sysost1), "size", 4 * KiB);
            qdev_connect_clock_in(DEVICE(&s->sysost1), "clk",
                qdev_get_clock_out(DEVICE(&s->cpm), "riscv-ost-clk"));
            object_property_set_link(OBJECT(&s->riscv), "ost",
                                     OBJECT(&s->sysost1), &error_abort);
        } else {
            qdev_prop_set_uint32(DEVICE(&s->sysost1), "size", 64 * KiB);
        }
        sysbus_realize(SYS_BUS_DEVICE(&s->sysost1), &error_fatal);
        if (fam_id == 0x0021) {
            qdev_prop_set_string(DEVICE(&s->riscv), "model", "t21");
        } else if (fam_id == 0x0023) {
            qdev_prop_set_string(DEVICE(&s->riscv), "model", "t23");
        } else if (t32) {
            qdev_prop_set_string(DEVICE(&s->riscv), "model", "t32");
            qdev_connect_clock_in(DEVICE(&s->riscv), "count-clk",
                qdev_get_clock_out(DEVICE(&s->cpm), "riscv-clk"));
        }
        sysbus_realize(SYS_BUS_DEVICE(&s->riscv), &error_fatal);
        if (fam_id == 0x0023) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->riscv), 1,
                                    0x12220000, 1);
            /* CLKGR0 bit 26 gates the block, as on the T31 */
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "riscv-clock", 0,
                qdev_get_gpio_in_named(DEVICE(&s->riscv), "clock", 0));
        } else if (fam_id == 0x0021) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->riscv), 0,
                                    0x12210000, 1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->sysost1), 0,
                                    0x12220000, 1);
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "riscv-clock", 0,
                qdev_get_gpio_in_named(DEVICE(&s->riscv), "clock", 0));
        } else if (fam_id == 0x0031 || t32) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->riscv), 0, 0x12210000);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->riscv), 1, 0x12220000);
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "riscv-clock", 0,
                qdev_get_gpio_in_named(DEVICE(&s->riscv), "clock", 0));
        }
        if (fam_id == 0x0031) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->sysost1), 0,
                                    0x12220000, 1);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->sysost1), 0,
                qdev_get_gpio_in_named(DEVICE(&s->riscv), "timer", 0));
        }
        if (t32 || fam_id == 0x0023) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->riscv), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 4));
        }
    }

    /*
     * Dedicated PWM controller - only the T32/T33 carry it, at
     * 0x13450000, with 4 channels as a T32LQ has; the device is realized
     * for all variants but mapped only where the hardware exists. IRQ ->
     * INTC source 56.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;

        qdev_prop_set_uint32(DEVICE(&s->pwm), "channels", 4);
        qdev_connect_clock_in(DEVICE(&s->pwm), "clk",
                              qdev_get_clock_out(DEVICE(&s->cpm), "pwm-clk"));
        sysbus_realize(SYS_BUS_DEVICE(&s->pwm), &error_fatal);
        if (cpufam == 0x0032 || cpufam == 0x0033) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->pwm), 0, 0x13450000);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->pwm), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 56));
        }
    }

    /* HASH engine: IRQ -> INTC source 22; the T33 moves its data ports */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        qdev_prop_set_bit(DEVICE(&s->hash), "t33", fam & FAM_T33);
    }
    qdev_connect_gpio_out_named(DEVICE(&s->cpm), "hash-clock", 0,
        qdev_get_gpio_in_named(DEVICE(&s->hash), "clock", 0));
    sysbus_realize(SYS_BUS_DEVICE(&s->hash), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->hash), 0,
                    s->memmap[INGENIC_T31_DEV_HASH]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->hash), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 22));

    /* RSA accelerator: IRQ -> INTC source 24; the T33's register set */
    qdev_prop_set_bit(DEVICE(&s->rsa), "t33",
                      ingenic_t31_family_bit(s->harb0_cpuid) & FAM_T33);
    sysbus_realize(SYS_BUS_DEVICE(&s->rsa), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->rsa), 0,
                    s->memmap[INGENIC_T31_DEV_RSA]);

    /*
     * GPIO: the T10 and T20 have six ports 0x100 apart, the T30 four and
     * the rest three, 0x1000 apart. Port N interrupts on INTC 17 - N.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;
        /* cpuid's family is the part's number in hex, the T10's 0x0005 */
        g_autofree char *family = g_strdup_printf("t%x", cpufam == 0x0005 ?
                                                  0x10 : cpufam == 0x2000 ?
                                                  0x20 : cpufam);

        qdev_prop_set_string(DEVICE(&s->gpio), "family", family);
        if (cpufam == 0x0005 || cpufam == 0x2000) {
            qdev_prop_set_uint32(DEVICE(&s->gpio), "port-stride", 0x100);
            qdev_prop_set_uint32(DEVICE(&s->gpio), "nr-ports", 6);
        } else if (cpufam == 0x0030) {
            qdev_prop_set_uint32(DEVICE(&s->gpio), "nr-ports", 4);
        }
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gpio), 0,
                    s->memmap[INGENIC_T31_DEV_GPIO]);
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;

        /* The T32 and T33 have the PWM block, the others the timer unit */
        if (cpufam == 0x0032 || cpufam == 0x0033) {
            ingenic_gpio_set_pwm(&s->gpio, ingenic_pwm_level, &s->pwm);
        } else {
            ingenic_gpio_set_pwm(&s->gpio, ingenic_tcu_pwm_level, &s->tcu);
        }
    }

    /* INTC: 64 sources -> MIPS IP2. Wired to CPU in board init. */
    sysbus_realize(SYS_BUS_DEVICE(&s->intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->intc), 0,
                    s->memmap[INGENIC_T31_DEV_INTC]);
    for (unsigned n = 0; n < s->gpio.nr_ports; n++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->gpio), n,
                           qdev_get_gpio_in(DEVICE(&s->intc), 17 - n));
    }

    /*
     * I2C0 is INTC source 60 (bank 1 bit 28), I2C1 source 59 (bit 27).
     * I2C0's pads are PA12 (SDA) and PA13 (SCL) on every family, and the
     * T10 kernels bit-bang them as GPIOs.
     */
    sysbus_realize(SYS_BUS_DEVICE(&s->i2c[0]), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[0]), 0,
                    s->memmap[INGENIC_T31_DEV_I2C0]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[0]), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 60));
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
    sysbus_realize(SYS_BUS_DEVICE(&s->i2c[1]), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[1]), 0,
                    s->memmap[INGENIC_T31_DEV_I2C1]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[1]), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 59));

    /*
     * I2C2 exists only on the T23/T30 (INTC source 58) and the T32/T33
     * (source 48); the T32 4.4 device tree probes it.
     */
    sysbus_realize(SYS_BUS_DEVICE(&s->i2c[2]), &error_fatal);
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;
        int irq = -1;

        if (cpufam == 0x0023 || cpufam == 0x0030) {
            irq = 58;
        } else if (cpufam == 0x0032 || cpufam == 0x0033) {
            irq = 48;
        }
        if (irq >= 0) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[2]), 0,
                            s->memmap[INGENIC_T31_DEV_I2C2]);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[2]), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), irq));
        }
    }

    /*
     * SSI0 (INTC source 9) on every family, SSI1 (source 8) on the T21,
     * T30 and T31 only. The T32 shows its DMA requests in SR (the T33 is
     * taken to as well); the T33 driver waits on END via CR0.FIE.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        for (i = 0; i < 2; i++) {
            DeviceState *d = DEVICE(&s->ssi[i]);

            qdev_prop_set_string(d, "bus-name", i ? "ssi1" : "ssi0");
            qdev_prop_set_bit(d, "dreq-status",
                              fam & (FAM_T23 | FAM_T32 | FAM_T33));
            qdev_prop_set_bit(d, "fie", fam & FAM_T33);
            sysbus_realize(SYS_BUS_DEVICE(d), &error_fatal);
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->ssi[0]), 0,
                        s->memmap[INGENIC_T31_DEV_SSI0]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->ssi[0]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 9));
        if (fam & (FAM_T21 | FAM_T30 | FAM_T31)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->ssi[1]), 0,
                            s->memmap[INGENIC_T31_DEV_SSI1]);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->ssi[1]), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 8));
        }

        /* The T31's SPI slave: INTC source 11, DMA requests 0x0e/0x0f */
        sysbus_realize(SYS_BUS_DEVICE(&s->ssi_slv), &error_fatal);
        if (fam & FAM_T31) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->ssi_slv), 0, 0x10040000);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->ssi_slv), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 11));
            for (i = 0; i < 2; i++) {
                qdev_connect_gpio_out_named(DEVICE(&s->ssi_slv), "dreq", i,
                    qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                           0x0e + i));
            }
        }

        /*
         * The T32's and T33's, a block of Ingenic's own: INTC source 14 by
         * the vendor device trees (the T40 and T41 have it at 0x10040000)
         */
        sysbus_realize(SYS_BUS_DEVICE(&s->sslv), &error_fatal);
        if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->sslv), 0, 0x10044000);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->sslv), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 14));
        }
    }

    /* TCSM - tightly coupled scratchpad memory (SPL runs from here) */
    memory_region_init_ram(&s->tcsm, OBJECT(dev), "ingenic-t31.tcsm",
                           INGENIC_T31_TCSM_SIZE, &error_abort);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T31_DEV_TCSM], &s->tcsm);

    /* SRAM */
    memory_region_init_ram(&s->sram, OBJECT(dev), "ingenic-t31.sram",
                           INGENIC_T31_SRAM_SIZE, &error_abort);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T31_DEV_SRAM], &s->sram);

    /*
     * A T33's USBPCR bit 0 turns its OTG's 256 KiB window into 10 KiB of
     * RAM, 0x13511000 to 0x135137ff, all ones around it, the core's
     * registers gone until the bit clears; the RAM keeps its words
     * across that and needs no GMAC clock (a T33L at U-Boot, whose words
     * past the RAM read unsettled values near all ones). Its bootrom
     * sets the bit for its Ethernet boot's GMAC descriptors and buffers,
     * 0x13511000 to 0x135137a0. A T32LQ's bit 0 changes nothing there
     */
    if (ingenic_t31_family_bit(s->harb0_cpuid) & FAM_T33) {
        memory_region_init(&s->otg_window, OBJECT(dev),
                           "ingenic-t33.otg-window", 256 * KiB);
        memory_region_init_io(&s->otg_ones, OBJECT(dev), &ingenic_t31_ones_ops,
                              s, "ingenic-t33.otg-ones", 256 * KiB);
        memory_region_init_ram(&s->otg_ram, OBJECT(dev), "ingenic-t33.otg-ram",
                               10 * KiB, &error_abort);
        memory_region_add_subregion(&s->otg_window, 0, &s->otg_ones);
        memory_region_add_subregion_overlap(&s->otg_window, 0x11000,
                                            &s->otg_ram, 1);
        memory_region_set_enabled(&s->otg_window, false);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            0x13500000, &s->otg_window, 1);
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "otg-ram", 0,
            qemu_allocate_irq(ingenic_t31_otg_ram, s, 0));
    }

    ingenic_nemc_create(s->memmap[INGENIC_T31_DEV_NEMC]);

    /*
     * NEMC chip-select window (parallel NOR) at phys 0x1A000000 (KSEG1
     * 0xBA000000). Boot mode 2 (nemc_boot) pin-muxes the bus then executes the
     * parallel NOR in place by jumping to 0xBA000004. Backed RAM so a NEMC
     * image (-device loader,addr=0x1a000000) can be run for bootrom analysis.
     */
    {
        MemoryRegion *nemc_cs = g_new0(MemoryRegion, 1);
        memory_region_init_ram(nemc_cs, OBJECT(dev), "ingenic-t31.nemc-cs",
                               16 * MiB, &error_abort);
        memory_region_add_subregion(get_system_memory(), 0x1a000000, nemc_cs);
    }

    /*
     * The T10L, T20X, T23N, T30X and T31X bootroms repeat every 16 KiB over
     * NEMC bank 0, a T21N's and T32LQ's every 32 KiB; the T33's is not
     * measured, and keeps a 32 KiB ROM without the alias. With Linux's
     * gates a T32NQ reads its word at 0x9fc all over the ROM. One dump of a
     * T33ZN was that word throughout, which a T33's ROM has at 0xb34; what
     * its gates were then is not known.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        bool rom16 = fam & (FAM_T10 | FAM_T20 | FAM_T23 | FAM_T30 | FAM_T31);
        bool bank0 = rom16 || (fam & (FAM_T21 | FAM_T32));

        if (!ingenic_bootrom_init(&s->bootrom, OBJECT(dev),
                                  "ingenic-t31.bootrom",
                                  rom16 ? 16 * KiB : 32 * KiB, bank0,
                                  fam & FAM_T32 ? 0x9fc :
                                  fam & FAM_T33 ? 0xb34 : 0x1c,
                                  fam & (FAM_T32 | FAM_T33) ? 0x4082d000 : 0,
                                  errp)) {
            return;
        }
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "nemc-gate", 0,
                                    ingenic_nemc_gate());
    }

    /*
     * UARTs. INTC source numbers (from BSP arch/mips/xburst/soc-t31/
     * include/soc/irq.h): UART0=51, UART1=50, UART2=49. Wired so the tty
     * layer's IRQ-driven TX path completes - otherwise userspace
     * writes to /dev/console block forever in tty_write.
     */
    {
        static const int uart_irq[INGENIC_T31_CPM_UARTS] = { 51, 50, 49 };
        /* The T10 and T30 have two */
        int uarts = extract32(s->harb0_cpuid, 12, 16) == 0x0005 ||
                    extract32(s->harb0_cpuid, 12, 16) == 0x0030
                    ? 2 : INGENIC_T31_CPM_UARTS;

        for (int n = 0; n < uarts; n++) {
            g_autofree char *name = g_strdup_printf("ingenic-t31-uart%d", n);
            DeviceState *uart = ingenic_uart_create(
                get_system_memory(), s->memmap[INGENIC_T31_DEV_UART0 + n],
                qdev_get_gpio_in(DEVICE(&s->intc), uart_irq[n]),
                serial_hd(n), name, DEVICE(&s->pdma), n);

            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "uart-clock", n,
                                        qdev_get_gpio_in_named(uart, "clock",
                                                               0));
        }
    }

    /*
     * HARB0, which holds the chip ID at 0x2C; the T32's (and T33's) a file
     * of registers that all keep a write, the ID among them
     */
    if (extract32(s->harb0_cpuid, 12, 16) == 0x0032 ||
        extract32(s->harb0_cpuid, 12, 16) == 0x0033) {
        ingenic_busregs_create("harb0-t32", s->memmap[INGENIC_T31_DEV_HARB0],
                               s->harb0_cpuid);
    } else {
        memory_region_init_io(&s->harb0, OBJECT(dev), &ingenic_t31_harb0_ops,
                              s, "ingenic-t31-harb0", 4 * KiB);
        memory_region_add_subregion(get_system_memory(),
                                    s->memmap[INGENIC_T31_DEV_HARB0],
                                    &s->harb0);
    }

    /* EFUSE - SoC variant and serial numbers */
    memory_region_init_io(&s->efuse, OBJECT(dev), &ingenic_t31_efuse_ops,
                          s, "ingenic-t31-efuse", 4 * KiB);
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T31_DEV_EFUSE], &s->efuse);

    /*
     * The TNPU's core, IRQ -> INTC source 0: its CCU over the stub at
     * 0x12700000, its window at 0x12608000 (T32Pro: 0x150b0000)
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        bool pro = s->harb0_cpuid == T32PRO_CPUID;

        qdev_prop_set_bit(DEVICE(&s->tnpu), "pro", pro);
        qdev_prop_set_bit(DEVICE(&s->tnpu), "t33", (fam & FAM_T33) && !pro);
        qdev_connect_clock_in(DEVICE(&s->tnpu), "clk",
                              qdev_get_clock_out(DEVICE(&s->cpm), "tnpu-clk"));
        sysbus_realize(SYS_BUS_DEVICE(&s->tnpu), &error_fatal);
        if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnpu), 0, 0x12700000,
                                    1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnpu), 1,
                                    pro ? 0x150b0000 : 0x12608000, 1);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->tnpu), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 0));
        }
        /*
         * its NNA, over the stub at 0x12500000, and colour converter (the
         * T32Pro's are elsewhere)
         */
        qdev_prop_set_bit(DEVICE(&s->tnna), "pro", pro);
        qdev_prop_set_bit(DEVICE(&s->tnna), "t33", (fam & FAM_T33) && !pro);
        sysbus_realize(SYS_BUS_DEVICE(&s->tnna), &error_fatal);
        if ((fam & (FAM_T32 | FAM_T33)) && !pro) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 0, 0x12500000,
                                    1);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->tnna), 1, 0x12b00000);
        } else if (pro) {
            /* its NNA, ORAM DMA, ORAM, LUT and colour converter */
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 2, 0x15070000,
                                    1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 3, 0x15050000,
                                    1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 4, 0x15100000,
                                    1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 5, 0x15060000,
                                    1);
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->tnna), 1, 0x15030000,
                                    1);
        }
    }

    /*
     * MSC0/MSC1 - SD/MMC controllers.
     * T10-T31 use the old Ingenic MSC register interface at 0x13450000.
     * T32/T33 switched to standard SDHCI at 0x13060000/0x13070000, which
     * their bootrom drives too.
     * Both device types must be realized (QEMU asserts all children are
     * realized), but only the active variant gets memory-mapped.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t cpufam = v ? (v->cpuid >> 12) & 0xFFFF : 0x0031;
        bool use_sdhci = cpufam == 0x0032 || cpufam == 0x0033;

        /* the controllers in use own the names msc0 and msc1 */
        for (int j = 0; use_sdhci && j < 2; j++) {
            g_autofree char *name = g_strdup_printf("msc%d", j);

            object_property_set_str(OBJECT(&s->msc[j]), "bus-name", "sd-bus",
                                    &error_abort);
            object_property_set_str(OBJECT(&s->sdhci[j]), "bus-name", name,
                                    &error_abort);
        }
        sysbus_realize(SYS_BUS_DEVICE(&s->msc[0]), &error_fatal);
        sysbus_realize(SYS_BUS_DEVICE(&s->msc[1]), &error_fatal);
        /* MSC0 -> INTC source 37, MSC1 -> 36 (XBurst1 T-series) */
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->msc[0]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 37));
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->msc[1]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 36));
        for (int j = 0; j < 2; j++) {
            object_property_set_uint(OBJECT(&s->sdhci[j]),
                                     "sd-spec-version", 3, &error_abort);
            /*
             * The Ingenic drivers read the write-protect bit inverted
             * (SDHCI_QUIRK_INVERTED_WRITE_PROTECT)
             */
            object_property_set_bool(OBJECT(&s->sdhci[j]),
                                     "wp-inverted", true, &error_abort);
            /* No pin carries its card-detect input, as on a T32LQ */
            object_property_set_bool(OBJECT(&s->sdhci[j]),
                                     "cd-tied", true, &error_abort);
            /* no kernel has a DMA buffer in the exception vectors' page */
            object_property_set_uint(OBJECT(&s->sdhci[j]), "dma-floor",
                                     0x1000, &error_abort);
            /*
             * As the parts read them: a DesignWare MSHC of SDHCI 4.20, with
             * SDMA, ADMA2 and the UHS modes. The kernels replace the caps
             */
            object_property_set_uint(OBJECT(&s->sdhci[j]), "capareg",
                                     0x08002077276dc898ULL, &error_abort);
            object_property_set_uint(OBJECT(&s->sdhci[j]), "preset-lo",
                                     0x00040002000401f4ULL, &error_abort);
            object_property_set_uint(OBJECT(&s->sdhci[j]), "preset-hi",
                                     0x0002000000010002ULL, &error_abort);
            object_property_set_uint(OBJECT(&s->sdhci[j]), "host-version",
                                     0x0005, &error_abort);
            sysbus_realize(SYS_BUS_DEVICE(&s->sdhci[j]), &error_fatal);
        }

        /*
         * T32/T33 drive the standard SDHCI blocks, which sit on the same
         * interrupt lines as the legacy MSC controllers: MSC0 -> INTC 37,
         * MSC1 -> INTC 36. These were realized and mapped but never wired,
         * so the controller delivered no interrupt at all and every command
         * ended in "Timeout waiting for hardware interrupt" after 10 s -
         * the card never finished enumerating and mmc_rescan span forever.
         */
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdhci[0]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 37));
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdhci[1]), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 36));

        if (use_sdhci) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdhci[0]), 0, 0x13060000);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdhci[1]), 0, 0x13070000);
            /* Each one's DesignWare MSHC areas */
            for (int k = 0; k < 2; k++) {
                hwaddr base = 0x13060000 + k * 0x10000;

                ingenic_busregs_create("mshc-ptr", base + 0xe0, 0);
                ingenic_busregs_create("mshc", base + 0x100, 0);
            }
        } else {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->msc[0]),
                            0, s->memmap[INGENIC_T31_DEV_MSC0]);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->msc[1]),
                            0, s->memmap[INGENIC_T31_DEV_MSC1]);
            /* Common-DMA requests: MSCn TX 0x1a + 2n, RX 0x1b + 2n */
            for (int j = 0; j < 2; j++) {
                for (int d = 0; d < INGENIC_MSC_NR_DREQ; d++) {
                    qdev_connect_gpio_out_named(DEVICE(&s->msc[j]), "dreq",
                        d, qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                                  0x1a + 2 * j + d));
                }
            }
        }
    }

    /*
     * The board's card-detect GPIO, held low while the first slot has a
     * card: a card inserted or ejected (-drive if=sd, the monitor's eject
     * and change) moves it, as a socket's switch does. The vendor kernels'
     * reference boards, whose pin a stock kernel waits on unless its
     * camera moved it: PB27 on Mango (T10), Bull (T20), Pike (T23), Monkey
     * (T30) and Swan (T31), PB20 on Turkey (T21), PB28 on Goat (T32, T33)
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        bool sdhci = fam & (FAM_T32 | FAM_T33);

        if (!ingenic_sd_cd_connect(sdhci ? DEVICE(&s->sdhci[0])
                                         : DEVICE(&s->msc[0]),
                                   DEVICE(&s->gpio), s->sd_cd,
                                   sdhci ? 60 : fam & FAM_T21 ? 52 : 59,
                                   errp)) {
            return;
        }
    }

    /*
     * The LZMA decompressors: the T32's and T33's two, whose vendor SPL
     * reads the first's version and unpacks U-Boot with it (Tassadar's
     * unpacks the kernel and the RAM disk on both at once), and the T23's
     * one, over the SRAM's first page, with the T41's registers: Zeratul's
     * SPL unpacks the kernel and its RAM disk with it, having opened the
     * IVDC's and the VPU's gates and set the VPU's clock.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        for (i = 0; i < 2; i++) {
            qdev_prop_set_string(DEVICE(&s->lzma[i]), "model",
                                 fam & FAM_T23 ? "t23" : "t32");
            sysbus_realize(SYS_BUS_DEVICE(&s->lzma[i]), &error_fatal);
        }
        if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->lzma[0]), 0, 0x131f0000);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->lzma[1]), 0, 0x131f8000);
            /*
             * As a T32LQ has them. The SDK's driver takes the same two on
             * the T33, whose vendor kernel names 58 IRQ_LZMA: not measured
             */
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->lzma[0]), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 58));
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->lzma[1]), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 53));
        } else if (fam & FAM_T23) {
            sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->lzma[0]), 0,
                                    0x132f0000, 1);
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "lzma-clock", 0,
                qdev_get_gpio_in_named(DEVICE(&s->lzma[0]), "clock", 0));
        }
    }

    /*
     * The AIC (INTC source 1) and the internal codec, at the same addresses
     * on every XBurst1 SoC; the codecs differ. DMA requests as the PDMA
     * numbers them: TX 0x06, RX 0x07 and, where the AIC has its TFIFO loop
     * for echo cancelling, 0x05 (the T10, T20 and T30 put I2S1 there).
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        static const uint8_t aic_drt[INGENIC_AIC_NR_DREQ] = {
            [INGENIC_AIC_DREQ_TX] = 0x06,
            [INGENIC_AIC_DREQ_RX] = 0x07,
            [INGENIC_AIC_DREQ_LOOP] = 0x05,
        };
        const char *codec = fam & (FAM_T10 | FAM_T20) ? "t10"
                            : fam & FAM_T30 ? "t30"
                            : fam & FAM_T21 ? "t21" : fam & FAM_T23 ? "t23"
                            : fam & (FAM_T32 | FAM_T33) ? "t32" : "t31";

        qdev_prop_set_string(DEVICE(&s->aic), "codec", codec);
        object_property_set_link(OBJECT(&s->aic), "pdma", OBJECT(&s->pdma),
                                 &error_abort);
        if (!(fam & FAM_T33)) {
            /* Here the AIC is the I2S master, at the CPM's clocks */
            qdev_connect_clock_in(DEVICE(&s->aic), "i2s-tx",
                qdev_get_clock_out(DEVICE(&s->cpm), "i2s-tx"));
            qdev_connect_clock_in(DEVICE(&s->aic), "i2s-rx",
                qdev_get_clock_out(DEVICE(&s->cpm), "i2s-rx"));
        }
        sysbus_realize(SYS_BUS_DEVICE(&s->aic), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->aic), 0,
                        s->memmap[INGENIC_T31_DEV_AIC]);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->aic), 1,
                        s->memmap[INGENIC_T31_DEV_CODEC]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->aic), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 1));
        for (i = 0; i < INGENIC_AIC_NR_DREQ; i++) {
            if (i == INGENIC_AIC_DREQ_LOOP &&
                (fam & (FAM_T10 | FAM_T20 | FAM_T30))) {
                continue;
            }
            qdev_connect_gpio_out_named(DEVICE(&s->aic), "dreq", i,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                       aic_drt[i]));
        }
    }

    /*
     * The DMIC: the T10's at 0x10022000 (INTC source 0, no DMA request; no
     * kernel drives it, and a T10L reads its resets there, where a T20X
     * reads 0), the T30's at 0x10023000 (INTC source 40, DMA request
     * 0x21), the T31's at 0x10034000 (12, 0x0d); the T32 and T32 Pro have
     * the AudioSystem's (INTC source 33). The T33 has none: Ingenic's list
     * of its differences from the T32 says so, and its audio driver has no
     * DMIC part.
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *dmic = SYS_BUS_DEVICE(&s->dmic);
        SysBusDevice *as_dmic = SYS_BUS_DEVICE(&s->as_dmic);
        bool t30 = fam & FAM_T30;

        object_property_set_link(OBJECT(dmic), "pdma", OBJECT(&s->pdma),
                                 &error_abort);
        sysbus_realize(dmic, &error_fatal);
        sysbus_realize(as_dmic, &error_fatal);
        if (fam & FAM_T10) {
            sysbus_mmio_map(dmic, 0, 0x10022000);
            sysbus_connect_irq(dmic, 0, qdev_get_gpio_in(DEVICE(&s->intc), 0));
        }
        if (fam & (FAM_T30 | FAM_T31)) {
            sysbus_mmio_map(dmic, 0, t30 ? 0x10023000
                                         : s->memmap[INGENIC_T31_DEV_DMIC]);
            sysbus_connect_irq(dmic, 0, qdev_get_gpio_in(DEVICE(&s->intc),
                                                         t30 ? 40 : 12));
            qdev_connect_gpio_out_named(DEVICE(dmic), "dreq", 0,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                       t30 ? 0x21 : 0x0d));
        }
        if (extract32(s->harb0_cpuid, 12, 16) == 0x0032) {
            sysbus_mmio_map(as_dmic, 0, 0x134d0000);
            sysbus_connect_irq(as_dmic, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 33));
        }
    }

    /*
     * The T21's, T23's, T31's and T32's ISP and VIC (INTC sources 29 and
     * 30): frames from the image sensor out to the tx-isp driver's buffers
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *isp;

        object_initialize_child(OBJECT(s), "isp", &s->isp,
                                fam & FAM_T21 ? TYPE_INGENIC_T21_ISP
                                : fam & FAM_T23 ? TYPE_INGENIC_T23_ISP
                                : fam & FAM_T32 ? TYPE_INGENIC_T32_ISP
                                : v && v->cpuid == T32PRO_CPUID &&
                                  !ingenic_t31_cw080(v)
                                ? TYPE_INGENIC_T32PRO_ISP
                                : fam & FAM_T33 ? TYPE_INGENIC_T33_ISP
                                : TYPE_INGENIC_T31_ISP);
        isp = SYS_BUS_DEVICE(&s->isp);
        qdev_prop_set_bit(DEVICE(isp), "mipi-switch", s->mipi_switch[0] >= 0);
        /* 4K parts, by their briefs; measured on a T32NQ only */
        if (v && (!strcmp(v->name, "t32nq") || !strcmp(v->name, "t32zn") ||
                  !strcmp(v->name, "t32vn"))) {
            qdev_prop_set_uint32(DEVICE(isp), "awb-cols-max", 16);
        }
        object_property_set_link(OBJECT(isp), "cpm", OBJECT(&s->cpm),
                                 &error_abort);
        if (fam & FAM_T32) {
            object_property_set_link(OBJECT(isp), "ldc-engine",
                                     OBJECT(&s->ldc), &error_abort);
        }
        sysbus_realize(isp, &error_fatal);
        /*
         * A board's MIPI switch: two or three sensors on the one CSI
         * receiver, the GPIOs choosing whose lanes it sees
         */
        for (int sw = 0; sw < ARRAY_SIZE(s->mipi_switch); sw++) {
            if (s->mipi_switch[sw] < 0) {
                continue;
            }
            if (s->mipi_switch[sw] >=
                object_property_get_uint(OBJECT(&s->gpio), "nr-ports",
                                         &error_abort) * 32) {
                error_setg(errp, "mipi-switch: no GPIO %d",
                           s->mipi_switch[sw]);
                return;
            }
            qdev_connect_gpio_out_named(DEVICE(&s->gpio), "pad",
                                        s->mipi_switch[sw],
                qdev_get_gpio_in_named(DEVICE(isp), "mipi-switch", sw));
        }
        if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(isp, 0, s->memmap[INGENIC_T31_DEV_ISP]);
            /* The RISC-V core sees the ISP's and VIC's lines too */
            for (int line = 0; line < 2; line++) {
                DeviceState *split;

                object_initialize_child(OBJECT(s), "isp-irq[*]",
                                        &s->isp_irq[line], TYPE_SPLIT_IRQ);
                split = DEVICE(&s->isp_irq[line]);
                qdev_prop_set_uint16(split, "num-lines", 2);
                qdev_realize(split, NULL, &error_fatal);
                qdev_connect_gpio_out(split, 0,
                    qdev_get_gpio_in(DEVICE(&s->intc), 29 + line));
                qdev_connect_gpio_out(split, 1,
                    qdev_get_gpio_in_named(DEVICE(&s->riscv), "soc-irq",
                                           29 + line));
                sysbus_connect_irq(isp, line, qdev_get_gpio_in(split, 0));
            }
        } else if (fam & (FAM_T21 | FAM_T23 | FAM_T31)) {
            sysbus_mmio_map(isp, 0, s->memmap[INGENIC_T31_DEV_ISP]);
            sysbus_connect_irq(isp, 0, qdev_get_gpio_in(DEVICE(&s->intc), 29));
            sysbus_connect_irq(isp, 1, qdev_get_gpio_in(DEVICE(&s->intc), 30));
        }
        if (fam & (FAM_T21 | FAM_T23 | FAM_T31 | FAM_T32 | FAM_T33)) {
            /* CLKGR0 bit 23 gates it (19 on the T32/T33), SRBC 22 resets it */
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-clock", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "clock", 0));
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-reset", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "reset", 0));
        }
        if (fam & (FAM_T21 | FAM_T23 | FAM_T31 | FAM_T32 | FAM_T33)) {
            /* the sensor's MCLK, which tx-isp stops as it closes */
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "cim-clock", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "mclk", 0));
        }
        /*
         * The CSI receiver: the T31's plain host, the T23's with lane maps,
         * the T32's and T33's four-lane one, ahead of a second at
         * 0x10023000 that nothing drives
         */
        if (fam & (FAM_T23 | FAM_T31 | FAM_T32 | FAM_T33)) {
            object_initialize_child(OBJECT(s), "csi", &s->csi,
                                    TYPE_INGENIC_MIPI_CSI);
            qdev_prop_set_string(DEVICE(&s->csi), "model",
                                 fam & FAM_T31 ? "dw" : fam & FAM_T23 ? "x2"
                                 : "x4");
            sysbus_realize(SYS_BUS_DEVICE(&s->csi), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->csi), 0,
                            fam & (FAM_T32 | FAM_T33) ? 0x10054000
                                                      : 0x10023000);
            qdev_connect_gpio_out_named(DEVICE(&s->csi), "reset", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "csi-reset", 0));
        }
        if (fam & (FAM_T32 | FAM_T33)) {
            object_initialize_child(OBJECT(s), "csi2", &s->csi2,
                                    TYPE_INGENIC_MIPI_CSI);
            qdev_prop_set_string(DEVICE(&s->csi2), "model", "x2");
            sysbus_realize(SYS_BUS_DEVICE(&s->csi2), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->csi2), 0, 0x10023000);
        }
    }

    /*
     * The T10's, T20's and T30's ISP (an Apical core) and VIC, on INTC
     * source 29; the T30's with its noise reducer at 0x13090000 (INTC
     * sources 33 and 35), ahead of its multi-scaler at 0x130b0000 (19)
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *isp, *ncu, *msc;

        if (fam & (FAM_T10 | FAM_T20 | FAM_T30)) {
            object_initialize_child(OBJECT(s), "t20-isp", &s->t20_isp,
                                    fam & FAM_T10 ? TYPE_INGENIC_T10_ISP
                                    : fam & FAM_T30 ? TYPE_INGENIC_T30_ISP
                                    : TYPE_INGENIC_T20_ISP);
            isp = SYS_BUS_DEVICE(&s->t20_isp);
            object_property_set_link(OBJECT(isp), "cpm", OBJECT(&s->cpm),
                                     &error_abort);
            sysbus_realize(isp, &error_fatal);
            sysbus_mmio_map(isp, 0, s->memmap[INGENIC_T31_DEV_ISP]);
            sysbus_connect_irq(isp, 0, qdev_get_gpio_in(DEVICE(&s->intc), 29));
            /* CLKGR0 bit 23 gates it, SRBC 22 resets it, too */
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-clock", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "clock", 0));
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "isp-reset", 0,
                qdev_get_gpio_in_named(DEVICE(isp), "reset", 0));
        }
        /*
         * The T20's and T30's plain CSI host at 0x10040000; this ISP model
         * takes no reset from it
         */
        if (fam & (FAM_T20 | FAM_T30)) {
            object_initialize_child(OBJECT(s), "csi", &s->csi,
                                    TYPE_INGENIC_MIPI_CSI);
            qdev_prop_set_string(DEVICE(&s->csi), "model", "dw");
            sysbus_realize(SYS_BUS_DEVICE(&s->csi), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->csi), 0, 0x10040000);
        }
        if (fam & FAM_T30) {
            object_initialize_child(OBJECT(s), "ncu", &s->ncu,
                                    TYPE_INGENIC_T30_NCU);
            ncu = SYS_BUS_DEVICE(&s->ncu);
            sysbus_realize(ncu, &error_fatal);
            sysbus_mmio_map(ncu, 0, 0x13090000);
            sysbus_connect_irq(ncu, 0, qdev_get_gpio_in(DEVICE(&s->intc), 33));
            sysbus_connect_irq(ncu, 1, qdev_get_gpio_in(DEVICE(&s->intc), 35));
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ncu-reset", 0,
                                        qdev_get_gpio_in_named(DEVICE(ncu),
                                                               "reset", 0));
            qdev_connect_gpio_out_named(DEVICE(isp), "frame-start", 0,
                                        qdev_get_gpio_in_named(DEVICE(ncu),
                                                               "frame-start",
                                                               0));
            qdev_connect_gpio_out_named(DEVICE(isp), "frame-out", 0,
                                        qdev_get_gpio_in_named(DEVICE(ncu),
                                                               "frame", 0));
            object_initialize_child(OBJECT(s), "mscaler", &s->mscaler,
                                    TYPE_INGENIC_T30_MSCALER);
            msc = SYS_BUS_DEVICE(&s->mscaler);
            object_property_set_link(OBJECT(msc), "ncu", OBJECT(ncu),
                                     &error_fatal);
            object_property_set_link(OBJECT(msc), "core", OBJECT(isp),
                                     &error_fatal);
            sysbus_realize(msc, &error_fatal);
            sysbus_mmio_map(msc, 0, 0x130b0000);
            sysbus_connect_irq(msc, 0, qdev_get_gpio_in(DEVICE(&s->intc), 19));
            qdev_connect_gpio_out_named(DEVICE(ncu), "frame-out", 0,
                                        qdev_get_gpio_in_named(DEVICE(msc),
                                                               "frame", 0));
        }
    }

    /* The T31's AVPU, the Allegro encoder (INTC source 62, IRQ_HELIX0) */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *avpu = SYS_BUS_DEVICE(&s->avpu);

        if (fam & FAM_T31) {
            qdev_prop_set_uint32(DEVICE(avpu), "axi-id", 0x41584930);
        }
        sysbus_realize(avpu, &error_fatal);
        if (fam & FAM_T31) {
            sysbus_mmio_map(avpu, 0, 0x13200000);
            sysbus_connect_irq(avpu, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 62));
        }
    }

    /*
     * The HELIX encoder: the T23's at 0x13100000 (INTC source 40), the
     * T10's, T20's, T21's and T30's at 0x13200000 (62)
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *helix;

        object_initialize_child(OBJECT(s), "helix", &s->helix,
                                fam & FAM_T10 ? TYPE_INGENIC_T10_HELIX
                                : fam & FAM_T21 ? TYPE_INGENIC_T21_HELIX
                                : fam & (FAM_T20 | FAM_T30)
                                ? TYPE_INGENIC_T30_HELIX : TYPE_INGENIC_HELIX);
        helix = SYS_BUS_DEVICE(&s->helix);
        if (fam & FAM_T23) {
            object_property_set_link(OBJECT(helix), "isp", OBJECT(&s->isp),
                                     &error_abort);
        }
        sysbus_realize(helix, &error_fatal);
        qdev_connect_gpio_out_named(DEVICE(&s->cpm), "vpu-reset", 0,
                                    qdev_get_gpio_in_named(DEVICE(helix),
                                                           "reset", 0));
        if (fam & FAM_T23) {
            sysbus_mmio_map(helix, 0, 0x13100000);
            sysbus_connect_irq(helix, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 40));
        } else if (fam & (FAM_T10 | FAM_T20 | FAM_T21 | FAM_T30)) {
            /* under the TCSM and SRAM its window holds */
            sysbus_mmio_map_overlap(helix, 0, 0x13200000, -1);
            sysbus_connect_irq(helix, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 62));
        }
    }

    /* The T30's RADIX, its H.265 encoder (INTC source 45) */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        if (fam & FAM_T30) {
            SysBusDevice *radix;

            object_initialize_child(OBJECT(s), "radix", &s->radix,
                                    TYPE_INGENIC_RADIX);
            radix = SYS_BUS_DEVICE(&s->radix);
            sysbus_realize(radix, &error_fatal);
            sysbus_mmio_map(radix, 0, 0x13600000);
            sysbus_connect_irq(radix, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 45));
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "radix-reset", 0,
                                        qdev_get_gpio_in_named(DEVICE(radix),
                                                               "reset", 0));
        }
    }

    /*
     * The T32's HERA (INTC source 62) and the JPEG engine at its module
     * 0x1e (63), above the SRAM there
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        if (fam & (FAM_T32 | FAM_T33)) {
            SysBusDevice *hera, *jpeg;

            object_initialize_child(OBJECT(s), "hera", &s->hera,
                                    TYPE_INGENIC_HERA);
            hera = SYS_BUS_DEVICE(&s->hera);
            object_property_set_link(OBJECT(hera), "isp", OBJECT(&s->isp),
                                     &error_abort);
            if (s->hera.silicon_time && !(fam & FAM_T32)) {
                error_setg(errp, "silicon-time: no job time is measured for "
                           "this part's HERA");
                return;
            }
            s->isp.ivdc_paced = s->hera.silicon_time;
            sysbus_realize(hera, &error_fatal);
            sysbus_mmio_map(hera, 0, 0x13200000);
            sysbus_connect_irq(hera, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 62));
            object_initialize_child(OBJECT(s), "jpeg", &s->jpeg,
                                    TYPE_INGENIC_JPEG);
            jpeg = SYS_BUS_DEVICE(&s->jpeg);
            object_property_set_link(OBJECT(jpeg), "isp", OBJECT(&s->isp),
                                     &error_abort);
            sysbus_realize(jpeg, &error_fatal);
            sysbus_mmio_map_overlap(jpeg, 0, 0x132f0000, 1);
            sysbus_connect_irq(jpeg, 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 63));
        }
    }

    /*
     * The IVDC, which in direct mode passes the ISP's channel 0 straight to
     * the encoder: the T23's at 0x13200000 (INTC source 38), the T32's and
     * T33's at 0x13100000 (57), its registers over the start of the window
     * the vendor kernels give it
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        if (fam & (FAM_T23 | FAM_T32 | FAM_T33)) {
            bool t23 = fam & FAM_T23;
            SysBusDevice *ivdc;

            object_initialize_child(OBJECT(s), "ivdc", &s->ivdc,
                                    TYPE_INGENIC_IVDC);
            ivdc = SYS_BUS_DEVICE(&s->ivdc);
            /* the encoders code in host time: their frames wait for them */
            qdev_prop_set_bit(DEVICE(ivdc), "hold-lines", true);
            qdev_prop_set_bit(DEVICE(ivdc), "line-event", t23);
            qdev_prop_set_bit(DEVICE(ivdc), "sensor-match", !t23);
            qdev_prop_set_bit(DEVICE(ivdc), "sid-fifo", !t23);
            if (!t23) {
                object_property_set_link(OBJECT(ivdc), "hera",
                                         OBJECT(&s->hera), &error_abort);
            }
            sysbus_realize(ivdc, &error_fatal);
            sysbus_mmio_map(ivdc, 0, t23 ? 0x13200000 : 0x13100000);
            sysbus_connect_irq(ivdc, 0, qdev_get_gpio_in(DEVICE(&s->intc),
                                                         t23 ? 38 : 57));
            for (unsigned n = 0; n < INGENIC_IVDC_SENSORS; n++) {
                qdev_connect_gpio_out_named(DEVICE(&s->isp), "ivdc-frame", n,
                                            qdev_get_gpio_in_named(
                                                DEVICE(ivdc), "frame", n));
            }
            for (unsigned n = 0; n < 2 * INGENIC_IVDC_SENSORS; n++) {
                qdev_connect_gpio_out_named(DEVICE(ivdc), "taken", n,
                                            qdev_get_gpio_in_named(
                                                DEVICE(&s->isp), "ivdc-taken",
                                                n));
            }
            /* The T23's runs on the VPU's clock, as a T23N's hangs without */
            if (t23) {
                qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ivdc-clock", 0,
                    qdev_get_gpio_in_named(DEVICE(ivdc), "clock", 0));
                qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ivdc-gate", 0,
                    qdev_get_gpio_in_named(DEVICE(ivdc), "gate", 0));
            }
            qdev_connect_gpio_out_named(DEVICE(ivdc), "waiting", 0,
                                        qdev_get_gpio_in_named(
                                            DEVICE(&s->isp), "ivdc-waiting",
                                            0));
        }
    }

    /* The IPU, which libimp draws the OSD with (INTC source 6) */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);
        SysBusDevice *ipu = SYS_BUS_DEVICE(&s->ipu);

        /* IPU_RD_ARB_CTL resets to 0x8d10 on these, 0x10 elsewhere */
        if (fam & (FAM_T10 | FAM_T20 | FAM_T30)) {
            qdev_prop_set_uint32(DEVICE(ipu), "arb-ctl", 0x8d10);
        }
        /* IPU_STATUS reads OUT_END out of reset on these, 0 on the T23 on */
        qdev_prop_set_bit(DEVICE(ipu), "out-end",
                          fam & (FAM_T20 | FAM_T21 | FAM_T30 | FAM_T31));
        sysbus_realize(ipu, &error_fatal);
        if (fam & (FAM_T10 | FAM_T20 | FAM_T21 | FAM_T23 | FAM_T30 |
                   FAM_T31 | FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(ipu, 0, s->memmap[INGENIC_T31_DEV_IPU]);
            sysbus_connect_irq(ipu, 0, qdev_get_gpio_in(DEVICE(&s->intc), 6));
        }
    }

    /*
     * AES (INTC source 23), with EDIN on the T32 and the T33's own register
     * layout and EDOUT; DES everywhere but the T33, whose vendor tree drops
     * it (it has no interrupt the drivers use).
     */
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        qdev_prop_set_bit(DEVICE(&s->aes), "edin", fam & (FAM_T32 | FAM_T33));
        qdev_prop_set_bit(DEVICE(&s->aes), "edout", fam & FAM_T33);
        qdev_prop_set_bit(DEVICE(&s->aes), "t33", fam & FAM_T33);
        object_property_set_link(OBJECT(&s->aes), "pdma", OBJECT(&s->pdma),
                                 &error_abort);
        sysbus_realize(SYS_BUS_DEVICE(&s->aes), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->aes), 0,
                        s->memmap[INGENIC_T31_DEV_AES]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->aes), 0,
                           qdev_get_gpio_in(DEVICE(&s->intc), 23));
        sysbus_realize(SYS_BUS_DEVICE(&s->des), &error_fatal);
        if (!(fam & FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->des), 0,
                            s->memmap[INGENIC_T31_DEV_DES]);
        }
        /*
         * The LDC: the T32's and T33's at 0x13040000 (IRQ_LDC, INTC 38), the
         * T30's own at 0x130a0000 (INTC 20)
         */
        qdev_prop_set_string(DEVICE(&s->ldc), "model",
                             fam & FAM_T30 ? "t30" : "t32");
        sysbus_realize(SYS_BUS_DEVICE(&s->ldc), &error_fatal);
        /* On the T33 and T32 Pro the ISP's own LDC raises IRQ_LDC too */
        object_property_set_int(OBJECT(&s->ldc_irq), "num-lines", 2,
                                &error_fatal);
        qdev_realize(DEVICE(&s->ldc_irq), NULL, &error_fatal);
        if (fam & (FAM_T30 | FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->ldc), 0,
                            fam & FAM_T30 ? 0x130a0000 : 0x13040000);
        }
        if (fam & FAM_T30) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->ldc), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 20));
        } else if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->ldc), 0,
                               qdev_get_gpio_in(DEVICE(&s->ldc_irq), 0));
            qdev_connect_gpio_out(DEVICE(&s->ldc_irq), 0,
                                  qdev_get_gpio_in(DEVICE(&s->intc), 38));
        }
        if (fam & FAM_T33) {
            qdev_connect_gpio_out_named(DEVICE(&s->isp), "ldc-irq", 0,
                                        qdev_get_gpio_in(DEVICE(&s->ldc_irq),
                                                         1));
        }
        if (fam & FAM_T30) {
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "ldc-reset", 0,
                                        qdev_get_gpio_in_named(DEVICE(&s->ldc),
                                                               "reset", 0));
        }
        /* The T32's and T33's I2D over the stub, IRQ -> INTC 39 (32 + 7) */
        sysbus_realize(SYS_BUS_DEVICE(&s->i2d), &error_fatal);
        if (fam & (FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2d), 0, 0x13030000);
            sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2d), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 39));
        }
        qdev_prop_set_string(DEVICE(&s->usbphy), "model",
                             fam & FAM_T10 ? "t10" : fam & FAM_T20 ? "t20"
                             : fam & (FAM_T23 | FAM_T32 | FAM_T33) ? "t23"
                             : "t31");
        sysbus_realize(SYS_BUS_DEVICE(&s->usbphy), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->usbphy), 0,
                        s->memmap[INGENIC_T31_DEV_USBPHY]);

        /*
         * The D-PHY, held in reset by the CSI host's DPHY_RSTZ (the T32's
         * and T33's four-lane one). The T10, T20 and T21 have none.
         */
        qdev_prop_set_string(DEVICE(&s->dphy), "model",
                             fam & FAM_T23 ? "t23" : fam & FAM_T30 ? "t30"
                             : fam & (FAM_T32 | FAM_T33) ? "t32" : "t31");
        sysbus_realize(SYS_BUS_DEVICE(&s->dphy), &error_fatal);
        if (fam & (FAM_T23 | FAM_T30 | FAM_T31 | FAM_T32 | FAM_T33)) {
            sysbus_mmio_map(SYS_BUS_DEVICE(&s->dphy), 0, 0x10022000);
            qdev_connect_gpio_out_named(DEVICE(&s->csi), "phy-reset", 0,
                qdev_get_gpio_in_named(DEVICE(&s->dphy), "reset", 0));
        }
    }

    /*
     * The SADC's resets as a T10L, T21N, T31X and T32LQ read them; the rest
     * alike
     */
    switch (extract32(s->harb0_cpuid, 12, 16)) {
    case 0x0005:        /* T10 */
        qdev_prop_set_uint32(DEVICE(&s->sadc), "adcfg", 0);
        break;
    case 0x0021:
    case 0x0031:
        qdev_prop_set_uint32(DEVICE(&s->sadc), "adstb", 0x00100000);
        break;
    case 0x0032:
        qdev_prop_set_uint32(DEVICE(&s->sadc), "adclk", 0x04021000);
        break;
    default:
        break;
    }
    sysbus_realize(SYS_BUS_DEVICE(&s->sadc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sadc), 0,
                    s->memmap[INGENIC_T31_DEV_SADC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sadc), 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), 18));

    /*
     * DMA requests as the PDMA numbers them: SSI0 TX/RX 0x16/0x17, SSI1
     * 0x18/0x19 (the SPI slave on the T32 and T33, which have no SSI1),
     * I2Cn 0x24 + 2n/0x25 + 2n, DES 0x2e/0x2f. The PDMA tells each SSI when
     * a channel serves it. The SADC's 0x09 never rises on a T31X, single or
     * repeated conversions alike. The T33's AES asks for its source and
     * destination segments on 0x20/0x21, by the vendor kernel's names for
     * them.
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
            if (i && (ingenic_t31_family_bit(s->harb0_cpuid) &
                      (FAM_T32 | FAM_T33))) {
                qdev_connect_gpio_out_named(DEVICE(&s->sslv), "dreq", d,
                    qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq",
                                           0x18 + d));
                continue;
            }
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
        if (ingenic_t31_family_bit(s->harb0_cpuid) & FAM_T33) {
            qdev_connect_gpio_out_named(DEVICE(&s->aes), "dreq", d,
                qdev_get_gpio_in_named(DEVICE(&s->pdma), "dreq", 0x20 + d));
        }
    }

    /* Unimplemented device stubs */
    for (i = 0; i < ARRAY_SIZE(ingenic_t31_unimp); i++) {
        create_unimplemented_device(ingenic_t31_unimp[i].name,
                                    ingenic_t31_unimp[i].base,
                                    ingenic_t31_unimp[i].size);
    }
    {
        const T31Variant *v = (const T31Variant *)s->variant;
        uint32_t fam = ingenic_t31_family_bit(v ? v->cpuid : 0x10031003);

        for (i = 0; i < ARRAY_SIZE(ingenic_t31_family_unimp); i++) {
            if (ingenic_t31_family_unimp[i].fams & fam) {
                create_unimplemented_device(ingenic_t31_family_unimp[i].name,
                                            ingenic_t31_family_unimp[i].base,
                                            ingenic_t31_family_unimp[i].size);
            }
        }

        /*
         * The LCD controller, IRQ_LCDC on INTC source 31, its pixel clock
         * and its gate from the CPM; "lcd" names its console. A T31X also
         * loses the SLCD register write that follows a read of the display
         * registers.
         */
        if (fam & (FAM_T20 | FAM_T21 | FAM_T23 | FAM_T31)) {
            DeviceState *lcd;

            object_initialize_child(OBJECT(s), "lcdc", &s->lcdc,
                                    TYPE_INGENIC_LCDC);
            lcd = DEVICE(&s->lcdc);
            lcd->id = g_strdup("lcd");
            qdev_prop_set_bit(lcd, "xburst1", true);
            qdev_prop_set_bit(lcd, "slcd-quirk", !!(fam & FAM_T31));
            qdev_connect_clock_in(lcd, "clk",
                                  qdev_get_clock_out(DEVICE(&s->cpm),
                                                     "lcd-clk"));
            sysbus_realize(SYS_BUS_DEVICE(lcd), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(lcd), 0,
                            s->memmap[INGENIC_T31_DEV_LCDC]);
            sysbus_connect_irq(SYS_BUS_DEVICE(lcd), 0,
                               qdev_get_gpio_in(DEVICE(&s->intc), 31));
            qdev_connect_gpio_out_named(DEVICE(&s->cpm), "lcd-gate", 0,
                                        qdev_get_gpio_in_named(lcd, "gate",
                                                               0));
        }

        if (fam & FAM_T30) {
            sysbus_create_simple("ingenic-t30-dpu", 0x13050000, NULL);
        }

        /* A T33 is assumed to read as a T32 */
        ingenic_busregs_create(fam & FAM_T10 ? "harb2-t10" :
                               fam & FAM_T20 ? "harb2-t20" :
                               fam & FAM_T21 ? "harb2-t21" :
                               fam & FAM_T23 ? "harb2-t23" :
                               fam & FAM_T30 ? "harb2-t30" :
                               fam & FAM_T31 ? "harb2-t31" : "harb2-t32",
                               0x13400000, 0);
        /*
         * Below GPIO port A, which a T31X reads as 0 and drops writes to: a
         * T31LC's vendor U-Boot sets up GPIO -1 (an unset power pin), port
         * 0x7ffffff, and so stores to 0x1000f018, 0x1000f024 and 0x1000f038
         */
        if (fam & FAM_T31) {
            ingenic_busregs_create("gpio-gap", 0x1000f000, 0);
        }
    }
}

static const Property ingenic_t31_props[] = {
    DEFINE_PROP_STRING("soc-variant", IngenicT31State, soc_variant),
    DEFINE_PROP_UINT32("efuse-security", IngenicT31State, efuse_security, 0),
    DEFINE_PROP_UINT32("efuse-word13", IngenicT31State, efuse_word13, 0),
    DEFINE_PROP_STRING("efuse-keyhash", IngenicT31State, efuse_keyhash_hex),
    DEFINE_PROP_STRING("efuse-chipid", IngenicT31State, efuse_chipid_hex),
    DEFINE_PROP_STRING("efuse-file", IngenicT31State, efuse_file),
    DEFINE_PROP_STRING("efuse-fdekey", IngenicT31State, efuse_fdekey_hex),
    DEFINE_PROP_INT32("mipi-switch", IngenicT31State, mipi_switch[0], -1),
    DEFINE_PROP_STRING("sd-cd", IngenicT31State, sd_cd),
    DEFINE_PROP_INT32("mipi-switch2", IngenicT31State, mipi_switch[1], -1),
};

static const VMStateDescription vmstate_ingenic_t31 = {
    .name = TYPE_INGENIC_T31,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(efuse_ctrl, IngenicT31State),
        VMSTATE_UINT32(efuse_state, IngenicT31State),
        VMSTATE_UINT32(efuse_data, IngenicT31State),
        VMSTATE_END_OF_LIST()
    }
};

static void ingenic_t31_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ingenic_t31_realize;
    dc->vmsd = &vmstate_ingenic_t31;
    dc->user_creatable = false;
    device_class_set_props(dc, ingenic_t31_props);
}

static const TypeInfo ingenic_t31_type_info = {
    .name = TYPE_INGENIC_T31,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(IngenicT31State),
    .instance_init = ingenic_t31_init,
    .class_init = ingenic_t31_class_init,
};

static void ingenic_t31_register_types(void)
{
    type_register_static(&ingenic_t31_type_info);
}

type_init(ingenic_t31_register_types)
