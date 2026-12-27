/*
 * Ingenic T40/T41 System on Chip emulation
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MIPS_INGENIC_T40_H
#define HW_MIPS_INGENIC_T40_H

#include "qemu/seqlock.h"
#include "qom/object.h"
#include "hw/mips/ingenic-boot.h"
#include "hw/mips/mips.h"
#include "target/mips/cpu.h"
#include "hw/misc/ingenic-t40-cpm.h"
#include "hw/misc/ingenic-ddrc.h"
#include "hw/misc/ingenic-a1-sfc.h"
#include "hw/net/ingenic-gmac.h"
#include "hw/gpio/ingenic-gpio.h"
#include "hw/adc/ingenic-sadc.h"
#include "hw/intc/ingenic-intc.h"
#include "hw/i2c/ingenic-i2c.h"
#include "hw/ssi/ingenic-ssi.h"
#include "hw/misc/ingenic-aes.h"
#include "hw/misc/ingenic-des.h"
#include "hw/sd/sdhci.h"
#include "hw/usb/hcd-dwc2.h"
#include "hw/dma/ingenic-pdma.h"
#include "hw/intc/ingenic-xburst2-ccu.h"
#include "hw/timer/ingenic-tcu.h"
#include "hw/misc/ingenic-dtrng.h"
#include "hw/misc/ingenic-drawbox.h"
#include "hw/misc/ingenic-i2d.h"
#include "hw/misc/ingenic-ldc.h"
#include "hw/misc/ingenic-nna.h"
#include "hw/misc/ingenic-aip.h"
#include "hw/misc/ingenic-helix.h"
#include "hw/misc/ingenic-usbphy.h"
#include "hw/misc/ingenic-dphy.h"
#include "hw/misc/ingenic-mipi-csi.h"
#include "hw/misc/ingenic-pwm.h"
#include "hw/display/ingenic-vo.h"
#include "hw/display/ingenic-dpu.h"
#include "hw/misc/ingenic-rtc.h"
#include "hw/misc/ingenic-hash.h"
#include "hw/misc/ingenic-rsa.h"
#include "hw/misc/ingenic-lzma.h"
#include "hw/misc/ingenic-bscaler.h"
#include "hw/audio/ingenic-aic.h"
#include "hw/audio/ingenic-dmic.h"
#include "hw/audio/ingenic-as-dmic.h"
#include "hw/misc/ingenic-isp.h"
#include "hw/misc/ingenic-avpu.h"
#include "hw/misc/ingenic-ipu.h"
#include "hw/misc/ingenic-ivdc.h"
#include "hw/misc/ingenic-riscv.h"
#include "net/net.h"

enum {
    /* APB bus */
    INGENIC_T40_DEV_CPM,
    INGENIC_T40_DEV_INTC,
    INGENIC_T40_DEV_TCU,
    INGENIC_T40_DEV_RTC,
    INGENIC_T40_DEV_GPIO,
    INGENIC_T40_DEV_UART0,
    INGENIC_T40_DEV_UART1,
    INGENIC_T40_DEV_UART2,
    INGENIC_T40_DEV_UART3,
    INGENIC_T40_DEV_SSI_SLV,
    INGENIC_T40_DEV_SSI0,
    INGENIC_T40_DEV_I2C0,
    INGENIC_T40_DEV_I2C1,
    INGENIC_T40_DEV_I2C2,
    INGENIC_T40_DEV_I2C3,
    INGENIC_T40_DEV_USBPHY,
    INGENIC_T40_DEV_SADC,
    INGENIC_T40_DEV_DMIC,
    INGENIC_T40_DEV_MIPI_PHY,
    INGENIC_T40_DEV_MIPI,

    /* Core region */
    INGENIC_T40_DEV_G_OST,
    INGENIC_T40_DEV_N_OST,
    INGENIC_T40_DEV_CCU,
    INGENIC_T40_DEV_INTCN,
    INGENIC_T40_DEV_SRAM,
    INGENIC_T40_DEV_NNDMA,
    INGENIC_T40_DEV_RISCV,

    /* AHB bus */
    INGENIC_T40_DEV_HARB0,
    INGENIC_T40_DEV_DDR_PHY,
    INGENIC_T40_DEV_DDRC,
    INGENIC_T40_DEV_LCDC,
    INGENIC_T40_DEV_MSC0,
    INGENIC_T40_DEV_MSC1,
    INGENIC_T40_DEV_IPU,
    INGENIC_T40_DEV_BSCALER,
    INGENIC_T40_DEV_MONITOR,
    INGENIC_T40_DEV_I2D,
    INGENIC_T40_DEV_VO,
    INGENIC_T40_DEV_DRAWBOX,
    INGENIC_T40_DEV_RADIX,
    INGENIC_T40_DEV_EL150,
    INGENIC_T40_DEV_ISP,
    INGENIC_T40_DEV_NEMC,
    INGENIC_T40_DEV_PDMA,
    INGENIC_T40_DEV_AES,
    INGENIC_T40_DEV_SFC,
    INGENIC_T40_DEV_GMAC,
    INGENIC_T40_DEV_RSA,
    INGENIC_T40_DEV_HASH,
    INGENIC_T40_DEV_OTG,
    INGENIC_T40_DEV_EFUSE,

    /* Memory */
    INGENIC_T40_DEV_SDRAM,
};

/*
 * Boot SRAM: large enough to hold the SPL (up to ~29 KB) plus its
 * stack; also the size of the low-kseg0 alias window used during boot.
 */
#define INGENIC_T40_SRAM_SIZE    (128 * 1024)

#define TYPE_INGENIC_T40 "ingenic-t40"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicT40State, INGENIC_T40)

/* The global OST, the count both cores read */
typedef struct IngenicT40Gost {
    int64_t base_ns;
    uint64_t base_count;        /* the count at base_ns */
    uint32_t high_buf;
    uint32_t ccr;
    uint32_t enabled;
} IngenicT40Gost;

/* A core's OST, its clockevent */
typedef struct IngenicT40Cost {
    int64_t base_ns;
    uint32_t dfr;
    uint32_t enabled;
    uint32_t flag;
    uint32_t mask;
} IngenicT40Cost;

struct IngenicT40State {
    /*< private >*/
    DeviceState parent_obj;
    /*< public >*/

    const hwaddr *memmap;

    IngenicT40CpmState cpm;
    IngenicDdrcState ddrc;
    IngenicA1SfcState sfc;
    IngenicA1SfcState sfc1;     /* T41 */
    IngenicGmacState gmac;
    IngenicTcuState tcu;
    IngenicDtrngState dtrng;
    IngenicDrawboxState drawbox;
    IngenicI2dState i2d;
    IngenicLdcState ldc;        /* T41 */
    IngenicUsbPhyState usbphy;
    IngenicDphyState dphy;
    IngenicMipiCsiState csi;    /* the T40's four-lane host, the T41's */
    IngenicMipiCsiState csi2;   /* the T40's two-lane host */
    IngenicPwmState pwm;
    IngenicVoState vo;
    IngenicDpuState dpu;            /* T40 */
    IngenicLcdcState lcdc;          /* T41 */
    IngenicXBurst2SramState l2sram; /* the L2's and the NNA's SRAM */
    IngenicNnaState nna;
    IngenicAipState aip;            /* T41 */
    IngenicHelixState jpeg;         /* T41: HELIX's JPEG engine */
    IngenicRtcState rtc;
    IngenicGpioState gpio;
    IngenicSadcState sadc;
    IngenicIntcState intc;
    IngenicXBurst2CcuState ccu;
    IngenicI2cState i2c[4];
    IngenicSsiState ssi[2];
    IngenicAesState aes;
    IngenicDesState des;
    SDHCIState sdhci[2];
    DWC2State dwc2;
    IngenicPdmaState pdma;
    IngenicHashState hash;
    IngenicRsaState rsa;
    IngenicLzmaState lzma[2];   /* the T40 has one, the T41 two */
    IngenicBscalerState bscaler;    /* the T40's, over its LZMA */
    IngenicAicState aic;
    IngenicDmicState dmic;      /* T40 */
    IngenicAsDmicState as_dmic; /* T41 */
    IngenicIspState isp;
    IngenicAvpuState avpu;
    MemoryRegion avpu_mirror[32];
    IngenicIpuState ipu;
    IngenicIvdcState ivdc;      /* T41 */
    IngenicRiscvState riscv;    /* T41 */

    MemoryRegion sram;
    MemoryRegion bootrom;
    MemoryRegion harb0;
    MemoryRegion efuse;
    MemoryRegion gost;
    MemoryRegion cost;
    MemoryRegion gap;           /* 0x1000f000: reads 0, drops stores (T40) */
    MemoryRegion unmapped;      /* stores dropped, loads fault */
    MemoryRegion sfc_dma;       /* memory as the SFCs' DMA sees it */
    MemoryRegion sfc_dma_sys;
    MemoryRegion boot_window;

    /* Per-CPU state (dual-core XBurst2) */
    MIPSCPU *cpu[2];
    int num_cpus;
    qemu_irq cost_irq[2];
    QEMUTimer *cost_timer[2];
    IngenicT40Gost gost_state;
    QemuSeqLock gost_lock;      /* gost_state is read without the BQL */
    IngenicT40Cost cost_state[2];

    char *soc_variant;
    uint32_t efuse_subsoctype2;
    int64_t efuse_subsoctype2_prop;     /* efuse-subsoctype2; -1: variant */
    uint32_t efuse_security;
    uint32_t efuse_bootcfg;
    uint32_t efuse_keyhash[8];
    char *efuse_keyhash_hex;    /* the secure-boot key hash, 64 hex digits */
    char *efuse_chipid_hex;     /* efuse-chipid: words 0 to 2 */
    char *efuse_file;           /* efuse-file: a whole array */
    uint32_t efuse_chipid[3];
    uint32_t efuse_dump[64];
    unsigned efuse_dump_words;
    char *sd_cd;                /* sd-cd: the card-detect GPIO */
    uint32_t efuse_ctrl;        /* reg 0x000, its bits that read back */
    uint32_t efuse_state;       /* reg 0x008 bit 0: a read is done */
    uint32_t efuse_data;        /* reg 0x00c, from the last read */
    uint32_t harb0_cpuid;
    const void *variant;
};

extern const hwaddr ingenic_t40_memmap[];

/* L2 cache size of the variant's CPUs, available before realize */
uint32_t ingenic_t40_l2_cache_size(IngenicT40State *s);
/* Whether the second core has COP2 (MXU3): the T41's does, the T40's not */
bool ingenic_t40_cpu1_has_cop2(IngenicT40State *s);

/*
 * The variant the SoC is, which need not be the one asked for: its name, or
 * the family's for a "qemu" one
 */
const char *ingenic_t40_variant_name(IngenicT40State *s);

/* Warn when @ram_size is less than the variant's DDR, before realize */
bool ingenic_t40_check_variant(const char *name, Error **errp);
void ingenic_t40_check_ram(IngenicT40State *s, uint64_t ram_size);

/*
 * The CPU clock, which the CPM derives from CPCCR and the PLLs, set to the
 * variant's rate; for the CPUs' "clk-in", before they are realized.
 */
Clock *ingenic_t40_cpu_clock(IngenicT40State *s);

/* The GPIO as a T41's bootrom leaves it on a NOR boot; NULL on the T40 */
const IngenicRomGpio *ingenic_t40_rom_gpio(IngenicT40State *s);

#endif /* HW_MIPS_INGENIC_T40_H */
