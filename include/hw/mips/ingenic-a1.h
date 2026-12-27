/*
 * Ingenic A1 System on Chip emulation
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MIPS_INGENIC_A1_H
#define HW_MIPS_INGENIC_A1_H

#include "qemu/seqlock.h"
#include "qom/object.h"
#include "hw/mips/mips.h"
#include "target/mips/cpu.h"
#include "hw/misc/ingenic-a1-cpm.h"
#include "hw/misc/ingenic-ddrc.h"
#include "hw/misc/ingenic-a1-sfc.h"
#include "hw/net/ingenic-a1-xgmac.h"
#include "hw/gpio/ingenic-gpio.h"
#include "hw/intc/ingenic-intc.h"
#include "hw/i2c/ingenic-i2c.h"
#include "hw/ssi/ingenic-ssi.h"
#include "hw/misc/ingenic-aes.h"
#include "hw/sd/sdhci.h"
#include "hw/usb/hcd-dwc2.h"
#include "hw/dma/ingenic-pdma.h"
#include "hw/audio/ingenic-aic.h"
#include "hw/misc/ingenic-des.h"
#include "hw/misc/ingenic-usbphy.h"
#include "hw/intc/ingenic-xburst2-ccu.h"
#include "hw/misc/ingenic-nna.h"
#include "hw/ide/ahci-sysbus.h"
#include "hw/timer/ingenic-tcu.h"
#include "hw/misc/ingenic-dtrng.h"
#include "hw/misc/ingenic-pwm.h"
#include "hw/display/ingenic-vo.h"
#include "hw/display/ingenic-a1-vde.h"
#include "hw/display/ingenic-a1-hdmi.h"
#include "hw/misc/ingenic-a1-rtc.h"
#include "hw/misc/ingenic-a1-vdac.h"
#include "hw/misc/ingenic-hash.h"
#include "hw/misc/ingenic-a1-vc8000d.h"
#include "hw/misc/ingenic-a1-ipu.h"
#include "hw/misc/ingenic-rsa.h"
#include "hw/misc/ingenic-aip.h"
#include "hw/misc/ingenic-helix.h"
#include "hw/misc/ingenic-riscv.h"
#include "net/net.h"

enum {
    /* APB bus */
    INGENIC_A1_DEV_CPM,
    INGENIC_A1_DEV_TCU,
    INGENIC_A1_DEV_RTC,
    INGENIC_A1_DEV_GPIO,
    INGENIC_A1_DEV_AIC0,
    INGENIC_A1_DEV_AIC1,
    INGENIC_A1_DEV_CODEC,
    INGENIC_A1_DEV_UART0,
    INGENIC_A1_DEV_UART1,
    INGENIC_A1_DEV_UART2,
    INGENIC_A1_DEV_SSI0,
    INGENIC_A1_DEV_SSI1,
    INGENIC_A1_DEV_I2C0,
    INGENIC_A1_DEV_I2C1,
    INGENIC_A1_DEV_USBPHY,
    INGENIC_A1_DEV_DES,
    INGENIC_A1_DEV_DTRNG,
    INGENIC_A1_DEV_HDMI_PHY,
    INGENIC_A1_DEV_VDAC,
    INGENIC_A1_DEV_SATA_PHY0,
    INGENIC_A1_DEV_SATA_PHY1,

    /* Core region */
    INGENIC_A1_DEV_G_OST,
    INGENIC_A1_DEV_N_OST,
    INGENIC_A1_DEV_CCU,
    INGENIC_A1_DEV_INTCN,
    INGENIC_A1_DEV_SRAM,

    /* AHB0 bus */
    INGENIC_A1_DEV_HARB0,
    INGENIC_A1_DEV_DDR_PHY,
    INGENIC_A1_DEV_DDRC,
    INGENIC_A1_DEV_MSC0,
    INGENIC_A1_DEV_MSC1,
    INGENIC_A1_DEV_IPU,
    INGENIC_A1_DEV_AIP,
    INGENIC_A1_DEV_MONITOR,
    INGENIC_A1_DEV_GMAC0,
    INGENIC_A1_DEV_GMAC1,
    INGENIC_A1_DEV_SATA,
    INGENIC_A1_DEV_VO,
    INGENIC_A1_DEV_VDE,
    INGENIC_A1_DEV_HDMI,

    /* AHB1 bus (video) */
    INGENIC_A1_DEV_VC8000D,
    INGENIC_A1_DEV_JPEG,

    /* AHB2 bus */
    INGENIC_A1_DEV_HARB2,
    INGENIC_A1_DEV_NEMC,
    INGENIC_A1_DEV_PDMA,
    INGENIC_A1_DEV_AES,
    INGENIC_A1_DEV_SFC0,
    INGENIC_A1_DEV_SFC1,
    INGENIC_A1_DEV_PWM,
    INGENIC_A1_DEV_HASH,
    INGENIC_A1_DEV_RSA,
    INGENIC_A1_DEV_EFUSE,
    INGENIC_A1_DEV_OTG0,
    INGENIC_A1_DEV_OTG1,
    INGENIC_A1_DEV_OTG2,

    /* Memory */
    INGENIC_A1_DEV_SDRAM,
};

/*
 * Boot SRAM: large enough to hold the SPL (up to ~29 KB) plus its
 * stack; also the size of the low-kseg0 alias window used during boot.
 */
#define INGENIC_A1_SRAM_SIZE    (128 * 1024)

#define TYPE_INGENIC_A1 "ingenic-a1"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicA1State, INGENIC_A1)

/* The global OST, the count both cores read */
typedef struct IngenicA1Gost {
    int64_t base_ns;
    uint64_t base_count;        /* the count at base_ns */
    uint32_t high_buf;
    uint32_t ccr;
    uint32_t enabled;
} IngenicA1Gost;

/* A core's OST, its clockevent */
typedef struct IngenicA1Cost {
    int64_t base_ns;
    uint32_t dfr;
    uint32_t enabled;
    uint32_t flag;
    uint32_t mask;
} IngenicA1Cost;

struct IngenicA1State {
    /*< private >*/
    DeviceState parent_obj;
    /*< public >*/

    const hwaddr *memmap;

    IngenicA1CpmState cpm;
    IngenicDdrcState ddrc;
    IngenicA1SfcState sfc;
    IngenicA1SfcState sfc1;
    IngenicA1XgmacState gmac0;
    IngenicA1XgmacState gmac1;
    IngenicTcuState tcu;
    IngenicDtrngState dtrng;
    IngenicPwmState pwm;
    IngenicVoState vo;
    IngenicA1VdeState vde;
    IngenicA1HdmiState hdmi;
    IngenicA1VdacState vdac;
    IngenicA1RtcState rtc;
    IngenicGpioState gpio;
    IngenicIntcState intc;
    IngenicXBurst2CcuState ccu;
    IngenicXBurst2SramState l2sram; /* the L2's and the NNA's SRAM */
    IngenicNnaState nna;            /* its NNDMA */
    IngenicRiscvState riscv;
    IngenicI2cState i2c[2];
    IngenicSsiState ssi[2];
    IngenicAesState aes;
    SDHCIState sdhci[2];
    DWC2State dwc2[3];
    IngenicPdmaState pdma;
    IngenicAicState aic;
    IngenicAicState aic1;
    IngenicDesState des;
    IngenicUsbPhyState usbphy;
    SysbusAHCIState sata;
    IngenicHashState hash;
    IngenicA1Vc8000dState vc8000d;
    IngenicRsaState rsa;
    IngenicAipState aip;
    IngenicHelixState jpeg;
    IngenicA1IpuState ipu;

    MemoryRegion sram;
    MemoryRegion bootrom;
    MemoryRegion harb0;
    MemoryRegion efuse;
    MemoryRegion gost;
    MemoryRegion cost;

    /* Per-CPU state (dual-core XBurst2) */
    MIPSCPU *cpu[2];
    int num_cpus;
    qemu_irq cost_irq[2];
    QEMUTimer *cost_timer[2];
    IngenicA1Gost gost_state;
    QemuSeqLock gost_lock;      /* gost_state is read without the BQL */
    IngenicA1Cost cost_state[2];

    char *soc_variant;
    uint32_t efuse_subsoctype2;
    uint32_t efuse_security;
    uint32_t efuse_bootcfg;
    char *efuse_chipid_hex;     /* efuse-chipid: words 0 to 2 */
    char *efuse_file;           /* efuse-file: a whole array */
    char *sd_cd;                /* sd-cd: the card-detect GPIO */
    uint32_t efuse_chipid[3];
    uint32_t efuse_dump[64];
    unsigned efuse_dump_words;
    uint32_t efuse_ctrl;        /* reg 0x000, its bits that read back */
    uint32_t efuse_state;       /* reg 0x008 bit 0: a read is done */
    uint32_t efuse_data;        /* reg 0x00c, from the last read */
    uint32_t harb0_cpuid;
    const void *variant;
};

extern const hwaddr ingenic_a1_memmap[];

/*
 * The CPU clock, which the CPM derives from CPCCR and the PLLs, set to the
 * variant's rate; for the CPUs' "clk-in", before they are realized.
 */
Clock *ingenic_a1_cpu_clock(IngenicA1State *s);

/*
 * The variant the SoC is, which need not be the one asked for: its name, or
 * the family's for the "qemu" one
 */
const char *ingenic_a1_variant_name(IngenicA1State *s);

/* Warn when @ram_size is less than the variant's DDR, before realize */
bool ingenic_a1_check_variant(const char *name, Error **errp);
void ingenic_a1_check_ram(IngenicA1State *s, uint64_t ram_size);

#endif /* HW_MIPS_INGENIC_A1_H */
