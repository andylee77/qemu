/*
 * SigmaStar Infinity6C (SSC377 family) machine
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_SIGMASTAR_I6C_H
#define HW_ARM_SIGMASTAR_I6C_H

#include "hw/core/boards.h"
#include "hw/arm/boot.h"
#include "target/arm/cpu.h"
#include "hw/audio/sstar-bach.h"
#include "hw/char/sstar-urdma.h"
#include "hw/dma/sstar-bdma.h"
#include "hw/i2c/sstar-miic.h"
#include "hw/core/or-irq.h"
#include "hw/intc/arm_gicv3.h"
#include "hw/intc/sstar-intc.h"
#include "hw/misc/sstar-aesdma.h"
#include "hw/misc/sstar-cmdq.h"
#include "hw/misc/sstar-fsp.h"
#include "hw/misc/sstar-ipu.h"
#include "hw/misc/sstar-isp.h"
#include "hw/misc/sstar-jpe.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-scl.h"
#include "hw/misc/sstar-vif.h"
#include "hw/misc/sstar-vpu.h"
#include "hw/net/sstar-emac.h"
#include "hw/rtc/sstar-rtcpwc.h"
#include "hw/sd/sstar-fcie.h"
#include "hw/timer/sstar-timer.h"
#include "hw/usb/sstar-uhc.h"
#include "qom/object.h"

/* CPU physical map */
#define I6C_NOR_BASE        0x14000000
#define I6C_NOR_SIZE        0x02000000
#define I6C_GICD_BASE       0x16000000
#define I6C_GICR_BASE       0x16040000
#define I6C_IPU_BASE        0x19000000
#define I6C_IPU_SIZE        0x00390000
#define I6C_RIU_BASE        0x1F000000
#define I6C_RIU_SIZE        0x00400000
#define I6C_DRAM_BASE       0x20000000
#define I6C_DRAM_MIN        0x00100000
#define I6C_DRAM_MAX        0x10000000
#define I6C_DRAM_REPEAT_END 0x50000000
#define I6C_IMI_BASE        0xA0000000
#define I6C_IMI_SIZE        0x0003C000

/* A 16-bit RIU register r of bank b */
#define I6C_RIU_REG(b, r)   (I6C_RIU_BASE + (b) * 0x200 + (r) * 4)

/* 192 SPIs: INTIDs 32 to 223 */
#define I6C_GIC_NUM_IRQ     224

/* PPIs, as INTIDs */
#define I6C_PPI_MAINT       25  /* not confirmed on silicon */
#define I6C_PPI_HYP_TIMER   26
#define I6C_PPI_VIRT_TIMER  27
#define I6C_PPI_SEC_TIMER   29
#define I6C_PPI_NS_TIMER    30

/* The PMU's line: one of SPI 10, 16, 22 and 28; not confirmed on silicon */
#define I6C_SPI_PMU         10

/* Main intc lines reach the GIC as SPI 32 + k (IRQ) and 160 + k (FIQ) */
#define I6C_SPI_IRQ(k)      (32 + (k))
#define I6C_SPI_FIQ(k)      (160 + (k))

#define I6C_NUM_UARTS       3
#define I6C_NUM_BDMA        2
#define I6C_NUM_MIIC        3

#define TYPE_SIGMASTAR_I6C_MACHINE MACHINE_TYPE_NAME("sigmastar-i6c")
OBJECT_DECLARE_TYPE(SigmaStarI6CMachineState, SigmaStarI6CMachineClass,
                    SIGMASTAR_I6C_MACHINE)

struct SigmaStarI6CMachineClass {
    MachineClass parent_class;

    const char *part;
    uint64_t dram_size;
    uint32_t package;           /* 0: QFN88, 1: QFN128 */
};

struct SigmaStarI6CMachineState {
    MachineState parent_obj;

    ARMCPU cpu;
    GICv3State gic;
    SStarIntcState intc;
    SStarRiuState riu;
    SStarTimerState timer;
    SStarFspState fsp;
    SStarBdmaState bdma[I6C_NUM_BDMA];
    SStarEmacState emac;
    SStarFcieState fcie;
    SStarRtcpwcState rtcpwc;
    SStarAesdmaState aesdma;
    SStarUhcState uhc;
    SStarMiicState miic[I6C_NUM_MIIC];
    SStarMiuMmuState miu_mmu;
    MemoryRegion miu_cpu;
    SStarCmdqState cmdq;
    SStarVifState vif;
    SStarIspState isp;
    SStarSclState scl;
    SStarVpuState vpu;
    SStarJpeState jpe;
    SStarBachState bach;
    SStarIpuState ipu;
    OrIRQState miic_irq;
    MemoryRegion imi;
    MemoryRegion *dram_alias;
    MemoryRegion uart_usr[I6C_NUM_UARTS];
    SStarUrdmaState urdma[I6C_NUM_UARTS];
    struct arm_boot_info binfo;
    uint32_t flash_jedec;
    bool rom_boot;              /* the boot ROM loads the IPL at reset */
};

#endif /* HW_ARM_SIGMASTAR_I6C_H */
