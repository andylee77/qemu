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
#include "qom/object.h"

/* CPU physical map */
#define I6C_NOR_BASE        0x14000000
#define I6C_NOR_SIZE        0x02000000
#define I6C_GICD_BASE       0x16000000
#define I6C_GICR_BASE       0x16040000
#define I6C_RIU_BASE        0x1F000000
#define I6C_RIU_SIZE        0x00400000
#define I6C_DRAM_BASE       0x20000000
#define I6C_IMI_BASE        0xA0000000
#define I6C_IMI_SIZE        0x0003C000

/* A 16-bit RIU register r of bank b */
#define I6C_RIU_REG(b, r)   (I6C_RIU_BASE + (b) * 0x200 + (r) * 4)

/* 192 SPIs: INTIDs 32 to 223 */
#define I6C_GIC_NUM_IRQ     224

/* Main intc lines reach the GIC as SPI 32 + k (IRQ) and 160 + k (FIQ) */
#define I6C_SPI_IRQ(k)      (32 + (k))
#define I6C_SPI_FIQ(k)      (160 + (k))

#define TYPE_SIGMASTAR_I6C_MACHINE MACHINE_TYPE_NAME("sigmastar-i6c")
OBJECT_DECLARE_TYPE(SigmaStarI6CMachineState, SigmaStarI6CMachineClass,
                    SIGMASTAR_I6C_MACHINE)

struct SigmaStarI6CMachineClass {
    MachineClass parent_class;

    const char *part;
    uint64_t dram_size;
};

struct SigmaStarI6CMachineState {
    MachineState parent_obj;

    ARMCPU cpu;
    MemoryRegion imi;
    struct arm_boot_info binfo;
};

#endif /* HW_ARM_SIGMASTAR_I6C_H */
