/*
 * SigmaStar Infinity6C (SSC377 family) machine
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * One Cortex-A35 r1p0 running AArch32 only, with EL3 and EL2, its generic
 * timer counting 6 MHz (the 24 MHz crystal divided by 4). The crypto
 * extension is absent and CRC32 present, as the silicon reports.
 *
 * Physical map:
 *   0x14000000  SPI NOR read window, 32 MiB
 *   0xA0000000  IMI SRAM, 240 KiB
 *
 * A -kernel boot enters the kernel in Secure SVC, as the vendor boot
 * chain does.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/arm/sigmastar-i6c.h"
#include "hw/core/boards.h"
#include "hw/misc/unimp.h"
#include "system/address-spaces.h"
#include "system/qtest.h"
#include "system/system.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/cpu-features.h"

#define I6C_MIDR            0x411fd040  /* Cortex-A35 r1p0 */
#define I6C_CNTFRQ_HZ       6000000

static void i6c_cpu_init(SigmaStarI6CMachineState *s)
{
    Object *cpuobj = OBJECT(&s->cpu);
    ARMISARegisters *isar = &s->cpu.isar;

    /* The qtest accelerator runs no code and keeps AArch64 */
    if (!qtest_enabled()) {
        object_property_set_bool(cpuobj, "aarch64", false, &error_fatal);
    }
    object_property_set_bool(cpuobj, "has_el3", true, &error_fatal);
    object_property_set_bool(cpuobj, "has_el2", true, &error_fatal);
    object_property_set_uint(cpuobj, "midr", I6C_MIDR, &error_fatal);
    object_property_set_int(cpuobj, "cntfrq", I6C_CNTFRQ_HZ, &error_fatal);

    /* No AES, PMULL, SHA1 or SHA2; CRC32 stays */
    FIELD_DP32_IDREG(isar, ID_ISAR5, AES, 0);
    FIELD_DP32_IDREG(isar, ID_ISAR5, SHA1, 0);
    FIELD_DP32_IDREG(isar, ID_ISAR5, SHA2, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, AES, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, SHA1, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, SHA2, 0);

    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
}

static void i6c_init(MachineState *machine)
{
    SigmaStarI6CMachineState *s = SIGMASTAR_I6C_MACHINE(machine);
    SigmaStarI6CMachineClass *sc = SIGMASTAR_I6C_MACHINE_GET_CLASS(machine);
    MemoryRegion *sysmem = get_system_memory();

    /* The MIU decodes 0x20000000 to 0x9FFFFFFF */
    if (machine->ram_size > 2 * GiB) {
        error_report("%s: at most 2 GiB of DRAM", sc->part);
        exit(1);
    }

    object_initialize_child(OBJECT(machine), "cpu", &s->cpu,
                            machine->cpu_type);
    i6c_cpu_init(s);

    memory_region_add_subregion(sysmem, I6C_DRAM_BASE, machine->ram);
    memory_region_init_ram(&s->imi, NULL, "sigmastar.imi",
                           I6C_IMI_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, I6C_IMI_BASE, &s->imi);

    create_unimplemented_device("sigmastar.riu", I6C_RIU_BASE, I6C_RIU_SIZE);
    create_unimplemented_device("sigmastar.nor-xiu", I6C_NOR_BASE,
                                I6C_NOR_SIZE);

    s->binfo.loader_start = I6C_DRAM_BASE;
    s->binfo.ram_size = machine->ram_size;
    /*
     * The vendor U-Boot enters the kernel in Secure SVC. The qtest
     * accelerator keeps AArch64, which has no such entry.
     */
    s->binfo.secure_boot = !qtest_enabled();
    arm_load_kernel(&s->cpu, machine, &s->binfo);
}

static void i6c_machine_class_init(ObjectClass *oc, const void *data)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-a35"),
        NULL
    };
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = i6c_init;
    mc->max_cpus = 1;
    mc->default_cpus = 1;
    mc->min_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a35");
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_id = "sigmastar.dram";
    mc->ignore_memory_transaction_failures = false;
}

static void i6c_ssc377d_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    SigmaStarI6CMachineClass *sc = SIGMASTAR_I6C_MACHINE_CLASS(oc);

    sc->part = "SSC377D";
    sc->dram_size = 128 * MiB;
    mc->desc = "SigmaStar SSC377D (Infinity6C, Cortex-A35, 128 MiB)";
    mc->default_ram_size = sc->dram_size;
}

static const TypeInfo i6c_machine_types[] = {
    {
        .name = TYPE_SIGMASTAR_I6C_MACHINE,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .instance_size = sizeof(SigmaStarI6CMachineState),
        .class_size = sizeof(SigmaStarI6CMachineClass),
        .class_init = i6c_machine_class_init,
    }, {
        .name = MACHINE_TYPE_NAME("ssc377d"),
        .parent = TYPE_SIGMASTAR_I6C_MACHINE,
        .class_init = i6c_ssc377d_class_init,
    },
};

DEFINE_TYPES(i6c_machine_types)
