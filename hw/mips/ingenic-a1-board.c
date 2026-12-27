/*
 * Ingenic A1 board/machine emulation
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "exec/tb-flush.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/char/ingenic-uart.h"
#include "hw/mips/ingenic-boot.h"
#include "hw/core/boards.h"
#include "hw/core/clock.h"
#include "hw/core/loader.h"
#include "hw/mips/ingenic-a1.h"
#include "hw/net/ingenic-a1-xgmac.h"
#include "hw/sd/sd.h"
#include "system/block-backend.h"
#include "hw/core/qdev-properties.h"
#include "target/mips/cpu.h"
#include "system/physmem.h"
#include "system/address-spaces.h"
#include "system/blockdev.h"
#include "system/qtest.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "elf.h"

/*
 * DDR: its first 256 MiB below the peripherals, all of it again from
 * 0x20000000, where an A1X's Linux finds the rest:
 * mem=254M@0x0 rmem=258M@0x2FE00000
 */
#define INGENIC_A1_LOWMEM_SIZE     (256 * MiB)
#define INGENIC_A1_HIGHMEM_BASE    0x20000000
#define INGENIC_A1_RAM_MAX         (1 * GiB)       /* an A1A's */

typedef struct {
    MIPSCPU *cpu;
    uint32_t pc;
    uint32_t sp;
    bool is_uimage;
    bool is_flash;
    bool rom_stand_in;  /* boots past the bootrom, so sets up as it would */
    BlockBackend *blk;
    IngenicSpiNand *nand;   /* the SPI NAND whose array the SPL is in */
    const uint8_t *nor;     /* else the SFC's NOR array */
    uint32_t nor_size;
    uint32_t spl_total;
    hwaddr spl_phys;
    uint32_t argv[2];
    uint32_t sram_size;
    hwaddr sram_phys;
} A1BootResetCtx;

static void ingenic_a1_cpu_reset(void *opaque)
{
    A1BootResetCtx *b = opaque;
    CPUMIPSState *env = &b->cpu->env;

    /*
     * The reset can arrive while this CPU sleeps in 'wait' (a watchdog
     * reset from idle). Devices get reset either way, but a halted vCPU
     * would keep the new PC and never run again: reset the CPU itself,
     * which also clears halted.
     */
    cpu_reset(CPU(b->cpu));
    if (b->rom_stand_in) {
        /* As the bootrom does at reset: KSEG0 cacheable, noncoherent */
        env->CP0_Config0 = deposit32(env->CP0_Config0, CP0C0_K0, 3, 3);
    }

    /*
     * A fresh boot rewrites RAM wholesale; translation blocks from the
     * previous run otherwise linger on those pages and every guest
     * store pays a tb_page_remove list walk (measured at 95% host CPU
     * after a guest reboot). Boot with an empty translation cache.
     */
    queue_tb_flush(CPU(b->cpu));

    /*
     * From the array the guest sees, not its drive: a snapshot's load
     * resets with the drives drained, where a read never completes
     */
    if (b->is_flash && b->nand && b->nand->data) {
        uint8_t *spl_data = g_malloc(b->spl_total);
        if (ingenic_spinand_boot_read(b->nand, NULL, b->spl_total,
                                      spl_data) >= 0) {
            physical_memory_write(b->spl_phys, spl_data, b->spl_total);
        }
        g_free(spl_data);
    } else if (b->is_flash && b->blk && b->spl_total <= b->nor_size) {
        physical_memory_write(b->spl_phys, b->nor, b->spl_total);
    }

    env->active_tc.PC = (int32_t)b->pc;
    env->active_tc.gpr[29] = (int32_t)b->sp;

    if (b->is_uimage) {
        env->active_tc.gpr[4] = 2;
        env->active_tc.gpr[5] = (int32_t)b->argv[0];
        env->active_tc.gpr[6] = 0;
        env->active_tc.gpr[7] = 0;
    }

    /* Re-arm the boot SRAM alias for the SPL (also on guest reboot) */
    env->sram_alias_size = b->sram_size;
    env->sram_alias_phys = b->sram_phys;
}

/* Waking from hibernation is a cold boot: only the RTC stayed powered */
static void ingenic_a1_wakeup(MachineState *machine)
{
    qemu_system_reset(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void ingenic_a1_board_init(MachineState *machine)
{
    IngenicA1State *s;
    MIPSCPU *cpu;
    Clock *cpuclk;
    MemoryRegion *ram_low = g_new(MemoryRegion, 1);
    int num_cpus = machine->smp.cpus;

    if (machine->ram_size > INGENIC_A1_RAM_MAX) {
        error_report("%s: at most %" PRIu64 " MiB of RAM, as on an A1A",
                     MACHINE_GET_CLASS(machine)->name,
                     (uint64_t)INGENIC_A1_RAM_MAX / MiB);
        exit(1);
    }

    qemu_register_wakeup_support();

    s = INGENIC_A1(object_new(TYPE_INGENIC_A1));
    object_property_add_child(OBJECT(machine), "soc", OBJECT(s));
    object_unref(OBJECT(s));

    if (!s->soc_variant || !s->soc_variant[0]) {
        qdev_prop_set_string(DEVICE(s), "soc-variant", "a1n");
    }
    ingenic_a1_check_variant(s->soc_variant, &error_fatal);
    ingenic_a1_check_ram(s, machine->ram_size);
    ingenic_boot_name_soc(ingenic_a1_variant_name(s));

    cpuclk = ingenic_a1_cpu_clock(s);

    if (num_cpus < 1) {
        num_cpus = 1;
    }
    if (num_cpus > 2) {
        num_cpus = 2;
    }
    s->num_cpus = num_cpus;

    for (int i = 0; i < num_cpus; i++) {
        s->cpu[i] = mips_cpu_create_with_clock(machine->cpu_type,
                                               cpuclk, false);
        cpu_mips_irq_init_cpu(s->cpu[i]);
        cpu_mips_clock_init(s->cpu[i]);
        if (i > 0) {
            CPU(s->cpu[i])->halted = 1;
        }
    }
    cpu = s->cpu[0];

    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(&s->aic), "audiodev", machine->audiodev);
    }
    qdev_realize(DEVICE(s), NULL, &error_fatal);

    for (int i = 0; i < num_cpus; i++) {
        /* Core OST raises the CCU OST input; the CCU routes it to IP4. */
        s->cost_irq[i] = qdev_get_gpio_in_named(DEVICE(&s->ccu),
                                                "ost-in", i);
        /* INTC core <i> output -> CCU peripheral input <i>. */
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->intc), i,
                           qdev_get_gpio_in_named(DEVICE(&s->ccu),
                                                  "intc-in", i));
        /* CCU per-core interrupt outputs -> MIPS IP2/IP3/IP4. */
        qdev_connect_gpio_out_named(DEVICE(&s->ccu), "irq-ip2", i,
                                    s->cpu[i]->env.irq[2]);
        qdev_connect_gpio_out_named(DEVICE(&s->ccu), "irq-ip3", i,
                                    s->cpu[i]->env.irq[3]);
        qdev_connect_gpio_out_named(DEVICE(&s->ccu), "irq-ip4", i,
                                    s->cpu[i]->env.irq[4]);
    }

    /* Attach SD/MMC cards */
    for (int i = 0; i < 2; i++) {
        DriveInfo *di = drive_get(IF_SD, 0, i);
        BlockBackend *blk = di ? blk_by_legacy_dinfo(di) : NULL;
        BusState *bus;

        if (!blk) {
            continue;
        }
        bus = qdev_get_child_bus(DEVICE(&s->sdhci[i]), "sd-bus");
        if (!bus) {
            error_report("ingenic-a1: msc%d sd-bus not found", i);
            exit(1);
        }
        DeviceState *card = qdev_new(TYPE_SD_CARD);
        /* Busy on the first ACMD41, as real cards: the ROM polls twice */
        qdev_prop_set_uint8(card, "acmd41-busy", 1);
        qdev_prop_set_drive_err(card, "drive", blk, &error_fatal);
        qdev_realize_and_unref(card, bus, &error_fatal);
    }

    memory_region_init_alias(ram_low, OBJECT(machine), "ingenic-a1.sdram-low",
                             machine->ram, 0,
                             MIN(machine->ram_size, INGENIC_A1_LOWMEM_SIZE));
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_A1_DEV_SDRAM], ram_low);
    memory_region_add_subregion(get_system_memory(), INGENIC_A1_HIGHMEM_BASE,
                                machine->ram);

    if (machine->firmware) {
        /* Bootrom analysis mode (-bios) */
        cpu->env.active_tc.PC = (int32_t)0xbfc00000;
    } else if (machine->kernel_filename) {
        uint64_t entry;
        int64_t size;
        bool is_uimage = false;
        hwaddr kernel_start = 0, kernel_end = 0;

        size = load_elf(machine->kernel_filename, NULL,
                        cpu_mips_kseg0_to_phys, NULL,
                        &entry, NULL, NULL, NULL,
                        ELFDATA2LSB, EM_MIPS, 1, 0);
        if (size < 0) {
            hwaddr ep = 0, la = LOAD_UIMAGE_LOADADDR_INVALID;
            int is_linux = 0;
            size = load_uimage(machine->kernel_filename, &ep, &la,
                               &is_linux, cpu_mips_kseg0_to_phys, NULL);
            if (size > 0) {
                entry = ep;
                is_uimage = true;
                kernel_start = cpu_mips_kseg0_to_phys(NULL, la);
                kernel_end = kernel_start + size;
            }
        }
        if (size == -1) {
            size = load_image_targphys(machine->kernel_filename,
                                       s->memmap[INGENIC_A1_DEV_SDRAM],
                                       MIN(machine->ram_size,
                                           INGENIC_A1_LOWMEM_SIZE), NULL);
            entry = s->memmap[INGENIC_A1_DEV_SDRAM];
        }
        if (size < 0) {
            error_report("could not load kernel '%s'",
                         machine->kernel_filename);
            exit(1);
        }

        if (!is_uimage) {
            hwaddr phys = cpu_mips_kseg0_to_phys(NULL, entry);
            uint32_t *p = rom_ptr(phys, 4);
            if (p && le32_to_cpu(*p) == 0x03040506) {
                entry += 0x800;
            }
        }

        cpu->env.active_tc.PC = (int32_t)entry;

        if (is_uimage) {
            ingenic_uart_boot_setup(s->memmap[INGENIC_A1_DEV_UART1]);

            DriveInfo *di = drive_get(IF_MTD, 0, 0);
            IngenicBootDefaults d = { .camera = false };

            if (!di) {
                di = drive_get(IF_PFLASH, 0, 0);
            }
            if (!di) {
                di = drive_get(IF_NONE, 0, 0);
            }
            ingenic_boot_linux(machine, cpu,
                               di ? blk_by_legacy_dinfo(di) : NULL, &d,
                               kernel_start, kernel_end);
        }
    } else {
        /*
         * Boot from flash image. Same Ingenic SPL header format as
         * XBurst1: magic 0x03040506 at offset 0, SPL size at offset 12.
         * SPL linked at 0x80001000, code starts at +0x800 past header.
         */
        DriveInfo *di = drive_get(IF_MTD, 0, 0);
        if (!di) {
            di = drive_get(IF_PFLASH, 0, 0);
        }
        if (!di) {
            di = drive_get(IF_NONE, 0, 0);
        }
        if (!di) {
            if (qtest_enabled()) {
                /* qtest only inspects the machine; nothing runs on it */
                return;
            }
            error_report("no -kernel and no flash drive; nothing to boot");
            exit(1);
        }

        BlockBackend *blk = blk_by_legacy_dinfo(di);
        uint8_t header[16];
        if (ingenic_spinand_boot_read(&s->sfc.nand, blk, sizeof(header),
                                      header) < 0) {
            error_report("failed to read flash header");
            exit(1);
        }

        uint32_t magic = ldl_le_p(&header[0]);
        if (magic != 0x03040506) {
            error_report("flash missing Ingenic SPL header (got 0x%08x)",
                         magic);
            exit(1);
        }

        uint32_t spl_size = ldl_le_p(&header[12]);
        if (spl_size == 0 || spl_size > 256 * KiB) {
            error_report("SPL size %u out of range", spl_size);
            exit(1);
        }

        uint32_t total = 0x800 + spl_size;
        g_autofree uint8_t *spl_data = g_malloc(total);
        if (ingenic_spinand_boot_read(&s->sfc.nand, blk, total, spl_data) < 0) {
            error_report("failed to read SPL from flash");
            exit(1);
        }

        /*
         * Load the SPL into the boot SRAM. It is linked at 0x80001000
         * and runs from low kseg0; the SRAM alias redirects that to the
         * SRAM, so the SPL's DDR memory test cannot overwrite its own
         * code (on real silicon the SPL runs from on-chip SRAM).
         */
        hwaddr spl_phys = s->memmap[INGENIC_A1_DEV_SRAM] + 0x1000;
        physical_memory_write(spl_phys, spl_data, total);
        cpu->env.active_tc.PC = (int32_t)0x80001800;
    }

    /* Set stack to top of SRAM */
    cpu->env.active_tc.gpr[29] =
        (int32_t)(s->memmap[INGENIC_A1_DEV_SRAM] +
                  INGENIC_A1_SRAM_SIZE + 0x80000000);

    {
        A1BootResetCtx *b = g_new0(A1BootResetCtx, 1);
        b->cpu = cpu;
        b->rom_stand_in = !machine->firmware;
        b->pc = (uint32_t)cpu->env.active_tc.PC;
        b->sp = (uint32_t)cpu->env.active_tc.gpr[29];
        if (machine->kernel_filename) {
            b->is_uimage = (cpu->env.active_tc.gpr[4] == 2);
            b->argv[0] = (uint32_t)cpu->env.active_tc.gpr[5];
        } else {
            b->sram_size = INGENIC_A1_SRAM_SIZE;
            b->sram_phys = s->memmap[INGENIC_A1_DEV_SRAM];
            b->is_flash = true;
            DriveInfo *di = drive_get(IF_MTD, 0, 0);
            if (!di) {
                di = drive_get(IF_PFLASH, 0, 0);
            }
            if (!di) {
                di = drive_get(IF_NONE, 0, 0);
            }
            if (di) {
                b->blk = blk_by_legacy_dinfo(di);
                b->nand = &s->sfc.nand;
                b->nor = s->sfc.flash_data;
                b->nor_size = s->sfc.flash_size;
                uint8_t hdr[16];
                if (ingenic_spinand_boot_read(b->nand, b->blk, sizeof(hdr),
                                              hdr) >= 0) {
                    b->spl_total = 0x800 + ldl_le_p(&hdr[12]);
                    if (b->rom_stand_in) {
                        ingenic_boot_rom_flash_left(
                            s->memmap[INGENIC_A1_DEV_GPIO], 0x1000,
                            ingenic_rom_gpio_a1,
                            s->memmap[INGENIC_A1_DEV_SFC0],
                            b->spl_total - 0x800);
                    }
                }
                b->spl_phys = s->memmap[INGENIC_A1_DEV_SRAM] + 0x1000;
            }
        }
        qemu_register_reset(ingenic_a1_cpu_reset, b);
    }
}

static void ingenic_a1_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic A1 (XBurst2 MIPS32r2, dual-core)";
    mc->init = ingenic_a1_board_init;
    mc->wakeup = ingenic_a1_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurst2-MXU3.1");
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "ingenic-a1.sdram";
    mc->max_cpus = 2;
    mc->default_cpus = 2;
    mc->default_nic = TYPE_INGENIC_A1_XGMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-a1", ingenic_a1_machine_init)
