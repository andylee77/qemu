/*
 * Ingenic T31 board/machine emulation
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
#include "hw/mips/ingenic-t31.h"
#include "hw/net/ingenic-gmac.h"
#include "hw/sd/sd.h"
#include "system/block-backend.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "target/mips/cpu.h"
#include "system/physmem.h"
#include "system/address-spaces.h"
#include "system/blockdev.h"
#include "system/qtest.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "elf.h"

/* DDR sits below the peripherals at 0x10000000; no XBurst1 part has more */
#define INGENIC_T31_RAM_MAX     (256 * MiB)

/*
 * Boot state captured at machine init and re-applied on every CPU reset
 * so that 'reset' (U-Boot) and 'reboot' (Linux) actually re-enter the
 * loaded firmware. Without this, after a guest reset the MIPS CPU lands
 * at 0xBFC00000 (bootrom stub) and just executes ERETs into garbage.
 */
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
    uint32_t argv[2]; /* argv0=prog, argv1=cmdline (KSEG0 ptrs) */
} BootResetCtx;

static void ingenic_t31_cpu_reset(void *opaque)
{
    BootResetCtx *b = opaque;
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
}

/* Waking from hibernation is a cold boot: only the RTC stayed powered */
static void ingenic_t31_wakeup(MachineState *machine)
{
    qemu_system_reset(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void ingenic_t31_board_init(MachineState *machine)
{
    IngenicT31State *s;
    DeviceState *cpudev;
    MIPSCPU *cpu;

    if (machine->ram_size > INGENIC_T31_RAM_MAX) {
        error_report("%s: at most %" PRIu64
                     " MiB of RAM, below the peripherals",
                     MACHINE_GET_CLASS(machine)->name,
                     (uint64_t)INGENIC_T31_RAM_MAX / MiB);
        exit(1);
    }

    qemu_register_wakeup_support();

    /* Create SoC */
    s = INGENIC_T31(object_new(TYPE_INGENIC_T31));
    object_property_add_child(OBJECT(machine), "soc", OBJECT(s));
    object_unref(OBJECT(s));

    /*
     * If the user didn't specify a variant via -global, derive a
     * default from the machine type: a part with the machine's default
     * RAM, so -M ingenic-t20 picks the 128 MiB t20x.
     */
    if (!s->soc_variant || !s->soc_variant[0]) {
        const char *mname = MACHINE_GET_CLASS(machine)->name;
        if (strstr(mname, "t10")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t10");
        } else if (strstr(mname, "t33")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t33n");
        } else if (strstr(mname, "t32")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t32nq");
        } else if (strstr(mname, "t30")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t30x");
        } else if (strstr(mname, "t23")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t23n");
        } else if (strstr(mname, "t21")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t21n");
        } else if (strstr(mname, "t20")) {
            qdev_prop_set_string(DEVICE(s), "soc-variant", "t20x");
        }
    }
    ingenic_t31_check_variant(s->soc_variant, &error_fatal);
    ingenic_t31_check_ram(s, machine->ram_size);
    ingenic_boot_name_soc(ingenic_t31_variant_name(s));

    /* CPU, as the variant's reports itself, clocked as the CPM sets */
    cpudev = qdev_new(machine->cpu_type);
    qdev_connect_clock_in(cpudev, "clk-in", ingenic_t31_cpu_clock(s));
    qdev_prop_set_bit(cpudev, "big-endian", false);
    ingenic_t31_cpu_props(s, cpudev);
    qdev_realize(cpudev, NULL, &error_fatal);
    cpu = MIPS_CPU(cpudev);
    cpu_mips_irq_init_cpu(cpu);
    cpu_mips_clock_init(cpu);

    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(&s->aic), "audiodev", machine->audiodev);
        qdev_prop_set_string(DEVICE(&s->dmic), "audiodev", machine->audiodev);
        qdev_prop_set_string(DEVICE(&s->as_dmic), "audiodev",
                             machine->audiodev);
    }

    qdev_realize(DEVICE(s), NULL, &error_fatal);

    /*
     * The standalone System OST drives the BSP kernel tick via
     * MIPS hardware interrupt IP4 (CAUSEF_IP4 in irq.c).
     * cpu_mips_irq_init_cpu allocates env.irq[0..7] for IP0..IP7.
     */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sysost), 0, cpu->env.irq[4]);

    /* INTC drives MIPS IP2 (peripheral interrupts). */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->intc), 0, cpu->env.irq[2]);

    /*
     * Attach SD/MMC cards.
     * T32/T33 use SDHCI, older SoCs use the Ingenic MSC interface.
     */
    {
        const char *mname = MACHINE_GET_CLASS(machine)->name;
        bool is_sdhci = strstr(mname, "t32") || strstr(mname, "t33");

        for (int i = 0; i < 2; i++) {
            DriveInfo *di = drive_get(IF_SD, 0, i);
            BlockBackend *blk = di ? blk_by_legacy_dinfo(di) : NULL;
            DeviceState *card;
            BusState *bus;

            if (!blk) {
                continue;
            }
            if (is_sdhci) {
                bus = qdev_get_child_bus(DEVICE(&s->sdhci[i]), "sd-bus");
            } else {
                bus = BUS(&s->msc[i].sdbus);
            }
            if (!bus) {
                error_report("ingenic-t31: msc%d sd-bus not found", i);
                exit(1);
            }
            /*
             * Default to an SD card. Setting INGENIC_EMMC in the environment
             * attaches an eMMC instead, so the bootrom's MMC (vs SD) init path
             * can be exercised for analysis. eMMC and SD-card both derive from
             * sdmmc-common and bind to the same sd-bus.
             */
            if (getenv("INGENIC_EMMC")) {
                card = qdev_new(TYPE_EMMC);
            } else {
                card = qdev_new(TYPE_SD_CARD);
                /* Busy on the first ACMD41, as real cards: ROMs poll twice */
                qdev_prop_set_uint8(card, "acmd41-busy", 1);
            }
            qdev_prop_set_drive_err(card, "drive", blk, &error_fatal);
            qdev_realize_and_unref(card, bus, &error_fatal);
        }
    }

    /* SDRAM */
    memory_region_add_subregion(get_system_memory(),
                                s->memmap[INGENIC_T31_DEV_SDRAM],
                                machine->ram);
    ingenic_ddr_hole(OBJECT(machine), s->memmap[INGENIC_T31_DEV_SDRAM],
                     machine->ram_size, INGENIC_T31_RAM_MAX);
    /*
     * The DDR answers at 0x20000000 too, with the same hole above the RAM:
     * a T20X, T21N, T23N, T30X, T31X and T32LQ read their kernel's words
     * there and a word written there lands in the RAM. A 3.10 kernel's
     * dma_common_mmap() hands user space this alias of a KSEG1 buffer.
     */
    ingenic_ddr_alias(OBJECT(machine), machine->ram, machine->ram_size,
                      0x20000000, INGENIC_T31_RAM_MAX);
    if (s->harb0_cpuid == 0x10032004 || s->harb0_cpuid == 0x10032005) {
        /*
         * A T32LQ's DDR answers at 0x30000000, 0x40000000 and 0x80000000
         * as well; the T32Pro's passengerFS sample maps its frame at
         * 0x84000000 through /dev/rmem.
         */
        static const hwaddr t32_alias[] = {
            0x30000000, 0x40000000, 0x80000000
        };

        for (unsigned i = 0; i < ARRAY_SIZE(t32_alias); i++) {
            ingenic_ddr_alias(OBJECT(machine), machine->ram,
                              machine->ram_size, t32_alias[i],
                              INGENIC_T31_RAM_MAX);
        }
    }

    ingenic_bus_floor(OBJECT(machine), 0x30000000);

    /* Give GMAC direct RAM access for DMA descriptor handling */
    s->gmac.ram_ptr = memory_region_get_ram_ptr(machine->ram);
    s->gmac.ram_size = machine->ram_size;

    /*
     * Load firmware via -kernel. Three formats supported, in order:
     *  1. ELF — used for SPL / U-Boot.
     *  2. uImage — used to skip U-Boot and boot Linux directly. Entry
     *     point and load address come from the image header.
     *  3. Raw binary — loaded at SDRAM base.
     *
     * If no -kernel is given, boot from flash: parse the Ingenic SPL
     * header at flash offset 0 and load the SPL into SDRAM at its
     * linked address (0x80001000).
     */
    if (machine->firmware) {
        /*
         * Bootrom analysis mode (-bios): the SoC has loaded the real
         * 32 KiB bootrom image at 0x1FC00000.
         * Start the CPU at the reset vector like real silicon and let
         * the ROM drive CPU/clock/boot-device bring-up itself. No flash
         * or -kernel is required. (-bios takes precedence over -kernel.)
         */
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
                                       s->memmap[INGENIC_T31_DEV_SDRAM],
                                       machine->ram_size, NULL);
            entry = s->memmap[INGENIC_T31_DEV_SDRAM];
        }
        if (size < 0) {
            error_report("could not load kernel '%s'",
                         machine->kernel_filename);
            exit(1);
        }

        /*
         * Ingenic SPL images have a 2 KiB header starting with magic
         * 0x03040506. The bootrom skips this header and begins
         * execution at entry + 0x800.
         */
        if (!is_uimage) {
            hwaddr phys = cpu_mips_kseg0_to_phys(NULL, entry);
            uint32_t *p = rom_ptr(phys, 4);
            if (p && le32_to_cpu(*p) == 0x03040506) {
                entry += 0x800;
            }
        }

        cpu->env.active_tc.PC = (int32_t)entry;

        if (is_uimage) {
            /*
             * UART1 as U-Boot leaves it: with LCR 0 the BSP kernel's
             * check_uart() takes it for unused and its early console
             * writes nowhere
             */
            ingenic_uart_boot_setup(s->memmap[INGENIC_T31_DEV_UART1]);
        }

        if (is_uimage) {
            DriveInfo *di = drive_get(IF_MTD, 0, 0);
            IngenicBootDefaults d = {
                .camera = true,
                .ispmem = s->soc_variant &&
                          (g_str_has_prefix(s->soc_variant, "t10") ||
                           g_str_has_prefix(s->soc_variant, "t20")),
            };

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
         * No -kernel: boot from flash image.
         *
         * The Ingenic bootrom reads SFC flash at offset 0, finds a 2 KiB
         * header (magic 0x03040506), and loads the SPL binary (starting
         * at flash offset 0x800) into SDRAM. The SPL is linked at
         * 0x80001000 and its J instructions require PC[31:28]=0x8, so it
         * must be placed at physical 0x00001000.
         *
         * QEMU has SDRAM mapped from reset (no DDR init needed), so we
         * load the SPL directly to its linked address and jump there.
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

        /*
         * The SPL ELF is linked with the 2 KiB header occupying
         * 0x80001000..0x800017FF and code starting at 0x80001800.
         * J instructions encode absolute targets assuming this layout.
         * Load the entire header+code block to physical 0x1000 so the
         * addresses match, then start execution past the header.
         */
        uint32_t total = 0x800 + spl_size;
        g_autofree uint8_t *spl_data = g_malloc(total);
        if (ingenic_spinand_boot_read(&s->sfc.nand, blk, total, spl_data) < 0) {
            error_report("failed to read SPL from flash");
            exit(1);
        }

        hwaddr spl_phys = 0x00001000;
        physical_memory_write(spl_phys, spl_data, total);
        cpu->env.active_tc.PC = (int32_t)((spl_phys + 0x800) | 0x80000000);
    }

    /* SPL expects the bootrom to set up the stack in TCSM */
    cpu->env.active_tc.gpr[29] =
        (int32_t)(s->memmap[INGENIC_T31_DEV_TCSM] +
                  INGENIC_T31_TCSM_SIZE + 0x80000000);

    /*
     * Register a reset handler so that 'reset' / 'reboot' inside the
     * guest re-enters the loaded firmware. The MIPS CPU's own reset
     * lands at 0xBFC00000 (our bootrom stub), which doesn't know how
     * to find the loaded SPL/kernel.
     */
    {
        BootResetCtx *b = g_new0(BootResetCtx, 1);
        b->cpu = cpu;
        b->rom_stand_in = !machine->firmware;
        b->pc = (uint32_t)cpu->env.active_tc.PC;
        b->sp = (uint32_t)cpu->env.active_tc.gpr[29];
        if (machine->kernel_filename) {
            b->is_uimage = (cpu->env.active_tc.gpr[4] == 2);
            b->argv[0] = (uint32_t)cpu->env.active_tc.gpr[5];
        } else {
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
                const IngenicRomGpio *rom;
                uint32_t stride;
                uint8_t hdr[16];
                if (ingenic_spinand_boot_read(b->nand, b->blk, sizeof(hdr),
                                              hdr) >= 0) {
                    b->spl_total = 0x800 + ldl_le_p(&hdr[12]);
                    rom = ingenic_t31_rom_gpio(s, &stride);
                    if (b->rom_stand_in && rom) {
                        ingenic_boot_rom_flash_left(
                            s->memmap[INGENIC_T31_DEV_GPIO], stride, rom,
                            s->memmap[INGENIC_T31_DEV_SFC],
                            b->spl_total - 0x800);
                    }
                }
                b->spl_phys = 0x00001000;
            }
        }
        qemu_register_reset(ingenic_t31_cpu_reset, b);
    }
}

static void ingenic_t31_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T31 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

/*
 * All Ingenic T-series XBurst1 SoCs share the same peripheral memory
 * map. The only per-SoC differences are CPUID, EFUSE subtype, PLL
 * defaults, and RAM - all selected by -global ingenic-t31.soc-variant=
 * (e.g. t20x, t10l, t31al). Separate machine names are provided for
 * discoverability (-M ingenic-t20, -M ingenic-t10) but they all run
 * the same board_init and SoC model.
 */
DEFINE_MACHINE("ingenic-t31", ingenic_t31_machine_init)

static void ingenic_t20_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T20 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t20", ingenic_t20_machine_init)

static void ingenic_t21_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T21 (XBurst1 MIPS32r2, ePHY)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 64 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t21", ingenic_t21_machine_init)

static void ingenic_t23_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T23 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 64 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t23", ingenic_t23_machine_init)

static void ingenic_t30_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T30 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t30", ingenic_t30_machine_init)

static void ingenic_t32_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T32 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t32", ingenic_t32_machine_init)

static void ingenic_t33_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T33 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t33", ingenic_t33_machine_init)

static void ingenic_t10_machine_init(MachineClass *mc)
{
    mc->desc = "Ingenic T10 (XBurst1 MIPS32r2)";
    mc->init = ingenic_t31_board_init;
    mc->wakeup = ingenic_t31_wakeup;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurstR2");
    mc->default_ram_size = 64 * MiB;
    mc->default_ram_id = "ingenic-t31.sdram";
    mc->max_cpus = 1;
    mc->default_nic = TYPE_INGENIC_GMAC;
    machine_add_audiodev_property(mc);
}

DEFINE_MACHINE("ingenic-t10", ingenic_t10_machine_init)
