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
 *   0x00000000  not known (the boot ROM?): reads 0, ignores writes
 *   0x14000000  SPI NOR read window, 32 MiB
 *   0x16000000  GICv3: distributor, one redistributor at +0x40000
 *   0x19000000  IPU (DLA) engine aperture: the registers of its jobs,
 *               the rest reads 0 and ignores writes
 *   0x1F000000  RIU, 4 MiB: banks 0x0000-0x0FFF (PM), 0x1000-0x1FFF;
 *               the UARTs are 16550s with their registers 8 bytes
 *               apart: UART0 (the console) at 0x1F221000, UART1 at
 *               0x1F221200 and the FUART at 0x1F220400
 *               the SD host (FCIE IP 1) at bank 0x1410, the EMAC
 *               at banks 0x1510 and 0x1518, the RTC at PM bank 0x0034,
 *               the crypto engine at bank 0x1122, the USB host
 *               (EHCI) at bank 0x1424 and its PHY at 0x1421, the
 *               I2C masters (MIIC) at banks 0x1114 to 0x1116, the
 *               command queues (CMDQ) at 0x1120, 0x1123-0x1129 and
 *               0x1360-0x1363, the MIU MMU at 0x1659, the video
 *               input: VIF 0x1308-0x130A, ISP 0x1302-0x1304, SCL
 *               0x1210-0x1211, the JPEG encoder at 0x1232, the audio
 *               codec's capture DMA at 0x1502-0x1503
 *   0x1F343C00  the EMAC's 32-bit register view
 *   0x1F34D000  the video encoder's 32-bit registers (H.264, H.265), its
 *               RIU side at bank 0x162A
 *   0x1F400000  not known: reads 0, ignores writes
 *   0x20000000  DRAM (MIU0), the part's in-package size, repeated up to
 *   0x50000000  the rest of the decode, through the MIU MMU's table
 *   0xA0000000  IMI SRAM, 240 KiB
 *   0xA003C000  not known: reads 0, ignores writes
 *
 * A -kernel boot enters the kernel in Secure SVC, as the vendor boot
 * chain does, after a stub in the IMI makes the Secure set-up the IPL
 * leaves for a kernel that turns itself Non-secure.
 *
 * Without -kernel, the boot ROM's effect: -bios loads a raw image into
 * the IMI; else, with a flash drive, the ROM reads the boot straps and
 * copies the IPL from the flash into the IMI. Either way the CPU leaves
 * reset at the IMI's first word, in ARM state, Monitor mode, MMU off.
 * -kernel and -bios together are refused.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/arm/sigmastar-i6c.h"
#include "hw/core/boards.h"
#include "hw/core/generic-loader.h"
#include "hw/core/loader.h"
#include "hw/char/serial-mm.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/unimp.h"
#include "hw/sensor/image-sensor.h"
#include "qobject/qlist.h"
#include "system/address-spaces.h"
#include "system/blockdev.h"
#include "system/qtest.h"
#include "system/reset.h"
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
    /* Where the boot ROM starts the IPL */
    object_property_set_uint(cpuobj, "rvbar", I6C_IMI_BASE, &error_fatal);

    /* No AES, PMULL, SHA1 or SHA2; CRC32 stays */
    FIELD_DP32_IDREG(isar, ID_ISAR5, AES, 0);
    FIELD_DP32_IDREG(isar, ID_ISAR5, SHA1, 0);
    FIELD_DP32_IDREG(isar, ID_ISAR5, SHA2, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, AES, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, SHA1, 0);
    FIELD_DP64_IDREG(isar, ID_AA64ISAR0, SHA2, 0);

    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
}

static void i6c_gic_init(SigmaStarI6CMachineState *s)
{
    DeviceState *gicdev;
    DeviceState *cpudev = DEVICE(&s->cpu);
    SysBusDevice *gicsbd;
    QList *redist_region_count = qlist_new();
    /* PPIs follow the SPIs among the GIC's inputs, indexed by INTID */
    int ppi = I6C_GIC_NUM_IRQ - GIC_INTERNAL;
    static const int timer_ppis[] = {
        [GTIMER_PHYS] = I6C_PPI_NS_TIMER,
        [GTIMER_VIRT] = I6C_PPI_VIRT_TIMER,
        [GTIMER_HYP] = I6C_PPI_HYP_TIMER,
        [GTIMER_SEC] = I6C_PPI_SEC_TIMER,
    };

    object_initialize_child(OBJECT(s), "gic", &s->gic, gicv3_class_name());
    gicdev = DEVICE(&s->gic);
    gicsbd = SYS_BUS_DEVICE(&s->gic);
    qdev_prop_set_uint32(gicdev, "revision", 3);
    qdev_prop_set_uint32(gicdev, "num-cpu", 1);
    qdev_prop_set_uint32(gicdev, "num-irq", I6C_GIC_NUM_IRQ);
    qdev_prop_set_bit(gicdev, "has-security-extensions", true);
    qlist_append_int(redist_region_count, 1);
    qdev_prop_set_array(gicdev, "redist-region-count", redist_region_count);
    object_property_set_link(OBJECT(gicdev), "sysmem",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize(gicsbd, &error_fatal);
    sysbus_mmio_map(gicsbd, 0, I6C_GICD_BASE);
    sysbus_mmio_map(gicsbd, 1, I6C_GICR_BASE);

    for (int i = 0; i < ARRAY_SIZE(timer_ppis); i++) {
        qdev_connect_gpio_out(cpudev, i,
                              qdev_get_gpio_in(gicdev, ppi + timer_ppis[i]));
    }
    qdev_connect_gpio_out_named(cpudev, "gicv3-maintenance-interrupt", 0,
                                qdev_get_gpio_in(gicdev,
                                                 ppi + I6C_PPI_MAINT));
    qdev_connect_gpio_out_named(cpudev, "pmu-interrupt", 0,
                                qdev_get_gpio_in(gicdev, I6C_SPI_PMU));
    sysbus_connect_irq(gicsbd, 0, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
    sysbus_connect_irq(gicsbd, 1, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
    sysbus_connect_irq(gicsbd, 2, qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
    sysbus_connect_irq(gicsbd, 3, qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
}

/* Map a RIU block over the storage beneath it */
static void i6c_riu_map(SysBusDevice *sbd, int bank, int reg)
{
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(bank, reg),
                                        sysbus_mmio_get_region(sbd, 0), 1);
}

static void i6c_intc_init(SigmaStarI6CMachineState *s)
{
    DeviceState *gicdev = DEVICE(&s->gic);
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "intc", &s->intc, TYPE_SSTAR_INTC);
    sbd = SYS_BUS_DEVICE(&s->intc);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, 0x1009, SSTAR_INTC_REG_FIRST);
    for (int k = 0; k < SSTAR_INTC_NUM_IRQ; k++) {
        sysbus_connect_irq(sbd, k, qdev_get_gpio_in(gicdev, I6C_SPI_IRQ(k)));
    }
    for (int k = 0; k < SSTAR_INTC_NUM_FIQ; k++) {
        sysbus_connect_irq(sbd, SSTAR_INTC_FIQ_BASE + k,
                           qdev_get_gpio_in(gicdev, I6C_SPI_FIQ(k)));
    }
}

/* Main intc line @k of the IRQ group, or FIQ line @k with @fiq */
static qemu_irq i6c_intc_line(SigmaStarI6CMachineState *s, bool fiq, int k)
{
    return qdev_get_gpio_in(DEVICE(&s->intc),
                            fiq ? SSTAR_INTC_FIQ_BASE + k : k);
}

static void i6c_timer_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;
    /* FIQ lines: TIMER0 0, TIMER1 1, TIMER2 3, WDT 2 */
    static const int fiq[] = { 0, 1, 3, 2 };

    object_initialize_child(OBJECT(s), "timer", &s->timer, TYPE_SSTAR_TIMER);
    sbd = SYS_BUS_DEVICE(&s->timer);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, 0x0030, 0);
    for (int i = 0; i < ARRAY_SIZE(fiq); i++) {
        sysbus_connect_irq(sbd, i, i6c_intc_line(s, true, fiq[i]));
    }
}

/*
 * The serial flash: the FSP and QSPI banks (PM 0x0016, 0x0017), the CPU
 * read window, and the FSP's interrupt on main intc IRQ 5. The part is
 * the first -drive if=mtd.
 */
static void i6c_fsp_init(SigmaStarI6CMachineState *s)
{
    DeviceState *dev;
    SysBusDevice *sbd;
    DriveInfo *di = drive_get(IF_MTD, 0, 0);

    object_initialize_child(OBJECT(s), "fsp", &s->fsp, TYPE_SSTAR_FSP);
    dev = DEVICE(&s->fsp);
    sbd = SYS_BUS_DEVICE(dev);
    if (di) {
        qdev_prop_set_drive_err(dev, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
    }
    qdev_prop_set_uint32(dev, "flash-jedec", s->flash_jedec);
    sysbus_realize(sbd, &error_fatal);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(0x0016, 0),
                                        sysbus_mmio_get_region(sbd, 0), 1);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(0x0017, 0),
                                        sysbus_mmio_get_region(sbd, 1), 1);
    sysbus_mmio_map(sbd, 2, I6C_NOR_BASE);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, 5));
}

/* The BDMA groups: RIU bank, main intc IRQ line */
static const struct {
    int bank;
    int line;
} i6c_bdma[I6C_NUM_BDMA] = {
    { 0x1002, 40 },
    { 0x100b, 41 },
};

static void i6c_bdma_init(SigmaStarI6CMachineState *s)
{
    for (int i = 0; i < I6C_NUM_BDMA; i++) {
        SysBusDevice *sbd;

        object_initialize_child(OBJECT(s), "bdma[*]", &s->bdma[i],
                                TYPE_SSTAR_BDMA);
        sbd = SYS_BUS_DEVICE(&s->bdma[i]);
        object_property_set_link(OBJECT(sbd), "fsp", OBJECT(&s->fsp),
                                 &error_abort);
        qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
        qdev_prop_set_uint64(DEVICE(sbd), "imi-base", I6C_IMI_BASE);
        sysbus_realize(sbd, &error_fatal);
        i6c_riu_map(sbd, i6c_bdma[i].bank, 0);
        sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, i6c_bdma[i].line));
        qdev_connect_gpio_out_named(DEVICE(&s->fsp), "drq", i,
                                    qdev_get_gpio_in_named(DEVICE(sbd),
                                                           "fsp-drq", 0));
        qdev_connect_gpio_out_named(DEVICE(&s->fsp), "drop", i,
                                    qdev_get_gpio_in_named(DEVICE(sbd),
                                                           "fsp-drop", 0));
    }
}

/*
 * The EMAC: its RIU view on banks 0x1510 to 0x1513, its 32-bit view at
 * 0x1F343C00 and its PHY's registers on bank 0x1518, on main intc IRQ 19.
 * It takes the first -nic.
 */
#define I6C_EMAC_BANK       0x1510
#define I6C_EMAC_X32        0x1F343C00
#define I6C_EMAC_PHY_BANK   0x1518
#define I6C_EMAC_LINE       19

static void i6c_emac_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "emac", &s->emac, TYPE_SSTAR_EMAC);
    sbd = SYS_BUS_DEVICE(&s->emac);
    qemu_configure_nic_device(DEVICE(sbd), true, NULL);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_EMAC_BANK, 0);
    memory_region_add_subregion_overlap(get_system_memory(), I6C_EMAC_X32,
                                        sysbus_mmio_get_region(sbd, 1), 1);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(I6C_EMAC_PHY_BANK, 0),
                                        sysbus_mmio_get_region(sbd, 2), 1);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_EMAC_LINE));
}

/*
 * The SD host the boards use, FCIE IP 1: banks 0x1410 to 0x1412, main
 * intc IRQ 54, its card detect on GPIO pad 22 (low: a card is in). It
 * takes the first -drive if=sd.
 */
#define I6C_FCIE_BANK       0x1410
#define I6C_FCIE_LINE       54
#define I6C_FCIE_CDZ_PAD    22

static void i6c_fcie_init(SigmaStarI6CMachineState *s)
{
    DriveInfo *di = drive_get(IF_SD, 0, 0);
    SysBusDevice *sbd;
    DeviceState *card;

    object_initialize_child(OBJECT(s), "fcie", &s->fcie, TYPE_SSTAR_FCIE);
    sbd = SYS_BUS_DEVICE(&s->fcie);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_FCIE_BANK, 0);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_FCIE_LINE));
    qdev_connect_gpio_out_named(DEVICE(sbd), "cdz", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->riu),
                                                       "pad-in",
                                                       I6C_FCIE_CDZ_PAD));
    if (di) {
        card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(DEVICE(sbd),
                                                        "sd-bus"),
                               &error_fatal);
    }
}

/* The RTC and power controller: PM bank 0x0034, main intc IRQ 8 */
#define I6C_RTCPWC_BANK     0x0034
#define I6C_RTCPWC_LINE     8

static void i6c_rtcpwc_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "rtcpwc", &s->rtcpwc,
                            TYPE_SSTAR_RTCPWC);
    sbd = SYS_BUS_DEVICE(&s->rtcpwc);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_RTCPWC_BANK, 0);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_RTCPWC_LINE));
}

/* The crypto engine (AESDMA): bank 0x1122, main intc IRQ 23 */
#define I6C_AESDMA_BANK     0x1122
#define I6C_AESDMA_LINE     23

static void i6c_aesdma_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "aesdma", &s->aesdma,
                            TYPE_SSTAR_AESDMA);
    sbd = SYS_BUS_DEVICE(&s->aesdma);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_AESDMA_BANK, 0);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_AESDMA_LINE));
}

/*
 * The USB host: its EHCI's RIU view on bank 0x1424, the UTMI PHY on bank
 * 0x1421, main intc IRQ 31. The BC (0x1422) and USBC (0x1423) banks stay
 * plain storage. USB devices go on its bus with -device.
 */
#define I6C_UHC_BANK        0x1424
#define I6C_UTMI_BANK       0x1421
#define I6C_UHC_LINE        31

static void i6c_uhc_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "uhc", &s->uhc, TYPE_SSTAR_UHC);
    sbd = SYS_BUS_DEVICE(&s->uhc);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_UHC_BANK, 0);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(I6C_UTMI_BANK, 0),
                                        sysbus_mmio_get_region(sbd, 1), 1);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_UHC_LINE));
}

/*
 * The three MIIC I2C masters: banks 0x1114 to 0x1116, sharing main intc
 * IRQ 36. Their buses are i2c0 to i2c2; the board's image sensor goes on
 * its bus with -device (the MCF46D's GC4653 on i2c1 at 0x29).
 */
#define I6C_MIIC_BANK       0x1114
#define I6C_MIIC_LINE       36

static void i6c_miic_init(SigmaStarI6CMachineState *s)
{
    DeviceState *or;

    object_initialize_child(OBJECT(s), "miic-irq", &s->miic_irq, TYPE_OR_IRQ);
    or = DEVICE(&s->miic_irq);
    qdev_prop_set_uint16(or, "num-lines", I6C_NUM_MIIC);
    qdev_realize(or, NULL, &error_fatal);
    qdev_connect_gpio_out(or, 0, i6c_intc_line(s, false, I6C_MIIC_LINE));
    for (int i = 0; i < I6C_NUM_MIIC; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);
        SysBusDevice *sbd;

        object_initialize_child(OBJECT(s), name, &s->miic[i],
                                TYPE_SSTAR_MIIC);
        sbd = SYS_BUS_DEVICE(&s->miic[i]);
        sysbus_realize(sbd, &error_fatal);
        i6c_riu_map(sbd, I6C_MIIC_BANK + i, 0);
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(or, i));
    }
}

/*
 * The MIU MMU: registers 0x00 to 0x0B and 0x14 of bank 0x1659, main intc
 * IRQ 14. The MI engines (CMDQ, ISP, SCL, VENC) reach DRAM through its
 * view of the MIU space, which i6c_miu() gives them; the kernel's own DMA
 * engines are given plain MIU addresses and keep their window of the
 * CPU's map. The CPU reaches the MMU's window too: the MI layer writes
 * its buffers at their CPU-bus address (0x60000000 and up on the
 * MCF46D), so the CPU's decode window above the DRAM's repeat, to the
 * IMI, is the same view.
 */
#define I6C_MIU_MMU_BANK    0x1659
#define I6C_MIU_MMU_LINE    14

static void i6c_miu_mmu_init(SigmaStarI6CMachineState *s,
                             MachineState *machine)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "miu-mmu", &s->miu_mmu,
                            TYPE_SSTAR_MIU_MMU);
    sbd = SYS_BUS_DEVICE(&s->miu_mmu);
    object_property_set_link(OBJECT(sbd), "dram", OBJECT(machine->ram),
                             &error_abort);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-window",
                         I6C_DRAM_REPEAT_END - I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_MIU_MMU_BANK, 0);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(I6C_MIU_MMU_BANK,
                                                    SSTAR_MIU_MMU_INV_REG),
                                        sysbus_mmio_get_region(sbd, 2), 1);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_MIU_MMU_LINE));
    memory_region_init_alias(&s->miu_cpu, OBJECT(s), "sigmastar.miu-cpu",
                             sysbus_mmio_get_region(sbd, 1),
                             I6C_DRAM_REPEAT_END - I6C_DRAM_BASE,
                             I6C_IMI_BASE - I6C_DRAM_REPEAT_END);
    memory_region_add_subregion(get_system_memory(), I6C_DRAM_REPEAT_END,
                                &s->miu_cpu);
}

/* The bus masters' view of memory, through the MIU MMU */
static MemoryRegion *i6c_miu(SigmaStarI6CMachineState *s)
{
    return sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->miu_mmu), 1);
}

/*
 * The command queues: twelve engines on their RIU banks, one main intc
 * line per group of four (IRQ 17, 45, 50). Their rings are in the MIU
 * MMU's view; their writes reach the RIU through the CPU's map.
 */
static const int i6c_cmdq_lines[SSTAR_CMDQ_NUM_GROUPS] = { 17, 45, 50 };

static void i6c_cmdq_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "cmdq", &s->cmdq, TYPE_SSTAR_CMDQ);
    sbd = SYS_BUS_DEVICE(&s->cmdq);
    object_property_set_link(OBJECT(sbd), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    object_property_set_link(OBJECT(sbd), "bus",
                             OBJECT(get_system_memory()), &error_abort);
    qdev_prop_set_uint64(DEVICE(sbd), "riu-base", I6C_RIU_BASE);
    sysbus_realize(sbd, &error_fatal);
    for (int i = 0; i < SSTAR_CMDQ_NUM_ENGINES; i++) {
        memory_region_add_subregion_overlap(get_system_memory(),
                                            I6C_RIU_REG(sstar_cmdq_bank(i), 0),
                                            sysbus_mmio_get_region(sbd, i), 1);
    }
    for (int g = 0; g < SSTAR_CMDQ_NUM_GROUPS; g++) {
        sysbus_connect_irq(sbd, g, i6c_intc_line(s, false, i6c_cmdq_lines[g]));
    }
}

/*
 * The video input path, VIF -> ISP -> SCL in real time, one frame clock
 * (the VIF's, at the image sensor's rate): VIF banks 0x1308-0x130A on
 * main intc IRQ 57, ISP banks 0x1302-0x1304 on IRQ 25, SCL banks 0x1210
 * and 0x1211 on IRQs 20, 58, 59 and 61 (instances 0-3). The ISP's and
 * the SCL's frame events reach the CMDQ trigger bus. The ISP writes its
 * statistics and the SCL its output ports through the MIU MMU's view.
 */
#define I6C_VIF_BANK        0x1308
#define I6C_VIF_LINE        57
#define I6C_ISP_BANK        0x1302
#define I6C_ISP_LINE        25
#define I6C_SCL_BANK        0x1210

static const int i6c_scl_lines[SSTAR_SCL_INSTANCES] = { 20, 58, 59, 61 };

static void i6c_video_init(SigmaStarI6CMachineState *s)
{
    DeviceState *vif, *isp, *scl, *cmdq = DEVICE(&s->cmdq);

    object_initialize_child(OBJECT(s), "vif", &s->vif, TYPE_SSTAR_VIF);
    object_initialize_child(OBJECT(s), "isp", &s->isp, TYPE_SSTAR_ISP);
    object_initialize_child(OBJECT(s), "scl", &s->scl, TYPE_SSTAR_SCL);
    vif = DEVICE(&s->vif);
    isp = DEVICE(&s->isp);
    scl = DEVICE(&s->scl);
    object_property_set_link(OBJECT(isp), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    object_property_set_link(OBJECT(isp), "bus", OBJECT(get_system_memory()),
                             &error_abort);
    qdev_prop_set_uint64(isp, "riu-base", I6C_RIU_BASE);
    object_property_set_link(OBJECT(scl), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    object_property_set_link(OBJECT(scl), "bus", OBJECT(get_system_memory()),
                             &error_abort);
    qdev_prop_set_uint64(scl, "riu-base", I6C_RIU_BASE);
    sysbus_realize(SYS_BUS_DEVICE(vif), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(isp), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(scl), &error_fatal);
    i6c_riu_map(SYS_BUS_DEVICE(vif), I6C_VIF_BANK, 0);
    i6c_riu_map(SYS_BUS_DEVICE(isp), I6C_ISP_BANK, 0);
    i6c_riu_map(SYS_BUS_DEVICE(scl), I6C_SCL_BANK, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(vif), 0,
                       i6c_intc_line(s, false, I6C_VIF_LINE));
    sysbus_connect_irq(SYS_BUS_DEVICE(isp), 0,
                       i6c_intc_line(s, false, I6C_ISP_LINE));
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(scl), i,
                           i6c_intc_line(s, false, i6c_scl_lines[i]));
        qdev_connect_gpio_out_named(scl, "trig", i,
                                    qdev_get_gpio_in_named(cmdq, "event",
                                        SSTAR_CMDQ_EV_SC_TRIG0 + i));
    }
    for (int i = 0; i < 2; i++) {
        qdev_connect_gpio_out_named(vif, "frame", i,
                                    qdev_get_gpio_in_named(isp, "frame", i));
        qdev_connect_gpio_out_named(isp, "out", i,
                                    qdev_get_gpio_in_named(scl, "frame", i));
    }
    for (int i = 0; i < SSTAR_ISP_NUM_CMDQ_EV; i++) {
        qdev_connect_gpio_out_named(isp, "cmdq", i,
                                    qdev_get_gpio_in_named(cmdq, "event",
                                        SSTAR_CMDQ_EV_ISP_DONE + i));
    }
}

/*
 * The video encoder's host interface: 32-bit registers, not the RIU's,
 * at 0x1F34D000 over the RIU window, on main intc IRQ 26, with its
 * bridge at bank 0x162A. Its buffers are in the MIU MMU's view.
 */
#define I6C_VPU_BASE        0x1F34D000
#define I6C_VPU_LINE        26
#define I6C_VPU_BRIDGE_BANK 0x162A

static void i6c_vpu_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "vpu", &s->vpu, TYPE_SSTAR_VPU);
    sbd = SYS_BUS_DEVICE(&s->vpu);
    object_property_set_link(OBJECT(sbd), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    object_property_set_link(OBJECT(sbd), "scl", OBJECT(&s->scl),
                             &error_abort);
    sysbus_realize(sbd, &error_fatal);
    memory_region_add_subregion_overlap(get_system_memory(), I6C_VPU_BASE,
                                        sysbus_mmio_get_region(sbd, 0), 1);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        I6C_RIU_REG(I6C_VPU_BRIDGE_BANK, 0),
                                        sysbus_mmio_get_region(sbd, 1), 1);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_VPU_LINE));
}

/*
 * The JPEG encoder (JPE): bank 0x1232 on main intc IRQ 29, its picture
 * done on the CMDQ trigger bus (JPE0_TRIG). Its frames, tables and output
 * are in the MIU MMU's view. Its second bank, 0x1233, is RIU storage.
 */
#define I6C_JPE_BANK        0x1232
#define I6C_JPE_LINE        29

static void i6c_jpe_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "jpe", &s->jpe, TYPE_SSTAR_JPE);
    sbd = SYS_BUS_DEVICE(&s->jpe);
    object_property_set_link(OBJECT(sbd), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_JPE_BANK, 0);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_JPE_LINE));
    qdev_connect_gpio_out_named(DEVICE(sbd), "trig", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->cmdq),
                                                       "event",
                                                       SSTAR_CMDQ_EV_JPE));
}

/*
 * The audio codec (BACH): its capture DMA on banks 0x1502 and 0x1503,
 * main intc IRQ 42, the ring in the MIU MMU's view. Its other banks,
 * 0x1504, 0x1505 and the analog 0x1034, are RIU storage.
 */
#define I6C_BACH_BANK       0x1502
#define I6C_BACH_LINE       42

static void i6c_bach_init(SigmaStarI6CMachineState *s, MachineState *machine)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "bach", &s->bach, TYPE_SSTAR_BACH);
    sbd = SYS_BUS_DEVICE(&s->bach);
    object_property_set_link(OBJECT(sbd), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(sbd), "audiodev", machine->audiodev);
    }
    sysbus_realize(sbd, &error_fatal);
    i6c_riu_map(sbd, I6C_BACH_BANK, 0);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_BACH_LINE));
}

/* The UARTs' MPLL clock, 172.8 MHz */
#define I6C_UART_CLK_HZ     172800000

/* In the order of the serial ports: ttyS0, ttyS1, ttyS2 */
static const struct {
    hwaddr base;
    int line;                   /* main intc IRQ line */
    hwaddr urdma_base;
    int urdma_line;
} i6c_uarts[I6C_NUM_UARTS] = {
    { 0x1F221000, 34, 0x1F220E00, 35 },     /* UART0, the console */
    { 0x1F221200, 28, 0x1F221C00, 43 },     /* UART1 */
    { 0x1F220400, 47, 0x1F220600, 48 },     /* FUART */
};

/*
 * The registers after the 16550's, each in the low half of a 4-byte
 * slot: USR in the scratch slot (offset 0x38): bit 0 busy, bit 1 TX FIFO
 * not full, bit 2 TX FIFO empty; TFL (0x40) and RFL (0x48), the TX and
 * RX FIFO levels. The vendor drivers poll USR before each byte and
 * before a line-control change. Transmission here does not take line
 * time, so the core is never busy.
 */
#define I6C_UART_USR        0x38
#define I6C_UART_EXT_SIZE   0x14
#define UART_EXT_USR        0x00
#define UART_EXT_TFL        0x08
#define UART_EXT_RFL        0x10
#define USR_TFNF            BIT(1)
#define USR_TFE             BIT(2)
#define LSR_DR              0x01
#define LSR_THRE            0x20
#define FCR_FE              0x01

static uint64_t i6c_uart_usr_read(void *opaque, hwaddr addr, unsigned size)
{
    SerialState *ser = &SERIAL_MM(opaque)->serial;
    uint32_t v = 0;

    switch (addr) {
    case UART_EXT_USR:
        if (!fifo8_is_full(&ser->xmit_fifo)) {
            v |= USR_TFNF;
        }
        if (ser->lsr & LSR_THRE) {
            v |= USR_TFE;
        }
        break;
    case UART_EXT_TFL:
        v = fifo8_num_used(&ser->xmit_fifo);
        break;
    case UART_EXT_RFL:
        /* Without the FIFOs the level is the holding register's */
        v = ser->fcr & FCR_FE ? fifo8_num_used(&ser->recv_fifo)
                              : !!(ser->lsr & LSR_DR);
        break;
    }
    return v;
}

static void i6c_uart_usr_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
}

static const MemoryRegionOps i6c_uart_usr_ops = {
    .read = i6c_uart_usr_read,
    .write = i6c_uart_usr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void i6c_urdma_init(SigmaStarI6CMachineState *s, int i, SerialMM *smm)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "urdma[*]", &s->urdma[i],
                            TYPE_SSTAR_URDMA);
    sbd = SYS_BUS_DEVICE(&s->urdma[i]);
    object_property_set_link(OBJECT(sbd), "uart", OBJECT(smm), &error_abort);
    qdev_prop_set_uint64(DEVICE(sbd), "dram-base", I6C_DRAM_BASE);
    sysbus_realize(sbd, &error_fatal);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        i6c_uarts[i].urdma_base,
                                        sysbus_mmio_get_region(sbd, 0), 1);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false,
                                             i6c_uarts[i].urdma_line));
}

static void i6c_uart_init(SigmaStarI6CMachineState *s)
{
    for (int i = 0; i < ARRAY_SIZE(i6c_uarts); i++) {
        SerialMM *smm = serial_mm_init(get_system_memory(), i6c_uarts[i].base,
                                       3, i6c_intc_line(s, false,
                                                        i6c_uarts[i].line),
                                       I6C_UART_CLK_HZ / 16, serial_hd(i),
                                       DEVICE_LITTLE_ENDIAN);

        memory_region_init_io(&s->uart_usr[i], OBJECT(smm), &i6c_uart_usr_ops,
                              smm, "sigmastar.uart-ext", I6C_UART_EXT_SIZE);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            i6c_uarts[i].base + I6C_UART_USR,
                                            &s->uart_usr[i], 2);
        i6c_urdma_init(s, i, smm);
    }
}

/*
 * What the IPL leaves for the kernel, run in Secure SVC before it: VFP and
 * NEON open to Non-secure (NSACR.cp10, cp11), the system register
 * interface enabled at every level, the priority mask open, the
 * redistributor awake, every interrupt in Group 1 Non-secure and affinity
 * routing on for both states. The kernel itself then sets SCR.NS.
 */
static const uint32_t i6c_ipl_state[] = {
    0xee110f51, /* mrc   p15, 0, r0, c1, c1, 2     NSACR */
    0xe3800b03, /* orr   r0, r0, #0xc00            cp10, cp11 */
    0xee010f51, /* mcr   p15, 0, r0, c1, c1, 2 */
    0xe3a0000f, /* mov   r0, #0xf */
    0xeecc0fbc, /* mcr   p15, 6, r0, c12, c12, 5   ICC_MSRE */
    0xe3a00007, /* mov   r0, #0x7 */
    0xee0c0fbc, /* mcr   p15, 0, r0, c12, c12, 5   ICC_SRE */
    0xe3a000ff, /* mov   r0, #0xff */
    0xee040f16, /* mcr   p15, 0, r0, c4, c6, 0     ICC_PMR */
    0xe3001000, /* movw  r1, #0x0000 */
    0xe3411604, /* movt  r1, #0x1604               GICR RD_base */
    0xe5910014, /* ldr   r0, [r1, #0x14]           GICR_WAKER */
    0xe3c00002, /* bic   r0, r0, #2                ProcessorSleep */
    0xe5810014, /* str   r0, [r1, #0x14] */
    0xe5910014, /* 1: ldr r0, [r1, #0x14] */
    0xe3100004, /* tst   r0, #4                    ChildrenAsleep */
    0x1afffffc, /* bne   1b */
    0xe3e00000, /* mvn   r0, #0 */
    0xe3001000, /* movw  r1, #0x0000 */
    0xe3411605, /* movt  r1, #0x1605               GICR SGI_base */
    0xe5810080, /* str   r0, [r1, #0x80]           GICR_IGROUPR0 */
    0xe3001000, /* movw  r1, #0x0000 */
    0xe3411600, /* movt  r1, #0x1600               GICD */
    0xe5810084, /* str   r0, [r1, #0x84]           GICD_IGROUPR1..7 */
    0xe5810088, /* str   r0, [r1, #0x88] */
    0xe581008c, /* str   r0, [r1, #0x8c] */
    0xe5810090, /* str   r0, [r1, #0x90] */
    0xe5810094, /* str   r0, [r1, #0x94] */
    0xe5810098, /* str   r0, [r1, #0x98] */
    0xe581009c, /* str   r0, [r1, #0x9c] */
    0xe5910000, /* ldr   r0, [r1]                  GICD_CTLR */
    0xe3800030, /* orr   r0, r0, #0x30             ARE_S, ARE_NS */
    0xe5810000, /* str   r0, [r1] */
    0xe12fff1e, /* bx    lr */
};

static void i6c_write_ipl_state(ARMCPU *cpu,
                                const struct arm_boot_info *info)
{
    uint32_t blob[ARRAY_SIZE(i6c_ipl_state)];

    for (int i = 0; i < ARRAY_SIZE(blob); i++) {
        blob[i] = cpu_to_le32(i6c_ipl_state[i]);
    }
    rom_add_blob_fixed_as("sigmastar.ipl-state", blob, sizeof(blob),
                          info->board_setup_addr,
                          arm_boot_address_space(cpu, info));
}

/* DIDKEY register 0x70: the boot source the ROM latched from the straps */
#define I6C_BOOT_TYPE       (0x0038 * SSTAR_RIU_BANK_REGS + 0x70)
#define BOOT_NOR_SKIP_SD    BIT(1)
#define BOOT_NOR            BIT(5)

/*
 * The IPU (DLA) engine aperture, in the gap below the RIU window. Core
 * 0's CoreCtrl is at 0x19360000 (power staging +0x08, the profiling
 * timer +0xA0, the SR-write enable +0x9C); its job registers (the start
 * at +0x24) and its done status (+0x6C, mask +0x70, clear +0x74) are at
 * 0x19000000. A started job computes the network its registers name and
 * ends with the done status set and SPI 85 (main intc IRQ 53, level)
 * raised. The model, the picture and the outputs are in the MIU MMU's
 * view. The rest of the aperture reads 0 and ignores writes, so the OEM
 * mi_ipu HAL's power-on, a read-modify-write of CoreCtrl +0x08, completes.
 */
#define I6C_IPU_LINE        53

static void i6c_ipu_init(SigmaStarI6CMachineState *s)
{
    SysBusDevice *sbd;

    object_initialize_child(OBJECT(s), "ipu", &s->ipu, TYPE_SSTAR_IPU);
    sbd = SYS_BUS_DEVICE(&s->ipu);
    object_property_set_link(OBJECT(sbd), "miu", OBJECT(i6c_miu(s)),
                             &error_abort);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, I6C_IPU_BASE);
    sysbus_connect_irq(sbd, 0, i6c_intc_line(s, false, I6C_IPU_LINE));
}

/* An IPL's stage header: branch, magic "IPL_", size, auth, CID, CRC */
#define IPL_MAGIC           0x5f4c5049
#define IPL_HDR_SIZE        16

/*
 * The boot ROM, as its effect: copy the IPL from flash offset 0 into the
 * IMI. The size is the IPL header's. No ROM image is run. Whether the
 * ROM checks the IPL's CRC-16 is not known; this one does not.
 */
static void i6c_rom_boot(SigmaStarI6CMachineState *s)
{
    uint16_t boot = s->riu.regs[I6C_BOOT_TYPE];
    uint8_t hdr[IPL_HDR_SIZE];
    g_autofree uint8_t *ipl = NULL;
    uint32_t size;

    if (s->fsp.nand) {
        error_report("boot ROM: booting from SPI NAND is not modelled");
        return;
    }
    if (!(boot & (BOOT_NOR | BOOT_NOR_SKIP_SD))) {
        error_report("boot ROM: boot type 0x%04x is not SPI NOR", boot);
        return;
    }
    if (!sstar_fsp_rom_read(&s->fsp, 0, hdr, sizeof(hdr))) {
        error_report("boot ROM: the flash is too small for a %d-byte IPL "
                     "header", IPL_HDR_SIZE);
        return;
    }
    if (ldl_le_p(hdr + 4) != IPL_MAGIC) {
        error_report("boot ROM: flash offset 4 holds 0x%08x, not the IPL "
                     "magic 0x%08x (\"IPL_\")", ldl_le_p(hdr + 4), IPL_MAGIC);
        return;
    }
    size = lduw_le_p(hdr + 8);
    if (size < IPL_HDR_SIZE || size > I6C_IMI_SIZE) {
        error_report("boot ROM: the IPL header gives a size of 0x%x; "
                     "it must be 0x%x to 0x%x", size, IPL_HDR_SIZE,
                     I6C_IMI_SIZE);
        return;
    }
    ipl = g_malloc(size);
    sstar_fsp_rom_read(&s->fsp, 0, ipl, size);
    address_space_write(&address_space_memory, I6C_IMI_BASE,
                        MEMTXATTRS_UNSPECIFIED, ipl, size);
}

/*
 * The IPL times its delays on TIMER0's count and never starts it, so the
 * ROM leaves it free-running: MAX all ones, CTRL enable.
 */
static const struct {
    int reg;
    uint16_t value;
} i6c_rom_timer0[] = {
    { 0x10, 0x0000 },           /* CTRL */
    { 0x12, 0xffff },           /* MAX */
    { 0x13, 0xffff },
    { 0x10, 0x0001 },           /* CTRL: TIMER_EN */
};

/*
 * What the ROM leaves for the IPL. It enters it in Monitor mode: the
 * IPL's GIC set-up sets SCR.NS and then writes ICC_HSRE, which only
 * Monitor mode (or Hyp) may do, and it never changes mode itself.
 */
static void i6c_rom_enter(SigmaStarI6CMachineState *s)
{
    CPUARMState *env = &s->cpu.env;

    for (int r = 0; r < ARRAY_SIZE(i6c_rom_timer0); r++) {
        address_space_stw_le(&address_space_memory,
                             I6C_RIU_REG(0x0030, i6c_rom_timer0[r].reg),
                             i6c_rom_timer0[r].value,
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
    /* The qtest accelerator keeps AArch64 and runs no code */
    if (!is_a64(env)) {
        cpsr_write(env, ARM_CPU_MODE_MON, CPSR_M, CPSRWriteByInstr);
    }
}

/* The generic loader may bring the code, and qtest runs none */
static bool i6c_nothing_to_boot(SigmaStarI6CMachineState *s,
                                MachineState *machine)
{
    bool many = false;

    return !s->rom_boot && !machine->firmware && !machine->kernel_filename &&
           !qtest_enabled() &&
           !object_resolve_path_type("", TYPE_GENERIC_LOADER, &many) && !many;
}

static void i6c_reset(MachineState *machine, ResetType type)
{
    SigmaStarI6CMachineState *s = SIGMASTAR_I6C_MACHINE(machine);

    qemu_devices_reset(type);
    if (s->rom_boot) {
        i6c_rom_boot(s);
    }
    if (s->rom_boot || machine->firmware) {
        i6c_rom_enter(s);
    }
    if (i6c_nothing_to_boot(s, machine)) {
        warn_report("boot ROM: nothing to boot; give a flash image with "
                    "-drive if=mtd, or -kernel or -bios");
    }
}

/*
 * The MIU ignores the address bits above the fitted DRAM, so the DRAM
 * repeats, up to 0x50000000. The IPL sizes the DRAM by that wrap: it
 * writes patterns at 0, 32, 64, 128, 256 and 512 MiB from the base and
 * reads them back. Not confirmed on silicon. The rest of the decode
 * window, up to the IMI, goes through the MIU MMU (i6c_miu_mmu_init()).
 */
static void i6c_dram_alias_init(SigmaStarI6CMachineState *s,
                                MachineState *machine)
{
    uint64_t size = machine->ram_size;
    int n = (I6C_DRAM_REPEAT_END - I6C_DRAM_BASE) / size;

    s->dram_alias = g_new0(MemoryRegion, n);
    for (int i = 1; i < n; i++) {
        memory_region_init_alias(&s->dram_alias[i], OBJECT(s),
                                 "sigmastar.dram-alias[*]", machine->ram, 0,
                                 size);
        memory_region_add_subregion(get_system_memory(),
                                    I6C_DRAM_BASE + i * size,
                                    &s->dram_alias[i]);
    }
}

static void i6c_init(MachineState *machine)
{
    SigmaStarI6CMachineState *s = SIGMASTAR_I6C_MACHINE(machine);
    SigmaStarI6CMachineClass *sc = SIGMASTAR_I6C_MACHINE_GET_CLASS(machine);
    MemoryRegion *sysmem = get_system_memory();

    /*
     * The RIU gives the size as a power of two of 1 MiB. The repeat ends
     * 768 MiB up, so 512 MiB would leave the last 256 with nothing behind.
     */
    if (machine->ram_size < I6C_DRAM_MIN ||
        machine->ram_size > I6C_DRAM_MAX ||
        !is_power_of_2(machine->ram_size)) {
        error_report("%s: the DRAM must be a power of two from %" PRIu64
                     " to %" PRIu64 " MiB", sc->part,
                     (uint64_t)(I6C_DRAM_MIN / MiB),
                     (uint64_t)(I6C_DRAM_MAX / MiB));
        exit(1);
    }

    /* Each says what the CPU starts in, and in which mode */
    if (machine->kernel_filename && machine->firmware) {
        error_report("%s: -kernel and -bios both name what the CPU starts "
                     "in; give one of them", sc->part);
        exit(1);
    }

    /* for the image sensor's "info" text */
    object_register_sugar_prop(TYPE_IMAGE_SENSOR, "vendor", "SigmaStar",
                               false);
    object_register_sugar_prop(TYPE_IMAGE_SENSOR, "soc", sc->part, false);

    object_initialize_child(OBJECT(machine), "cpu", &s->cpu,
                            machine->cpu_type);
    i6c_cpu_init(s);
    i6c_gic_init(s);
    i6c_intc_init(s);

    memory_region_add_subregion(sysmem, I6C_DRAM_BASE, machine->ram);
    i6c_dram_alias_init(s, machine);
    memory_region_init_ram(&s->imi, NULL, "sigmastar.imi",
                           I6C_IMI_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, I6C_IMI_BASE, &s->imi);

    object_initialize_child(OBJECT(machine), "riu", &s->riu, TYPE_SSTAR_RIU);
    qdev_prop_set_uint64(DEVICE(&s->riu), "dram-size", machine->ram_size);
    qdev_prop_set_uint32(DEVICE(&s->riu), "package", sc->package);
    sysbus_realize(SYS_BUS_DEVICE(&s->riu), &error_fatal);
    /* Storage for every bank; blocks with a model of their own go on top */
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->riu), 0, I6C_RIU_BASE, -1);
    i6c_timer_init(s);
    i6c_uart_init(s);
    i6c_fsp_init(s);
    i6c_bdma_init(s);
    i6c_emac_init(s);
    i6c_fcie_init(s);
    i6c_rtcpwc_init(s);
    i6c_aesdma_init(s);
    i6c_uhc_init(s);
    i6c_miic_init(s);
    i6c_miu_mmu_init(s, machine);
    i6c_cmdq_init(s);
    i6c_video_init(s);
    i6c_vpu_init(s);
    i6c_jpe_init(s);
    i6c_bach_init(s, machine);
    i6c_ipu_init(s);
    /*
     * Below the flash window the bus answers: the vendor U-Boot reads
     * address 0 (a NULL string) and goes on. What is there, the boot
     * ROM or nothing, is not known; it reads 0 here.
     */
    create_unimplemented_device("sigmastar.low", 0, I6C_NOR_BASE);
    /*
     * Past the RIU window up to DRAM, and above the IMI, the bus
     * completes a CPU access too: the vendor kernel loads below its ATAG
     * list and stores to a link address with the MMU off, and boots.
     * What answers there, an alias or nothing, is not known; it reads 0
     * here and ignores writes.
     */
    /* not confirmed on silicon */
    create_unimplemented_device("sigmastar.riu-gap",
                                I6C_RIU_BASE + I6C_RIU_SIZE,
                                I6C_DRAM_BASE - I6C_RIU_BASE - I6C_RIU_SIZE);
    create_unimplemented_device("sigmastar.high", I6C_IMI_BASE + I6C_IMI_SIZE,
                                4 * GiB - I6C_IMI_BASE - I6C_IMI_SIZE);

    s->binfo.loader_start = I6C_DRAM_BASE;
    s->binfo.ram_size = machine->ram_size;
    if (machine->kernel_filename) {
        /*
         * The vendor U-Boot enters the kernel in Secure SVC. The qtest
         * accelerator keeps AArch64, which has no such entry.
         */
        s->binfo.secure_boot = !qtest_enabled();
        s->binfo.board_setup_addr = I6C_IMI_BASE;
        s->binfo.write_board_setup = i6c_write_ipl_state;
    } else if (machine->firmware) {
        if (load_image_targphys(machine->firmware, I6C_IMI_BASE,
                                I6C_IMI_SIZE, NULL) < 0) {
            error_report("could not load '%s' into the IMI",
                         machine->firmware);
            exit(1);
        }
    } else if (drive_get(IF_MTD, 0, 0)) {
        s->rom_boot = true;
    }
    /*
     * Without a kernel this only resets the CPU, which starts at rvbar;
     * with nothing to boot, code may come from the generic loader.
     */
    arm_load_kernel(&s->cpu, machine, &s->binfo);
}

static void i6c_machine_instance_init(Object *obj)
{
    SigmaStarI6CMachineState *s = SIGMASTAR_I6C_MACHINE(obj);

    object_property_add_uint32_ptr(obj, "flash-jedec", &s->flash_jedec,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "flash-jedec",
                                    "JEDEC ID the SPI NOR answers to RDID "
                                    "(e.g. 0xc84018); 0 takes the image's");
}

static void i6c_machine_class_init(ObjectClass *oc, const void *data)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-a35"),
        NULL
    };
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = i6c_init;
    mc->reset = i6c_reset;
    mc->max_cpus = 1;
    mc->default_cpus = 1;
    mc->min_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a35");
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_id = "sigmastar.dram";
    mc->ignore_memory_transaction_failures = false;
    machine_add_audiodev_property(mc);
}

/* The parts differ in their in-package DRAM and their package */
#define I6C_PART(id, part_, mib, package_, pkgname)                         \
    static void i6c_##id##_class_init(ObjectClass *oc, const void *data) \
    {                                                                       \
        MachineClass *mc = MACHINE_CLASS(oc);                               \
        SigmaStarI6CMachineClass *sc = SIGMASTAR_I6C_MACHINE_CLASS(oc);     \
                                                                            \
        sc->part = part_;                                                   \
        sc->dram_size = (mib) * MiB;                                        \
        sc->package = package_;                                             \
        mc->desc = "SigmaStar " part_ " (Infinity6C, Cortex-A35, "          \
                   #mib " MiB, " pkgname ")";                               \
        mc->default_ram_size = sc->dram_size;                               \
    }

I6C_PART(ssc377, "SSC377", 64, 0, "QFN88")
I6C_PART(ssc377d, "SSC377D", 128, 0, "QFN88")
I6C_PART(ssc377de, "SSC377DE", 128, 1, "QFN128")
I6C_PART(ssc377qe, "SSC377QE", 256, 1, "QFN128")
I6C_PART(ssc378de, "SSC378DE", 128, 1, "QFN128")
I6C_PART(ssc378qe, "SSC378QE", 256, 1, "QFN128")

#define I6C_PART_TYPE(id)                                                   \
    {                                                                       \
        .name = MACHINE_TYPE_NAME(#id),                                     \
        .parent = TYPE_SIGMASTAR_I6C_MACHINE,                               \
        .class_init = i6c_##id##_class_init,                                \
    }

static const TypeInfo i6c_machine_types[] = {
    {
        .name = TYPE_SIGMASTAR_I6C_MACHINE,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .instance_size = sizeof(SigmaStarI6CMachineState),
        .class_size = sizeof(SigmaStarI6CMachineClass),
        .instance_init = i6c_machine_instance_init,
        .class_init = i6c_machine_class_init,
    },
    I6C_PART_TYPE(ssc377),
    I6C_PART_TYPE(ssc377d),
    I6C_PART_TYPE(ssc377de),
    I6C_PART_TYPE(ssc377qe),
    I6C_PART_TYPE(ssc378de),
    I6C_PART_TYPE(ssc378qe),
};

DEFINE_TYPES(i6c_machine_types)
