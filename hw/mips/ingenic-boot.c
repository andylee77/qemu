/*
 * Ingenic boards: a direct Linux boot handed over as thingino's U-Boot does
 *
 * The kernel gets argc 2 and argv { "linux", command line } in a0/a1. The
 * command line is -append's; without one, what the flash's U-Boot
 * environment builds (its bootcmd's "setenv bootargs", variables expanded);
 * without that, thingino's defaults for the RAM size. An -initrd goes at
 * the top of the kernel's memory (the command line's mem=...@0), with
 * rd_start and rd_size appended, which the kernel parses itself: thingino's
 * U-Boot passes none, as it builds with the legacy MIPS command line.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/ctype.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "hw/core/loader.h"
#include "hw/mips/ingenic-boot.h"
#include "hw/misc/ingenic-nemc.h"
#include "hw/sensor/image-sensor.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "system/reset.h"
#include "system/system.h"
#include <zlib.h>

/* thingino's flash layout puts the U-Boot environment here */
#define ENV_OFFSET      0x50000
#define ENV_SIZE        (64 * KiB)

/* The low RAM KSEG0 reaches; argv goes at its top, out of mem= */
#define LOW_RAM_MAX     (256 * MiB)
#define ARGV_AREA       (8 * KiB)

/*
 * What each part's bootrom writes to the GPIO as it reads an SPL from NOR,
 * in its order, as its own run in the model shows: PC0 and PC1, the boot
 * select pins, as inputs with their pulls, then the SFC's pins in their
 * function with theirs (the T23's PA23, 24, 27 and 28 and PB15 and 16, the
 * T32's in function 0, the A1's PC20-25). All through the set and clear
 * ports, so the other pins keep their reset state.
 */
#define PXINT   0x10
#define PXMSK   0x20
#define PXPAT1  0x30
#define PXPAT0  0x40
#define PXPEN   0x60
#define PXPUEN  0x110
#define PXPDEN  0x120
#define SET     4
#define CLR     8

const IngenicRomGpio ingenic_rom_gpio_t10[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPEN + CLR, 3 },
    { 0, PXINT + CLR, 0x1f800000 }, { 0, PXMSK + CLR, 0x1f800000 },
    { 0, PXPAT1 + CLR, 0x1f800000 }, { 0, PXPAT0 + SET, 0x1f800000 },
    { 0, PXPEN + CLR, 0x1f800000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_t21[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 9 }, { 2, PXPUEN + CLR, 6 },
    { 0, PXINT + CLR, 0x1f800000 }, { 0, PXMSK + CLR, 0x1f800000 },
    { 0, PXPAT1 + CLR, 0x1f800000 }, { 0, PXPAT0 + SET, 0x1f800000 },
    { 0, PXPDEN + SET, 0x01554000 }, { 0, PXPDEN + CLR, 0x02aa8000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_t23[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 1 }, { 2, PXPDEN + CLR, 1 },
    { 2, PXPUEN + CLR, 2 }, { 2, PXPDEN + SET, 2 },
    { 0, PXINT + CLR, 0x19800000 }, { 0, PXMSK + CLR, 0x19800000 },
    { 0, PXPAT1 + CLR, 0x19800000 }, { 0, PXPAT0 + SET, 0x19800000 },
    { 0, PXPUEN + SET, 0x19800000 }, { 0, PXPDEN + CLR, 0x19800000 },
    { 1, PXINT + CLR, 0x00018000 }, { 1, PXMSK + CLR, 0x00018000 },
    { 1, PXPAT1 + SET, 0x00018000 }, { 1, PXPAT0 + CLR, 0x00018000 },
    { 1, PXPUEN + SET, 0x00018000 }, { 1, PXPDEN + CLR, 0x00018000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_t30[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 9 },
    { 0, PXINT + CLR, 0x1f800000 }, { 0, PXMSK + CLR, 0x1f800000 },
    { 0, PXPAT1 + CLR, 0x1f800000 }, { 0, PXPAT0 + SET, 0x1f800000 },
    { 0, PXPDEN + CLR, 0x03ffc000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_t31[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 1 }, { 2, PXPDEN + CLR, 1 },
    { 2, PXPUEN + CLR, 2 }, { 2, PXPDEN + SET, 2 },
    { 0, PXINT + CLR, 0x1f800000 }, { 0, PXMSK + CLR, 0x1f800000 },
    { 0, PXPAT1 + CLR, 0x1f800000 }, { 0, PXPAT0 + SET, 0x1f800000 },
    { 0, PXPUEN + SET, 0x1f800000 }, { 0, PXPDEN + CLR, 0x1f800000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_t32[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 1 }, { 2, PXPDEN + CLR, 1 },
    { 2, PXPUEN + CLR, 2 }, { 2, PXPDEN + SET, 2 },
    { 0, PXINT + CLR, 0x1f800000 }, { 0, PXMSK + CLR, 0x1f800000 },
    { 0, PXPAT1 + CLR, 0x1f800000 }, { 0, PXPAT0 + CLR, 0x1f800000 },
    { 0, PXPUEN + SET, 0x1f800000 }, { 0, PXPDEN + CLR, 0x1f800000 }, { 0xff }
};
const IngenicRomGpio ingenic_rom_gpio_a1[] = {
    { 2, PXINT + CLR, 3 }, { 2, PXMSK + SET, 3 }, { 2, PXPAT1 + SET, 3 },
    { 2, PXPAT0 + CLR, 3 }, { 2, PXPUEN + SET, 1 }, { 2, PXPDEN + CLR, 1 },
    { 2, PXPUEN + CLR, 2 }, { 2, PXPDEN + SET, 2 },
    { 2, PXINT + CLR, 0x03f00000 }, { 2, PXMSK + CLR, 0x03f00000 },
    { 2, PXPAT1 + CLR, 0x03f00000 }, { 2, PXPAT0 + CLR, 0x03f00000 },
    { 2, PXPUEN + SET, 0x02400000 }, { 2, PXPDEN + CLR, 0x02400000 },
    { 2, PXPUEN + CLR, 0x01b00000 }, { 2, PXPDEN + CLR, 0x01b00000 }, { 0xff }
};

typedef struct {
    Notifier done;
    hwaddr gpio, sfc;
    uint32_t stride, spl_size;
    const IngenicRomGpio *g;
} RomFlashLeft;

/*
 * After each reset the SFC reads as its last read of the SPL left it: one
 * device, 4-byte addresses off, TRAN_LEN the SPL's size, its clock gate
 * open
 */
static void rom_flash_left_reset(void *opaque)
{
    RomFlashLeft *r = opaque;

    for (const IngenicRomGpio *g = r->g; g->port != 0xff; g++) {
        address_space_stl_le(&address_space_memory,
                             r->gpio + g->port * r->stride + g->reg, g->value,
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
    address_space_stl_le(&address_space_memory, r->sfc + 0x00, 0x00000f8f,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, r->sfc + 0x04, 0x00000007,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, r->sfc + 0x14, 0x19010003,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, r->sfc + 0x2c, r->spl_size,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, r->sfc + 0x78, 0,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

/* The devices join the reset only once the machine is done: come after */
static void rom_flash_left_done(Notifier *n, void *data)
{
    qemu_register_reset(rom_flash_left_reset,
                        container_of(n, RomFlashLeft, done));
}

void ingenic_boot_rom_flash_left(hwaddr gpio, uint32_t stride,
                                 const IngenicRomGpio *g, hwaddr sfc,
                                 uint32_t spl_size)
{
    RomFlashLeft *r = g_new0(RomFlashLeft, 1);

    *r = (RomFlashLeft) {
        .done.notify = rom_flash_left_done, .gpio = gpio, .sfc = sfc,
        .stride = stride, .spl_size = spl_size, .g = g,
    };
    qemu_add_machine_init_done_notifier(&r->done);
}

#define BOOTROM_BASE    0x1fc00000

bool ingenic_bootrom_init(MemoryRegion *rom, Object *owner, const char *name,
                          uint64_t size, bool bank0, Error **errp)
{
    MachineState *ms = MACHINE(qdev_get_machine());

    memory_region_init_rom(rom, owner, name, size, &error_abort);
    memory_region_add_subregion(get_system_memory(), BOOTROM_BASE, rom);
    if (bank0) {
        ingenic_nemc_set_bootrom(rom);
    }
    if (ms && ms->firmware) {
        g_autofree char *data = NULL;
        g_autoptr(GError) err = NULL;
        gsize len;

        /* A longer dump, read on past the ROM, gives its first copy */
        if (!g_file_get_contents(ms->firmware, &data, &len, &err)) {
            error_setg(errp, "ingenic: failed to load -bios '%s': %s",
                       ms->firmware, err->message);
            return false;
        }
        memcpy(memory_region_get_ram_ptr(rom), data, MIN(len, size));
    } else {
        /*
         * ERET at each exception vector, so that a stray exception (MMIO
         * to an unmodelled device) returns rather than loops
         */
        static const uint32_t eret = 0x42000018;

        for (hwaddr v = 0; v < 0x400; v += 0x80) {
            rom_add_blob_fixed("ingenic.eret", &eret, 4, BOOTROM_BASE + v);
        }
    }
    return true;
}

static GHashTable *env_read(BlockBackend *blk)
{
    g_autofree uint8_t *buf = g_malloc(ENV_SIZE);
    const char *p = (const char *)buf + 4, *end = (const char *)buf + ENV_SIZE;
    GHashTable *env;

    if (!blk || blk_getlength(blk) < ENV_OFFSET + ENV_SIZE ||
        blk_pread(blk, ENV_OFFSET, ENV_SIZE, buf, 0) < 0 ||
        (uint32_t)ldl_le_p(buf) != (uint32_t)crc32(0, buf + 4, ENV_SIZE - 4)) {
        return NULL;
    }
    env = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, g_free);
    while (p < end && *p) {
        size_t len = strnlen(p, end - p);
        const char *eq = memchr(p, '=', len);

        if (eq) {
            g_hash_table_insert(env, g_strndup(p, eq - p),
                                g_strndup(eq + 1, p + len - eq - 1));
        }
        p += len + 1;
    }
    return env;
}

/*
 * What bootcmd's "setenv bootargs ..." leaves in bootargs: ${name} expanded,
 * the words joined by single spaces. A plain bootargs variable otherwise.
 */
static char *env_bootargs(GHashTable *env)
{
    const char *cmd = g_hash_table_lookup(env, "bootcmd");
    const char *set = cmd ? strstr(cmd, "setenv bootargs ") : NULL;
    const char *p = set ? set + strlen("setenv bootargs ") :
                    g_hash_table_lookup(env, "bootargs");
    g_autoptr(GString) out = g_string_new(NULL);
    g_auto(GStrv) words = NULL;

    if (!p) {
        return NULL;
    }
    for (; *p && !(set && *p == ';'); p++) {
        const char *close = p[0] == '$' && p[1] == '{' ? strchr(p, '}') : NULL;

        if (close) {
            g_autofree char *name = g_strndup(p + 2, close - p - 2);
            const char *val = g_hash_table_lookup(env, name);

            g_string_append(out, val ?: "");
            p = close;
        } else {
            g_string_append_c(out, *p);
        }
    }
    words = g_strsplit_set(out->str, " \t", -1);
    g_string_truncate(out, 0);
    for (int i = 0; words[i]; i++) {
        if (*words[i]) {
            g_string_append_printf(out, "%s%s", out->len ? " " : "", words[i]);
        }
    }
    return out->len ? g_strdup(out->str) : NULL;
}

/* thingino's Kconfig: rmem by RAM size, osmem below it from 0 */
static char *default_cmdline(uint64_t ram_size, const IngenicBootDefaults *d)
{
    unsigned ram = ram_size / MiB;
    unsigned rmem = !d->camera ? 0 : ram == 32 ? 10 : ram == 64 ? 23 :
                    ram == 128 ? 29 : ram == 256 ? 64 : 23;
    unsigned ispmem = d->ispmem ? 8 : 0;
    unsigned osmem = ram - rmem - ispmem;
    GString *s = g_string_new(NULL);

    g_string_printf(s, "mem=%uM@0x0 rmem=%uM@0x%x", osmem, rmem,
                    (unsigned)((osmem + ispmem) * MiB));
    if (ispmem) {
        g_string_append_printf(s, " ispmem=%uM@0x%x", ispmem,
                               (unsigned)(osmem * MiB));
    }
    g_string_append(s, " console=ttyS1,115200n8 panic=2");
    return g_string_free(s, false);
}

/* The top of the kernel's memory at 0: the command line's mem=size@0 */
static uint64_t cmdline_mem_top(const char *cmdline, uint64_t fallback)
{
    for (const char *p = cmdline; (p = strstr(p, "mem=")); p += 4) {
        const char *end, *after;
        uint64_t size, start = 0;

        if (p != cmdline && p[-1] != ' ') {
            continue;           /* rmem=, ispmem=, nmem= */
        }
        if (qemu_strtosz(p + 4, &end, &size) < 0) {
            continue;
        }
        if (*end == '@' && qemu_strtou64(end + 1, &after, 0, &start) < 0) {
            continue;
        }
        if (start == 0) {
            return MIN(size, fallback);
        }
    }
    return fallback;
}

/* The value of a "key=" word on the command line, as the kernel reads it */
static bool cmdline_u64(const char *cmdline, const char *key, uint64_t *val)
{
    size_t n = strlen(key);

    for (const char *p = cmdline; (p = strstr(p, key)); p += n) {
        const char *end;

        if (p != cmdline && p[-1] != ' ') {
            continue;
        }
        if (qemu_strtou64(p + n, &end, 0, val) < 0 ||
            (*end && *end != ' ')) {
            error_report("bad %s value on the kernel command line", key);
            exit(1);
        }
        return true;
    }
    return false;
}

void ingenic_boot_linux(MachineState *machine, MIPSCPU *cpu,
                        BlockBackend *flash, const IngenicBootDefaults *d,
                        hwaddr kernel_start, hwaddr kernel_end)
{
    uint64_t low = MIN(machine->ram_size, LOW_RAM_MAX);
    hwaddr argv_phys = low - ARGV_AREA;
    g_autofree uint8_t *area = g_malloc0(ARGV_AREA);
    g_autofree char *cmdline = NULL;
    size_t len;

    if (machine->kernel_cmdline && *machine->kernel_cmdline) {
        cmdline = g_strdup(machine->kernel_cmdline);
    } else {
        g_autoptr(GHashTable) env = env_read(flash);

        cmdline = env ? env_bootargs(env) : NULL;
        if (!cmdline) {
            cmdline = default_cmdline(machine->ram_size, d);
        }
    }

    if (machine->initrd_filename) {
        int64_t size = get_image_size(machine->initrd_filename, NULL);
        uint64_t top = MIN(cmdline_mem_top(cmdline, low), argv_phys);
        uint64_t rd_start = 0, rd_size = 0, span = size;
        bool has_start = cmdline_u64(cmdline, "rd_start=", &rd_start);
        bool has_size = cmdline_u64(cmdline, "rd_size=", &rd_size);
        hwaddr start;
        char *full;

        if (size <= 0) {
            error_report("could not load initrd '%s'",
                         machine->initrd_filename);
            exit(1);
        }
        if (has_size && rd_size != size) {
            warn_report("rd_size=0x%" PRIx64 " on the command line differs "
                        "from the size of initrd '%s' (0x%" PRIx64 "); the "
                        "kernel will use rd_size", rd_size,
                        machine->initrd_filename, (uint64_t)size);
            span = MAX(span, rd_size);
        }

        if (has_start) {
            /*
             * The kernel takes rd_start as a page aligned KSEG0 or KSEG1
             * address and ignores the initrd otherwise; the image goes
             * where a DFU load puts it, never elsewhere.
             */
            if (rd_start < 0x80000000 || rd_start >= 0xc0000000 ||
                (rd_start & (4 * KiB - 1))) {
                error_report("rd_start=0x%" PRIx64 " is not a page aligned "
                             "KSEG0 or KSEG1 address, the kernel would "
                             "ignore the initrd", rd_start);
                exit(1);
            }
            start = rd_start & 0x1fffffff;
            if (start >= machine->ram_size) {
                error_report("rd_start=0x%" PRIx64 " (physical 0x%" HWADDR_PRIx
                             ") is outside the RAM, which ends at 0x%"
                             PRIx64, rd_start, start,
                             (uint64_t)machine->ram_size);
                exit(1);
            }
            if (span > top || start > top - span) {
                error_report("initrd at rd_start=0x%" PRIx64 ", 0x%" PRIx64
                             " bytes, does not fit below the end of the "
                             "kernel's memory at 0x%" PRIx64,
                             rd_start, span, top);
                exit(1);
            }
            if (kernel_end && start < kernel_end &&
                start + span > kernel_start) {
                error_report("initrd at rd_start=0x%" PRIx64 ", 0x%" PRIx64
                             " bytes, overlaps the kernel at 0x%" HWADDR_PRIx
                             " to 0x%" HWADDR_PRIx, rd_start, span,
                             kernel_start, kernel_end);
                exit(1);
            }
        } else {
            start = size < top ? QEMU_ALIGN_DOWN(top - size, 64 * KiB) : 0;
            if (start < kernel_end) {
                start = 0;
            }
        }

        if (!start ||
            load_image_targphys(machine->initrd_filename, start, size,
                                NULL) != size) {
            error_report("could not load initrd '%s' between the kernel and "
                         "0x%" PRIx64, machine->initrd_filename, top);
            exit(1);
        }
        if (has_start && has_size) {
            full = g_strdup(cmdline);
        } else if (has_start) {
            full = g_strdup_printf("%s rd_size=0x%" PRIx64, cmdline,
                                   (uint64_t)size);
        } else {
            full = g_strdup_printf("%s rd_start=0x%08" HWADDR_PRIx
                                   " rd_size=0x%" PRIx64, cmdline,
                                   start | 0x80000000, (uint64_t)size);
        }
        g_free(cmdline);
        cmdline = full;
    }

    /* argv[2], then "linux", then the command line */
    len = MIN(strlen(cmdline), ARGV_AREA - 17);
    if (len < strlen(cmdline)) {
        warn_report("kernel command line cut to %zu bytes", len);
    }
    stl_le_p(area, (argv_phys + 8) | 0x80000000);
    stl_le_p(area + 4, (argv_phys + 16) | 0x80000000);
    memcpy(area + 8, "linux", 6);
    memcpy(area + 16, cmdline, len);
    rom_add_blob_fixed("ingenic.argv", area, 16 + len + 1, argv_phys);

    cpu->env.active_tc.gpr[4] = 2;
    cpu->env.active_tc.gpr[5] = (int32_t)(argv_phys | 0x80000000);
    cpu->env.active_tc.gpr[6] = 0;
    cpu->env.active_tc.gpr[7] = 0;
}

void ingenic_boot_name_soc(const char *variant)
{
    object_register_sugar_prop(TYPE_IMAGE_SENSOR, "vendor", "Ingenic", false);
    if (variant) {
        object_register_sugar_prop(TYPE_IMAGE_SENSOR, "soc", variant, false);
    }
}

/*
 * Above the RAM, as far as its window, the DDR controller answers: a
 * T23DL's (32 MB), T31X's and T40N's (128 MB) read 0 there up to 0x0ff00000
 * and drop writes, with no bus error and no mirror of the RAM. A vendor SPL
 * probes there to size the RAM (a T23DL's at 0x03f18000).
 */
static uint64_t ingenic_ddr_hole_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    return 0;
}

static void ingenic_ddr_hole_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
}

static const MemoryRegionOps ingenic_ddr_hole_ops = {
    .read = ingenic_ddr_hole_read,
    .write = ingenic_ddr_hole_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

void ingenic_ddr_hole(Object *owner, hwaddr base, uint64_t ram_size,
                      uint64_t window)
{
    MemoryRegion *mr;

    if (ram_size >= window) {
        return;
    }
    mr = g_new(MemoryRegion, 1);
    memory_region_init_io(mr, owner, &ingenic_ddr_hole_ops, NULL,
                          "ingenic-ddr-hole", window - ram_size);
    /* below any device mapped there */
    memory_region_add_subregion_overlap(get_system_memory(), base + ram_size,
                                        mr, -1);
}

void ingenic_ddr_alias(Object *owner, MemoryRegion *ram, uint64_t ram_size,
                       hwaddr base, uint64_t window)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    memory_region_init_alias(mr, owner, "ingenic-ddr-alias", ram, 0, ram_size);
    memory_region_add_subregion(get_system_memory(), base, mr);
    ingenic_ddr_hole(owner, base, ram_size, window);
}

/*
 * Measured with devmem on a T20X, T21N, T23N, T30X, T31X (0 at 0x30000000,
 * 0x40000000, 0x60000000, 0x80000000), a T40XP (0 or 0xffffffff by address)
 * and a T41NQ (stale bus data, mostly a MIPS lw word, from 0x30000000 to
 * 0x9fffffff): no bus error anywhere. The data is undefined, so 0 stands in
 * for it, deterministically. Below the RAM holes and aliases, and the T40's
 * unmapped region (-2000).
 */
static uint64_t ingenic_bus_floor_read(void *opaque, hwaddr addr,
                                       unsigned size)
{
    return 0;
}

static void ingenic_bus_floor_write(void *opaque, hwaddr addr, uint64_t val,
                                    unsigned size)
{
}

static const MemoryRegionOps ingenic_bus_floor_ops = {
    .read = ingenic_bus_floor_read,
    .write = ingenic_bus_floor_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

void ingenic_bus_floor(Object *owner, hwaddr base)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    memory_region_init_io(mr, owner, &ingenic_bus_floor_ops, NULL,
                          "ingenic-bus-floor", 0x100000000ULL - base);
    memory_region_add_subregion_overlap(get_system_memory(), base, mr, -100);
}

bool ingenic_sd_cd_connect(DeviceState *slot, DeviceState *gpio,
                           const char *pin, int ref, Error **errp)
{
    unsigned pins = object_property_get_uint(OBJECT(gpio), "nr-ports",
                                             &error_abort) * 32;
    int n;

    if (!pin || !pin[0] || !strcmp(pin, "auto")) {
        n = drive_get(IF_SD, 0, 0) ? ref : -1;
    } else if (!strcmp(pin, "none") || !strcmp(pin, "-1")) {
        n = -1;
    } else if (qemu_toupper(pin[0]) == 'P' && pin[1] &&
               qemu_strtoi(pin + 2, NULL, 10, &n) == 0 && n >= 0 && n < 32) {
        n += (qemu_toupper(pin[1]) - 'A') * 32;
    } else if (qemu_strtoi(pin, NULL, 0, &n) < 0) {
        error_setg(errp, "sd-cd: '%s' is not a pin (59, PB27), none or auto",
                   pin);
        return false;
    }
    if (n < -1 || n >= (int)pins) {
        error_setg(errp, "sd-cd: no GPIO %s", pin);
        return false;
    }
    if (n >= 0) {
        qdev_connect_gpio_out_named(slot, "card-detect", 0,
            qemu_irq_invert(qdev_get_gpio_in_named(gpio, "pull", n)));
    }
    return true;
}
