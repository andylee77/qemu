/*
 * QTest testcase for how a SigmaStar Infinity6C machine is set up
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The DRAM sizes, the CPU models and the images to start that the machine
 * takes and refuses, and the state it starts software in, read by a few
 * instructions of the test's own under TCG: an image for the boot ROM's
 * place in Monitor mode with TIMER0 running, a kernel in Secure SVC with
 * what the IPL leaves; and what it says with nothing to boot.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "sigmastar-i6c-refused.h"

#define DRAM                0x20000000
#define DRAM_REPEAT_END     0x50000000
#define MIB                 (1024 * 1024)

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define TIMER0_CNT_L        REG(0x0030, 0x14)
#define TIMER0_CNT_H        REG(0x0030, 0x15)
#define MS                  1000000LL

#define OUT                 (DRAM + 0x00100000)
#define DONE_MAGIC          0xc0de

/* The DRAM repeats at its own size, to the end of the decode */
static void test_dram_size(void)
{
    static const uint32_t good[] = { 1, 4, 64, 256 };
    static const char * const bad[] = {
        "512K", "3M", "192M", "512M", "1G", "2G",
    };

    for (int i = 0; i < ARRAY_SIZE(good); i++) {
        uint32_t size = good[i] * MIB;
        QTestState *qts = qtest_initf("-machine ssc377d -m %uM", good[i]);

        qtest_writel(qts, DRAM + 0x100, 0x11223344);
        qtest_writel(qts, DRAM + size - 4, 0x55667788);
        g_assert_cmphex(qtest_readl(qts, DRAM + size + 0x100), ==,
                        0x11223344);
        g_assert_cmphex(qtest_readl(qts, DRAM + 2 * size - 4), ==,
                        0x55667788);
        g_assert_cmphex(qtest_readl(qts, DRAM_REPEAT_END - 4), ==,
                        0x55667788);
        qtest_writel(qts, DRAM_REPEAT_END - size + 0x100, 0x99aabbcc);
        g_assert_cmphex(qtest_readl(qts, DRAM + 0x100), ==, 0x99aabbcc);
        qtest_quit(qts);
    }
    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        g_autofree char *args = g_strdup_printf("-machine ssc377d -m %s",
                                                bad[i]);

        i6c_refused(args, "a power of two from 1 to 256 MiB");
    }
}

/* The parts have a Cortex-A35: no other is taken and passed over */
static void test_cpu_type(void)
{
    QTestState *qts = qtest_init("-machine ssc377d -cpu cortex-a35");

    qtest_quit(qts);
    i6c_refused("-machine ssc377d -cpu cortex-a72",
                "Invalid CPU model: cortex-a72");
}

static char *write_code(const uint32_t *insn, int n)
{
    g_autofree uint32_t *code = g_new(uint32_t, n);
    char *path = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-boot-XXXXXX", &path, NULL);

    g_assert_cmpint(fd, >=, 0);
    for (int i = 0; i < n; i++) {
        code[i] = cpu_to_le32(insn[i]);
    }
    g_assert_cmpint(write(fd, code, n * 4), ==, n * 4);
    close(fd);
    return path;
}

/* Run @args until the code has stored @n words at OUT, the last the magic */
static void run_code(const char *args, uint32_t *out, int n)
{
    QTestState *qts = qtest_initf("-machine ssc377d -accel tcg %s", args);
    uint32_t end = OUT + 4 * (n - 1);

    for (int i = 0; i < 1000 && qtest_readl(qts, end) != DONE_MAGIC; i++) {
        g_usleep(10000);
    }
    for (int i = 0; i < n; i++) {
        out[i] = qtest_readl(qts, OUT + 4 * i);
    }
    g_assert_cmphex(out[n - 1], ==, DONE_MAGIC);
    qtest_quit(qts);
}

static const uint32_t rom_code[] = {
    0xe3004000, /* movw  r4, #0x0000 */
    0xe3424010, /* movt  r4, #0x2010 */
    0xe10f0000, /* mrs   r0, cpsr */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe30c00de, /* movw  r0, #0xc0de */
    0xe4840004, /* str   r0, [r4], #4 */
    0xeafffffe, /* 1: b  1b */
};

/* What the boot ROM enters starts in Monitor mode */
static void test_rom_mode(void)
{
    g_autofree char *path = write_code(rom_code, ARRAY_SIZE(rom_code));
    g_autofree char *args = g_strdup_printf("-bios %s", path);
    uint32_t out[2];

    run_code(args, out, ARRAY_SIZE(out));
    g_assert_cmphex(out[0] & 0x1f, ==, 0x16);
    unlink(path);
}

/*
 * The boot ROM leaves TIMER0 counting, at 12 MHz. The read of the count's
 * low half holds the high half for the next read
 */
static void test_rom_timer(void)
{
    g_autofree char *path = write_code(rom_code, ARRAY_SIZE(rom_code));
    QTestState *qts = qtest_initf("-machine ssc377d -bios %s", path);

    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, TIMER0_CNT_L), ==, 120000 & 0xffff);
    qtest_clock_step(qts, MS);
    g_assert_cmphex(qtest_readw(qts, TIMER0_CNT_H), ==, 120000 >> 16);
    g_assert_cmphex(qtest_readw(qts, TIMER0_CNT_L), ==, 132000 & 0xffff);
    g_assert_cmphex(qtest_readw(qts, TIMER0_CNT_H), ==, 132000 >> 16);
    qtest_quit(qts);
    unlink(path);
}

/* An image for the ROM's place and a kernel: which one is not guessed */
static void test_bios_kernel(void)
{
    g_autofree char *path = write_code(rom_code, ARRAY_SIZE(rom_code));
    g_autofree char *args = g_strdup_printf("-machine ssc377d -kernel %s "
                                            "-bios %s", path, path);

    i6c_refused(args, "-kernel and -bios both name what the CPU starts in");
    unlink(path);
}

#ifndef _WIN32
/* What QEMU has said on stderr, started with @args and @accel */
static char *start_message(const char *accel, const char *args)
{
    g_autofree char *path = NULL;
    char *err = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-boot-XXXXXX", &path, NULL);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf("-machine ssc377d -accel %s %s 2>%s", accel, args,
                      path);
    qtest_quit(qts);
    g_assert_true(g_file_get_contents(path, &err, NULL, NULL));
    unlink(path);
    return err;
}

/* With nothing to boot it says so, unless a loader may bring the code */
static void test_nothing(void)
{
    static const char loader[] = "-device loader,addr=0xa0000000,"
                                 "data=0xeafffffe,data-len=4";
    g_autofree char *two = g_strdup_printf("%s %s", loader, loader);
    g_autofree char *none = start_message("tcg", "");
    g_autofree char *one = start_message("tcg", loader);
    g_autofree char *more = start_message("tcg", two);
    g_autofree char *qtest = start_message("qtest", "");

    g_assert_nonnull(strstr(none, "boot ROM: nothing to boot"));
    g_assert_null(strstr(one, "nothing to boot"));
    g_assert_null(strstr(more, "nothing to boot"));
    g_assert_null(strstr(qtest, "nothing to boot"));
}
#endif

/* A test that runs no code may name a kernel too */
static void test_qtest_kernel(void)
{
    g_autofree char *path = write_code(rom_code, ARRAY_SIZE(rom_code));
    QTestState *qts = qtest_initf("-machine ssc377d -kernel %s", path);

    qtest_writel(qts, OUT, DONE_MAGIC);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, OUT), ==, DONE_MAGIC);
    qtest_quit(qts);
    unlink(path);
}

static const uint32_t kernel_code[] = {
    0xe3004000, /* movw  r4, #0x0000 */
    0xe3424010, /* movt  r4, #0x2010 */
    0xe10f0000, /* mrs   r0, cpsr */
    0xe4840004, /* str   r0, [r4], #4 */
    0xee110f11, /* mrc   p15, 0, r0, c1, c1, 0     SCR */
    0xe4840004, /* str   r0, [r4], #4 */
    0xee110f51, /* mrc   p15, 0, r0, c1, c1, 2     NSACR */
    0xe4840004, /* str   r0, [r4], #4 */
    0xeedc0fbc, /* mrc   p15, 6, r0, c12, c12, 5   ICC_MSRE */
    0xe4840004, /* str   r0, [r4], #4 */
    0xee1c0fbc, /* mrc   p15, 0, r0, c12, c12, 5   ICC_SRE */
    0xe4840004, /* str   r0, [r4], #4 */
    0xee140f16, /* mrc   p15, 0, r0, c4, c6, 0     ICC_PMR */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe3001000, /* movw  r1, #0x0000 */
    0xe3411604, /* movt  r1, #0x1604               GICR RD_base */
    0xe5910014, /* ldr   r0, [r1, #0x14]           GICR_WAKER */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe3411605, /* movt  r1, #0x1605               GICR SGI_base */
    0xe5910080, /* ldr   r0, [r1, #0x80]           GICR_IGROUPR0 */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe3411600, /* movt  r1, #0x1600               GICD */
    0xe5910000, /* ldr   r0, [r1]                  GICD_CTLR */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe2811084, /* add   r1, r1, #0x84             GICD_IGROUPR1 */
    0xe3a02006, /* mov   r2, #6 */
    0xe4910004, /* 1: ldr r0, [r1], #4             up to IGROUPR6 */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe2522001, /* subs  r2, r2, #1 */
    0x1afffffb, /* bne   1b */
    0xe30c00de, /* movw  r0, #0xc0de */
    0xe4840004, /* str   r0, [r4], #4 */
    0xeafffffe, /* 1: b  1b */
};

/* What the IPL leaves for a kernel that turns itself Non-secure */
static void test_kernel_entry(void)
{
    g_autofree char *path = write_code(kernel_code, ARRAY_SIZE(kernel_code));
    g_autofree char *args = g_strdup_printf("-kernel %s", path);
    uint32_t out[16];

    run_code(args, out, ARRAY_SIZE(out));
    g_assert_cmphex(out[0] & 0x1f, ==, 0x13);           /* SVC */
    g_assert_cmphex(out[1] & 1, ==, 0);                 /* Secure */
    g_assert_cmphex(out[2] & 0xc00, ==, 0xc00);         /* cp10, cp11 */
    g_assert_cmphex(out[3] & 0xf, ==, 0xf);
    g_assert_cmphex(out[4] & 0x7, ==, 0x7);
    g_assert_cmphex(out[5], ==, 0xf8);                  /* 5 bits of it */
    g_assert_cmphex(out[6] & 0x6, ==, 0);               /* awake */
    g_assert_cmphex(out[7], ==, 0xffffffff);
    g_assert_cmphex(out[8] & 0x30, ==, 0x30);           /* ARE_S, ARE_NS */
    /* The GIC has 224 interrupts */
    for (int i = 9; i < 15; i++) {
        g_assert_cmphex(out[i], ==, 0xffffffff);
    }
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/boot/dram-size", test_dram_size);
    qtest_add_func("sigmastar-i6c/boot/cpu-type", test_cpu_type);
    qtest_add_func("sigmastar-i6c/boot/rom-timer", test_rom_timer);
    qtest_add_func("sigmastar-i6c/boot/bios-kernel", test_bios_kernel);
    qtest_add_func("sigmastar-i6c/boot/qtest-kernel", test_qtest_kernel);
    if (qtest_has_accel("tcg")) {
        qtest_add_func("sigmastar-i6c/boot/rom-mode", test_rom_mode);
        qtest_add_func("sigmastar-i6c/boot/kernel-entry", test_kernel_entry);
#ifndef _WIN32
        qtest_add_func("sigmastar-i6c/boot/nothing", test_nothing);
#endif
    }

    return g_test_run();
}
