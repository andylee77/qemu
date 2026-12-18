/*
 * QTest testcase for the SigmaStar Infinity6C encoder's host interface
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The WAVE521 host registers at 0x1F34D000, taken through the vendor
 * driver's bring-up: the configuration words, the bus quiesce over FIO
 * (the status reads idle), the reset, the boot (INIT_VPU), the version
 * query and a register-path command, and the command ring's doorbell.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define VPU(off)            (0x1F34D000 + (off))
#define VCPU_CUR_PC         0x004
#define FIO_CTRL            0x020
#define FIO_DATA            0x024
#define RESET_REQ           0x050
#define RESET_STATUS        0x054
#define REMAP_CORE_START    0x06c
#define BUSY_STATUS         0x070
#define RET_VPU_CONFIG0     0x098
#define RET_VPU_CONFIG1     0x09c
#define COMMAND             0x100
#define QUERY_OPTION        0x104
#define RET_SUCCESS         0x108
#define RET_FAIL_REASON     0x10c
#define RET_PRODUCT         0x120
#define RET_SEQ_OK          0x1dc
#define RING_RD             0x1f4
#define RING_WR             0x1f8

static uint32_t fio_read(QTestState *qts, uint32_t addr)
{
    qtest_writel(qts, VPU(FIO_CTRL), addr);
    g_assert_cmphex(qtest_readl(qts, VPU(FIO_CTRL)) & 0x80000000, !=, 0);
    return qtest_readl(qts, VPU(FIO_DATA));
}

static void fio_write(QTestState *qts, uint32_t addr, uint32_t data)
{
    qtest_writel(qts, VPU(FIO_DATA), data);
    qtest_writel(qts, VPU(FIO_CTRL), addr | 0x10000);
    g_assert_cmphex(qtest_readl(qts, VPU(FIO_CTRL)) & 0x80000000, !=, 0);
}

static void command(QTestState *qts, uint32_t cmd)
{
    qtest_writel(qts, VPU(BUSY_STATUS), 1);
    qtest_writel(qts, VPU(COMMAND), cmd);
    g_assert_cmphex(qtest_readl(qts, VPU(BUSY_STATUS)), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SUCCESS)), ==, 1);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_FAIL_REASON)), ==, 0);
}

static void test_bring_up(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    g_assert_cmphex(qtest_readl(qts, VPU(RET_VPU_CONFIG0)), ==, 0x004f0908);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_VPU_CONFIG1)), ==, 0xc8e18003);
    g_assert_cmphex(qtest_readl(qts, VPU(VCPU_CUR_PC)), ==, 0);

    /* The backbone's bus quiesce, then the reset */
    fio_write(qts, 0x8e10, 7);
    g_assert_cmphex(fio_read(qts, 0x8e14), ==, 0x3f);
    g_assert_cmphex(fio_read(qts, 0x88f4), ==, 0x3f);
    g_assert_cmphex(fio_read(qts, 0x8e10), ==, 7);
    qtest_writel(qts, VPU(RESET_REQ), 0x0fffffff);
    g_assert_cmphex(qtest_readl(qts, VPU(RESET_STATUS)), ==, 0);
    qtest_writel(qts, VPU(RESET_REQ), 0);

    /* The boot: the core runs */
    qtest_writel(qts, VPU(BUSY_STATUS), 1);
    qtest_writel(qts, VPU(COMMAND), 1);
    qtest_writel(qts, VPU(REMAP_CORE_START), 1);
    g_assert_cmphex(qtest_readl(qts, VPU(BUSY_STATUS)), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SUCCESS)), ==, 1);
    g_assert_cmphex(qtest_readl(qts, VPU(VCPU_CUR_PC)), !=, 0);

    /* GET_VPU_INFO */
    qtest_writel(qts, VPU(QUERY_OPTION), 0);
    command(qts, 0x4000);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_PRODUCT)), ==, 0x5210);

    /* CREATE_INSTANCE, then GetSeqInfo */
    command(qts, 0x8);
    qtest_writel(qts, VPU(QUERY_OPTION), 0x40);
    command(qts, 0x4000);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SEQ_OK)), ==, 1);

    /* The ring's doorbell is taken at once */
    qtest_writel(qts, VPU(RING_WR), 2);
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 2);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/vpu/bring_up", test_bring_up);

    return g_test_run();
}
