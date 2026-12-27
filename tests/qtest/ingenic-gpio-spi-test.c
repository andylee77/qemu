/*
 * QTest testcase for the Ingenic GPIO SPI bus, the MS419xx variants on it
 * and their home sensors
 *
 * The test is a vendor lens driver: it bit-bangs frames through a T31's PB
 * registers on the pads of a Vanhua Z55D's zoom lens (CLK PB29, MOSI PB27,
 * MISO PB28, CS PB30, VD_FZ PB31) in each SPI mode and both bit orders,
 * reads registers back on MISO, and watches the photo interrupters on PB22
 * (zoom) and PB19 (focus).
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define GPIO            0x10010000
#define PORT(pin)       (GPIO + ((pin) / 32) * 0x1000)
#define BIT_OF(pin)     (1u << ((pin) % 32))
#define MSK             0x20
#define PAT1            0x30
#define PAT0            0x40
#define MS              1000000ULL

#define CLK     61
#define MOSI    59
#define MISO    60
#define CS      62
#define VD      63
#define ZOOMPI  54
#define FOCUSPI 51

typedef struct Spi {
    QTestState *qts;
    int mode;
} Spi;

static void pin_out(QTestState *qts, int pin, int level)
{
    uint32_t base = PORT(pin);

    qtest_writel(qts, base + PAT0 + (level ? 4 : 8), BIT_OF(pin));
    qtest_writel(qts, base + PAT1 + 8, BIT_OF(pin));
    qtest_writel(qts, base + MSK + 4, BIT_OF(pin));
}

static void pin_in(QTestState *qts, int pin)
{
    uint32_t base = PORT(pin);

    qtest_writel(qts, base + MSK + 4, BIT_OF(pin));
    qtest_writel(qts, base + PAT1 + 4, BIT_OF(pin));
}

static int pin_get(QTestState *qts, int pin)
{
    return !!(qtest_readl(qts, PORT(pin)) & BIT_OF(pin));
}

static int64_t prop(QTestState *qts, const char *id, const char *name)
{
    char *path = g_strdup_printf("/machine/peripheral/%s", id);
    QDict *r = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': "
                         "{'path': %s, 'property': %s}}", path, name);
    int64_t v = qdict_get_int(r, "return");

    qobject_unref(r);
    g_free(path);
    return v;
}

static void set_prop(QTestState *qts, const char *id, const char *name,
                     int64_t v)
{
    char *path = g_strdup_printf("/machine/peripheral/%s", id);

    qtest_qmp_assert_success(qts, "{'execute': 'qom-set', 'arguments': "
                             "{'path': %s, 'property': %s, 'value': %"
                             PRId64 "}}", path, name, v);
    g_free(path);
}

static void spi_init(Spi *s)
{
    pin_in(s->qts, MISO);
    pin_out(s->qts, MOSI, 0);
    pin_out(s->qts, CLK, s->mode >> 1);
    pin_out(s->qts, CS, 0);
}

/*
 * One byte as the chip sees the wire: bit j of @w is the j-th bit clocked,
 * whatever order the bus is set to assemble bytes in. MISO is read just
 * before each sampling edge.
 */
static uint8_t spi_wire_byte(Spi *s, uint8_t w)
{
    int cpol = s->mode >> 1, cpha = s->mode & 1;
    uint8_t rx = 0;

    for (int j = 0; j < 8; j++) {
        pin_out(s->qts, MOSI, w >> j & 1);
        if (!cpha) {
            rx |= pin_get(s->qts, MISO) << j;
        }
        pin_out(s->qts, CLK, !cpol);
        if (cpha) {
            rx |= pin_get(s->qts, MISO) << j;
        }
        pin_out(s->qts, CLK, cpol);
    }
    return rx;
}

static void spi_frame(Spi *s, uint8_t reg, bool read, uint16_t v,
                      uint16_t *out)
{
    uint8_t lo, hi;

    pin_out(s->qts, CS, 1);
    spi_wire_byte(s, reg | (read ? 0x40 : 0));
    lo = spi_wire_byte(s, v & 0xff);
    hi = spi_wire_byte(s, v >> 8);
    pin_out(s->qts, CS, 0);
    if (out) {
        *out = lo | hi << 8;
    }
}

static void ms_write(Spi *s, uint8_t reg, uint16_t v)
{
    spi_frame(s, reg, false, v, NULL);
}

static uint16_t ms_read(Spi *s, uint8_t reg)
{
    uint16_t v;

    spi_frame(s, reg, true, 0, &v);
    return v;
}

/* A VD_FZ pulse, 3 ms a level: a move of PSUM 8 takes 2.4 ms at INTCT 256 */
static void vd_pulse(QTestState *qts)
{
    pin_out(qts, VD, 1);
    qtest_clock_step(qts, 3 * MS);
    pin_out(qts, VD, 0);
    qtest_clock_step(qts, 3 * MS);
}

static QTestState *lens_init(const char *bus_opts, const char *chip_opts)
{
    return qtest_initf("-machine ingenic-t31 "
                       "-global ingenic-t31.soc-variant=t31x "
                       "-device ingenic-gpio-spi,id=spi0,clk=%d,mosi=%d,"
                       "miso=%d,cs=%d,cs-high=on%s "
                       "-device ms419xx,id=ms,bus=spi0,cs=0,vd-pin=%d,"
                       "out-lead=on,%s",
                       CLK, MOSI, MISO, CS, bus_opts, VD, chip_opts);
}

/* every SPI mode, both bit orders, writes and read-backs on MISO */
static void test_modes(void)
{
    for (int lsb = 0; lsb < 2; lsb++) {
        for (int mode = 0; mode < 4; mode++) {
            char *bus = g_strdup_printf(",mode=%d,lsb-first=%s", mode,
                                        lsb ? "on" : "off");
            QTestState *qts = lens_init(bus, lsb ? "lsb-first=off"
                                                 : "lsb-first=on");
            Spi s = { qts, mode };

            spi_init(&s);
            g_assert_cmphex(ms_read(&s, 0x20), ==, 0x3c0a);
            g_assert_cmphex(ms_read(&s, 0x22), ==, 0x0003);
            ms_write(&s, 0x24, 0x3c08);
            ms_write(&s, 0x29, 0xa5c3);
            g_assert_cmphex(ms_read(&s, 0x24), ==, 0x3c08);
            g_assert_cmphex(ms_read(&s, 0x29), ==, 0x25c3 & 0x3fff);
            ms_write(&s, 0x2c, 0xffff);
            g_assert_cmphex(ms_read(&s, 0x2c), ==, 0x0007);
            /* an address the chip has none at keeps nothing */
            ms_write(&s, 0x30, 0x1234);
            g_assert_cmphex(ms_read(&s, 0x30), ==, 0);
            /* the frame of a deselected chip is nothing */
            pin_out(qts, MOSI, 1);
            pin_out(qts, CLK, !(mode >> 1));
            pin_out(qts, CLK, mode >> 1);
            g_assert_cmphex(ms_read(&s, 0x20), ==, 0x3c0a);
            qtest_quit(qts);
            g_free(bus);
        }
    }
}

/*
 * The zoom lens of the Z55D: zoom is motor CD (PI on PB22), focus is AB
 * (PI on PB19). Each PI reads low below its flag, and only with the LED
 * bit of its drive register set.
 */
static void lens_drive(Spi *s)
{
    ms_write(s, 0x20, 0x1e01);
    ms_write(s, 0x22, 0x0001);
    ms_write(s, 0x27, 0x0001);
    ms_write(s, 0x25, 0x0100);
    ms_write(s, 0x2a, 0x0100);
}

static void test_home(void)
{
    QTestState *qts = lens_init(",mode=3",
                                "range=640,range-ab=128,pi-cd-pin=54,"
                                "pi-cd-pos=128,"
                                "pi-ab-pin=51,pi-ab-pos=64,pi-ab-level=1");
    Spi s = { qts, 3 };

    spi_init(&s);
    pin_in(qts, ZOOMPI);
    pin_in(qts, FOCUSPI);
    pin_out(qts, VD, 0);
    lens_drive(&s);

    /* the LED off: both read the upper level */
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 1);
    g_assert_cmpint(pin_get(qts, FOCUSPI), ==, 0);
    /* LED on at position 0: below both flags */
    ms_write(&s, 0x29, 0x3c00);
    ms_write(&s, 0x24, 0x3c00);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 0);
    g_assert_cmpint(pin_get(qts, FOCUSPI), ==, 1);

    /* zoom forward 128 (two full steps): PSUM 16 in one move */
    ms_write(&s, 0x29, 0x3c10);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-cd"), ==, 128);
    g_assert_cmpint(prop(qts, "ms", "steps-cd"), ==, 16);
    /* info qtree printed every device on the system bus as a sysbus device */
    g_free(qtest_hmp(qts, "info qtree"));
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 1);
    g_assert_cmpint(pin_get(qts, FOCUSPI), ==, 1);
    /* and back by half a flag's width: the sensor flips at the edge */
    ms_write(&s, 0x29, 0x3d08);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-cd"), ==, 64);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 0);
    ms_write(&s, 0x29, 0x3d08);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-cd"), ==, 0);
    /* a move into the stop is lost, the sensor stays */
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-cd"), ==, 0);
    g_assert_cmpint(prop(qts, "ms", "stalls-cd"), ==, 1);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 0);

    /* focus up to its flag */
    ms_write(&s, 0x29, 0x3c00);
    ms_write(&s, 0x24, 0x3c08);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-ab"), ==, 64);
    g_assert_cmpint(pin_get(qts, FOCUSPI), ==, 0);
    /* focus has a stop of its own at 128: 64 more is the last move */
    ms_write(&s, 0x24, 0x3c10);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-ab"), ==, 64);
    g_assert_cmpint(prop(qts, "ms", "stalls-ab"), ==, 1);
    ms_write(&s, 0x24, 0x3c00);

    /* the lens placed away from its home, and the LED taking the beam off */
    set_prop(qts, "ms", "position-cd", 500);
    g_assert_cmpint(prop(qts, "ms", "steps-cd"), ==, 62);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 1);
    ms_write(&s, 0x29, 0x3000);
    set_prop(qts, "ms", "position-cd", 0);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 1);
    ms_write(&s, 0x29, 0x3800);
    g_assert_cmpint(pin_get(qts, ZOOMPI), ==, 0);
    qtest_quit(qts);
}

/* The MS41939 sheet: one stepper (CD), no 0x22 to 0x25, the IR-cut bridge */
static void test_ms41939(void)
{
    QTestState *qts = lens_init(",mode=3", "variant=ms41939,range=640");
    Spi s = { qts, 3 };

    spi_init(&s);
    pin_out(qts, VD, 0);
    g_assert_cmphex(ms_read(&s, 0x20), ==, 0x3c0a);
    g_assert_cmphex(ms_read(&s, 0x22), ==, 0);
    g_assert_cmphex(ms_read(&s, 0x27), ==, 0x0003);
    ms_write(&s, 0x22, 0x1234);
    ms_write(&s, 0x23, 0xffff);
    ms_write(&s, 0x25, 0x0100);
    ms_write(&s, 0x24, 0x3c08);
    g_assert_cmphex(ms_read(&s, 0x22), ==, 0);
    g_assert_cmphex(ms_read(&s, 0x24), ==, 0);
    g_assert_cmphex(ms_read(&s, 0x25), ==, 0);
    ms_write(&s, 0x28, 0xb0b0);
    g_assert_cmphex(ms_read(&s, 0x28), ==, 0xb0b0);

    ms_write(&s, 0x20, 0x1e01);
    ms_write(&s, 0x27, 0x0001);
    ms_write(&s, 0x2a, 0x0100);
    ms_write(&s, 0x29, 0x3c08);
    vd_pulse(qts);
    g_assert_cmpint(prop(qts, "ms", "position-ab"), ==, 0);
    g_assert_cmpint(prop(qts, "ms", "position-cd"), ==, 64);

    /* the DC motor: SEL, IN1, IN2 as the sheet's table has them */
    ms_write(&s, 0x2c, 0x0006);
    g_assert_cmpint(prop(qts, "ms", "ircut"), ==, 6);
    ms_write(&s, 0x2c, 0x0005);
    g_assert_cmpint(prop(qts, "ms", "ircut"), ==, 5);
    qtest_quit(qts);
}

static void test_bad_pins(void)
{
    if (g_test_subprocess()) {
        qtest_init("-machine ingenic-t31 "
                   "-device ingenic-gpio-spi,clk=3,mosi=3");
        return;
    }
    g_test_trap_subprocess(NULL, 0, 0);
    g_test_trap_assert_failed();
}

static void test_bad_variant(void)
{
    if (g_test_subprocess()) {
        qtest_init("-machine ingenic-t31 "
                   "-device ingenic-gpio-spi,id=s,clk=61,mosi=59 "
                   "-device ms419xx,bus=s,variant=ms41908");
        return;
    }
    g_test_trap_subprocess(NULL, 0, 0);
    g_test_trap_assert_failed();
}

static void wait_status(QTestState *qts, const char *key, const char *busy)
{
    for (int i = 0; i < 6000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", key);
        QDict *ret = qdict_get_qdict(rsp, "return");
        const char *st = qdict_get_try_str(ret, "status");
        bool done = st && strcmp(st, busy) && strcmp(st, "setup") &&
                    strcmp(st, "device");

        if (done) {
            g_assert_cmpstr(st, !=, "failed");
            qobject_unref(rsp);
            return;
        }
        qobject_unref(rsp);
        g_usleep(10000);
    }
    g_assert_not_reached();
}

/* A lens saved mid-move comes up in the same place, registers and sensors */
static void test_migrate(void)
{
    const char *opts = "range=640,pi-cd-pin=54,pi-cd-pos=128";
    g_autofree char *path = g_strdup_printf("%s/gpio-spi-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src = lens_init(",mode=3", opts), *dst;
    Spi s = { src, 3 };

    spi_init(&s);
    pin_in(src, ZOOMPI);
    pin_out(src, VD, 0);
    lens_drive(&s);
    ms_write(&s, 0x29, 0x3c10);
    vd_pulse(src);
    g_assert_cmpint(prop(src, "ms", "position-cd"), ==, 128);
    ms_write(&s, 0x24, 0x3c08);

    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    dst = qtest_initf("-machine ingenic-t31 "
                      "-global ingenic-t31.soc-variant=t31x "
                      "-device ingenic-gpio-spi,id=spi0,clk=%d,mosi=%d,"
                      "miso=%d,cs=%d,cs-high=on,mode=3 "
                      "-device ms419xx,id=ms,bus=spi0,cs=0,vd-pin=%d,"
                      "out-lead=on,%s -incoming %s",
                      CLK, MOSI, MISO, CS, VD, opts, uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    s.qts = dst;
    g_assert_cmpint(prop(dst, "ms", "position-cd"), ==, 128);
    g_assert_cmpint(pin_get(dst, ZOOMPI), ==, 1);
    g_assert_cmphex(ms_read(&s, 0x29), ==, 0x3c10);
    g_assert_cmphex(ms_read(&s, 0x24), ==, 0x3c08);
    ms_write(&s, 0x29, 0x3d08);
    pin_out(dst, VD, 0);
    vd_pulse(dst);
    g_assert_cmpint(prop(dst, "ms", "position-cd"), ==, 64);
    g_assert_cmpint(pin_get(dst, ZOOMPI), ==, 0);
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("ingenic-gpio-spi/modes", test_modes);
    qtest_add_func("ingenic-gpio-spi/bad-pins", test_bad_pins);
    qtest_add_func("ms419xx/home-sensors", test_home);
    qtest_add_func("ms419xx/ms41939", test_ms41939);
    qtest_add_func("ms419xx/bad-variant", test_bad_variant);
    qtest_add_func("ms419xx/migrate", test_migrate);
    return g_test_run();
}
