/*
 * MS419xx lens motor driver (SPI): two micro-stepping motor drivers
 *
 * Follows RuiMeng's MS41929 datasheet (V1.2, 2015.08.10): Serial Interface
 * Specifications (p.12) for the frame, the Register Map and List (pp.12 to
 * 14) and the Register detail description (pp.15 to 31) for the bits.
 * "variant" picks the part: "ms41929" (the default) has the two motors
 * below; "ms41939" follows its V2.7 sheet (2024.07.04, p.12 on): one
 * stepper, the beta motor on C and D with the registers 0x27 to 0x2a, no
 * 0x22 to 0x25 (they are not kept and read 0, and motor AB never moves),
 * and the same 0x0b, 0x20, 0x21 and 0x2c bits as the MS41929.
 *
 * The frame is 24 bits, sent LSB first with chip select high: the address
 * A5 to A0, C0 (1 reads) and C1, then D15 to D0 as low byte and high byte.
 * Registers (the reset values are the datasheet's "Initial Value"; bits it
 * calls reserved are not kept):
 *
 *   0x0b  D10 MODESEL_FZ (0: VD_FZ acts on its rising edge, 1: falling),
 *         D8 TESTEN1
 *   0x20  D14:13 PWMRES, D12:8 PWMMODE, D7:0 DT1, the start point wait
 *         (n * 8192 / OSCIN; 0 stops the other registers being updated);
 *         resets to 0x3c0a
 *   0x21  D8 TESTEN2, D4:0 FZTEST
 *   0x22  D13:8 PHMODAB, D7:0 DT2A, the start point excitation wait; 0x0003
 *   0x23  PPWB, PPWA (peak pulse width)
 *   0x24  D13:12 MICROAB (3: 64 divisions, 2: 128, 0 and 1: 256), D11 LEDB,
 *         D10 ENDISAB (1: outputs on), D9 BRAKEAB, D8 CCWCWAB (0 forward,
 *         1 reverse), D7:0 PSUMAB, the step count per VD
 *   0x25  INTCTAB, the step cycle (0: the position is held)
 *   0x27 to 0x2a  the same for the second motor (CD)
 *   0x2c  D2 SEL, D1 IN1, D0 IN2, the infrared rejector bridge
 *
 * Each active VD_FZ edge starts a move after DT1 and DT2 (both nonzero):
 * PSUM * 8 sine-wave 256ths of a cycle, 3 * INTCT / OSCIN each (24 * INTCT *
 * PSUM / OSCIN in all, as the datasheet's p.19 formula has it), whatever
 * the number of divisions; what has not been done when the next edge
 * comes is cancelled (p.17). The rotor moves only with ENDIS set and BRAKE
 * clear and INTCT not 0. The position of each motor is a property, in
 * 256ths of a cycle: 64 are a full step of a four-phase motor, the 8
 * PSUM units the vendor's sample_motor3 counts as one step. A motor runs
 * between 0 and "range" (0: no stops; "range-ab" and "range-cd" set one
 * motor's), and a move into a stop runs up to it and loses the rest.
 *
 * The sheet's photo interrupter lights from the drive register's D11 (LEDB
 * for motor AB, the same bit of 0x29 for CD). "pi-ab-pin" and "pi-cd-pin"
 * put a home sensor on a pad of the SoC's controller: it reads
 * "pi-ab-level" (0 by default) while the motor is below "pi-ab-pos" (256ths
 * of a cycle, as the position) and the other level from there up, as a
 * flag on a lens group breaking a slot sensor's beam. With "pi-led" set (the
 * default; assumed, the sheets give the bit no more than its name) the
 * sensor reads the upper level whenever D11 is clear, as a photo
 * transistor with its LED off. "steps-ab" and "steps-cd" give the positions
 * in PSUM units (8 of the 256ths). The position properties can be set, to
 * start a lens away from its stop. "ircut" is register 0x2c as written;
 * "out-lead" answers a read's command byte with the register's low byte and
 * the next with the high byte, for a master that shifts its bits one byte
 * behind the exchange (ingenic-gpio-spi).
 *
 * "cs-pin" takes the chip select from a pad of the SoC's controller, for a
 * driver that sets it as a GPIO and leaves the SSI's own CE pins alone (the
 * EZVIZ CS-MY3-3WHY's ez_ms419x9: PB30): give the device a "cs" of 2, which
 * no SSI controller wires, so that the pad alone selects it.
 *
 * "lens" links the motors to an image sensor's lens: "lens-zoom" and
 * "lens-focus" name the motor (0 for AB, 1 for CD; -1: none) whose position
 * in "lens-step" units (64, the vendor's step) the sensor takes as its zoom
 * and its focus, and the sensor's own "lens" is turned on.
 *
 * "vd-pin" is the VD_FZ input, a GPIO of the SoC's controller (the sample's
 * VDFZ, PB31); "reset-pin" holds the registers at their initial values while
 * at "reset-level". The datasheet's RSTB is active low, but the sample's
 * driver leaves its pin low after a high pulse and works, so the board must
 * invert it: the default is high.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/ingenic-gpio.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_MS419XX "ms419xx"
OBJECT_DECLARE_SIMPLE_TYPE(Ms419xxState, MS419XX)

#define MS_REGS     64
#define MS_DRIVE(ch) ((ch) ? 0x29 : 0x24)
#define MS_INTCT(ch) ((ch) ? 0x2a : 0x25)
#define MS_DT2(ch)   ((ch) ? 0x27 : 0x22)

typedef struct Ms419xxMove {
    QEMUTimer *timer;       /* the move's end */
    QEMUTimer *wait;        /* the start point waits' end */
    QEMUTimer *pi;          /* the rotor's crossing of the home sensor */
    int64_t start_ns;
    int64_t unit_ns;
    int32_t units;
    int32_t done;
    int8_t dir;
    bool active;
} Ms419xxMove;

struct Ms419xxState {
    SSIPeripheral parent_obj;

    DeviceState *gpio;
    int32_t vd_pin, reset_pin, cs_pin;
    int32_t range;
    int32_t range_m[2];
    uint32_t reset_level;
    uint32_t oscin;
    bool lsb_first;
    char *variant;
    bool has_ab, out_lead, pi_led;
    DeviceState *lens;
    int32_t lens_zoom, lens_focus;
    uint32_t lens_step;
    int32_t pi_pin[2];
    int32_t pi_pos[2];
    uint32_t pi_level[2];
    qemu_irq pi_pull[2];

    uint16_t reg[MS_REGS];
    unsigned nbytes;
    uint8_t cmd, lo;
    bool vd;
    int64_t pos[2];
    uint64_t stalls[2];
    int64_t due[2];         /* each wait's deadline: where the move begins */
    Ms419xxMove mv[2];
};

/* The bits each register keeps, 0 for an address the chip has none at */
static uint16_t ms_mask(const Ms419xxState *s, unsigned addr)
{
    if (!s->has_ab && addr >= 0x22 && addr <= 0x25) {
        return 0;
    }
    switch (addr) {
    case 0x0b:
        return 0x0500;
    case 0x20:
        return 0x7fff;
    case 0x21:
        return 0x011f;
    case 0x22:
    case 0x27:
        return 0x3fff;
    case 0x23:
    case 0x28:
    case 0x25:
    case 0x2a:
        return 0xffff;
    case 0x24:
    case 0x29:
        return 0x3fff;
    case 0x2c:
        return 0x0007;
    default:
        return 0;
    }
}

static uint8_t ms_wire(const Ms419xxState *s, uint8_t b)
{
    return s->lsb_first ? revbit8(b) : b;
}

/* "range-ab" and "range-cd" give a motor a stop of its own (-1: "range") */
static int32_t ms_range(const Ms419xxState *s, int ch)
{
    return s->range_m[ch] >= 0 ? s->range_m[ch] : s->range;
}

/* The lens' zoom and focus places, in steps, to the sensor that blurs */
static void ms_lens_update(Ms419xxState *s, int ch)
{
    const char *prop = ch == s->lens_zoom ? "zoom" :
                       ch == s->lens_focus ? "focus" : NULL;

    if (s->lens && prop) {
        /* with no stops ("range" 0) a reverse move runs below 0 */
        object_property_set_uint(OBJECT(s->lens), prop,
                                 MIN(MAX(s->pos[ch], 0) / s->lens_step,
                                     UINT32_MAX), &error_abort);
    }
}

static void ms_pi_update(Ms419xxState *s, int ch)
{
    ms_lens_update(s, ch);
    bool below = s->pos[ch] < s->pi_pos[ch];

    if (!s->pi_pull[ch]) {
        return;
    }
    if (s->pi_led && !(s->reg[MS_DRIVE(ch)] & BIT(11))) {
        below = false;
    }
    qemu_set_irq(s->pi_pull[ch], below ? s->pi_level[ch] : !s->pi_level[ch]);
}

static void ms_apply(Ms419xxState *s, int ch, int n)
{
    Ms419xxMove *m = &s->mv[ch];
    int64_t target, range = ms_range(s, ch);

    if (n <= 0) {
        return;
    }
    target = s->pos[ch] + m->dir * n;
    m->done += n;
    if (range > 0 && (target < 0 || target > range)) {
        /* the rotor runs up to the stop and loses the rest */
        s->stalls[ch]++;
        trace_ms419xx_stall(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), ch,
                            s->pos[ch]);
        target = target < 0 ? 0 : range;
        n = llabs(target - s->pos[ch]);
    }
    if (!n) {
        return;
    }
    s->pos[ch] = target;
    trace_ms419xx_move(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), ch, target,
                       m->dir < 0, n);
    ms_pi_update(s, ch);
}

/* What the move has done by now (or all of it, when it is over) */
static void ms_progress(Ms419xxState *s, int ch, bool over)
{
    Ms419xxMove *m = &s->mv[ch];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int n = over ? m->units - m->done :
            MIN((now - m->start_ns) / m->unit_ns, m->units) - m->done;

    ms_apply(s, ch, n);
}

/*
 * Where the rotor passes the home sensor's place on this move, as a timer:
 * the pad reads the other level from then on, however late the move's
 * progress is taken
 */
static void ms_pi_arm(Ms419xxState *s, int ch)
{
    Ms419xxMove *m = &s->mv[ch];
    int64_t pos = s->pos[ch], stop = ms_range(s, ch), at = s->pi_pos[ch], k;

    timer_del(m->pi);
    if (!s->pi_pull[ch] || !m->active) {
        return;
    }
    if (m->dir > 0) {
        k = at - pos;
        if (k <= 0 || (stop > 0 && pos + k > stop)) {
            return;
        }
    } else {
        k = pos - at + 1;
        if (k <= 0 || pos - k < 0) {
            return;
        }
    }
    if (m->done + k <= m->units) {
        timer_mod(m->pi, m->start_ns + (m->done + k) * m->unit_ns);
    }
}

static void ms_begin(Ms419xxState *s, int ch)
{
    Ms419xxMove *m = &s->mv[ch];
    uint16_t v = s->reg[MS_DRIVE(ch)];
    unsigned psum = v & 0xff, intct = s->reg[MS_INTCT(ch)];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!psum || !intct || !(v & BIT(10)) || (v & BIT(9))) {
        m->active = false;
        return;
    }
    m->active = true;
    m->dir = v & BIT(8) ? -1 : 1;
    m->units = psum * 8;
    m->done = 0;
    /* from the deadline of the wait, not from when the timer was served */
    m->start_ns = s->due[ch] ? s->due[ch] : now;
    trace_ms419xx_begin(now, ch, now - m->start_ns);
    s->due[ch] = 0;
    m->unit_ns = MAX(muldiv64(3ull * intct, NANOSECONDS_PER_SECOND,
                              s->oscin), 1);
    timer_mod(m->timer, m->start_ns + m->unit_ns * m->units);
    ms_pi_arm(s, ch);
}

static void ms_move_done(Ms419xxState *s, int ch)
{
    if (s->mv[ch].active) {
        ms_progress(s, ch, true);
        s->mv[ch].active = false;
        timer_del(s->mv[ch].pi);
    }
}

static void ms_cross(Ms419xxState *s, int ch)
{
    if (s->mv[ch].active) {
        ms_progress(s, ch, false);
    }
}

static void ms_cross0(void *opaque)
{
    ms_cross(opaque, 0);
}

static void ms_cross1(void *opaque)
{
    ms_cross(opaque, 1);
}

static void ms_done0(void *opaque)
{
    ms_move_done(opaque, 0);
}

static void ms_done1(void *opaque)
{
    ms_move_done(opaque, 1);
}

/* The start point waits over: the registers are taken and the motor runs */
static void ms_start0(void *opaque)
{
    ms_begin(opaque, 0);
}

static void ms_start1(void *opaque)
{
    ms_begin(opaque, 1);
}

static void ms_vd_edge(Ms419xxState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    unsigned dt1 = s->reg[0x20] & 0xff;

    for (int ch = !s->has_ab; ch < 2; ch++) {
        unsigned dt2 = s->reg[MS_DT2(ch)] & 0xff;
        Ms419xxMove *m = &s->mv[ch];

        if (m->active) {
            /* what has not run by this edge is cancelled */
            timer_del(m->timer);
            timer_del(m->pi);
            ms_progress(s, ch, false);
            m->active = false;
        }
        timer_del(m->wait);
        s->due[ch] = 0;
        if (dt1 && dt2) {
            s->due[ch] = now + muldiv64((uint64_t)(dt1 + dt2) * 8192,
                                    NANOSECONDS_PER_SECOND, s->oscin);
            timer_mod(m->wait, s->due[ch]);
        }
    }
}

static void ms_reset_regs(Ms419xxState *s)
{
    memset(s->reg, 0, sizeof(s->reg));
    s->reg[0x20] = 0x3c0a;
    s->reg[0x22] = s->has_ab ? 0x0003 : 0;
    s->reg[0x27] = 0x0003;
    s->nbytes = 0;
    for (int ch = 0; ch < 2; ch++) {
        timer_del(s->mv[ch].timer);
        timer_del(s->mv[ch].wait);
        timer_del(s->mv[ch].pi);
        s->due[ch] = 0;
        s->mv[ch].active = false;
    }
}

static void ms_vd(void *opaque, int line, int level)
{
    Ms419xxState *s = opaque;
    bool falling_edge = s->reg[0x0b] & BIT(10);

    if (!!level != s->vd && (falling_edge ? !level : level)) {
        ms_vd_edge(s);
    }
    s->vd = !!level;
}

static void ms_rst(void *opaque, int line, int level)
{
    Ms419xxState *s = opaque;

    if (level == s->reset_level) {
        ms_reset_regs(s);
    }
}

static int ms_set_cs(SSIPeripheral *dev, bool select)
{
    Ms419xxState *s = MS419XX(dev);

    if (select) {
        s->nbytes = 0;
    }
    return 0;
}

static uint32_t ms_transfer(SSIPeripheral *dev, uint32_t val)
{
    Ms419xxState *s = MS419XX(dev);
    uint8_t b = ms_wire(s, val), out = 0;
    unsigned n = s->nbytes++, addr = s->cmd & (MS_REGS - 1);

    if (n == 0) {
        s->cmd = b;
        if (!(b & 0x40) || !s->out_lead) {
            return 0;
        }
        return ms_wire(s, s->reg[b & (MS_REGS - 1)]);
    }
    if (s->cmd & 0x40) {
        unsigned first = s->out_lead ? 0 : 1;

        if (n >= first && n < first + 2) {
            out = s->reg[addr] >> (8 * (n - first));
        }
        return ms_wire(s, out);
    }
    if (n == 1) {
        s->lo = b;
    } else if (n == 2) {
        s->reg[addr] = (s->lo | b << 8) & ms_mask(s, addr);
        trace_ms419xx_write(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), addr,
                            s->reg[addr]);
        if (addr == MS_DRIVE(0) || addr == MS_DRIVE(1)) {
            ms_pi_update(s, addr == MS_DRIVE(1));
        }
    }
    return 0;
}

static void ms_get_pos(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    int64_t pos = MS419XX(obj)->pos[GPOINTER_TO_INT(opaque)];

    visit_type_int(v, name, &pos, errp);
}

static void ms_set_pos(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    Ms419xxState *s = MS419XX(obj);
    int ch = GPOINTER_TO_INT(opaque);
    int64_t pos;

    if (!visit_type_int(v, name, &pos, errp)) {
        return;
    }
    if (pos < 0 || (ms_range(s, ch) > 0 && pos > ms_range(s, ch))) {
        error_setg(errp, "%s is 0 to the range", name);
        return;
    }
    s->pos[ch] = pos;
    ms_pi_update(s, ch);
}

static void ms_get_steps(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    int64_t steps = MS419XX(obj)->pos[GPOINTER_TO_INT(opaque)] / 8;

    visit_type_int(v, name, &steps, errp);
}

static void ms_get_ircut(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    int64_t v2c = MS419XX(obj)->reg[0x2c];

    visit_type_int(v, name, &v2c, errp);
}

static void ms_get_stalls(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    uint64_t n = MS419XX(obj)->stalls[GPOINTER_TO_INT(opaque)];

    visit_type_uint64(v, name, &n, errp);
}

static void ms_realize(SSIPeripheral *dev, Error **errp)
{
    Ms419xxState *s = MS419XX(dev);
    DeviceState *d = DEVICE(dev);
    bool ambiguous;
    uint32_t pins;

    if (!s->gpio) {
        Object *o = object_resolve_path_type("", TYPE_INGENIC_GPIO,
                                             &ambiguous);

        if (!o || ambiguous) {
            error_setg(errp, "no single Ingenic GPIO controller: "
                       "set the gpio link");
            return;
        }
        s->gpio = DEVICE(o);
    }
    if (!object_dynamic_cast(OBJECT(s->gpio), TYPE_INGENIC_GPIO)) {
        error_setg(errp, "gpio is not an %s", TYPE_INGENIC_GPIO);
        return;
    }
    pins = INGENIC_GPIO(s->gpio)->nr_ports * 32;
    if (!s->variant || !strcmp(s->variant, "ms41929")) {
        s->has_ab = true;
    } else if (!strcmp(s->variant, "ms41939")) {
        s->has_ab = false;
    } else {
        error_setg(errp, "variant is ms41929 or ms41939");
        return;
    }
    if (s->lens) {
        if (!s->lens_step || s->lens_zoom < -1 || s->lens_zoom > 1 ||
            s->lens_focus < -1 || s->lens_focus > 1 ||
            (s->lens_zoom >= 0 && s->lens_zoom == s->lens_focus)) {
            error_setg(errp, "lens-zoom and lens-focus are -1, 0 (AB) or 1 "
                       "(CD), not the same motor; lens-step is not 0");
            return;
        }
        if (!object_property_set_bool(OBJECT(s->lens), "lens", true, errp)) {
            return;
        }
    }
    for (int ch = 0; ch < 2; ch++) {
        if (s->pi_pin[ch] >= (int32_t)pins || s->pi_pos[ch] < 0 ||
            s->pi_level[ch] > 1 ||
            (s->pi_pin[ch] >= 0 && (s->pi_pin[ch] == s->vd_pin ||
                                    s->pi_pin[ch] == s->reset_pin))) {
            error_setg(errp, "a pi pin is a GPIO under %u, not the vd or "
                       "reset pin; pi-pos is not negative, pi-level is 0 "
                       "or 1", pins);
            return;
        }
    }
    if (s->cs_pin >= (int32_t)pins) {
        error_setg(errp, "cs-pin is a GPIO under %u", pins);
        return;
    }
    if (s->vd_pin >= (int32_t)pins || s->reset_pin >= (int32_t)pins ||
        s->range < 0 || s->reset_level > 1 || !s->oscin) {
        error_setg(errp, "vd-pin and reset-pin are GPIOs under %u, range "
                   "is not negative, reset-level is 0 or 1, oscin is set",
                   pins);
        return;
    }
    qdev_init_gpio_in_named(d, ms_vd, "vd", 1);
    qdev_init_gpio_in_named(d, ms_rst, "reset", 1);
    if (s->vd_pin >= 0) {
        qdev_connect_gpio_out_named(s->gpio, "pad", s->vd_pin,
                                    qdev_get_gpio_in_named(d, "vd", 0));
    }
    if (s->cs_pin >= 0) {
        qdev_connect_gpio_out_named(s->gpio, "pad", s->cs_pin,
                                    qdev_get_gpio_in_named(d, SSI_GPIO_CS, 0));
    }
    if (s->reset_pin >= 0) {
        qdev_connect_gpio_out_named(s->gpio, "pad", s->reset_pin,
                                    qdev_get_gpio_in_named(d, "reset", 0));
    }
    s->mv[0].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_done0, s);
    s->mv[1].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_done1, s);
    s->mv[0].wait = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_start0, s);
    s->mv[1].wait = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_start1, s);
    s->mv[0].pi = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_cross0, s);
    s->mv[1].pi = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_cross1, s);
    for (int ch = 0; ch < 2; ch++) {
        if (s->pi_pin[ch] >= 0) {
            s->pi_pull[ch] = qdev_get_gpio_in_named(s->gpio, "pull",
                                                    s->pi_pin[ch]);
        }
    }
    object_property_add(OBJECT(d), "position-ab", "int", &int_type_info,
                        ms_get_pos, ms_set_pos, NULL, GINT_TO_POINTER(0));
    object_property_add(OBJECT(d), "position-cd", "int", &int_type_info,
                        ms_get_pos, ms_set_pos, NULL, GINT_TO_POINTER(1));
    object_property_add(OBJECT(d), "steps-ab", "int", &int_type_info,
                        ms_get_steps, NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(OBJECT(d), "steps-cd", "int", &int_type_info,
                        ms_get_steps, NULL, NULL, GINT_TO_POINTER(1));
    object_property_add(OBJECT(d), "ircut", "int", &int_type_info,
                        ms_get_ircut, NULL, NULL, NULL);
    object_property_add(OBJECT(d), "stalls-ab", "uint64", &uint64_type_info,
                        ms_get_stalls, NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(OBJECT(d), "stalls-cd", "uint64", &uint64_type_info,
                        ms_get_stalls, NULL, NULL, GINT_TO_POINTER(1));
}

static void ms_reset_hold(Object *obj, ResetType type)
{
    Ms419xxState *s = MS419XX(obj);

    ms_reset_regs(s);
    s->vd = true;
    s->pos[0] = s->pos[1] = 0;
    s->stalls[0] = s->stalls[1] = 0;
    for (int ch = 0; ch < 2; ch++) {
        ms_pi_update(s, ch);
    }
}

static const Property ms_props[] = {
    DEFINE_PROP_LINK("gpio", Ms419xxState, gpio, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_LINK("lens", Ms419xxState, lens, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_INT32("lens-zoom", Ms419xxState, lens_zoom, -1),
    DEFINE_PROP_INT32("lens-focus", Ms419xxState, lens_focus, -1),
    DEFINE_PROP_UINT32("lens-step", Ms419xxState, lens_step, 64),
    DEFINE_PROP_INT32("vd-pin", Ms419xxState, vd_pin, -1),
    DEFINE_PROP_INT32("reset-pin", Ms419xxState, reset_pin, -1),
    DEFINE_PROP_INT32("cs-pin", Ms419xxState, cs_pin, -1),
    DEFINE_PROP_UINT32("reset-level", Ms419xxState, reset_level, 1),
    DEFINE_PROP_UINT32("oscin", Ms419xxState, oscin, 27000000),
    DEFINE_PROP_INT32("range", Ms419xxState, range, 0),
    DEFINE_PROP_INT32("range-ab", Ms419xxState, range_m[0], -1),
    DEFINE_PROP_INT32("range-cd", Ms419xxState, range_m[1], -1),
    DEFINE_PROP_BOOL("lsb-first", Ms419xxState, lsb_first, true),
    DEFINE_PROP_STRING("variant", Ms419xxState, variant),
    DEFINE_PROP_BOOL("out-lead", Ms419xxState, out_lead, false),
    DEFINE_PROP_BOOL("pi-led", Ms419xxState, pi_led, true),
    DEFINE_PROP_INT32("pi-ab-pin", Ms419xxState, pi_pin[0], -1),
    DEFINE_PROP_INT32("pi-cd-pin", Ms419xxState, pi_pin[1], -1),
    DEFINE_PROP_INT32("pi-ab-pos", Ms419xxState, pi_pos[0], 0),
    DEFINE_PROP_INT32("pi-cd-pos", Ms419xxState, pi_pos[1], 0),
    DEFINE_PROP_UINT32("pi-ab-level", Ms419xxState, pi_level[0], 0),
    DEFINE_PROP_UINT32("pi-cd-level", Ms419xxState, pi_level[1], 0),
};

static const VMStateDescription vmstate_ms_move = {
    .name = "ms419xx-move",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, Ms419xxMove),
        VMSTATE_TIMER_PTR(wait, Ms419xxMove),
        VMSTATE_INT64(start_ns, Ms419xxMove),
        VMSTATE_INT64(unit_ns, Ms419xxMove),
        VMSTATE_INT32(units, Ms419xxMove),
        VMSTATE_INT32(done, Ms419xxMove),
        VMSTATE_INT8(dir, Ms419xxMove),
        VMSTATE_BOOL(active, Ms419xxMove),
        VMSTATE_END_OF_LIST()
    },
};

/* A snapshot of a release without the fields: the deadline, the crossing */
static int ms_post_load(void *opaque, int version_id)
{
    Ms419xxState *s = opaque;

    for (int ch = 0; ch < 2; ch++) {
        Ms419xxMove *m = &s->mv[ch];

        if (!s->due[ch] && timer_pending(m->wait)) {
            s->due[ch] = timer_expire_time_ns(m->wait);
        }
        ms_pi_arm(s, ch);
        /* a snapshot of a machine without the link has the sensor at 0 */
        ms_lens_update(s, ch);
    }
    return 0;
}

static const VMStateDescription vmstate_ms = {
    .name = TYPE_MS419XX,
    .version_id = 3,
    .minimum_version_id = 2,
    .post_load = ms_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(reg, Ms419xxState, MS_REGS),
        VMSTATE_UINT32(nbytes, Ms419xxState),
        VMSTATE_UINT8(cmd, Ms419xxState),
        VMSTATE_UINT8(lo, Ms419xxState),
        VMSTATE_BOOL(vd, Ms419xxState),
        VMSTATE_INT64_ARRAY(pos, Ms419xxState, 2),
        VMSTATE_UINT64_ARRAY(stalls, Ms419xxState, 2),
        VMSTATE_INT64_ARRAY_V(due, Ms419xxState, 2, 3),
        VMSTATE_STRUCT_ARRAY(mv, Ms419xxState, 2, 1, vmstate_ms_move,
                             Ms419xxMove),
        VMSTATE_END_OF_LIST()
    },
};

static void ms_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = ms_realize;
    k->transfer = ms_transfer;
    k->set_cs = ms_set_cs;
    k->cs_polarity = SSI_CS_HIGH;
    rc->phases.hold = ms_reset_hold;
    dc->desc = "MS419xx lens motor driver";
    dc->vmsd = &vmstate_ms;
    device_class_set_props(dc, ms_props);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo ms_info = {
    .name = TYPE_MS419XX,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(Ms419xxState),
    .class_init = ms_class_init,
};

static void ms_register_types(void)
{
    type_register_static(&ms_info);
}

type_init(ms_register_types)
