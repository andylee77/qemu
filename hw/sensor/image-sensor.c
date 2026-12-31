/*
 * A camera image sensor's I2C control interface
 *
 * The register file a sensor driver programs over I2C: the chip ID its
 * detect routine checks, and every other register reading back what was
 * last written to it. The register address is one or two bytes, big
 * endian, and auto-increments across a burst, as on the parts listed.
 * An 8-bit part that banks its registers picks the page with one of them:
 * GalaxyCore's 0xfe, which leaves 0xf0-0xff on every page, OmniVision's
 * 0xfd or PixelPlus's 0xef.
 *
 * The IDs are what the vendor drivers' sensor_detect() reads.
 *
 * It is also the camera: the scene it sees, at the rate the registers the
 * guest wrote give (for a part's line_time rows that are set for it, up to
 * the rate of the row's mode, else 30, as before a mode is written), is what
 * the SoC's video input takes in, rendered as the ISP puts it out. An "fps"
 * given is the most it runs at.
 * A board with several sensors gives each its "input", the VIC (or the
 * MIPI switch's port) it feeds: input 1 sees the scene mirrored, 2 upside
 * down and 3 both, so that a stream shows which sensor it came from.
 * With "noise" set the scene's luma carries noise that changes every frame,
 * which no prediction removes: pictures an encoder cannot code small.
 * With "sensor-noise" set every Bayer sample carries a sensor's noise
 * instead, independent from frame to frame: a read-noise floor and a shot
 * noise whose variance grows with the level, both with the analog gain the
 * guest programs, as image_sensor_noise_law() measured them. "read-noise"
 * (the floor's sigma) and "shot-noise" (the variance per level), at 1x gain
 * in the 16-bit samples of image_sensor_render_bayer(), replace the
 * measured ones when set.
 *
 * On the parts whose exposure registers are known the picture follows the
 * exposure in linear light: as rendered at the part's reference (lines at
 * 1x gain, a well-lit room), twice as bright at twice that, and at the
 * reference until an integration time is written; the others are taken
 * at their reference. "light" is the scene's brightness in
 * percent of that room's; it can change at any time, and "light-to" ramps
 * it there over "light-secs" seconds of frames (dusk, a light switched
 * off). "kelvin" is the light's colour temperature (6500 as rendered),
 * which the picture shows as the ISP's white balance would have to take
 * out; the model's ISPs apply none.
 *
 * The raw signal a grey gives, which the ISPs' AWB statistics see, is the
 * sensor's own: a table of its raw R/G and B/G by the light's temperature,
 * from the AWB calibration of the sensor's tuning file for the part the guest
 * runs, for the models that have one (image-sensor-raw.c.inc). "raw-r" and
 * "raw-b" give a grey's raw R/G and B/G in 1/256ths, whatever the light, in
 * its place.
 *
 * IR reaches the picture while the IR-cut filter is out: the light's own
 * ("ambient-ir", percent of its visible light) and the IR LEDs' ("ir",
 * percent of the room's light at full power), on the reflectances the
 * picture shows, and without colour. "ircut" names the board's filter
 * pins as thingino.json does (a number, 'o' after it for active low;
 * spaces or commas between, a comma doubled on the command line): one
 * pin's level sets it (high: in), or a pulse on the first of two puts it
 * in and on the second takes it out, latching. "irled" names the LEDs'
 * GPIOs, or pwmN for a PWM channel, its duty the LED's power.
 *
 * "mains-hz" (50 or 60; 0, the default, a steady light) makes the light
 * flicker as a lamp on that mains does, "flicker-depth" (percent of the
 * mean light, 100 by default) its swing, both settable at run time. The
 * light pulses at twice the mains frequency as 1 - d cos(W t), the shape
 * a choice (the mean stays 1, a rectified sine at 100), and each line takes
 * in its mean over the line's integration time, which starts at the
 * frame's start (frame number times the frame period) plus the line's
 * number times the line time: horizontal bands, gone where the integration
 * time is a whole number of the pulse's periods, drifting from frame to
 * frame by the frame period's remainder. It follows the integration time
 * as the exposure registers have latched it, on the parts that model them
 * and once the guest has written one; the picture's rows are taken as the
 * frame's lines in order, blanking counted. In WDR the long exposure's
 * bands show in the fused picture, each exposure's alone in its own; the
 * IR LEDs do not flicker. The picture, the statistics and the raw frames
 * all come out banded.
 *
 * The raw samples come in the sensor's own Bayer order, whatever order
 * the guest tells its ISP: the model's is the one the vendor drivers give
 * for the part's readout unmirrored and unflipped (their mbus_code, the
 * same on every part they cover but where noted), and "bayer" ("rggb",
 * "grbg", "gbrg" or "bggr") sets another. A real sensor's order moves with
 * its own mirror and flip, which drivers follow with their mbus_code; the
 * model does not read those registers, so its order stays put.
 *
 * With "object" a white square crosses the ramp and back every 4 seconds;
 * "motion" off stands it and the stripe still. With "stamp" the frame's
 * number and the sensor's input are drawn top left as a row of 32 cells,
 * black 0 and white 1, at full contrast whatever the exposure, unmirrored:
 * 1 0, the input's 2 bits, the frame's low 24 bits (high first), the even
 * parity of those 26, then 1 0 1.
 *
 * With "info" the picture says what it was taken from, in text on a dark
 * box centred on the bars' edge with the ramp, in the same place over a
 * scene, unmirrored and at full contrast: the "vendor" and the "soc", which
 * the machine gives, the model, the size its video input takes and the frame
 * rate it sends at (see "fps"), the frame's number, the rate measured in guest
 * time over about the last second, and the integration time and the gain of
 * this frame (of the long exposure in WDR). What is not known is left out, the
 * measured rate for a second after a pause of over a second in the frames
 * too. The box covers the middle of the bars' lower part and of the ramp's
 * upper part, and can cover the side of "object" towards the bars.
 * In a picture under 154 rows (upside down, 154 and three times the stamp's
 * height) it moves off the edge, to stay in the picture and below the stamp.
 * image_sensor_render_exposure(), which the statistics take, leaves the text
 * out: AE and AWB do not see it.
 *
 * With "scene" naming a YUV4MPEG2 file (4:2:0, as ffmpeg's -f yuv4mpegpipe
 * -pix_fmt yuv420p writes) or a FIFO the scene is that video instead of the
 * bars: a file loops, the guest's frame n showing the file's frame n
 * modulo its frames; a FIFO gives the latest frame written to it, read by
 * a thread of its own so that nothing waits. Each picture is the frame
 * scaled to the size it is rendered at; the light, IR, noise, input mirror
 * and flip and the stamp apply as they do to the bars, but not "object",
 * which is the bars'.
 *
 * A GC4653 or GC5603 set up by its driver's DOL table runs WDR: two
 * exposures a frame, the long one's integration time where the linear mode
 * keeps it, the short one's at 0x0200 and 0x0201 (a T41LQ's GC5603 reads
 * the exposures in the lines' ratio in its ISP's statistics). The picture
 * is taken at the long one, the short one the light over their ratio, as a
 * T31 asks them of a GC4653 in WDR mode (its ISP's AE0 and AE1); put out,
 * the two are fused: the long exposure's light, the short's where the long
 * saturates, up to the ratio, the brightest of it compressed to full scale
 * (l / (1 + l (k - 1) / k), the model's curve).
 *
 * Writes to the exposure and gain registers of the parts that model them
 * reach the picture at a frame boundary, the frames after the write that
 * their drivers declare (integration_time_apply_delay, again_apply_delay:
 * 2, but 8 for the OS02G10's integration time), as the registers were left
 * by the boundaries so far: a gain written a frame after the integration
 * time shows a frame after it. A group hold lands what it holds together
 * (SmartSens' 0x3812, the IMX307's 0x3001, the OV2735B's and OS02G10's
 * update at page 1 register 1), and "latch" off applies writes at once. I2C
 * reads see every write at once, and a sensor in standby applies them at
 * once. The frame a write counts from is the last the sensor drew.
 *
 * Fault knobs, set at run time with qom-set or as device properties, each
 * traced (image_sensor_fault) and counted in a read-only property: a latch
 * is held for "latch-hold-frames" more frames at the "latch-hold-nth" latch
 * from now, or every "latch-hold-every"th (counters "latches" and
 * "latches-held"); "drop-nth" from now, "drop-every" or the register
 * "drop-reg" (a page's register as page << 8 | register; 0xffffffff: none)
 * loses a write, or with "nack" fails it on the bus ("writes",
 * "writes-dropped", "writes-nacked"); the register "late-reg" lands
 * "late-frames" frames after the others ("writes-late"); "skip-nth" from
 * now and "skip-every" frame is not put out, which the VIC sees as a frame
 * missing ("frames", "frames-skipped"). A write that sets a model's
 * soft-reset bit (the registers vendor init tables reset it by) makes it
 * NACK its address for "reset-busy-us" (default: the model's own, see
 * image_sensor_soft_resets), traced as the fault "reset-busy". The knobs
 * and counters are saved with the machine, with the writes still waiting.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/cutils.h"
#include "qemu/thread.h"
#ifndef _WIN32
#include <poll.h>
#endif
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/sensor/image-sensor.h"
#include "ui/vgafont.h"
#ifdef CONFIG_AVX2_OPT
#include "host/cpuinfo.h"
#include <immintrin.h>
#endif
#ifdef __aarch64__
#include <arm_neon.h>
#endif
#include "trace.h"
#include <math.h>

/*
 * Integration time, as the vendor drivers write it: the sum of up to three
 * registers' fields, (value & mask) << shift, in 1/2^frac_bits lines; and
 * the gain, 1x = 1024. ref is the exposure in lines at 1x that shows the
 * scene as rendered.
 */
typedef struct ImageSensorExposure {
    struct {
        uint16_t reg;
        uint8_t mask;
        uint8_t shift;
    } it[3];
    uint8_t frac_bits;
    uint32_t (*gain)(ImageSensorState *s);
    uint32_t ref;
    /*
     * A shutter in place of an integration time: the frame length's
     * registers (high, low), the integration time that length less the
     * field
     */
    uint16_t vts[2];
    /* the frame length of a part that has no register for it: the driver's */
    uint16_t vts_fixed;
    /*
     * Frames from a write to the frame it shows in, as the drivers declare
     * them (integration_time_apply_delay, again_apply_delay); 0: 2, which
     * every driver of the modelled parts but the OS02G10's integration time
     * has
     */
    uint8_t it_delay, gain_delay;
    /*
     * A group hold: GROUP keeps back what is written between @hold_reg
     * taking @hold_open and @hold_close, SYNC what is written before
     * @hold_reg takes @hold_close (a page 1 register's "update" of the
     * OmniVision parts' pages), to land together
     */
    enum {
        IMAGE_SENSOR_HOLD_NONE,
        IMAGE_SENSOR_HOLD_GROUP,
        IMAGE_SENSOR_HOLD_SYNC,
    } hold;
    uint16_t hold_reg;
    uint8_t hold_open, hold_close;
} ImageSensorExposure;

/* SmartSens' 0x3812: 0x00 opens a group, 0x30 closes it */
#define SMARTSENS_HOLD \
    .hold = IMAGE_SENSOR_HOLD_GROUP, .hold_reg = 0x3812, \
    .hold_open = 0x00, .hold_close = 0x30

/* GC2053: analog gain by the (0xb4, 0xb3) pair of the driver's table */
static uint32_t image_sensor_gc2053_gain(ImageSensorState *s)
{
    static const struct {
        uint16_t reg;
        uint32_t gain;
    } table[] = {
        { 0x000, 1024 }, { 0x010, 1184 }, { 0x020, 1424 }, { 0x030, 1632 },
        { 0x040, 2032 }, { 0x050, 2352 }, { 0x060, 2832 }, { 0x070, 3248 },
        { 0x080, 4160 }, { 0x090, 4800 }, { 0x0a0, 5776 }, { 0x0b0, 6640 },
        { 0x0c0, 8064 }, { 0x05a, 9296 }, { 0x083, 11552 }, { 0x093, 13312 },
        { 0x084, 16432 }, { 0x094, 18912 }, { 0x12c, 22528 },
        { 0x13c, 25936 }, { 0x08c, 31840 }, { 0x09c, 36656 },
        { 0x264, 45600 }, { 0x274, 52512 }, { 0x0c6, 64768 },
        { 0x0dc, 82880 }, { 0x285, 88000 }, { 0x295, 107904 },
        { 0x0ce, 113168 },
    };
    uint16_t reg = (s->regs[0xb4] & 3) << 8 | s->regs[0xb3];
    /* 0xb1:0xb2 is a pre-gain in 1/64ths */
    uint32_t pregain = s->regs[0xb1] << 6 | s->regs[0xb2] >> 2;

    for (int i = 0; i < ARRAY_SIZE(table); i++) {
        if (table[i].reg == reg) {
            return (uint64_t)table[i].gain * pregain / 64;
        }
    }
    return pregain * 16;
}

static const ImageSensorExposure image_sensor_gc2053_exposure = {
    .it = { { 0x03, 0x3f, 8 }, { 0x04, 0xff, 0 } },
    .gain = image_sensor_gc2053_gain,
    .ref = 600,
};

/*
 * SmartSens: analog gain coarse (0x3e08 bits 4:2, ones from the bottom
 * doubling it) times fine (0x3e09 in 1/16ths), digital gain coarse
 * (0x3e06 likewise) times fine (0x3e07 in 1/128ths)
 */
static uint32_t image_sensor_smartsens_gain(ImageSensorState *s)
{
    uint32_t again = (extract32(s->regs[0x3e08], 2, 3) + 1) *
                     s->regs[0x3e09] * 64;
    uint32_t dgain = (extract32(s->regs[0x3e06], 0, 4) + 1) *
                     s->regs[0x3e07] * 8;

    return (uint64_t)again * dgain / 1024;
}

/* integration time in half lines, from bit 4 of 0x3e02 */
static const ImageSensorExposure image_sensor_sc4236_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_smartsens_gain,
    .ref = 1000,
};

/* OS02G10: page 1, the gain in 1/16ths */
static uint32_t image_sensor_os02g10_gain(ImageSensorState *s)
{
    return s->regs[0x124] * 64;
}

static const ImageSensorExposure image_sensor_os02g10_exposure = {
    .it_delay = 8,
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x101, .hold_close = 0x01,
    .it = { { 0x103, 0xff, 8 }, { 0x104, 0xff, 0 } },
    .gain = image_sensor_os02g10_gain,
    .ref = 600,
};

/* OS08C10: the gain in 1/128ths, 0x3508 bits 5:0 its high byte */
static uint32_t image_sensor_os08c10_gain(ImageSensorState *s)
{
    return ((s->regs[0x3508] & 0x3f) << 8 | s->regs[0x3509]) * 8;
}

static const ImageSensorExposure image_sensor_os08c10_exposure = {
    .it = { { 0x3501, 0xff, 8 }, { 0x3502, 0xff, 0 } },
    .gain = image_sensor_os08c10_gain,
    .ref = 1250,
};

/* CV2003 and CV2005: analog gain 256 / (256 - code), to 32x at 0xf8 */
static uint32_t image_sensor_cv_gain(uint8_t code)
{
    return 1024 * 256 / (256 - MIN(code, 0xf8));
}

/* CV2005: the code at 0x3118 */
static uint32_t image_sensor_cv2005_gain(ImageSensorState *s)
{
    return image_sensor_cv_gain(s->regs[0x3118]);
}

/* the shutter at 0x304a:0x3049:0x3048, the frame length at 0x301d:0x301c */
static const ImageSensorExposure image_sensor_cv2005_exposure = {
    .it = { { 0x304a, 0xff, 16 }, { 0x3049, 0xff, 8 }, { 0x3048, 0xff, 0 } },
    .gain = image_sensor_cv2005_gain,
    .ref = 1500,
    .vts = { 0x301d, 0x301c },
};

/*
 * CV2003 (the T23 drivers, 5161 lines a frame at 15 fps): the CV2005's
 * shutter, the frame length at 0x3021:0x3020, the gain code at 0x3154
 */
static uint32_t image_sensor_cv2003_gain(ImageSensorState *s)
{
    return image_sensor_cv_gain(s->regs[0x3154]);
}

static const ImageSensorExposure image_sensor_cv2003_exposure = {
    .it = { { 0x304a, 0xff, 16 }, { 0x3049, 0xff, 8 }, { 0x3048, 0xff, 0 } },
    .gain = image_sensor_cv2003_gain,
    .ref = 2325,
    .vts = { 0x3021, 0x3020 },
};

/*
 * SOI (JX-): the gain at 0x00, a power of two in bits 6:4 times 1 + bits
 * 3:0 / 16; the integration time in lines at 0x02:0x01. The JXF22 and
 * JXF37 follow it: the T10's, T21's and T32's AE loops do not settle a
 * JXH42 or JXF23 at the scene as rendered within a stream's first seconds
 */
static uint32_t image_sensor_octave_gain(uint8_t code)
{
    return (16 + (code & 0xf)) * 64 << extract32(code, 4, 3);
}

static uint32_t image_sensor_soi_gain(ImageSensorState *s)
{
    return image_sensor_octave_gain(s->regs[0x00]);
}

static const ImageSensorExposure image_sensor_soi_exposure = {
    .it = { { 0x02, 0xff, 8 }, { 0x01, 0xff, 0 } },
    .gain = image_sensor_soi_gain,
    .ref = 600,
};

/*
 * SC2336 and SC2336P: the drivers write the analog coarse gain's code to
 * 0x3e09 (0x00, 0x08, 0x09, 0x0b, 0x0f, 0x1f: 1x to 32x) and the fine gain
 * to 0x3e07 in 1/128ths, and the integration time as SmartSens'. Only the
 * T41 driver doubles the lines it is given (its field is in half lines, as
 * the SC4236's), the others write them as they come
 */
static uint32_t image_sensor_coarse_fine_gain(ImageSensorState *s,
                                              uint16_t coarse_reg)
{
    static const struct {
        uint8_t reg;
        uint8_t gain;
    } coarse[] = {
        { 0x00, 1 }, { 0x08, 2 }, { 0x09, 4 }, { 0x0b, 8 }, { 0x0f, 16 },
        { 0x1f, 32 },
    };
    uint32_t g = 1;

    for (int i = 0; i < ARRAY_SIZE(coarse); i++) {
        if (coarse[i].reg == s->regs[coarse_reg]) {
            g = coarse[i].gain;
        }
    }
    return g * MAX(s->regs[0x3e07], 0x80) * 8;
}

static uint32_t image_sensor_sc2336_gain(ImageSensorState *s)
{
    return image_sensor_coarse_fine_gain(s, 0x3e09);
}

static const ImageSensorExposure image_sensor_sc2336_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc2336_gain,
    .ref = 700,
};

/*
 * SC2331 (the T23 driver): the SC2336's gain codes at 0x3e08, in half
 * lines as the SC2336's
 */
static uint32_t image_sensor_sc2331_gain(ImageSensorState *s)
{
    return image_sensor_coarse_fine_gain(s, 0x3e08);
}

static const ImageSensorExposure image_sensor_sc2331_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc2331_gain,
    .ref = 510,
};

/*
 * GC2083: the vendor table's total gain by the registers it writes, the
 * PGA's 0xd0 and the column gain's 0xb8 and 0xb9 (1/64ths, in a few rows
 * past 6 bits as the driver has them). Off the table, the column gain
 */
static uint32_t image_sensor_gc2083_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t pga, col0, col1;
        uint32_t gain;
    } table[] = {
        { 0x00, 0x01, 0x00, 1024 }, { 0x10, 0x01, 0x0c, 1216 },
        { 0x01, 0x01, 0x1a, 1440 }, { 0x11, 0x01, 0x2b, 1712 },
        { 0x02, 0x02, 0x00, 2048 }, { 0x12, 0x02, 0x18, 2432 },
        { 0x03, 0x02, 0x33, 2864 }, { 0x13, 0x03, 0x15, 3408 },
        { 0x04, 0x04, 0x00, 4096 }, { 0x14, 0x04, 0xe0, 4880 },
        { 0x05, 0x05, 0x26, 5728 }, { 0x15, 0x06, 0x2b, 6832 },
        { 0x44, 0x08, 0x00, 8192 }, { 0x54, 0x09, 0x22, 9760 },
        { 0x45, 0x0b, 0x0d, 11472 }, { 0x55, 0x0d, 0x16, 13664 },
        { 0x04, 0x10, 0x00, 16384 }, { 0x14, 0x13, 0x04, 19520 },
        { 0x24, 0x16, 0x1a, 22944 }, { 0x34, 0x1a, 0x2b, 27311 },
        { 0x44, 0x20, 0x00, 32768 }, { 0x54, 0x26, 0x07, 39024 },
        { 0x64, 0x2c, 0x33, 45871 }, { 0x74, 0x35, 0x17, 54639 },
        { 0x84, 0x35, 0x17, 65536 }, { 0x94, 0x35, 0x17, 78047 },
        { 0x85, 0x35, 0x17, 91743 }, { 0x95, 0x35, 0x17, 109278 },
        { 0xa5, 0x35, 0x17, 128447 },
    };
    uint8_t pga = s->regs[0xd0], col0 = s->regs[0xb8], col1 = s->regs[0xb9];

    for (int i = 0; i < ARRAY_SIZE(table); i++) {
        if (table[i].pga == pga && table[i].col0 == col0 &&
            table[i].col1 == col1) {
            return table[i].gain;
        }
    }
    return MAX((col0 * 64 + (col1 & 0x3f)) * 16, 1024);
}

/* the integration time in lines at 0x0d03:0x0d04 */
static const ImageSensorExposure image_sensor_gc2083_exposure = {
    .it = { { 0x0d03, 0xff, 8 }, { 0x0d04, 0xff, 0 } },
    .gain = image_sensor_gc2083_gain,
    .ref = 600,
};

/*
 * GC4653 and GC4663 (their drivers' gain tables are the same): the column
 * gain 0x02b8 and 0x02b9 in 1/64ths is the table's total gain; the T40's
 * driver adds a digital gain at 0x020e:0x020f in 1/256ths for the top rows
 */
static uint32_t image_sensor_gc4653_gain(ImageSensorState *s)
{
    uint32_t col = MAX((s->regs[0x2b8] * 64 + (s->regs[0x2b9] & 0x3f)) * 16,
                       1024);
    uint32_t dg = s->regs[0x20e] << 8 | s->regs[0x20f];

    return dg ? (uint64_t)col * dg / 256 : col;
}

/* linear mode (and DOL's long exposure): the lines at 0x0202:0x0203 */
static const ImageSensorExposure image_sensor_gc4653_exposure = {
    .it = { { 0x0202, 0x3f, 8 }, { 0x0203, 0xff, 0 } },
    .gain = image_sensor_gc4653_gain,
    .ref = 1100,
};

/*
 * OS02B10: the OS02G10's registers; its driver's integration time lands in
 * 2 frames like its gain, 1361 lines a frame
 */
static const ImageSensorExposure image_sensor_os02b10_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x101, .hold_close = 0x01,
    .it = { { 0x103, 0xff, 8 }, { 0x104, 0xff, 0 } },
    .gain = image_sensor_os02g10_gain,
    .ref = 610,
};

/* OS03B10 (the T31 driver, 1590 lines a frame): the OS02B10's registers */
static const ImageSensorExposure image_sensor_os03b10_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x101, .hold_close = 0x01,
    .it = { { 0x103, 0xff, 8 }, { 0x104, 0xff, 0 } },
    .gain = image_sensor_os02g10_gain,
    .ref = 715,
};

/* OV2735B: an OS02G10's, on its page 1 */
static const ImageSensorExposure image_sensor_ov2735b_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x101, .hold_close = 0x01,
    .it = { { 0x103, 0xff, 8 }, { 0x104, 0xff, 0 } },
    .gain = image_sensor_os02g10_gain,
    .ref = 600,
};

/*
 * SC3336, SC3338, SC301IOT and SC223A: the analog gain's code at 0x3e09
 * (the drivers' tables, per part), its coarse digital gain at 0x3e06 (0x00,
 * 0x01: 1x, 2x) and the fine at 0x3e07 in 1/128ths. T41 drivers leave 0x3e06
 * out
 */
typedef struct ImageSensorGainCode {
    uint8_t reg;
    uint16_t gain;
} ImageSensorGainCode;

static uint32_t image_sensor_analog_code_gain(ImageSensorState *s,
                                              const ImageSensorGainCode *analog,
                                              unsigned n)
{
    uint32_t g = 1024;

    for (unsigned i = 0; i < n; i++) {
        if (analog[i].reg == s->regs[0x3e09]) {
            g = analog[i].gain;
        }
    }
    return (uint64_t)g * (extract32(s->regs[0x3e06], 0, 4) + 1) *
           MAX(s->regs[0x3e07], 0x80) / 0x80;
}

static uint32_t image_sensor_sc3336_gain(ImageSensorState *s)
{
    static const ImageSensorGainCode analog[] = {
        { 0x00, 1024 }, { 0x40, 1556 }, { 0x48, 3112 }, { 0x49, 6225 },
        { 0x4b, 12450 }, { 0x4f, 24901 }, { 0x5f, 49806 },
    };

    return image_sensor_analog_code_gain(s, analog, ARRAY_SIZE(analog));
}

static uint32_t image_sensor_sc301iot_gain(ImageSensorState *s)
{
    static const ImageSensorGainCode analog[] = {
        { 0x00, 1024 }, { 0x40, 1606 }, { 0x48, 3212 }, { 0x49, 6425 },
        { 0x4b, 12850 }, { 0x4f, 25701 },
    };

    return image_sensor_analog_code_gain(s, analog, ARRAY_SIZE(analog));
}

static uint32_t image_sensor_sc223a_gain(ImageSensorState *s)
{
    static const ImageSensorGainCode analog[] = {
        { 0x00, 1024 }, { 0x40, 1853 }, { 0x48, 3706 }, { 0x49, 7412 },
        { 0x4b, 14824 }, { 0x4f, 29648 },
    };

    return image_sensor_analog_code_gain(s, analog, ARRAY_SIZE(analog));
}

/* the lines from the field of 0x3e00:0x3e01:0x3e02, 16 to the line */
static const ImageSensorExposure image_sensor_sc3336_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc3336_gain,
    .ref = 735,
};

/* SC4336 and SC4336P: the SC2336's gain registers, lines as the SC3336's */
static const ImageSensorExposure image_sensor_sc4336_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2336_gain,
    .ref = 675,
};

/* SC1A4T (the T23 driver, 3000 lines at 15 fps): the same */
static const ImageSensorExposure image_sensor_sc1a4t_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2336_gain,
    .ref = 1350,
};

/*
 * SC3332 (the T23 driver, 2720 lines at 15 fps): the SC2336's gain codes at
 * 0x3e09, lines as the SC3336's
 */
static const ImageSensorExposure image_sensor_sc3332_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2336_gain,
    .ref = 1225,
};

/*
 * SC2300 (the T20 and T21 drivers, 2250 lines a frame, started at 2240):
 * the coarse code at 0x3e08 (the driver's table: 0x03 1x, 0x07 2x, then
 * 0x23 2.4x doubling at 0x27, 0x2f, 0x3f and 0x7f) times the fine gain at
 * 0x3e09 over 0x20. The ref keeps the started exposure from saturating the
 * scene: the T21's AE does not come out of a white picture
 */
static uint32_t image_sensor_sc2300_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t reg;
        uint16_t gain;
    } coarse[] = {
        { 0x03, 1024 }, { 0x07, 2048 }, { 0x23, 2458 }, { 0x27, 4915 },
        { 0x2f, 9830 }, { 0x3f, 19661 }, { 0x7f, 39322 },
    };
    uint32_t g = 1024;

    for (int i = 0; i < ARRAY_SIZE(coarse); i++) {
        if (coarse[i].reg == s->regs[0x3e08]) {
            g = coarse[i].gain;
        }
    }
    return (uint64_t)g * MAX(s->regs[0x3e09], 0x20) / 0x20;
}

static const ImageSensorExposure image_sensor_sc2300_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2300_gain,
    .ref = 1800,
};

/*
 * SC5336 (the T41 driver, 1800 lines at 30 fps): the SC2336's gain codes at
 * 0x3e09, lines as the SC3336's
 */
static const ImageSensorExposure image_sensor_sc5336_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2336_gain,
    .ref = 810,
};

/*
 * SC401AI: the analog gain code at 0x3e08 (0x03: 1x, 0x23: 1.469x, doubling
 * at 0x27, 0x2f and 0x3f) times the fine gain at 0x3e09 over 0x40; the
 * T31 driver doubles the lines it is given, 1800 lines a frame, and
 * writes no group hold
 */
static uint32_t image_sensor_sc401ai_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t reg;
        uint16_t gain;
    } coarse[] = {
        { 0x03, 1024 }, { 0x23, 1504 }, { 0x27, 3008 }, { 0x2f, 6016 },
        { 0x3f, 12032 },
    };
    uint32_t g = 1024;

    for (int i = 0; i < ARRAY_SIZE(coarse); i++) {
        if (coarse[i].reg == s->regs[0x3e08]) {
            g = coarse[i].gain;
        }
    }
    return (uint64_t)g * MAX(s->regs[0x3e09], 0x40) / 0x40;
}

static const ImageSensorExposure image_sensor_sc401ai_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc401ai_gain,
    .ref = 810,
};

/*
 * SC2235, SC2332, SC3235 and SC3335, the older SmartSens gain: a coarse
 * code at 0x3e08 (bits 4:2, ones from the bottom, as the SC4236's) times a
 * fine gain at 0x3e09, 1x at 16 (SC2235), 32 (SC2332, SC3235) or 64
 * (SC3335); the drivers leave the digital gain to the ISP
 */
static uint32_t image_sensor_smartsens_fine_gain(ImageSensorState *s,
                                                 uint32_t one)
{
    uint32_t fine = s->regs[0x3e09] ? s->regs[0x3e09] : one;

    return (uint64_t)(extract32(s->regs[0x3e08], 2, 3) + 1) * fine * 1024 /
           one;
}

static uint32_t image_sensor_sc2235_gain(ImageSensorState *s)
{
    return image_sensor_smartsens_fine_gain(s, 16);
}

static uint32_t image_sensor_sc3235_gain(ImageSensorState *s)
{
    return image_sensor_smartsens_fine_gain(s, 32);
}

static uint32_t image_sensor_sc3335_gain(ImageSensorState *s)
{
    return image_sensor_smartsens_fine_gain(s, 64);
}

static const ImageSensorExposure image_sensor_sc2235_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc2235_gain,
    .ref = 650,
};

/* SC2332 and SC3235 */
static const ImageSensorExposure image_sensor_sc3235_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc3235_gain,
    .ref = 700,
};

static const ImageSensorExposure image_sensor_sc3335_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc3335_gain,
    .ref = 735,
};

/*
 * SC301IOT (the T31 driver, 1920 lines a frame): the analog codes of its
 * own table, 1.569x at the first
 */
static const ImageSensorExposure image_sensor_sc301iot_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc301iot_gain,
    .ref = 865,
};

/*
 * SC223A (the T31 driver, 1440 lines a frame): the analog codes of its own
 * table, 1.81x at the first, lines doubled as the SC401AI's
 */
static const ImageSensorExposure image_sensor_sc223a_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc223a_gain,
    .ref = 650,
};

/*
 * SC5235 (the T31 driver, 2666 lines at 15 fps): the SC3235's gain codes,
 * lines doubled as the SC401AI's
 */
static const ImageSensorExposure image_sensor_sc5235_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc3235_gain,
    .ref = 1200,
};

/*
 * SC1235 (the T30 driver, 1200 lines a frame): one gain code at
 * 0x3e08:0x3e09, 1x at 0x10 in 1/16ths
 */
static uint32_t image_sensor_sc1235_gain(ImageSensorState *s)
{
    uint32_t code = (s->regs[0x3e08] == 1 ? 0x100 : 0) | s->regs[0x3e09];

    return MAX(code, 0x10) * 64;
}

static const ImageSensorExposure image_sensor_sc1235_exposure = {
    SMARTSENS_HOLD,
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc1235_gain,
    .ref = 540,
};

/*
 * MIS20C1 (the T23 driver, 1125 lines a frame): the lines at 0x3100:0x3101,
 * the gain 1024 / (1024 - code) of 0x3102:0x3103, to 32x at 0x3e0, and
 * 0x3008 taking them
 */
static uint32_t image_sensor_mis20c1_gain(ImageSensorState *s)
{
    uint32_t code = MIN((s->regs[0x3102] & 3) << 8 | s->regs[0x3103], 0x3e0);

    return 1024 * 1024 / (1024 - code);
}

static const ImageSensorExposure image_sensor_mis20c1_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x3008, .hold_close = 0x01,
    .it = { { 0x3100, 0xff, 8 }, { 0x3101, 0xff, 0 } },
    .gain = image_sensor_mis20c1_gain,
    .ref = 505,
};

/*
 * PS5250 (the T20 driver, 1349 lines a frame): page 1; the shutter's offset
 * from the frame's end at 0x0c:0x0d, 0x09 taking it with the gain, 0x83: 16
 * codes an octave from 1x at 0, as the SOI's gain
 */
static uint32_t image_sensor_ps5250_gain(ImageSensorState *s)
{
    return image_sensor_octave_gain(s->regs[0x183] & 0x7f);
}

static const ImageSensorExposure image_sensor_ps5250_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x109, .hold_close = 0x01,
    .it = { { 0x10c, 0xff, 8 }, { 0x10d, 0xff, 0 } },
    .gain = image_sensor_ps5250_gain,
    .ref = 600,
    .vts_fixed = 1349,
};

/*
 * PS5260 (the T21 driver, 1125 lines a frame): the PS5250's registers; in
 * the high gain mode (bit 0 of 0x18 clear) the driver writes the code less
 * 16, which the sensor's extra octave makes up
 */
static uint32_t image_sensor_ps5260_gain(ImageSensorState *s)
{
    uint32_t gain = image_sensor_octave_gain(s->regs[0x183] & 0x7f);

    return s->regs[0x118] & 1 ? gain : gain * 2;
}

static const ImageSensorExposure image_sensor_ps5260_exposure = {
    .hold = IMAGE_SENSOR_HOLD_SYNC, .hold_reg = 0x109, .hold_close = 0x01,
    .it = { { 0x10c, 0xff, 8 }, { 0x10d, 0xff, 0 } },
    .gain = image_sensor_ps5260_gain,
    .ref = 505,
    .vts_fixed = 1124,
};

/* JXQ03 and JXQ03P: the SOI's gain and lines, 1600 lines a frame */
static const ImageSensorExposure image_sensor_jxq03_exposure = {
    .it = { { 0x02, 0xff, 8 }, { 0x01, 0xff, 0 } },
    .gain = image_sensor_soi_gain,
    .ref = 720,
};

/* JXH62 and JXH42: the same, 900 lines a frame */
static const ImageSensorExposure image_sensor_jxh62_exposure = {
    .it = { { 0x02, 0xff, 8 }, { 0x01, 0xff, 0 } },
    .gain = image_sensor_soi_gain,
    .ref = 405,
};

/* JXH63P (the T23 driver): the same, 3000 lines a frame */
static const ImageSensorExposure image_sensor_jxh63p_exposure = {
    .it = { { 0x02, 0xff, 8 }, { 0x01, 0xff, 0 } },
    .gain = image_sensor_soi_gain,
    .ref = 1350,
};

/*
 * GC4023: the total gain of the driver's table by the registers it writes,
 * the analog pair 0x0614 and 0x0615 and the column gain 0x00b8 and 0x00b9;
 * off the table, the column gain in 1/64ths
 */
static uint32_t image_sensor_gc4023_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t r614, r615, b8, b9;
        uint16_t gain;
    } table[] = {
        { 0x00, 0x00, 0x01, 0x00, 1024 }, { 0x80, 0x02, 0x01, 0x0b, 1215 },
        { 0x01, 0x00, 0x01, 0x19, 1440 }, { 0x81, 0x02, 0x01, 0x2a, 1696 },
        { 0x02, 0x00, 0x02, 0x00, 2048 }, { 0x82, 0x02, 0x02, 0x17, 2432 },
        { 0x03, 0x00, 0x02, 0x33, 2863 }, { 0x83, 0x02, 0x03, 0x14, 3391 },
        { 0x04, 0x00, 0x04, 0x00, 4096 }, { 0x80, 0x02, 0x04, 0x2f, 4848 },
        { 0x01, 0x00, 0x05, 0x26, 5727 }, { 0x81, 0x02, 0x06, 0x28, 6799 },
        { 0x02, 0x00, 0x08, 0x00, 8192 }, { 0x82, 0x02, 0x09, 0x1e, 9712 },
        { 0x03, 0x00, 0x0b, 0x0c, 11472 }, { 0x83, 0x02, 0x0d, 0x11, 13583 },
        { 0x04, 0x00, 0x10, 0x00, 16384 }, { 0x84, 0x02, 0x12, 0x3d, 19408 },
        { 0x05, 0x00, 0x16, 0x19, 22944 }, { 0x85, 0x02, 0x1a, 0x22, 27183 },
        { 0xb5, 0x04, 0x20, 0x00, 32768 }, { 0x85, 0x05, 0x25, 0x3a, 38831 },
        { 0x05, 0x08, 0x2c, 0x33, 45871 }, { 0x45, 0x09, 0x35, 0x05, 54367 },
        { 0x55, 0x0a, 0x40, 0x00, 65535 },
    };
    uint8_t b8 = s->regs[0xb8], b9 = s->regs[0xb9];

    for (int i = 0; i < ARRAY_SIZE(table); i++) {
        if (table[i].r614 == s->regs[0x614] &&
            table[i].r615 == s->regs[0x615] &&
            table[i].b8 == b8 && table[i].b9 == b9) {
            return table[i].gain;
        }
    }
    return MAX((b8 * 64 + (b9 & 0x3f)) * 16, 1024);
}

static const ImageSensorExposure image_sensor_gc4023_exposure = {
    .it = { { 0x0202, 0x3f, 8 }, { 0x0203, 0xff, 0 } },
    .gain = image_sensor_gc4023_gain,
    .ref = 675,
};

/*
 * IMX307 and IMX327 (the T31 driver's linear mode has the same registers):
 * the gain at 0x3014 in 0.3 dB steps; a shutter, the lines being the frame
 * length VMAX at 0x3019:0x3018 less the shutter's start SHS1 at
 * 0x3022:0x3021:0x3020
 */
static uint32_t image_sensor_imx307_gain(ImageSensorState *s)
{
    return lround(1024 * pow(10, s->regs[0x3014] * 0.3 / 20));
}

static const ImageSensorExposure image_sensor_imx307_exposure = {
    /* REGHOLD: 1 holds the registers, 0 releases them */
    .hold = IMAGE_SENSOR_HOLD_GROUP, .hold_reg = 0x3001, .hold_open = 0x01,
    .hold_close = 0x00,
    .it = { { 0x3020, 0xff, 0 }, { 0x3021, 0xff, 8 }, { 0x3022, 0x03, 16 } },
    .gain = image_sensor_imx307_gain,
    .ref = 500,
    .vts = { 0x3019, 0x3018 },
};

/*
 * GC8613A: the gain from the registers the drivers' tables write for a
 * step: the analog pair 0x0614 and 0x0615, the column gain 0x00b8 and
 * 0x00b9, and in the 4-lane mode's 10-bit table the fine step at 0x0065
 * too (gc8613a_again_lut and gc8613a_again_lut_10bit of the PRJ010 driver,
 * gc8613a_set_expo). The two tables agree to a unit of 1024ths where they
 * share a row; off the tables, the column gain in 1/64ths
 */
#include "image-sensor-gc8613a.c.inc"

static uint32_t image_sensor_gc8613a_gain(ImageSensorState *s)
{
    uint8_t r614 = s->regs[0x614], r615 = s->regs[0x615];
    uint8_t b8 = s->regs[0xb8], b9 = s->regs[0xb9], r65 = s->regs[0x65];

    for (int i = 0; i < ARRAY_SIZE(image_sensor_gc8613a_lut10); i++) {
        const ImageSensorGc8613aRow *r = &image_sensor_gc8613a_lut10[i];

        if (r->r614 == r614 && r->r615 == r615 && r->b8 == b8 &&
            r->b9 == b9 && r->r65 == r65) {
            return r->gain;
        }
    }
    for (int i = 0; i < ARRAY_SIZE(image_sensor_gc8613a_lut8); i++) {
        const ImageSensorGc8613aRow *r = &image_sensor_gc8613a_lut8[i];

        if (r->r614 == r614 && r->r615 == r615 && r->b8 == b8 &&
            r->b9 == b9) {
            return r->gain;
        }
    }
    return MAX((b8 * 64 + (b9 & 0x3f)) * 16, 1024);
}

/*
 * The lines at 0x0202:0x0203 (gc8613a_set_expo); ref is 45% of the 2250
 * lines of the driver's first mode, as the others'
 */
static const ImageSensorExposure image_sensor_gc8613a_exposure = {
    .it = { { 0x0202, 0x3f, 8 }, { 0x0203, 0xff, 0 } },
    .gain = image_sensor_gc8613a_gain,
    .ref = 1000,
};

/*
 * GC13B0: the gain is the register pair 0x0204:0x0205 as it stands, 1x at
 * 0x0400 and 0x3ff0 the driver's maximum (gc13b0_set_expo, its again table
 * is that pair). The driver writes the lines halved (it >>= 1), so the
 * registers count two lines, and so does the model: ref is 45% of the
 * 1670 counts of the 3840x2880 mode's frame
 */
static uint32_t image_sensor_gc13b0_gain(ImageSensorState *s)
{
    return MAX(s->regs[0x204] << 8 | s->regs[0x205], 1024);
}

static const ImageSensorExposure image_sensor_gc13b0_exposure = {
    .it = { { 0x0202, 0xff, 8 }, { 0x0203, 0xff, 0 } },
    .gain = image_sensor_gc13b0_gain,
    .ref = 750,
};

/*
 * IMX681: the gain code 0x0204 (bits 1:0) and 0x0205, the table of the
 * driver's imx681_again_lut by code, the code of the entry at or below it
 * off the table
 */
static uint32_t image_sensor_imx681_gain(ImageSensorState *s)
{
    static const struct {
        uint16_t code, gain;
    } lut[] = {
        { 0x000, 1024 }, { 0x023, 1060 }, { 0x045, 1097 }, { 0x065, 1136 },
        { 0x085, 1176 }, { 0x0a4, 1219 }, { 0x0c1, 1261 }, { 0x0dd, 1305 },
        { 0x0f8, 1351 }, { 0x113, 1399 }, { 0x12c, 1448 }, { 0x145, 1500 },
        { 0x15d, 1553 }, { 0x174, 1608 }, { 0x18a, 1664 }, { 0x1a0, 1724 },
        { 0x1b4, 1783 }, { 0x1c8, 1846 }, { 0x1dc, 1913 }, { 0x1ee, 1978 },
        { 0x200, 2048 }, { 0x212, 2122 }, { 0x223, 2198 }, { 0x233, 2274 },
        { 0x243, 2356 }, { 0x252, 2438 }, { 0x261, 2526 }, { 0x26f, 2614 },
        { 0x27c, 2702 }, { 0x28a, 2803 }, { 0x296, 2896 }, { 0x2a3, 3004 },
        { 0x2af, 3111 }, { 0x2ba, 3216 }, { 0x2c5, 3328 }, { 0x2d0, 3449 },
        { 0x2da, 3566 }, { 0x2e4, 3692 }, { 0x2ee, 3826 }, { 0x2f7, 3956 },
        { 0x300, 4096 }, { 0x309, 4245 }, { 0x312, 4405 }, { 0x31a, 4559 },
        { 0x322, 4723 }, { 0x329, 4877 }, { 0x331, 5065 }, { 0x338, 5242 },
        { 0x33e, 5405 }, { 0x345, 5607 }, { 0x34b, 5793 }, { 0x352, 6026 },
        { 0x358, 6241 }, { 0x35d, 6432 }, { 0x363, 6678 }, { 0x368, 6898 },
        { 0x36d, 7133 }, { 0x372, 7384 }, { 0x377, 7653 }, { 0x37c, 7943 },
        { 0x380, 8192 }, { 0x385, 8525 }, { 0x389, 8811 }, { 0x38d, 9118 },
        { 0x391, 9446 }, { 0x395, 9799 }, { 0x399, 10180 }, { 0x39c, 10485 },
        { 0x39f, 10810 }, { 0x3a3, 11275 }, { 0x3a6, 11650 }, { 0x3a9, 12052 },
        { 0x3ac, 12483 }, { 0x3af, 12945 }, { 0x3b2, 13443 }, { 0x3b4, 13797 },
        { 0x3b7, 14364 }, { 0x3b9, 14768 }, { 0x3bc, 15420 }, { 0x3be, 15887 },
        { 0x3c0, 16384 },
    };
    unsigned code = (s->regs[0x204] & 3) << 8 | s->regs[0x205], g = 1024;

    for (int i = 0; i < ARRAY_SIZE(lut) && lut[i].code <= code; i++) {
        g = lut[i].gain;
    }
    return g;
}

/*
 * The lines in 17 bits at 0x0229:0x022a:0x022b, held by the group hold
 * 0x0104 as the driver writes it (1 before the registers, 0 after);
 * ref is 45% of the 2227 lines of the 3840x2160 mode
 */
static const ImageSensorExposure image_sensor_imx681_exposure = {
    .hold = IMAGE_SENSOR_HOLD_GROUP, .hold_reg = 0x0104, .hold_open = 0x01,
    .hold_close = 0x00,
    .it = { { 0x0229, 0x01, 16 }, { 0x022a, 0xff, 8 }, { 0x022b, 0xff, 0 } },
    .gain = image_sensor_imx681_gain,
    .ref = 1000,
};

/*
 * SC431HAI (the PRJ007 to PRJ009 drivers): the coarse code at 0x3e08 (0x00,
 * then 0x80 1.54x, doubling at 0x81, 0x83, 0x87 and 0x8f) times the fine
 * gain at 0x3e09 over 0x20, which is its sc431hai_again_lut; the driver
 * doubles the lines it is given as the SC401AI's does, and writes no
 * group hold
 */
static uint32_t image_sensor_sc431hai_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t reg;
        uint16_t gain;
    } coarse[] = {
        { 0x00, 1024 }, { 0x80, 1577 }, { 0x81, 3154 }, { 0x83, 6308 },
        { 0x87, 12616 }, { 0x8f, 25231 },
    };
    uint32_t g = 1024;

    for (int i = 0; i < ARRAY_SIZE(coarse); i++) {
        if (coarse[i].reg == s->regs[0x3e08]) {
            g = coarse[i].gain;
        }
    }
    return (uint64_t)g * MAX(s->regs[0x3e09], 0x20) / 0x20;
}

static const ImageSensorExposure image_sensor_sc431hai_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 5,
    .gain = image_sensor_sc431hai_gain,
    .ref = 810,
};

/*
 * The highest gain code of the IMX335 and the IMX415: 72 dB, the IMX415's
 * datasheet's end of the range. The IMX335's driver stops at 209, and what
 * either does with a higher code is not confirmed on silicon
 */
#define IMX_GAIN_MAX    240

/*
 * IMX335 (the SigmaStar Infinity6C driver): the gain code at 0x30e9 bits
 * 2:0 and 0x30e8 in 0.3 dB steps; a shutter, the lines being VMAX at
 * 0x3031:0x3030 less SHR0 at 0x305a:0x3059:0x3058, held by REGHOLD 0x3001
 * as the IMX307's. VMAX's bits 19:16 at 0x3032 are 0 in the driver's
 * modes. ref is 45% of the 4950 lines of the 25 fps mode
 */
static uint32_t image_sensor_imx335_gain(ImageSensorState *s)
{
    uint32_t code = (s->regs[0x30e9] & 7) << 8 | s->regs[0x30e8];

    return lround(1024 * pow(10, MIN(code, IMX_GAIN_MAX) * 0.3 / 20));
}

static const ImageSensorExposure image_sensor_imx335_exposure = {
    .hold = IMAGE_SENSOR_HOLD_GROUP, .hold_reg = 0x3001, .hold_open = 0x01,
    .hold_close = 0x00,
    .it = { { 0x3058, 0xff, 0 }, { 0x3059, 0xff, 8 }, { 0x305a, 0x0f, 16 } },
    .gain = image_sensor_imx335_gain,
    .ref = 2200,                /* not confirmed on silicon */
    .vts = { 0x3031, 0x3030 },
};

/*
 * IMX415 (the SigmaStar Infinity6C driver): GAIN_PCG_0, 0x3091 bit 0 and
 * 0x3090, in 0.3 dB steps; a shutter, the lines being VMAX at
 * 0x3025:0x3024 less SHR0 at 0x3052:0x3051:0x3050, held by REGHOLD 0x3001.
 * VMAX's bits 19:16 at 0x3026 are 0 in the driver's modes. ref is 45% of
 * the 2250 lines of the 30 fps mode
 */
static uint32_t image_sensor_imx415_gain(ImageSensorState *s)
{
    uint32_t code = (s->regs[0x3091] & 1) << 8 | s->regs[0x3090];

    return lround(1024 * pow(10, MIN(code, IMX_GAIN_MAX) * 0.3 / 20));
}

static const ImageSensorExposure image_sensor_imx415_exposure = {
    .hold = IMAGE_SENSOR_HOLD_GROUP, .hold_reg = 0x3001, .hold_open = 0x01,
    .hold_close = 0x00,
    .it = { { 0x3050, 0xff, 0 }, { 0x3051, 0xff, 8 }, { 0x3052, 0x0f, 16 } },
    .gain = image_sensor_imx415_gain,
    .ref = 1000,                /* not confirmed on silicon */
    .vts = { 0x3025, 0x3024 },
};

/*
 * SC438HAI (the SigmaStar Infinity6C driver): the analog coarse code at
 * 0x3e08 (0x00 1x, 0x01 2x, 0x80 2.53x, doubling at 0x81, 0x83, 0x87 and
 * 0x8f) times the fine gain at 0x3e09 over 0x20, times the digital gain:
 * 0x3e06 bits 2:0, ones from the bottom, each doubling, and 0x3e07 over
 * 0x80. The lines are whole, in bits 19:4 of 0x3e00:0x3e01:0x3e02, with
 * no group hold. ref is 45% of the 1600 lines of the 30 fps mode
 */
static uint32_t image_sensor_sc438hai_gain(ImageSensorState *s)
{
    static const struct {
        uint8_t reg;
        uint16_t gain;
    } coarse[] = {
        { 0x00, 1024 }, { 0x01, 2048 }, { 0x80, 2591 }, { 0x81, 5181 },
        { 0x83, 10362 }, { 0x87, 20725 }, { 0x8f, 41451 },
    };
    uint64_t g = 1024;

    for (int i = 0; i < ARRAY_SIZE(coarse); i++) {
        if (coarse[i].reg == s->regs[0x3e08]) {
            g = coarse[i].gain;
        }
    }
    g = g * MAX(s->regs[0x3e09], 0x20) / 0x20;
    g <<= ctz32(~extract32(s->regs[0x3e06], 0, 3));
    return g * MAX(s->regs[0x3e07], 0x80) / 0x80;
}

static const ImageSensorExposure image_sensor_sc438hai_exposure = {
    .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 }, { 0x3e02, 0xf0, 0 } },
    .frac_bits = 4,
    .gain = image_sensor_sc438hai_gain,
    .ref = 720,                 /* not confirmed on silicon */
};

/*
 * A two-exposure (DOL) WDR mode: on while @mode reads @on, which a write
 * of @reset_val to @reset (the part's soft reset) clears; each exposure's
 * integration time in lines, (high & 0x3f) << 8 | low
 */
typedef struct ImageSensorWdr {
    uint16_t mode;
    uint8_t on;
    uint16_t reset;
    uint8_t reset_val;
    uint16_t it_long[2], it_short[2];
} ImageSensorWdr;

/* GC4653 and GC5603: what the DOL table alone writes, 0x0107 */
static const ImageSensorWdr image_sensor_gc_wdr = {
    .mode = 0x0107, .on = 0x89, .reset = 0x03fe, .reset_val = 0xf0,
    .it_long = { 0x0202, 0x0203 }, .it_short = { 0x0200, 0x0201 },
};

#define IMAGE_SENSOR_RAW_POINTS 10

/* A grey's raw R/G and B/G, 1/1024ths, at image_sensor_raw_kelvin[] */
struct ImageSensorRaw {
    uint16_t r[IMAGE_SENSOR_RAW_POINTS];
    uint16_t b[IMAGE_SENSOR_RAW_POINTS];
};

#include "image-sensor-raw.c.inc"

/*
 * What sets a sensor's line rate, from the registers a driver writes: the
 * pixel clock over the line length (HTS), which is lines a second whatever
 * the frame length does. A mode is told by the registers that fix the pixel
 * clock (@sig, in the PLL's block), and the rate is its own scaled by the
 * line length written against the one it was taken at: the product of the
 * two is the pixel clock in the line length's units. A mode that does not
 * write the line length (@hts 0) keeps its rate. Where no mode matches, the
 * model's fixed rate stands.
 */
#define IMAGE_SENSOR_LINE_SIG 9

/* The frame rate where no "fps" is given and no registers settle one */
#define IMAGE_SENSOR_FPS 30

typedef struct ImageSensorLineMode {
    ImageSensorRawPart part;    /* only this part's driver; NONE: any */
    uint32_t hts;
    uint32_t rate;              /* lines a second at that line length */
    uint8_t sig[IMAGE_SENSOR_LINE_SIG];
    /* whatever the signature registers read: the row for the rest */
    bool any_sig;
    /*
     * The lines a second the frame length's registers count, where the
     * rate above (a load's, the driver's lines x fps) is not it; 0: it
     */
    uint32_t frame_rate;
    /*
     * The frame rate the mode runs at the most, from its driver's table:
     * the registers give no more than that. 0: 30, a row not checked for
     * the rates above it (an "fps" given still limits the rate)
     */
    uint16_t max_fps;
} ImageSensorLineMode;

typedef struct ImageSensorLineTime {
    uint16_t hts[2];            /* the line length's registers, high first */
    uint16_t vts[2];            /* the frame length's, 0: not modelled */
    uint8_t vts_mul;            /* lines to a count of it, 0: 1 */
    /*
     * A write of via[i][1] lands in the register that via[i][0] holds, for
     * a part whose driver writes the frame length through an index and a
     * data register
     */
    uint16_t via[2][2];
    uint16_t sig[IMAGE_SENSOR_LINE_SIG];
    unsigned nsig;
    const ImageSensorLineMode *modes;
    unsigned n;
} ImageSensorLineTime;

typedef struct ImageSensorFlipRow ImageSensorFlipRow;

struct ImageSensorModel {
    const char *name;
    uint8_t addr;               /* the 7-bit I2C address it answers */
    uint8_t reg_bytes;          /* register address width */
    uint8_t page_reg;           /* a banked part's page select, else 0 */
    struct {
        uint16_t reg;
        uint8_t val;
    } id[4];
    uint16_t stream_reg;        /* frames flow while these bits are set */
    uint8_t stream_mask;        /* 0: the part always streams */
    bool stream_standby;        /* standby bits: frames flow while clear */
    const ImageSensorExposure *exposure;
    const ImageSensorWdr *wdr;
    /*
     * The line rate where the registers the guest has written give none
     * (line_time below): the mode the T31 driver starts in, the lines of
     * its frame (sensor_attr.total_height) at its nominal rate, from which
     * the line rate follows. A lower frame rate stretches the blanking and
     * leaves it; 0: the driver's mode is not known here.
     */
    uint16_t lines;
    uint8_t lines_fps;
    /*
     * The same for the T21's, T23's, Apical cores' (T30), T40's and T41's
     * drivers, whose mode can differ from the T31's or which have none here;
     * lines 0: the T31's
     */
    struct {
        uint16_t lines;
        uint8_t fps;
    } t21, t23, t31, apical, t40, t41;
    /* the line rate the guest's registers give, over the fixed one above */
    const ImageSensorLineTime *line_time;
    ImageSensorBayer bayer;     /* the drivers' mbus_code, unflipped */
    uint8_t drv_bayer;          /* +1: what the driver says, if not that */
    uint8_t alt_bayer;          /* +1: a second order the driver says */
    /*
     * The media bus code the drivers give for the flip registers' values;
     * one row for each driver that differs
     */
    const ImageSensorFlipRow *flip;
    unsigned nflip;
};

#include "image-sensor-line.c.inc"

/*
 * A flip or mirror register's value and the media bus code the drivers give
 * it (what their set_vflip, set_hvflip say, read from the 3.10 and 4.4
 * sources): @reg (with the page in bits 15:8) under @mask has @val[i] where
 * the driver says @code[i]. A part written through a pair of registers
 * (the address, then the data) has them in @via.
 */
struct ImageSensorFlipRow {
    uint16_t reg;
    uint8_t mask;
    uint8_t via[2];
    uint8_t n;
    uint8_t val[4];
    ImageSensorBayer code[4];
};

#define B_RGGB IMAGE_SENSOR_RGGB
#define B_BGGR IMAGE_SENSOR_BGGR
#define B_GRBG IMAGE_SENSOR_GRBG
#define B_GBRG IMAGE_SENSOR_GBRG

/*
 * jxf37 (T31, T41) and jxh62 (T23, T31): the vertical flip is bit 4 of 0x12,
 * written through the group registers. (A T41's jxf37 says BGGR for a
 * flip and mirror both, which writes the same bit: not told apart here.)
 */
static const ImageSensorFlipRow image_sensor_flip_jxf37[] = {
    { 0x12, 0x10, { 0xc0, 0xc1 }, 2, { 0x00, 0x10 }, { B_BGGR, B_GRBG } },
};
static const ImageSensorFlipRow image_sensor_flip_jxh62[] = {
    { 0x12, 0x10, { 0xc4, 0xc5 }, 2, { 0x00, 0x10 }, { B_BGGR, B_GRBG } },
};

/*
 * os02g10 (T23, T31) and os03b10 (T31): bits 1:0 of 0x3f on page 1. The 3.10
 * drivers of the os02g10 and the 4.4 ones name the same values differently.
 */
static const ImageSensorFlipRow image_sensor_flip_os02g10[] = {
    /* 3.10: 1 BGGR, 0 GBRG, 3 GRBG, 2 RGGB */
    { 0x13f, 0x03, { 0 }, 4, { 1, 0, 3, 2 },
      { B_BGGR, B_GBRG, B_GRBG, B_RGGB } },
    /* 4.4: 1 GBRG, 0 BGGR, 3 RGGB, 2 GRBG */
    { 0x13f, 0x03, { 0 }, 4, { 1, 0, 3, 2 },
      { B_GBRG, B_BGGR, B_RGGB, B_GRBG } },
};
static const ImageSensorFlipRow image_sensor_flip_os03b10[] = {
    { 0x13f, 0x03, { 0 }, 4, { 1, 0, 3, 2 },
      { B_GBRG, B_BGGR, B_RGGB, B_GRBG } },
};

/* os02n10 (T23): bits 1:0 of 0x12 on page 1 */
static const ImageSensorFlipRow image_sensor_flip_os02n10[] = {
    { 0x112, 0x03, { 0 }, 4, { 0, 2, 1, 3 },
      { B_BGGR, B_GBRG, B_RGGB, B_GRBG } },
};

/*
 * jxf22 (T30) and jxf23 (the 7.x T30 driver): the vertical flip is bit 4 of
 * 0x12 (the other trees' drivers leave the code alone); ov2735b (T21, T30):
 * bit 1 of 0x3f on page 1; gc2023 (T30): bit 1 of 0x17 on page 0
 */
static const ImageSensorFlipRow image_sensor_flip_jxf22[] = {
    { 0x12, 0x10, { 0 }, 2, { 0x00, 0x10 }, { B_BGGR, B_GRBG } },
};
static const ImageSensorFlipRow image_sensor_flip_ov2735b[] = {
    { 0x13f, 0x02, { 0 }, 2, { 0x00, 0x02 }, { B_BGGR, B_GRBG } },
};
static const ImageSensorFlipRow image_sensor_flip_gc2023[] = {
    { 0x17, 0x02, { 0 }, 2, { 0x00, 0x02 }, { B_RGGB, B_GBRG } },
};

/* cv2003 (T41) bits 1:0 of 0x3028; cv8001 (T41) of 0x3034 */
static const ImageSensorFlipRow image_sensor_flip_cv2003[] = {
    { 0x3028, 0x03, { 0 }, 4, { 0, 1, 2, 3 },
      { B_RGGB, B_GRBG, B_GBRG, B_BGGR } },
};
static const ImageSensorFlipRow image_sensor_flip_cv8001[] = {
    { 0x3034, 0x03, { 0 }, 4, { 0, 1, 2, 3 },
      { B_RGGB, B_GRBG, B_GBRG, B_BGGR } },
};

static const ImageSensorModel image_sensor_models[] = {
    { "jxh42",   0x30, 1, 0,     { { 0x0a, 0xa0 }, { 0x0b, 0x42 },
                                   { 0x09, 0x81 } },
      0x12, 0x40, true, .exposure = &image_sensor_jxh62_exposure,
      .line_time = &image_sensor_jxh42_line,
      .bayer = IMAGE_SENSOR_GBRG },
    { "jxf22",   0x40, 1, 0,     { { 0x0a, 0x0f }, { 0x0b, 0x22 } },
      .exposure = &image_sensor_soi_exposure,
      .line_time = &image_sensor_jxf22_line,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_jxf22,
      .nflip = ARRAY_SIZE(image_sensor_flip_jxf22) },
    { "sc2232h", 0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x07 },
                                   { 0x3109, 0x01 } },
      0x0100, 0x01,
      .t21 = { 1500, 25 },
      .line_time = &image_sensor_sc2232h_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc2336",  0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x3a } },
      0x0100, 0x01, .exposure = &image_sensor_sc2336_exposure,
      .lines = 1440, .lines_fps = 25,
      .line_time = &image_sensor_sc2336_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc4236",  0x30, 2, 0,     { { 0x3107, 0x32 }, { 0x3108, 0x35 } },
      0x0100, 0x01, .exposure = &image_sensor_sc4236_exposure,
      .lines = 1920, .lines_fps = 25,
      .apical = { 1920, 25 },
      .line_time = &image_sensor_sc4236_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "gc2053",  0x37, 1, 0xfe,  { { 0xf0, 0x20 }, { 0xf1, 0x53 } },
      .exposure = &image_sensor_gc2053_exposure,
      .lines = 1418, .lines_fps = 30,
      .t21 = { 1350, 25 },
      .line_time = &image_sensor_gc2053_line },
    /* the T41 driver reads 0x3003 and 0x3002, the T32 one 0x3011 and 0x3138 */
    { "cv2003",  0x35, 2, 0,     { { 0x3002, 0x04 }, { 0x3003, 0x20 },
                                   { 0x3011, 0x20 }, { 0x3138, 0x03 } },
      0x3000, 0x01, true, .exposure = &image_sensor_cv2003_exposure,
      .flip = image_sensor_flip_cv2003,
      .nflip = ARRAY_SIZE(image_sensor_flip_cv2003) },
    /* the T33 SDK's driver reads 0x3003, then 0x3002 */
    { "cv2005",  0x35, 2, 0,     { { 0x3003, 0x20 }, { 0x3002, 0x05 } },
      0x3000, 0x01, true, .exposure = &image_sensor_cv2005_exposure,
      .lines = 3624, .lines_fps = 15,
      .line_time = &image_sensor_cv2005_line },
    /* 0x3003 is the high byte: the T32, T40 and T41 drivers agree */
    { "cv8001",  0x35, 2, 0,     { { 0x3002, 0x01 }, { 0x3003, 0x80 } },
      0x3000, 0x01, true,
      .line_time = &image_sensor_cv8001_line,
      .flip = image_sensor_flip_cv8001,
      .nflip = ARRAY_SIZE(image_sensor_flip_cv8001) },
    { "imx307",  0x1a, 2, 0,     { { 0x3008, 0xa0 }, { 0x301e, 0xb2 } },
      0x3000, 0x01, true,
      .lines = 1125, .lines_fps = 30,
      .exposure = &image_sensor_imx307_exposure,
      .line_time = &image_sensor_imx307_line },
    { "gc4023",  0x29, 2, 0,     { { 0x03f0, 0x40 }, { 0x03f1, 0x23 } },
      .lines = 1500, .lines_fps = 30,
      .t41 = { 1875, 20 },
      .exposure = &image_sensor_gc4023_exposure,
      .line_time = &image_sensor_gc4023_line },
    /*
     * BGGR: the T41 driver starts it flipped (shvflip 1) and says GRBG, the
     * T32's and T33's say BGGR
     */
    { "gc5613",  0x31, 2, 0,     { { 0x03f0, 0x56 }, { 0x03f1, 0x03 } },
      0x0100, 0x01,
      .t41 = { 1750, 30 },
      .line_time = &image_sensor_gc5613_line,
      .bayer = IMAGE_SENSOR_BGGR, .drv_bayer = IMAGE_SENSOR_GRBG + 1,
      .alt_bayer = IMAGE_SENSOR_BGGR + 1 },
    /* gc2063 and gc4663 answer as gc2053 and gc4653 do */
    { "gc2023",  0x37, 1, 0xfe,  { { 0xf0, 0x20 }, { 0xf1, 0x23 } },
      0xf2, 0x0f,
      .flip = image_sensor_flip_gc2023,
      .nflip = ARRAY_SIZE(image_sensor_flip_gc2023) },
    { "gc2063",  0x37, 1, 0xfe,  { { 0xf0, 0x20 }, { 0xf1, 0x53 } },
      .exposure = &image_sensor_gc2053_exposure,
      .lines = 1418, .lines_fps = 30 },
    { "gc1084",  0x37, 2, 0,     { { 0x03f0, 0x10 }, { 0x03f1, 0x84 } },
      .lines = 750, .lines_fps = 30,
      .bayer = IMAGE_SENSOR_GRBG },
    /* the drivers stream with 0x023e = 0x99 and stop with 0x00 */
    { "gc2083",  0x37, 2, 0,     { { 0x03f0, 0x20 }, { 0x03f1, 0x83 } },
      0x023e, 0x80, .exposure = &image_sensor_gc2083_exposure,
      .lines = 1350, .lines_fps = 25 },
    { "gc3003a", 0x37, 2, 0,     { { 0x03f0, 0x30 }, { 0x03f1, 0x03 },
                                   { 0x036a, 0x10 } },
      .t23 = { 1340, 30 } },
    { "gc4653",  0x29, 2, 0,     { { 0x03f0, 0x46 }, { 0x03f1, 0x53 } },
      .wdr = &image_sensor_gc_wdr,
      .exposure = &image_sensor_gc4653_exposure,
      .lines = 1800, .lines_fps = 30,
      .t23 = { 1800, 25 },
      .t31 = { 1600, 30 },
      .t40 = { 1920, 25 },
      .t41 = { 1920, 25 },
      .line_time = &image_sensor_gc4653_line,
      .bayer = IMAGE_SENSOR_GRBG },
    { "gc4663",  0x29, 2, 0,     { { 0x03f0, 0x46 }, { 0x03f1, 0x53 } },
      .exposure = &image_sensor_gc4653_exposure,
      .bayer = IMAGE_SENSOR_GRBG },
    /*
     * gc5603 answers as gc5613 does; GRBG as the T31, T40 and T41 drivers
     * give it, the T41's BGGR in its 2960x1666 and 40 fps modes, which the
     * model does not tell: both count, and the T32's BGGR
     */
    { "gc5603",  0x31, 2, 0,     { { 0x03f0, 0x56 }, { 0x03f1, 0x03 } },
      .wdr = &image_sensor_gc_wdr,
      .t41 = { 1750, 30 },
      .line_time = &image_sensor_gc5603_line,
      .bayer = IMAGE_SENSOR_GRBG, .alt_bayer = IMAGE_SENSOR_BGGR + 1 },
    /*
     * 0x3008 reads its reset value, as an imx307 does: older sinfo tables
     * see one
     */
    { "imx327",  0x1a, 2, 0,     { { 0x3008, 0xa0 }, { 0x301e, 0xb2 },
                                   { 0x301f, 0x01 } },
      0x3000, 0x01, true, .exposure = &image_sensor_imx307_exposure,
      .t23 = { 2781, 25 } },
    { "jxf23",   0x40, 1, 0,     { { 0x0a, 0x0f }, { 0x0b, 0x23 } },
      .exposure = &image_sensor_soi_exposure,
      .lines = 1350, .lines_fps = 25,
      .line_time = &image_sensor_jxf23_line,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_jxf22,
      .nflip = ARRAY_SIZE(image_sensor_flip_jxf22) },
    { "jxf28",   0x40, 1, 0,     { { 0x0a, 0x0f }, { 0x0b, 0x28 } },
      .bayer = IMAGE_SENSOR_BGGR },
    { "jxf37",   0x40, 1, 0,     { { 0x0a, 0x0f }, { 0x0b, 0x37 } },
      .exposure = &image_sensor_soi_exposure,
      .lines = 1350, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_jxf37_line,
      .flip = image_sensor_flip_jxf37,
      .nflip = ARRAY_SIZE(image_sensor_flip_jxf37) },
    { "jxh62",   0x30, 1, 0,     { { 0x0a, 0xa0 }, { 0x0b, 0x62 } },
      0x12, 0x40, true,
      .lines = 900, .lines_fps = 25,
      .exposure = &image_sensor_jxh62_exposure,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_jxh62,
      .nflip = ARRAY_SIZE(image_sensor_flip_jxh62) },
    { "jxh63p",  0x40, 1, 0,     { { 0x0a, 0x08 }, { 0x0b, 0x48 } },
      .exposure = &image_sensor_jxh63p_exposure,
      .line_time = &image_sensor_jxh63p_line,
      .t23 = { 3000, 30 },
      .bayer = IMAGE_SENSOR_BGGR },
    { "jxk04",   0x40, 1, 0,     { { 0x0a, 0x04 }, { 0x0b, 0x04 } },
      0x12, 0x40, true,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_jxk04_line },
    { "jxq03",   0x40, 1, 0,     { { 0x0a, 0x05 }, { 0x0b, 0x07 } },
      .lines = 1600, .lines_fps = 25,
      .exposure = &image_sensor_jxq03_exposure,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_jxq03_line },
    { "jxq03p",  0x40, 1, 0,     { { 0x0a, 0x08 }, { 0x0b, 0x43 } },
      .exposure = &image_sensor_jxq03_exposure,
      .lines = 1600, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_jxq03p_line },
    { "mis2008", 0x30, 2, 0,     { { 0x3000, 0x20 }, { 0x3001, 0x08 } },
      .lines = 1350, .lines_fps = 25,
      .line_time = &image_sensor_mis2008_line,
      .bayer = IMAGE_SENSOR_GRBG },
    { "mis20c1", 0x30, 2, 0,     { { 0x3000, 0x20 }, { 0x3001, 0xc1 } },
      .exposure = &image_sensor_mis20c1_exposure,
      .bayer = IMAGE_SENSOR_GRBG },
    /* the T32 drivers check 0x05 as well */
    { "os02b10", 0x3c, 1, 0xfd,  { { 0x02, 0x23 }, { 0x03, 0x08 } },
      .exposure = &image_sensor_os02b10_exposure,
      .t21 = { 1361, 25 },
      .bayer = IMAGE_SENSOR_BGGR },
    /* BGGR but for one T31 mode's GBRG */
    { "os02g10", 0x3c, 1, 0xfd,  { { 0x02, 0x56 }, { 0x03, 0x02 },
                                   { 0x04, 0x47 } },
      .exposure = &image_sensor_os02g10_exposure,
      .lines = 1330, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_os02g10,
      .nflip = ARRAY_SIZE(image_sensor_flip_os02g10) },
    { "os02n10", 0x3c, 1, 0xfd,  { { 0x02, 0x53 }, { 0x03, 0x02 },
                                   { 0x04, 0x4e }, { 0x05, 0x10 } },
      .t23 = { 1109, 30 },
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_os02n10,
      .nflip = ARRAY_SIZE(image_sensor_flip_os02n10) },
    { "os03b10", 0x3c, 1, 0xfd,  { { 0x02, 0x53 }, { 0x03, 0x03 },
                                   { 0x04, 0x42 } },
      .exposure = &image_sensor_os03b10_exposure,
      .lines = 1590, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_os03b10,
      .nflip = ARRAY_SIZE(image_sensor_flip_os03b10) },
    { "os04d10", 0x3c, 1, 0xfd,  { { 0x02, 0x53 }, { 0x03, 0x04 },
                                   { 0x04, 0x44 }, { 0x05, 0x10 } },
      .bayer = IMAGE_SENSOR_BGGR },
    { "os05a10", 0x36, 2, 0,     { { 0x300a, 0x53 }, { 0x300b, 0x05 },
                                   { 0x300c, 0x41 } },
      0x0100, 0x01,
      .line_time = &image_sensor_os05a10_line,
      /* the T30 driver's vertical flip says GRBG whatever the flip */
      .bayer = IMAGE_SENSOR_BGGR, .alt_bayer = IMAGE_SENSOR_GRBG + 1 },
    { "os08a10", 0x36, 2, 0,     { { 0x300a, 0x53 }, { 0x300b, 0x08 },
                                   { 0x300c, 0x41 } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR },
    { "os08c10", 0x36, 2, 0,     { { 0x300a, 0x53 }, { 0x300b, 0x08 },
                                   { 0x300c, 0x43 } },
      0x0100, 0x01, .exposure = &image_sensor_os08c10_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "ov2710",  0x36, 2, 0,     { { 0x300a, 0x27 }, { 0x300b, 0x10 } },
      0x4202, 0x0f, true,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_ov2710_line },
    /* 0x04 is the revision, which the driver takes as 0x06 or 0x07 */
    { "ov2735b", 0x3c, 1, 0xfd,  { { 0x02, 0x27 }, { 0x03, 0x35 },
                                   { 0x04, 0x07 } },
      0x36, 0x01, true, .exposure = &image_sensor_ov2735b_exposure,
      .t21 = { 1595, 25 }, .line_time = &image_sensor_ov2735b_line,
      .bayer = IMAGE_SENSOR_BGGR,
      .flip = image_sensor_flip_ov2735b,
      .nflip = ARRAY_SIZE(image_sensor_flip_ov2735b) },
    { "ov9712",  0x30, 1, 0,     { { 0x0a, 0x97 }, { 0x0b, 0x11 } },
      0x09, 0x10, true, .line_time = &image_sensor_ov9712_line,
      .bayer = IMAGE_SENSOR_BGGR },
    /* 0x380e: the frame length's high byte the T23 and T31 tables leave */
    { "ov9732",  0x36, 2, 0,     { { 0x300a, 0x97 }, { 0x300b, 0x32 },
                                   { 0x380e, 0x03 } },
      0x0100, 0x01,
      .t23 = { 974, 25 },
      .line_time = &image_sensor_ov9732_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "ov9750",  0x36, 2, 0,     { { 0x300b, 0x97 }, { 0x300c, 0x50 } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR },
    { "ps5250",  0x48, 1, 0xef,  { { 0x00, 0x52 }, { 0x01, 0x50 } },
      .exposure = &image_sensor_ps5250_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "ps5260",  0x48, 1, 0xef,  { { 0x00, 0x52 }, { 0x01, 0x60 } },
      .exposure = &image_sensor_ps5260_exposure,
      .t21 = { 1125, 15 },
      .t23 = { 1125, 15 },
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc1235",  0x30, 2, 0,     { { 0x3107, 0x12 }, { 0x3108, 0x35 } },
      0x0100, 0x01, .exposure = &image_sensor_sc1235_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc1a4t",  0x30, 2, 0,     { { 0x3107, 0xda }, { 0x3108, 0x4d } },
      0x0100, 0x01,
      .t23 = { 3000, 15 },
      .exposure = &image_sensor_sc1a4t_exposure,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc1a4t_line },
    { "sc2135",  0x30, 2, 0,     { { 0x3107, 0x21 }, { 0x3108, 0x35 } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc2232",  0x30, 2, 0,     { { 0x3107, 0x22 }, { 0x3108, 0x32 },
                                   { 0x3109, 0x01 } },
      0x0100, 0x01,
      .t21 = { 1500, 25 },
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc2232_line },
    { "sc2235",  0x30, 2, 0,     { { 0x3107, 0x22 }, { 0x3108, 0x35 } },
      0x0100, 0x01,
      .t21 = { 1350, 25 },
      .t23 = { 1440, 25 },
      .exposure = &image_sensor_sc2235_exposure,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc2235_line },
    { "sc223a",  0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x3e } },
      0x0100, 0x01, .exposure = &image_sensor_sc223a_exposure,
      .lines = 1440, .lines_fps = 25,
      .t23 = { 1440, 30 },
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc223a_line },
    { "sc2300",  0x30, 2, 0,     { { 0x3107, 0x23 }, { 0x3108, 0x00 } },
      0x0100, 0x01, .exposure = &image_sensor_sc2300_exposure,
      .t21 = { 2250, 25 },
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc231hai", 0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x6a } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc2310",  0x30, 2, 0,     { { 0x3107, 0x23 }, { 0x3108, 0x11 } },
      0x0100, 0x01,
      .t23 = { 1125, 30 },
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc2310_line },
    { "sc2331",  0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x5c } },
      0x0100, 0x01, .exposure = &image_sensor_sc2331_exposure,
      .t23 = { 1130, 30 },
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc2331_line },
    { "sc2332",  0x30, 2, 0,     { { 0x3107, 0xcb }, { 0x3108, 0x17 } },
      0x0100, 0x01,
      .lines = 1350, .lines_fps = 25,
      .exposure = &image_sensor_sc3235_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc2336p", 0x30, 2, 0,     { { 0x3107, 0x9b }, { 0x3108, 0x3a } },
      0x0100, 0x01, .exposure = &image_sensor_sc2336_exposure,
      .lines = 2400, .lines_fps = 15,
      .line_time = &image_sensor_sc2336p_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc301iot", 0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x40 } },
      0x0100, 0x01, .exposure = &image_sensor_sc301iot_exposure,
      .lines = 1920, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc301iot_line },
    { "sc3235",  0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x05 } },
      0x0100, 0x01,
      .lines = 1620, .lines_fps = 25,
      .exposure = &image_sensor_sc3235_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc3332",  0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x44 } },
      0x0100, 0x01, .exposure = &image_sensor_sc3332_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc3335",  0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x1a } },
      0x0100, 0x01,
      .lines = 1632, .lines_fps = 25,
      .t23 = { 1620, 25 },
      .line_time = &image_sensor_sc3335_line,
      .exposure = &image_sensor_sc3335_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    /* sc3338 answers as sc3336 does */
    { "sc3336",  0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x41 } },
      0x0100, 0x01,
      .lines = 1632, .lines_fps = 25,
      .line_time = &image_sensor_sc3336_line,
      .exposure = &image_sensor_sc3336_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc3338",  0x30, 2, 0,     { { 0x3107, 0xcc }, { 0x3108, 0x41 } },
      0x0100, 0x01,
      .lines = 1632, .lines_fps = 25,
      .t41 = { 1350, 30 },
      .exposure = &image_sensor_sc3336_exposure,
      .line_time = &image_sensor_sc3338_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc401ai", 0x30, 2, 0,     { { 0x3107, 0xcd }, { 0x3108, 0x2e } },
      0x0100, 0x01, .exposure = &image_sensor_sc401ai_exposure,
      .lines = 1800, .lines_fps = 25,
      .line_time = &image_sensor_sc401ai_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc4336",  0x30, 2, 0,     { { 0x3107, 0xdc }, { 0x3108, 0x42 } },
      0x0100, 0x01,
      .lines = 1500, .lines_fps = 30,
      .exposure = &image_sensor_sc4336_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc4336p", 0x30, 2, 0,     { { 0x3107, 0x9c }, { 0x3108, 0x42 } },
      0x0100, 0x01,
      .lines = 1500, .lines_fps = 30,
      .t41 = { 1535, 30 },
      .exposure = &image_sensor_sc4336_exposure,
      .line_time = &image_sensor_sc4336p_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc500ai", 0x30, 2, 0,     { { 0x3107, 0xce }, { 0x3108, 0x1f } },
      0x0100, 0x01,
      .lines = 1980, .lines_fps = 25,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc5235",  0x30, 2, 0,     { { 0x3107, 0x52 }, { 0x3108, 0x35 } },
      0x0100, 0x01, .exposure = &image_sensor_sc5235_exposure,
      .t23 = { 2666, 15 },
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc5235_line },
    { "sc5336",  0x30, 2, 0,     { { 0x3107, 0xce }, { 0x3108, 0x50 } },
      0x0100, 0x01, .exposure = &image_sensor_sc5336_exposure,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc8238",  0x30, 2, 0,     { { 0x3107, 0x82 }, { 0x3108, 0x35 } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc830ai", 0x30, 2, 0,     { { 0x3107, 0xc1 }, { 0x3108, 0x43 } },
      0x0100, 0x01,
      .line_time = &image_sensor_sc830ai_line,
      .bayer = IMAGE_SENSOR_BGGR },
    { "sc835hai", 0x30, 2, 0,     { { 0x3107, 0xc1 }, { 0x3108, 0x70 } },
      0x0100, 0x01,
      .bayer = IMAGE_SENSOR_BGGR,
      .line_time = &image_sensor_sc835hai_line },
    /*
     * The CW080's sensors, from the SDK 2.1.0 PRJ010 drivers' tables. The
     * first mode of each is the unwritten default; none has an AWB table
     * of its own (no tuning file for the part in the SDK), the ISP's
     * default stands.
     */
    /*
     * 0x03f0, 0x03f1, 0x03f2 = 0x86, 0x13, 0x23; SRGGB10 in every mode. The
     * SigmaStar Infinity6C's GC8613 driver reads 0x03f0 and 0x03f2 and
     * writes the same registers: it runs on this model
     */
    { "gc8613a", 0x31, 2, 0,     { { 0x03f0, 0x86 }, { 0x03f1, 0x13 },
                                   { 0x03f2, 0x23 } },
      0x0100, 0x01,
      .exposure = &image_sensor_gc8613a_exposure,
      .lines = 2250, .lines_fps = 20,
      .line_time = &image_sensor_gc8613a_line,
      .bayer = IMAGE_SENSOR_RGGB },
    /* 0x4a in the driver (cbus_device); SGBRG10 */
    { "gc13b0",  0x4a, 2, 0,     { { 0x03f0, 0x13 }, { 0x03f1, 0xb0 } },
      0x0100, 0x01,
      .exposure = &image_sensor_gc13b0_exposure,
      .lines = 3340, .lines_fps = 15,
      .line_time = &image_sensor_gc13b0_line,
      /* the CW080's is GBRG, its 3.10 and 4.4 T32 drivers say GRBG */
      .bayer = IMAGE_SENSOR_GBRG, .alt_bayer = IMAGE_SENSOR_GRBG + 1 },
    /* 0x10 is the 0x20 of the driver's header, as Sony writes it */
    { "imx681",  0x10, 2, 0,     { { 0x0016, 0x06 }, { 0x0017, 0x81 } },
      0x0100, 0x01,
      .exposure = &image_sensor_imx681_exposure,
      .lines = 2227, .lines_fps = 30,
      .line_time = &image_sensor_imx681_line,
      .bayer = IMAGE_SENSOR_RGGB },
    /* 0x3107, 0x3108 = 0xcd, 0x6b of the PRJ009 driver; SBGGR10 */
    { "sc431hai", 0x30, 2, 0,    { { 0x3107, 0xcd }, { 0x3108, 0x6b } },
      0x0100, 0x01,
      .exposure = &image_sensor_sc431hai_exposure,
      .lines = 1800, .lines_fps = 25,
      .line_time = &image_sensor_sc431hai_line,
      .bayer = IMAGE_SENSOR_BGGR },
    /*
     * The SigmaStar Infinity6C boards' sensors, as their SigmaStar drivers
     * run them. The first mode of each is the driver's 30 fps one, or its
     * 25 fps one where it has none.
     */
    /*
     * The driver reads no ID: its table (0x3003, 0x3033 = 0x00) is never
     * compared. Standby at 0x3000; RGGB
     */
    { "imx335",  0x1a, 2, 0,     { { 0x3003, 0x00 }, { 0x3033, 0x00 } },
      0x3000, 0x01, true,
      .exposure = &image_sensor_imx335_exposure,
      .lines = 4950, .lines_fps = 25,
      .line_time = &image_sensor_imx335_line,
      .bayer = IMAGE_SENSOR_RGGB },
    /*
     * The driver reads 0x3f12 and 0x3f13 and does not compare them (its
     * table has 0x14, 0x75); STANDBY 0x3000 and XMSTA 0x3002 are 1 after
     * reset. GBRG
     */
    { "imx415",  0x1a, 2, 0,     { { 0x3f12, 0x14 }, { 0x3f13, 0x75 },
                                   { 0x3000, 0x01 }, { 0x3002, 0x01 } },
      0x3000, 0x01, true,
      .exposure = &image_sensor_imx415_exposure,
      .lines = 2250, .lines_fps = 30,
      .line_time = &image_sensor_imx415_line,
      .bayer = IMAGE_SENSOR_GBRG },
    /*
     * 0x3107, 0x3108 = 0xce, 0x78; 0x8037 reads 0x0f for the vendor's own
     * module, which checks it before its table. BGGR
     */
    { "sc438hai", 0x30, 2, 0,    { { 0x3107, 0xce }, { 0x3108, 0x78 },
                                   { 0x8037, 0x0f } },
      0x0100, 0x01,
      .exposure = &image_sensor_sc438hai_exposure,
      .lines = 1600, .lines_fps = 30,
      .line_time = &image_sensor_sc438hai_line,
      .bayer = IMAGE_SENSOR_BGGR },
};

/*
 * A soft reset: the register and bits a vendor init table writes to reset
 * the part, and how long the part then ignores its I2C address. Only an
 * OV9712's window is known to exist (its tables write 0x12 = 0x80 and go on
 * at once, which silicon NACKs); a GC4653 answers the very next read after
 * 0x03fe = 0xf0 (measured). The other tables go on after their reset with
 * no delay and run on silicon, so their windows are 0 until measured; the
 * "reset-busy-us" property sets one for any model.
 */
struct ImageSensorSoftReset {
    const char *prefix;         /* the model names it covers */
    uint8_t reg_bytes;
    uint16_t reg;
    uint8_t mask;               /* a write with (data & mask) == val resets */
    uint8_t val;
    uint32_t busy_us;
};

static const ImageSensorSoftReset image_sensor_soft_resets[] = {
    { "ov9712", 1, 0x12, 0x80, 0x80, 150 },
    { "ov2710", 2, 0x3008, 0x80, 0x80, 0 },
    { "ov9732", 2, 0x0103, 0x01, 0x01, 0 },
    { "ov9750", 2, 0x0103, 0x01, 0x01, 0 },
    { "os05a10", 2, 0x0103, 0x01, 0x01, 0 },
    { "os08", 2, 0x0103, 0x01, 0x01, 0 },
    { "sc", 2, 0x0103, 0x01, 0x01, 0 },
    { "gc", 1, 0xfe, 0x80, 0x80, 0 },
    { "gc", 2, 0x03fe, 0xff, 0xf0, 0 },
};

static const ImageSensorSoftReset *image_sensor_soft_reset_of(
    const ImageSensorModel *m)
{
    for (int i = 0; i < ARRAY_SIZE(image_sensor_soft_resets); i++) {
        const ImageSensorSoftReset *r = &image_sensor_soft_resets[i];

        if (r->reg_bytes == m->reg_bytes && g_str_has_prefix(m->name,
                                                              r->prefix)) {
            return r;
        }
    }
    return NULL;
}

/* 75% colour bars, BT.601 limited range: Y, Cb, Cr */
static const uint8_t image_sensor_bars[8][3] = {
    { 180, 128, 128 },          /* white */
    { 162,  44, 142 },          /* yellow */
    { 131, 156,  44 },          /* cyan */
    { 112,  72,  58 },          /* green */
    {  84, 184, 198 },          /* magenta */
    {  65, 100, 212 },          /* red */
    {  35, 212, 114 },          /* blue */
    {  16, 128, 128 },          /* black */
};

#define GC_PAGE_REG     0xfe
#define GC_GLOBAL_REGS  0xf0    /* 0xf0-0xff are on every page */

/* The page select is on every page, as GalaxyCore's 0xf0-0xff are */
static uint16_t image_sensor_index(ImageSensorState *s, uint16_t reg)
{
    uint8_t page_reg = s->model->page_reg;

    if (!page_reg || reg == page_reg ||
        (page_reg == GC_PAGE_REG && reg >= GC_GLOBAL_REGS)) {
        return reg;
    }
    return s->page << 8 | reg;
}

static void image_sensor_indirect(ImageSensorState *s, uint16_t reg,
                                  uint8_t data);

static void image_sensor_advance(ImageSensorState *s)
{
    s->pointer++;
    if (s->model->reg_bytes == 1) {
        s->pointer &= 0xff;
    }
}

typedef struct ImageSensorHeld {
    uint16_t reg;
    uint8_t data;
    bool wdr_reset;
} ImageSensorHeld;

static unsigned image_sensor_delay(const ImageSensorExposure *e, uint16_t reg)
{
    bool it = e->vts[0] && (reg == e->vts[0] || reg == e->vts[1]);
    unsigned d;

    for (int i = 0; i < ARRAY_SIZE(e->it); i++) {
        it |= e->it[i].mask && e->it[i].reg == reg;
    }
    d = it ? e->it_delay : e->gain_delay;
    return d ? d : 2;
}

static void image_sensor_land_all(ImageSensorState *s)
{
    s->npend = 0;
}

/* Where entry @i lands, a group's @group frames out being its own */
static uint64_t image_sensor_due(ImageSensorState *s, uint16_t reg,
                                 unsigned group)
{
    const ImageSensorExposure *e = s->model->exposure;
    uint64_t due = s->frame + (group ? group : image_sensor_delay(e, reg));

    if (reg == s->late_reg) {
        due += s->late_frames;
        s->n_late++;
        trace_image_sensor_fault(s->input, "late", reg, s->late_frames);
    }
    return due;
}

/* Stamps the writes a group hold kept back with the frame they land at */
static void image_sensor_group_close(ImageSensorState *s)
{
    const ImageSensorExposure *e = s->model->exposure;
    unsigned group = 0;

    for (unsigned i = 0; i < s->npend; i++) {
        if (s->pend[i].due == UINT64_MAX) {
            group = MAX(group, image_sensor_delay(e, s->pend[i].reg));
        }
    }
    for (unsigned i = 0; i < s->npend; i++) {
        if (s->pend[i].due == UINT64_MAX) {
            s->pend[i].due = image_sensor_due(s, s->pend[i].reg, group);
        }
    }
}

static void image_sensor_queue(ImageSensorState *s, uint16_t reg,
                               uint8_t data, uint8_t old)
{
    const ImageSensorExposure *e = s->model->exposure;
    ImageSensorPending *p;

    if (s->npend == IMAGE_SENSOR_PENDING) {
        /* nothing draws frames: the oldest write counts as landed */
        memmove(s->pend, s->pend + 1, sizeof(s->pend) - sizeof(s->pend[0]));
        s->npend--;
    }
    p = &s->pend[s->npend++];
    p->reg = reg;
    p->data = data;
    p->old = old;
    p->landed = false;
    p->held = false;
    p->due = s->group_open || e->hold == IMAGE_SENSOR_HOLD_SYNC ?
             UINT64_MAX : image_sensor_due(s, reg, 0);
}

static void image_sensor_store(ImageSensorState *s, uint16_t reg, uint8_t data,
                               bool wdr_reset)
{
    const ImageSensorExposure *e = s->model->exposure;
    uint8_t old = s->regs[reg];

    if (wdr_reset) {
        s->regs[s->model->wdr->mode] = 0;
    }
    s->regs[reg] = data;
    if (!e || !s->latch) {
        return;
    }
    if (!image_sensor_streaming(s)) {
        image_sensor_land_all(s);
        return;
    }
    if (e->hold && reg == e->hold_reg) {
        if (e->hold == IMAGE_SENSOR_HOLD_GROUP && data == e->hold_open) {
            s->group_open = true;
        } else if (data == e->hold_close) {
            s->group_open = false;
            image_sensor_group_close(s);
        }
        return;
    }
    image_sensor_queue(s, reg, data, old);
}

static void image_sensor_indirect(ImageSensorState *s, uint16_t reg,
                                  uint8_t data)
{
    const ImageSensorModel *m = s->model;
    const ImageSensorLineTime *lt = m->line_time;

    for (unsigned i = 0; lt && i < ARRAY_SIZE(lt->via); i++) {
        if (lt->via[i][1] && lt->via[i][1] == reg) {
            image_sensor_store(s, s->regs[lt->via[i][0]], data, false);
        }
    }
    /* the flip register, written through the address and data registers */
    for (unsigned i = 0; i < m->nflip; i++) {
        const ImageSensorFlipRow *r = &m->flip[i];

        if (r->via[1] && r->via[1] == reg &&
            s->regs[r->via[0]] == (r->reg & 0xff)) {
            s->regs[r->reg] = data;
        }
    }
}

static void image_sensor_sample_pins(ImageSensorState *s);

void image_sensor_hold(ImageSensorState *s)
{
    if (!s->held) {
        s->held = g_array_new(false, false, sizeof(ImageSensorHeld));
    }
    if (!s->hold++) {
        image_sensor_sample_pins(s);
    }
}

void image_sensor_release(ImageSensorState *s)
{
    assert(s->hold);
    if (--s->hold) {
        return;
    }
    if (s->ircut_late) {
        s->filter_in = s->ircut_late == 1;
        s->ircut_late = 0;
    }
    for (unsigned i = 0; i < s->held->len; i++) {
        ImageSensorHeld *h = &g_array_index(s->held, ImageSensorHeld, i);

        image_sensor_store(s, h->reg, h->data, h->wdr_reset);
        image_sensor_indirect(s, h->reg, h->data);
    }
    g_array_set_size(s->held, 0);
}

/* The MCLK pad of the parts whose vendor kernels' MCLK_PORTA gives it */
#define IMAGE_SENSOR_MCLK_PIN   15      /* PA15 */
#define IMAGE_SENSOR_MCLK_FUNC  1

static bool image_sensor_pin_drives(ImageSensorState *s, int pin, bool level);

/* Whether GPIO @pin is in pin function @func, not a GPIO or an interrupt */
static bool image_sensor_pin_func(Object *gpio, int pin, unsigned func)
{
    char port = 'a' + pin / 32;
    g_autofree char *intr = g_strdup_printf("int-p%c", port);
    g_autofree char *msk = g_strdup_printf("msk-p%c", port);
    g_autofree char *pat1 = g_strdup_printf("pat1-p%c", port);
    g_autofree char *pat0 = g_strdup_printf("pat0-p%c", port);
    unsigned bit = pin % 32;
    uint64_t i = object_property_get_uint(gpio, intr, NULL);
    uint64_t m = object_property_get_uint(gpio, msk, NULL);
    uint64_t p1 = object_property_get_uint(gpio, pat1, NULL);
    uint64_t p0 = object_property_get_uint(gpio, pat0, NULL);

    return !extract64(i, bit, 1) && !extract64(m, bit, 1) &&
           (extract64(p1, bit, 1) << 1 | extract64(p0, bit, 1)) == func;
}

/*
 * A sensor answers on I2C only while its MCLK reaches it, on the pad's pin
 * function and from a CIM divider that runs, and its reset pin is not held
 */
static bool image_sensor_powered(ImageSensorState *s)
{
    if (s->mclk_gpio && s->mclk_cpm &&
        (!image_sensor_pin_func(s->mclk_gpio, IMAGE_SENSOR_MCLK_PIN,
                                IMAGE_SENSOR_MCLK_FUNC) ||
         !object_property_get_bool(s->mclk_cpm, "mclk-running", NULL))) {
        return false;
    }
    return s->reset_pin < 0 ||
           !image_sensor_pin_drives(s, s->reset_pin, !s->reset_low);
}

static int image_sensor_event(I2CSlave *i2c, enum i2c_event event)
{
    ImageSensorState *s = IMAGE_SENSOR(i2c);

    if ((event == I2C_START_SEND || event == I2C_START_RECV) &&
        (!image_sensor_powered(s) ||
         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->reset_busy_until)) {
        return -1;
    }
    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
    }
    return 0;
}

static void image_sensor_soft_reset(ImageSensorState *s, uint16_t reg,
                                    uint8_t data)
{
    const ImageSensorSoftReset *r = s->soft_reset;
    uint32_t us;

    if (!r || reg != r->reg || (data & r->mask) != r->val) {
        return;
    }
    us = s->reset_busy_us == UINT32_MAX ? r->busy_us : s->reset_busy_us;
    if (us) {
        s->reset_busy_until = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              us * (int64_t)SCALE_US;
        trace_image_sensor_fault(s->input, "reset-busy", reg, us);
    }
}

static int image_sensor_send(I2CSlave *i2c, uint8_t data)
{
    ImageSensorState *s = IMAGE_SENSOR(i2c);
    bool streaming = image_sensor_streaming(s);
    uint16_t reg;

    if (s->addr_bytes < s->model->reg_bytes) {
        s->pointer = s->addr_bytes++ ? s->pointer << 8 | data : data;
        return 0;
    }
    reg = image_sensor_index(s, s->pointer);
    s->n_writes++;
    if ((s->drop_nth && --s->drop_nth == 0) ||
        (s->drop_every && s->n_writes % s->drop_every == 0) ||
        reg == s->drop_reg) {
        trace_image_sensor_fault(s->input, s->nack ? "nack" : "drop", reg,
                                 data);
        image_sensor_advance(s);
        if (s->nack) {
            s->n_nacked++;
            return -1;
        }
        s->n_dropped++;
        return 0;
    }
    if (s->model->page_reg && s->pointer == s->model->page_reg) {
        s->page = data & 7;
    }
    bool wdr_reset = s->model->wdr && reg == s->model->wdr->reset &&
                     data == s->model->wdr->reset_val;

    if (s->hold) {
        ImageSensorHeld h = { reg, data, wdr_reset };

        g_array_append_val(s->held, h);
        trace_image_sensor_write(s->input, reg, data);
        image_sensor_advance(s);
        return 0;
    }
    image_sensor_store(s, reg, data, wdr_reset);
    image_sensor_indirect(s, reg, data);
    trace_image_sensor_write(s->input, reg, data);
    image_sensor_soft_reset(s, reg, data);
    if (image_sensor_streaming(s) != streaming) {
        trace_image_sensor_stream(s->input, !streaming);
    }
    image_sensor_advance(s);
    return 0;
}

static uint8_t image_sensor_recv(I2CSlave *i2c)
{
    ImageSensorState *s = IMAGE_SENSOR(i2c);
    uint16_t reg = image_sensor_index(s, s->pointer);
    uint8_t v = s->regs[reg];

    for (unsigned i = s->hold ? s->held->len : 0; i--;) {
        ImageSensorHeld *h = &g_array_index(s->held, ImageSensorHeld, i);

        if (h->reg == reg) {
            v = h->data;
            break;
        }
    }
    trace_image_sensor_read(s->input, reg, v);
    image_sensor_advance(s);
    return v;
}

bool image_sensor_streaming(ImageSensorState *s)
{
    const ImageSensorModel *m = s->model;

    if (!m->stream_mask) {
        return true;
    }
    return !(s->regs[m->stream_reg] & m->stream_mask) == m->stream_standby;
}

bool image_sensor_stopping(ImageSensorState *s)
{
    const ImageSensorModel *m = s->model;

    for (unsigned i = s->hold && m->stream_mask ? s->held->len : 0; i--;) {
        ImageSensorHeld *h = &g_array_index(s->held, ImageSensorHeld, i);

        if (h->reg == m->stream_reg) {
            return !(h->data & m->stream_mask) != m->stream_standby;
        }
    }
    return false;
}

static uint32_t image_sensor_lines(ImageSensorState *s, const uint16_t *it)
{
    return (s->regs[it[0]] & 0x3f) << 8 | s->regs[it[1]];
}

/*
 * The line rate the registers give, 0 where no mode of the model matches
 * what the guest has written
 */
static uint32_t image_sensor_line_time_rate(ImageSensorState *s,
                                            ImageSensorRawPart part,
                                            uint32_t *frame_rate,
                                            uint32_t *max_fps)
{
    const ImageSensorLineTime *lt = s->model->line_time;
    uint32_t hts = 0;

    for (unsigned i = 0; i < 2 && lt->hts[i]; i++) {
        hts = hts << 8 | s->regs[lt->hts[i]];
    }
    for (unsigned i = 0; i < lt->n; i++) {
        const ImageSensorLineMode *m = &lt->modes[i];
        unsigned k = 0;

        if (m->part && m->part != part) {
            continue;
        }
        while (!m->any_sig && k < lt->nsig &&
               s->regs[lt->sig[k]] == m->sig[k]) {
            k++;
        }
        if (!m->any_sig && k < lt->nsig) {
            continue;
        }
        if (max_fps) {
            *max_fps = m->max_fps ?: IMAGE_SENSOR_FPS;
        }
        if (frame_rate) {
            *frame_rate = hts && m->hts ?
                (uint64_t)(m->frame_rate ?: m->rate) * m->hts / hts :
                m->frame_rate ?: m->rate;
        }
        return hts && m->hts ? (uint64_t)m->rate * m->hts / hts : m->rate;
    }
    return 0;
}

/* The lines (and their frame rate) the driver of @part starts in */
static uint32_t image_sensor_mode_lines(const ImageSensorModel *m,
                                        ImageSensorRawPart part,
                                        uint32_t *fps)
{
    uint32_t lines = m ? m->lines : 0;

    *fps = m ? m->lines_fps : 0;
    if (m && part == IMAGE_SENSOR_PART_T21 && m->t21.lines) {
        lines = m->t21.lines;
        *fps = m->t21.fps;
    } else if (m && part == IMAGE_SENSOR_PART_T23 && m->t23.lines) {
        lines = m->t23.lines;
        *fps = m->t23.fps;
    } else if (m && part == IMAGE_SENSOR_PART_T31 && m->t31.lines) {
        lines = m->t31.lines;
        *fps = m->t31.fps;
    } else if (m && part == IMAGE_SENSOR_PART_APICAL && m->apical.lines) {
        lines = m->apical.lines;
        *fps = m->apical.fps;
    } else if (m && part == IMAGE_SENSOR_PART_T40 && m->t40.lines) {
        lines = m->t40.lines;
        *fps = m->t40.fps;
    } else if (m && part == IMAGE_SENSOR_PART_T41 && m->t41.lines) {
        lines = m->t41.lines;
        *fps = m->t41.fps;
    }
    return lines;
}

uint32_t image_sensor_line_rate(ImageSensorState *s, ImageSensorRawPart part)
{
    const ImageSensorModel *m = s->model;
    uint32_t fps, lines = image_sensor_mode_lines(m, part, &fps), rate;

    if (part != IMAGE_SENSOR_PART_NONE) {
        s->part = part;
    }
    if (m && m->line_time) {
        rate = image_sensor_line_time_rate(s, part, NULL, NULL);
        if (rate) {
            return rate;
        }
    }
    return lines * fps;
}

int64_t image_sensor_frame_ns(ImageSensorState *s, ImageSensorRawPart part)
{
    const ImageSensorLineTime *lt = s->model ? s->model->line_time : NULL;
    int64_t floor_ns = s->fps ? NANOSECONDS_PER_SECOND / s->fps : 0;
    int64_t ns = floor_ns ?: NANOSECONDS_PER_SECOND / IMAGE_SENSOR_FPS;
    uint64_t vts = 0;
    uint32_t rate = 0, max_fps = IMAGE_SENSOR_FPS;

    if (part != IMAGE_SENSOR_PART_NONE) {
        s->part = part;
    }
    if (!lt || !lt->vts[0]) {
        return ns;
    }
    vts = (s->regs[lt->vts[0]] << 8 | s->regs[lt->vts[1]]) *
          (lt->vts_mul ?: 1);
    image_sensor_line_time_rate(s, part, &rate, &max_fps);
    if (!vts || !rate) {
        return ns;
    }
    ns = vts * NANOSECONDS_PER_SECOND / rate;
    /*
     * An "fps" given is the limit; else the registers rule, to the rate the
     * mode they matched is audited for (30 where it is not)
     */
    return MAX(ns, floor_ns ?: NANOSECONDS_PER_SECOND / max_fps);
}

uint32_t image_sensor_fps(ImageSensorState *s, ImageSensorRawPart part)
{
    int64_t ns = image_sensor_frame_ns(s, part);

    return MAX(1, (NANOSECONDS_PER_SECOND + ns / 2) / ns);
}

bool image_sensor_exposure_modelled(ImageSensorState *s)
{
    return s->model->exposure;
}

bool image_sensor_wdr(ImageSensorState *s)
{
    const ImageSensorWdr *w = s->model->wdr;

    return w && s->regs[w->mode] == w->on &&
           image_sensor_lines(s, w->it_short);
}

/* The long exposure over the short, at least 1 */
static double image_sensor_wdr_ratio(ImageSensorState *s)
{
    const ImageSensorWdr *w = s->model->wdr;

    return MAX((double)image_sensor_lines(s, w->it_long) /
               image_sensor_lines(s, w->it_short), 1.0);
}

/* on I2C buses, which take no hotplug: the set is fixed once realized */
static ImageSensorState *image_sensor_inputs[IMAGE_SENSOR_INPUTS];

ImageSensorState *image_sensor_find(unsigned input)
{
    return input < IMAGE_SENSOR_INPUTS ? image_sensor_inputs[input] : NULL;
}

/*
 * A frame boundary at @frame: the writes due by it land, together as one
 * latch, which a fault can hold back for more frames. Frames going back
 * (a restart) land everything.
 */
static void image_sensor_latch(ImageSensorState *s, uint64_t frame)
{
    unsigned landing = 0;
    bool fresh = false;

    if (frame < s->latch_frame) {
        for (unsigned i = 0; i < s->npend; i++) {
            if (s->pend[i].due != UINT64_MAX) {
                s->pend[i].landed = true;
            }
        }
    }
    s->latch_frame = frame;
    for (unsigned i = 0; i < s->npend; i++) {
        if (!s->pend[i].landed && s->pend[i].due <= frame) {
            landing++;
            fresh |= !s->pend[i].held;
        }
    }
    if (landing) {
        bool hold = false;

        /* what a fault held comes round again as the same latch */
        if (fresh) {
            s->n_latches++;
            if (s->latch_hold_nth && --s->latch_hold_nth == 0) {
                hold = true;
            }
            if (s->latch_hold_every &&
                s->n_latches % s->latch_hold_every == 0) {
                hold = true;
            }
        }
        for (unsigned i = 0; i < s->npend; i++) {
            ImageSensorPending *p = &s->pend[i];

            if (!p->landed && p->due <= frame) {
                if (hold) {
                    p->due = frame + MAX(s->latch_hold_frames, 1);
                    p->held = true;
                } else {
                    p->landed = true;
                }
            }
        }
        if (hold) {
            s->n_held++;
            trace_image_sensor_fault(s->input, "hold", frame,
                                     MAX(s->latch_hold_frames, 1));
        }
        trace_image_sensor_latch(s->input, frame, hold ? 0 : landing);
    }
    while (s->npend && s->pend[0].landed) {
        memmove(s->pend, s->pend + 1, (--s->npend) * sizeof(s->pend[0]));
    }
}

/*
 * The registers as the frame boundaries so far left them: those of writes
 * still to land back as they were, until image_sensor_view_end()
 */
typedef struct ImageSensorView {
    uint8_t keep[IMAGE_SENSOR_PENDING];
} ImageSensorView;

static void image_sensor_view_begin(ImageSensorState *s, ImageSensorView *v)
{
    for (unsigned i = 0; i < s->npend; i++) {
        v->keep[i] = s->regs[s->pend[i].reg];
    }
    for (unsigned i = s->npend; i--;) {
        s->regs[s->pend[i].reg] = s->pend[i].old;
    }
    for (unsigned i = 0; i < s->npend; i++) {
        if (s->pend[i].landed) {
            s->regs[s->pend[i].reg] = s->pend[i].data;
        }
    }
}

static void image_sensor_view_end(ImageSensorState *s, ImageSensorView *v)
{
    for (unsigned i = 0; i < s->npend; i++) {
        s->regs[s->pend[i].reg] = v->keep[i];
    }
}

static uint32_t image_sensor_gain(ImageSensorState *s)
{
    const ImageSensorExposure *e = s->model->exposure;
    ImageSensorView v;
    uint32_t gain;

    image_sensor_view_begin(s, &v);
    gain = e->gain(s);
    image_sensor_view_end(s, &v);
    return gain;
}

/* The rows of a picture of @h that are the bars, over the ramp */
static uint32_t image_sensor_bars_rows(uint32_t h)
{
    return h * 2 / 3;
}

/* A side of the stamp's cells */
static uint32_t image_sensor_stamp_cell(uint32_t w)
{
    return MAX(w / 64, 2) & ~1;
}

#include "image-sensor-info.c.inc"

void image_sensor_set_size(ImageSensorState *s, uint32_t w, uint32_t h)
{
    s->in_w = w;
    s->in_h = h;
}

bool image_sensor_frame_start(ImageSensorState *s, uint64_t frame)
{
    s->frame = frame;
    image_sensor_latch(s, frame);
    if (!image_sensor_streaming(s)) {
        return true;
    }
    s->n_frames++;
    if ((s->skip_nth && --s->skip_nth == 0) ||
        (s->skip_every && s->n_frames % s->skip_every == 0)) {
        s->n_skipped++;
        trace_image_sensor_fault(s->input, "skip", frame, 0);
        return false;
    }
    image_sensor_info_count(s);
    return true;
}

/*
 * The exposure against the reference, 1.0 showing the scene as rendered; in
 * @lines_out the integration time in lines, 0 until the guest has written one
 */
static double image_sensor_exposure(ImageSensorState *s, double *lines_out)
{
    const ImageSensorExposure *e = s->model->exposure;
    uint64_t it = 0;
    uint32_t lines, gain;

    ImageSensorView view;
    uint64_t vts = 0;

    *lines_out = 0;
    if (!e) {
        return 1.0;
    }
    image_sensor_view_begin(s, &view);
    gain = e->gain(s);
    for (int i = 0; i < ARRAY_SIZE(e->it); i++) {
        uint64_t field = s->regs[e->it[i].reg] & e->it[i].mask;

        it += field << e->it[i].shift;
    }
    if (e->vts[0]) {
        vts = s->regs[e->vts[0]] << 8 | s->regs[e->vts[1]];
    }
    image_sensor_view_end(s, &view);
    /* no driver programs 0 lines: nothing written yet is the reference */
    if (!it && (!vts || e->vts_fixed)) {
        return 1.0;
    }
    if (e->vts[0] || e->vts_fixed) {
        vts = vts ? vts : e->vts_fixed;
        it = vts > it ? vts - it : 1;
    }
    *lines_out = (double)it / (1 << e->frac_bits);
    lines = it * 16 >> e->frac_bits;
    if (lines != s->traced_lines || gain != s->traced_gain) {
        s->traced_lines = lines;
        s->traced_gain = gain;
        trace_image_sensor_exposure(s->input, lines, gain);
    }
    return (double)it / (1 << e->frac_bits) * gain / 1024 / e->ref;
}

/* The light at frame @frame, a ramp's way along, in percent */
static uint32_t image_sensor_light_at(ImageSensorState *s, uint64_t frame)
{
    uint64_t span = (uint64_t)s->light_secs * image_sensor_fps(s, s->part);
    uint64_t gone;

    if (!s->ramping) {
        return s->light;
    }
    gone = frame > s->ramp_frame ? frame - s->ramp_frame : 0;
    if (gone >= span) {
        s->ramping = false;
        s->light = s->light_to;
        return s->light;
    }
    return s->ramp_from + ((int64_t)s->light_to - s->ramp_from) *
           (int64_t)gone / (int64_t)span;
}

/* Whether GPIO @pin is an output driving @level */
static bool image_sensor_pin_drives(ImageSensorState *s, int pin, bool level)
{
    char port = 'a' + pin / 32;
    g_autofree char *intr = g_strdup_printf("int-p%c", port);
    g_autofree char *msk = g_strdup_printf("msk-p%c", port);
    g_autofree char *pat1 = g_strdup_printf("pat1-p%c", port);
    g_autofree char *pat0 = g_strdup_printf("pat0-p%c", port);
    uint32_t bit = BIT(pin % 32);
    uint32_t out = ~object_property_get_uint(s->gpio, intr, NULL) &
                   object_property_get_uint(s->gpio, msk, NULL) &
                   ~object_property_get_uint(s->gpio, pat1, NULL);
    uint32_t hi = object_property_get_uint(s->gpio, pat0, NULL);

    return (out & bit) && !(hi & bit) == !level;
}

/* The IR LEDs' power, 0 to 1 each, summed */
static double image_sensor_irleds(ImageSensorState *s)
{
    double sum = 0;

    for (unsigned i = 0; i < s->irleds; i++) {
        int pin = s->irled_pin[i];
        bool low = s->irled_low[i];

        if (pin >= 0) {
            sum += image_sensor_pin_drives(s, pin, !low);
        } else if (s->pwm) {
            g_autofree char *per = g_strdup_printf("pwm%d-period-ns", -1 - pin);
            g_autofree char *hi = g_strdup_printf("pwm%d-high-ns", -1 - pin);
            g_autofree char *lvl = g_strdup_printf("pwm%d-level", -1 - pin);
            uint64_t period = object_property_get_uint(s->pwm, per, NULL);
            double duty = period ? (double)object_property_get_uint(
                                       s->pwm, hi, NULL) / period :
                          object_property_get_uint(s->pwm, lvl, NULL);

            sum += low ? 1 - duty : duty;
        }
    }
    return sum;
}

/* The IR cut's filter and the LEDs' power, as the pins are now */
static void image_sensor_sample_pins(ImageSensorState *s)
{
    if (s->ircut_pins == 1) {
        int pin = s->ircut_pin[0];

        if (image_sensor_pin_drives(s, pin, !s->ircut_low[0])) {
            s->filter_in = true;
        } else if (image_sensor_pin_drives(s, pin, s->ircut_low[0])) {
            s->filter_in = false;
        }
    }
    s->held_leds = image_sensor_irleds(s);
}

/*
 * The visible light and the IR the sensor takes in at frame @frame, as
 * fractions of the reference room's light through the exposure; @amb is the
 * IR that comes with the room's light (the part of @ir that flickers with
 * it, the LEDs' being steady) and @it the integration time in lines
 */
static void image_sensor_light(ImageSensorState *s, uint64_t frame,
                               double *vis, double *ir, double *amb,
                               double *it)
{
    double e = image_sensor_exposure(s, it);
    double light = image_sensor_light_at(s, frame) / 100.0;
    double leds;

    /* held: the pins as the hold found them, however the guest drives them */
    if (!s->hold) {
        image_sensor_sample_pins(s);
    }
    leds = s->held_leds;
    if (s->filter_in != s->traced_filter ||
        lround(leds * 100) != s->traced_leds ||
        lround(light * 100) != s->traced_light) {
        s->traced_filter = s->filter_in;
        s->traced_leds = lround(leds * 100);
        s->traced_light = lround(light * 100);
        trace_image_sensor_ir(s->input, s->filter_in, s->traced_leds,
                              s->traced_light);
    }
    *vis = e * light;
    *amb = s->filter_in ? 0 : e * light * s->ambient_ir / 100.0;
    *ir = s->filter_in ? 0 : e * (light * s->ambient_ir / 100.0 +
                                  leds * s->ir / 100.0);
}

/*
 * Rendered luma is gamma-encoded (2.2 here): the light is scaled before
 * it, and the chroma with the luma, up to the colours as rendered, the
 * share IR has of it taking the colour out; as tables for luma and chroma
 */
static void image_sensor_tables(double vis, double ir, double fuse,
                                uint8_t *lut, uint8_t *clut)
{
    double f = vis + ir;
    double c = f > 0 ? MIN(pow(f, 1 / 2.2), 1.0) * vis / f : 0;
    /* the brightest the fused exposures hold, put out at full scale */
    double k = MAX(MIN(f, fuse), 1.0);

    for (int y = 0; y < 256; y++) {
        double n = MIN(MAX((y - 16) / 219.0, 0.0), 1.0);
        double l = MIN(pow(n, 2.2) * f, fuse ? fuse : 1.0);

        l = fuse ? l / (1 + l * (k - 1) / k) : l;
        lut[y] = y < 16 ? y : 16 + lround(pow(l, 1 / 2.2) * 219);
        clut[y] = 128 + lround((y - 128) * c);
    }
}

static void image_sensor_expose(ImageSensorState *s, double vis, double ir,
                                double fuse, uint8_t *lut, uint8_t *clut)
{
    const double key[3] = { vis, ir, fuse };

    /* a frame's renders mostly ask for the tables of the last */
    if (s->expose_valid && !memcmp(s->expose_key, key, sizeof(key))) {
        memcpy(lut, s->expose_lut, 256);
        memcpy(clut, s->expose_clut, 256);
        return;
    }
    image_sensor_tables(vis, ir, fuse, lut, clut);
    memcpy(s->expose_key, key, sizeof(key));
    memcpy(s->expose_lut, lut, 256);
    memcpy(s->expose_clut, clut, 256);
    s->expose_valid = true;
}

/* Whether a table leaves what goes through it as it is */
static bool image_sensor_identity(const uint8_t *lut)
{
    for (int i = 0; i < 256; i++) {
        if (lut[i] != i) {
            return false;
        }
    }
    return true;
}

/* A colour temperature's R, G and B against 6500K, white's luma kept */
static void image_sensor_tint(uint32_t kelvin, double *gain)
{
    double rgb[2][3];

    for (int k = 0; k < 2; k++) {
        double t = (k ? 6500 : MIN(MAX(kelvin, 1000), 40000)) / 100.0;

        rgb[k][0] = t <= 66 ? 255 : 329.698727446 * pow(t - 60, -0.1332047592);
        rgb[k][1] = t <= 66 ? 99.4708025861 * log(t) - 161.1195681661 :
                    288.1221695283 * pow(t - 60, -0.0755148492);
        rgb[k][2] = t >= 66 ? 255 : t <= 19 ? 0 :
                    138.5177312231 * log(t - 10) - 305.0447927307;
    }
    for (int c = 0; c < 3; c++) {
        gain[c] = MAX(rgb[0][c], 0) / rgb[1][c];
    }
    double y = 0.299 * gain[0] + 0.587 * gain[1] + 0.114 * gain[2];

    for (int c = 0; c < 3; c++) {
        gain[c] /= y;
    }
}

/* A table's value at @kelvin: linear in mired, held beyond the ends */
static double image_sensor_raw_at(const uint16_t *v, uint32_t kelvin)
{
    const uint16_t *k = image_sensor_raw_kelvin;
    int n = IMAGE_SENSOR_RAW_POINTS;

    if (kelvin <= k[0]) {
        return v[0];
    }
    for (int i = 1; i < n; i++) {
        if (kelvin <= k[i]) {
            double m = 1e6 / kelvin, m0 = 1e6 / k[i - 1], m1 = 1e6 / k[i];

            return v[i - 1] + (v[i] - v[i - 1]) * (m0 - m) / (m0 - m1);
        }
    }
    return v[n - 1];
}

/* The table a model has on @part, if any */
static const ImageSensorRaw *image_sensor_raw_of(const ImageSensorState *s,
                                                 ImageSensorRawPart part)
{
    for (int i = 0; i < ARRAY_SIZE(image_sensor_raw_models); i++) {
        if (image_sensor_raw_models[i].part == part &&
            !strcmp(s->model->name, image_sensor_raw_models[i].model)) {
            return image_sensor_raw_models[i].raw;
        }
    }
    return NULL;
}

/* A grey's raw R/G and B/G in the scene's light; false: no table or override */
static bool image_sensor_raw_rg_bg(ImageSensorState *s,
                                   ImageSensorRawPart part, double r[2])
{
    const ImageSensorRaw *raw = image_sensor_raw_of(s, part);
    uint32_t kelvin = s->kelvin ?: 6500;

    if (!raw && !s->raw_r && !s->raw_b) {
        return false;
    }
    r[0] = s->raw_r ? s->raw_r / 256.0 :
           raw ? image_sensor_raw_at(raw->r, kelvin) / 1024 :
           (part == IMAGE_SENSOR_PART_APICAL ? IMAGE_SENSOR_RAW_APICAL_R :
            IMAGE_SENSOR_RAW_R) / 256.0;
    r[1] = s->raw_b ? s->raw_b / 256.0 :
           raw ? image_sensor_raw_at(raw->b, kelvin) / 1024 :
           (part == IMAGE_SENSOR_PART_APICAL ? IMAGE_SENSOR_RAW_APICAL_B :
            IMAGE_SENSOR_RAW_B) / 256.0;
    return true;
}

/*
 * The raw R/G and B/G of a grey are the sensor's for the scene's light, as
 * the tuning file of the part the guest runs has them; the picture shows it
 * tinted by image_sensor_tint(), whose linear-light ratio (the picture's
 * gamma is 2.2) the factors take out.
 */
bool image_sensor_raw_factors(ImageSensorState *s, ImageSensorRawPart part,
                              double f[3])
{
    double r[2], g[3];

    if (!image_sensor_raw_rg_bg(s, part, r)) {
        return false;
    }
    image_sensor_tint(s->kelvin ?: 6500, g);
    f[0] = r[0] / pow(g[0] / g[1], 2.2);
    f[1] = 1;
    f[2] = r[1] / pow(g[2] / g[1], 2.2);
    return true;
}

/* The tint of green in linear light is what the picture's G carries */
bool image_sensor_raw_response(ImageSensorState *s, ImageSensorRawPart part,
                               double f[3])
{
    double r[2], g[3], gg;

    if (!image_sensor_raw_rg_bg(s, part, r)) {
        return false;
    }
    image_sensor_tint(s->kelvin ?: 6500, g);
    gg = pow(g[1], 2.2);
    f[0] = r[0] * gg;
    f[1] = gg;
    f[2] = r[1] * gg;
    return true;
}

/*
 * A T41NQ's GC4023 (Bayer samples of 16 bits, the sensor's 10 at the top,
 * levels above its black): from 10 raw frames of a still scene at each gain
 * and three exposure times, the temporal variance of each sample against its
 * mean level. Read: the variance of a dark frame (a 2 line exposure), less
 * the 1/12 code of the 10-bit rounding the ISP adds back. Shot: the slope of
 * variance over level, from the bins with levels of 1000 to 45000; at 1x and
 * 4x the law holds within 2 to 5 % (rms 1 to 2 %), at 11x within 25 % (rms
 * 12 to 17 %), the sensor's own curve there bending towards a higher floor
 * and a lower slope. The four Bayer channels' laws differ by less than 3 %
 * in the slope; the read variances are their mean. The gains are the
 * register's (1024 is 1x): 4096 and 11472 on the sensor, which showed the
 * scene 3.9 and 13.4 times as bright.
 */
static const struct {
    double gain, read, shot;
} image_sensor_noise_nodes[] = {
    { 1.0, 696, 13.64 }, { 4.0, 2862, 50.51 }, { 11.203, 44335, 137.3 },
};

/* The variance of a sample at @level: read + shot * level */
static double image_sensor_noise_var(const ImageSensorState *s, double gain,
                                     double level)
{
    const int n = ARRAY_SIZE(image_sensor_noise_nodes);
    double read, shot, lg = log2(gain);
    int i = 0;

    /*
     * Between the nodes by the log of the gain; past them the read
     * variance goes with the gain squared and the shot noise with the gain
     */
    while (i < n - 2 && gain > image_sensor_noise_nodes[i + 1].gain) {
        i++;
    }
    if (gain < image_sensor_noise_nodes[0].gain) {
        read = image_sensor_noise_nodes[0].read *
               pow(gain / image_sensor_noise_nodes[0].gain, 2);
        shot = image_sensor_noise_nodes[0].shot *
               gain / image_sensor_noise_nodes[0].gain;
    } else if (gain > image_sensor_noise_nodes[n - 1].gain) {
        read = image_sensor_noise_nodes[n - 1].read *
               pow(gain / image_sensor_noise_nodes[n - 1].gain, 2);
        shot = image_sensor_noise_nodes[n - 1].shot *
               gain / image_sensor_noise_nodes[n - 1].gain;
    } else {
        double l0 = log2(image_sensor_noise_nodes[i].gain);
        double l1 = log2(image_sensor_noise_nodes[i + 1].gain);
        double f = (lg - l0) / (l1 - l0);

        read = image_sensor_noise_nodes[i].read +
               (image_sensor_noise_nodes[i + 1].read -
                image_sensor_noise_nodes[i].read) * f;
        shot = image_sensor_noise_nodes[i].shot +
               (image_sensor_noise_nodes[i + 1].shot -
                image_sensor_noise_nodes[i].shot) * f;
    }
    if (s->read_noise > 0) {
        read = s->read_noise * s->read_noise * gain * gain;
    }
    if (s->shot_noise > 0) {
        shot = s->shot_noise * gain;
    }
    return read + shot * level;
}

/* The analog gain the guest has programmed, 1.0 where the model has none */
static double image_sensor_analog_gain(ImageSensorState *s)
{
    const ImageSensorExposure *e = s->model->exposure;

    return e ? image_sensor_gain(s) / 1024.0 : 1.0;
}

static uint64_t image_sensor_mix(uint64_t x)
{
    x = (x ^ x >> 30) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ x >> 27) * 0x94d049bb133111ebull;
    return x ^ x >> 31;
}

/*
 * Two normal variates, N(0, 1), for the pair @i of frame @frame: the same
 * for the YUV and the raw render of a frame, so that a run repeats
 */
static void image_sensor_gauss(const ImageSensorState *s, uint64_t frame,
                               uint64_t i, double z[2])
{
    uint64_t h = image_sensor_mix(image_sensor_mix(frame * 4 + s->input) +
                                  i * 0x9e3779b97f4a7c15ull);
    double u = ((h >> 32) + 0.5) / 4294967296.0;
    double r = sqrt(-2 * log(u));
    double a = 2 * M_PI * (((h & 0xffffffffu) + 0.5) / 4294967296.0);

    z[0] = r * cos(a);
    z[1] = r * sin(a);
}

/* The sensor's noise on the picture's luma, in luma levels */
static void image_sensor_noise_luma(ImageSensorState *s, uint64_t frame,
                                    uint32_t w, uint32_t h, uint8_t *luma)
{
    double gain = image_sensor_analog_gain(s);

    if (gain <= 0) {
        return;
    }
    for (size_t i = 0; i < (size_t)w * h; i += 2) {
        double z[2];

        image_sensor_gauss(s, frame, i / 2, z);
        for (int k = 0; k < 2 && i + k < (size_t)w * h; k++) {
            /* a luma level is 1.164 * 257 of a 16-bit sample */
            double level = MAX(luma[i + k] - 16, 0) * 1.164 * 257;
            double sd = sqrt(image_sensor_noise_var(s, gain, level));

            luma[i + k] = MIN(MAX(lround(luma[i + k] + z[k] * sd /
                                         (1.164 * 257)), 0), 255);
        }
    }
}

static uint8_t image_sensor_clamp(double v)
{
    return MIN(MAX(lround(v), 0), 255);
}

/* A template row (@w luma, then @w of interleaved Cb, Cr) in @kelvin's light */
static void image_sensor_tint_row(uint8_t *row, uint32_t w, const double *g)
{
    for (uint32_t x = 0; x + 1 < w; x += 2) {
        double cb = row[w + x] - 128, cr = row[w + x + 1] - 128;
        double ucb = 0, ucr = 0;

        for (int i = 0; i < 2; i++) {
            double y = 1.164 * (row[x + i] - 16);
            double r = (y + 1.596 * cr) * g[0];
            double gg = (y - 0.392 * cb - 0.813 * cr) * g[1];
            double b = (y + 2.017 * cb) * g[2];

            row[x + i] = image_sensor_clamp(16 + 0.257 * r + 0.504 * gg +
                                            0.098 * b);
            ucb += -0.148 * r - 0.291 * gg + 0.439 * b;
            ucr += 0.439 * r - 0.368 * gg - 0.071 * b;
        }
        row[w + x] = image_sensor_clamp(128 + ucb / 2);
        row[w + x + 1] = image_sensor_clamp(128 + ucr / 2);
    }
}

/* The frame number's cells over the picture, top left (see the header) */
static void image_sensor_stamp(ImageSensorState *s, uint64_t frame, uint32_t w,
                               uint32_t h, uint8_t *luma, uint8_t *uv)
{
    uint32_t cs = image_sensor_stamp_cell(w);
    uint32_t bits = (s->input & 3) << 24 | (frame & 0xffffff);
    uint8_t cell[32] = { 1, 0 };

    for (int i = 0; i < 26; i++) {
        cell[2 + i] = extract32(bits, 25 - i, 1);
    }
    cell[28] = ctpop32(bits) & 1;
    cell[29] = 1;
    cell[31] = 1;
    for (uint32_t y = 0; y < MIN(cs, h); y++) {
        for (uint32_t x = 0; x < MIN(32 * cs, w); x++) {
            luma[y * w + x] = cell[x / cs] ? 235 : 16;
        }
    }
    for (uint32_t y = 0; y < MIN(cs, h) / 2; y++) {
        memset(uv + y * w, 128, MIN(32 * cs, w));
    }
}

/*
 * Bars over a luma ramp, crossed by a white stripe every two seconds so
 * that motion shows in what is encoded
 */
void image_sensor_render_exposure(ImageSensorState *s, uint64_t frame,
                                  uint32_t w, uint32_t h, uint8_t *nv12,
                                  ImageSensorExposureSel exposure)
{
    s->exposure = exposure;
    s->measured = true;
    image_sensor_render(s, frame, w, h, nv12);
    s->measured = false;
    s->exposure = IMAGE_SENSOR_FUSED;
}

bool image_sensor_tinted(const ImageSensorState *s)
{
    return s->kelvin && s->kelvin != 6500;
}

void image_sensor_render_untinted(ImageSensorState *s, uint64_t frame,
                                  uint32_t w, uint32_t h, uint8_t *nv12,
                                  ImageSensorExposureSel exposure)
{
    s->untinted = true;
    image_sensor_render_exposure(s, frame, w, h, nv12, exposure);
    s->untinted = false;
}

void image_sensor_render(ImageSensorState *s, uint64_t frame, uint32_t w,
                         uint32_t h, uint8_t *nv12)
{
    image_sensor_render_planes(s, frame, w, h, nv12, nv12 + w * h);
}

/*
 * The scene from a video: a YUV4MPEG2 file (a loop, frame n of the guest
 * showing the file's n modulo its frames) or a FIFO (the latest frame
 * written to it). Frames are 4:2:0 planar, one "FRAME\n" ahead of each.
 */
enum {
    SCENE_HEADER,       /* the stream's first line */
    SCENE_FRAME_LINE,   /* "FRAME" and its parameters */
    SCENE_BODY,
    SCENE_HUNT,         /* out of step: looking for a header */
};

#define SCENE_MAGIC "YUV4MPEG2 "
#define SCENE_MAX_DIM 16384

static bool image_sensor_scene_header(const char *line, uint32_t *w,
                                      uint32_t *h, Error **errp)
{
    g_auto(GStrv) tok = g_strsplit(line, " ", -1);
    uint64_t v;

    *w = *h = 0;
    if (strcmp(tok[0], "YUV4MPEG2")) {
        error_setg(errp, "not a YUV4MPEG2 stream");
        return false;
    }
    for (int i = 1; tok[i]; i++) {
        switch (tok[i][0]) {
        case 'W':
        case 'H':
            if (qemu_strtou64(tok[i] + 1, NULL, 10, &v) || !v ||
                v > SCENE_MAX_DIM) {
                error_setg(errp, "bad size '%s'", tok[i]);
                return false;
            }
            *(tok[i][0] == 'W' ? w : h) = v;
            break;
        case 'C':
            if (strcmp(tok[i] + 1, "420") && strcmp(tok[i] + 1, "420jpeg") &&
                strcmp(tok[i] + 1, "420mpeg2") &&
                strcmp(tok[i] + 1, "420paldv")) {
                error_setg(errp, "'%s' is not 4:2:0 (ffmpeg -pix_fmt yuv420p)",
                           tok[i]);
                return false;
            }
            break;
        }
    }
    if (!*w || !*h) {
        error_setg(errp, "no frame size in the header");
        return false;
    }
    return true;
}

static void image_sensor_scene_size(ImageSensorState *s, uint32_t w,
                                    uint32_t h)
{
    s->scene_w = w;
    s->scene_h = h;
    s->scene_fsize = (size_t)w * h + 2 * (size_t)((w + 1) / 2) * ((h + 1) / 2);
}

#ifndef _WIN32
static void *image_sensor_scene_thread(void *opaque);
#endif

/* @len bytes of a regular file at @off: false if it holds fewer */
static bool image_sensor_scene_read_at(int fd, void *buf, size_t len,
                                       off_t off)
{
    uint8_t *p = buf;

    if (lseek(fd, off, SEEK_SET) != off) {
        return false;
    }
    while (len) {
        ssize_t n = read(fd, p, len);

        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            return false;
        }
        p += n;
        len -= n;
    }
    return true;
}

static void image_sensor_scene_open(ImageSensorState *s, Error **errp)
{
    Error *local = NULL;
    uint32_t w, h;
    struct stat st;
    char line[256];
    ssize_t n;
    char *nl;

#ifdef _WIN32
    s->scene_fd = qemu_open(s->scene, O_RDONLY | O_BINARY, errp);
#else
    s->scene_fd = qemu_open(s->scene, O_RDONLY | O_NONBLOCK, errp);
#endif
    if (s->scene_fd < 0) {
        return;
    }
    if (fstat(s->scene_fd, &st) < 0) {
        error_setg_errno(errp, errno, "image-sensor: scene '%s'", s->scene);
        return;
    }
    s->scene_stream = !S_ISREG(st.st_mode);
    s->scene_state = SCENE_HEADER;
    if (s->scene_stream) {
#ifdef _WIN32
        error_setg(errp, "image-sensor: scene '%s': only a file here",
                   s->scene);
#else
        qemu_mutex_init(&s->scene_lock);
        s->scene_thread_up = true;
        qemu_thread_create(&s->scene_thread, "image-sensor-scene",
                           image_sensor_scene_thread, s, QEMU_THREAD_JOINABLE);
#endif
        return;
    }
    n = lseek(s->scene_fd, 0, SEEK_SET) ? -1 :
        read(s->scene_fd, line, sizeof(line) - 1);
    nl = n > 0 ? memchr(line, '\n', n) : NULL;
    if (!nl) {
        error_setg(errp, "image-sensor: scene '%s': not a YUV4MPEG2 file",
                   s->scene);
        return;
    }
    *nl = 0;
    if (!image_sensor_scene_header(line, &w, &h, &local)) {
        error_setg(errp, "image-sensor: scene '%s': %s", s->scene,
                   error_get_pretty(local));
        error_free(local);
        return;
    }
    image_sensor_scene_size(s, w, h);
    s->scene_off = nl + 1 - line;
    s->scene_frames = (st.st_size - s->scene_off) / (6 + s->scene_fsize);
    if (!s->scene_frames) {
        error_setg(errp, "image-sensor: scene '%s': no complete %ux%u frame",
                   s->scene, w, h);
        return;
    }
    s->scene_cur = g_malloc(s->scene_fsize);
    s->scene_cur_idx = UINT64_MAX;
}

/* The file's frame @idx into scene_cur; false: keep what it holds */
static bool image_sensor_scene_load(ImageSensorState *s, uint64_t idx)
{
    off_t at = s->scene_off + idx * (6 + s->scene_fsize);
    char mark[6];

    if (!image_sensor_scene_read_at(s->scene_fd, mark, 6, at) ||
        memcmp(mark, "FRAME\n", 6) ||
        !image_sensor_scene_read_at(s->scene_fd, s->scene_cur, s->scene_fsize,
                                    at + 6)) {
        return false;
    }
    s->scene_cur_idx = idx;
    s->scene_serial++;
    s->scene_cur_w = s->scene_w;
    s->scene_cur_h = s->scene_h;
    return true;
}

#ifndef _WIN32
/* A frame complete: it is the one the guest's next frame takes up */
static void image_sensor_scene_publish(ImageSensorState *s)
{
    uint8_t *t;
    bool fits;

    qemu_mutex_lock(&s->scene_lock);
    t = s->scene_ready;
    fits = s->scene_ready_w == s->scene_w && s->scene_ready_h == s->scene_h;
    s->scene_ready = s->scene_acc;
    s->scene_ready_w = s->scene_w;
    s->scene_ready_h = s->scene_h;
    s->scene_ready_new = true;
    qemu_mutex_unlock(&s->scene_lock);
    if (!fits) {
        g_free(t);
        t = NULL;
    }
    s->scene_acc = t ? t : g_malloc(s->scene_fsize);
}

/*
 * Take in what a FIFO holds, in the reader thread, so that the guest never
 * waits and a writer is never held up by a pipe's few KB: a header, then
 * frames, the latest complete one kept. A writer that goes (end of file)
 * starts the next at a header; data out of step is skipped to the next
 * header.
 */
static void image_sensor_scene_pump(ImageSensorState *s)
{
    size_t hunt = 0;

    for (;;) {
        ssize_t n;
        char c;

        if (s->scene_state == SCENE_BODY) {
            n = read(s->scene_fd, s->scene_acc + s->scene_fill,
                     s->scene_fsize - s->scene_fill);
        } else {
            n = read(s->scene_fd, &c, 1);
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0) {
            return;             /* EAGAIN: no more for now */
        }
        if (n == 0) {
            s->scene_state = SCENE_HEADER;
            s->scene_fill = 0;
            return;
        }
        switch (s->scene_state) {
        case SCENE_BODY:
            s->scene_fill += n;
            if (s->scene_fill == s->scene_fsize) {
                image_sensor_scene_publish(s);
                s->scene_state = SCENE_FRAME_LINE;
                s->scene_fill = 0;
            }
            break;
        case SCENE_HUNT:
            hunt = c == SCENE_MAGIC[hunt] ? hunt + 1 : c == 'Y';
            if (hunt == strlen(SCENE_MAGIC)) {
                memcpy(s->scene_line, SCENE_MAGIC, hunt);
                s->scene_fill = hunt;
                s->scene_state = SCENE_HEADER;
            }
            break;
        default:
            if (c != '\n') {
                if (s->scene_fill < sizeof(s->scene_line) - 1) {
                    s->scene_line[s->scene_fill++] = c;
                    break;
                }
                s->scene_state = SCENE_HUNT;
                s->scene_fill = hunt = 0;
                break;
            }
            s->scene_line[s->scene_fill] = 0;
            s->scene_fill = 0;
            if (s->scene_state == SCENE_FRAME_LINE &&
                g_str_has_prefix(s->scene_line, "FRAME")) {
                s->scene_state = s->scene_acc ? SCENE_BODY : SCENE_HUNT;
            } else if (g_str_has_prefix(s->scene_line, SCENE_MAGIC)) {
                uint32_t w, h;

                if (image_sensor_scene_header(s->scene_line, &w, &h, NULL)) {
                    if (w != s->scene_w || h != s->scene_h || !s->scene_acc) {
                        image_sensor_scene_size(s, w, h);
                        g_free(s->scene_acc);
                        s->scene_acc = g_malloc(s->scene_fsize);
                    }
                    s->scene_state = SCENE_FRAME_LINE;
                } else {
                    s->scene_state = SCENE_HUNT;
                }
            } else {
                s->scene_state = SCENE_HUNT;
            }
            hunt = 0;
            break;
        }
    }
}

static void *image_sensor_scene_thread(void *opaque)
{
    ImageSensorState *s = opaque;

    while (!qatomic_read(&s->scene_quit)) {
        struct pollfd pfd = { .fd = s->scene_fd, .events = POLLIN };

        if (poll(&pfd, 1, 50) > 0) {
            image_sensor_scene_pump(s);
            if (pfd.revents & POLLHUP) {
                g_usleep(20000);    /* no writer: HUP until one comes */
            }
        }
    }
    return NULL;
}
#endif

static void image_sensor_scene_close(ImageSensorState *s)
{
    if (s->scene_thread_up) {
        qatomic_set(&s->scene_quit, true);
        qemu_thread_join(&s->scene_thread);
        qemu_mutex_destroy(&s->scene_lock);
        s->scene_thread_up = false;
    }
    if (s->scene_fd >= 0) {
        qemu_close(s->scene_fd);
        s->scene_fd = -1;
    }
    g_clear_pointer(&s->scene_cur, g_free);
    g_clear_pointer(&s->scene_acc, g_free);
    g_clear_pointer(&s->scene_ready, g_free);
    for (int i = 0; i < IMAGE_SENSOR_SCENE_CACHE; i++) {
        g_clear_pointer(&s->scene_cache[i].buf, g_free);
    }
}

/* The picture the scene gives for guest frame @frame; false: none yet */
static bool image_sensor_scene_pick(ImageSensorState *s, uint64_t frame)
{
    if (s->scene_fd < 0) {
        return false;
    }
    if (!s->scene_stream) {
        uint64_t idx = frame % s->scene_frames;

        return idx == s->scene_cur_idx || image_sensor_scene_load(s, idx) ||
               s->scene_cur_idx != UINT64_MAX;
    }
    /* the pictures of one frame (main, sub, raw) come from one frame */
    if (!s->scene_polled_valid || s->scene_polled != frame) {
        s->scene_polled = frame;
        s->scene_polled_valid = true;
        qemu_mutex_lock(&s->scene_lock);
        if (s->scene_ready_new) {
            uint8_t *t = s->scene_cur;
            uint32_t w = s->scene_cur_w, h = s->scene_cur_h;

            s->scene_cur = s->scene_ready;
            s->scene_cur_w = s->scene_ready_w;
            s->scene_cur_h = s->scene_ready_h;
            s->scene_ready = t;
            s->scene_ready_w = w;
            s->scene_ready_h = h;
            s->scene_ready_new = false;
            s->scene_serial++;
        }
        qemu_mutex_unlock(&s->scene_lock);
    }
    return s->scene_cur && s->scene_cur_w;
}

/*
 * The kernels of the scaling, which -O2 does not vectorise for a length
 * known only at run time: built for it, and where the host has AVX2 also for
 * that, picked as a kernel runs (the integers come out the same either way).
 * clang vectorises at -O2 and has no optimize attribute.
 */
#ifdef __clang__
#define ISK_OPT
#else
#define ISK_OPT             __attribute__((optimize("O3")))
#endif

#define ISK(n)              image_sensor_k_##n##_dflt
#define ISK_ATTR            ISK_OPT
#include "image-sensor-kern.c.inc"
#undef ISK
#undef ISK_ATTR

#ifdef CONFIG_AVX2_OPT
#define ISK(n)              image_sensor_k_##n##_avx2
#define ISK_ATTR            ISK_OPT __attribute__((target("avx2")))
#define ISK_AVX2
#include "image-sensor-kern.c.inc"
#undef ISK_AVX2
#undef ISK
#undef ISK_ATTR
#define IMAGE_SENSOR_KERNEL(n, ...)                                     \
    ((cpuinfo & CPUINFO_AVX2) ? image_sensor_k_##n##_avx2(__VA_ARGS__) : \
                                image_sensor_k_##n##_dflt(__VA_ARGS__))
#else
#define IMAGE_SENSOR_KERNEL(n, ...)  image_sensor_k_##n##_dflt(__VA_ARGS__)
#endif

void image_sensor_lookup(uint8_t *dst, const uint8_t *src, size_t n,
                         const uint8_t *lut)
{
    IMAGE_SENSOR_KERNEL(lookup, dst, src, n, lut);
}

static void image_sensor_map(uint8_t *p, size_t n, const uint8_t *lut)
{
    image_sensor_lookup(p, p, n, lut);
}

/* @n bytes of @src to @dst, put through @lut if there is one */
static void image_sensor_put(uint8_t *restrict dst, const uint8_t *restrict src,
                             size_t n, const uint8_t *lut)
{
    if (!lut) {
        memcpy(dst, src, n);
        return;
    }
    IMAGE_SENSOR_KERNEL(lookup, dst, src, n, lut);
}

/*
 * A plane (@src, and @src2 beside it, interleaved with it) enlarged: each
 * sample is the nearest source one, and rows that take the same one are
 * alike. Parameters are as image_sensor_scale()'s.
 */
static void image_sensor_enlarge(const uint8_t *src, const uint8_t *src2,
                                 uint32_t sw, uint32_t sh, uint8_t *dst,
                                 uint32_t dw, uint32_t dh, size_t pitch,
                                 unsigned step, bool mirror, bool flip,
                                 const uint8_t *lut)
{
    g_autofree uint32_t *x0 = g_new(uint32_t, dw);
    uint32_t last = UINT32_MAX;
    uint32_t ng = dw / 16;
    g_autofree uint32_t *base = g_new(uint32_t, ng);
    g_autofree uint8_t *idx = g_new(uint8_t, ng * 16);
    g_autofree uint8_t *line = g_malloc(2 * (dw + 16));
    const uint8_t *prev = NULL;

    for (uint32_t x = 0; x < dw; x++) {
        uint64_t m = mirror ? dw - 1 - x : x;

        x0[x] = m * sw / dw;
    }
    /*
     * A group of 16 samples takes its bytes from 16 of the source's, as the
     * source is no larger: a shuffle does a group, unless the 16 bytes would
     * run past the row
     */
    for (uint32_t g = 0; g < ng; g++) {
        uint32_t lo = MIN(x0[16 * g], x0[16 * g + 15]);
        uint32_t hi = MAX(x0[16 * g], x0[16 * g + 15]);

        base[g] = hi - lo < 16 && lo + 16 <= sw ? lo : UINT32_MAX;
        for (unsigned i = 0; i < 16; i++) {
            idx[16 * g + i] = x0[16 * g + i] - lo;
        }
    }
    for (uint32_t y = 0; y < dh; y++) {
        uint64_t m = flip ? dh - 1 - y : y;
        uint32_t y0 = m * sh / dh;
        uint8_t *out = dst + y * pitch;

        if (y0 == last && (step == 1 || src2)) {
            memcpy(out, prev, dw * (src2 ? 2 : 1));
        } else if (y0 == last) {
            for (uint32_t x = 0; x < dw; x++) {
                out[x * step] = prev[x * step];
            }
        } else {
            const uint8_t *rows[2] = { src + (size_t)y0 * sw, NULL };
            uint8_t *to[2] = { step == 1 ? out : line, line + dw + 16 };

            if (src2) {
                rows[1] = src2 + (size_t)y0 * sw;
            }
            for (unsigned p = 0; p < 1 + !!src2; p++) {
                IMAGE_SENSOR_KERNEL(shuffle_row, rows[p], to[p], ng, base,
                                    idx);
                for (uint32_t g = 0; g <= ng; g++) {
                    if (g < ng && base[g] != UINT32_MAX) {
                        continue;
                    }
                    for (uint32_t x = 16 * g; x < MIN(16 * g + 16, dw); x++) {
                        to[p][x] = rows[p][x0[x]];
                    }
                }
                if (lut) {
                    image_sensor_map(to[p], dw, lut);
                }
            }
            if (src2) {
                IMAGE_SENSOR_KERNEL(interleave, to[0], to[1], out, dw);
            } else if (step != 1) {
                for (uint32_t x = 0; x < dw; x++) {
                    out[x * step] = line[x];
                }
            }
        }
        last = y0;
        prev = out;
    }
}

/*
 * One plane of @sw x @sh scaled to @dw x @dh by averaging the source pixels
 * each lands on (the nearest one when enlarging), written @step bytes apart
 * and @pitch a row, mirrored or flipped as asked, each put through @lut
 * if there is one
 */
static void image_sensor_scale(const uint8_t *src, uint32_t sw, uint32_t sh,
                               uint8_t *dst, uint32_t dw, uint32_t dh,
                               size_t pitch, unsigned step, bool mirror,
                               bool flip, const uint8_t *lut)
{
    g_autofree uint32_t *x0 = NULL;
    g_autofree uint32_t *x1 = NULL;
    g_autofree uint32_t *col = NULL;

    if (sw == dw && sh == dh) {
        for (uint32_t y = 0; y < dh; y++) {
            const uint8_t *row = src + (size_t)(flip ? dh - 1 - y : y) * sw;
            uint8_t *out = dst + y * pitch;

            if (step == 1 && !mirror) {
                image_sensor_put(out, row, dw, lut);
                continue;
            }
            if (step == 1) {
                IMAGE_SENSOR_KERNEL(reverse, out, row, dw);
                if (lut) {
                    image_sensor_map(out, dw, lut);
                }
                continue;
            }
            if (mirror) {
                row += dw - 1;
            }
            for (uint32_t x = 0; x < dw; x++, out += step) {
                uint8_t v = mirror ? *row-- : *row++;

                *out = lut ? lut[v] : v;
            }
        }
        return;
    }
    if (sw == 2 * dw && sh == 2 * dh) {
        /* half size, as an ISP's statistics take it */
        for (uint32_t y = 0; y < dh; y++) {
            const uint8_t *r0 = src + (size_t)(flip ? dh - 1 - y : y) * 2 * sw;
            const uint8_t *r1 = r0 + sw;
            uint8_t *out = dst + y * pitch;

            if (step == 1 && !mirror && !lut) {
                IMAGE_SENSOR_KERNEL(half_row, r0, r1, out, dw);
                continue;
            }
            for (uint32_t x = 0; x < dw; x++, out += step) {
                uint32_t i = 2 * (mirror ? dw - 1 - x : x);
                uint8_t v = (r0[i] + r0[i + 1] + r1[i] + r1[i + 1] + 2) >> 2;

                *out = lut ? lut[v] : v;
            }
        }
        return;
    }
    if (sw <= dw && sh <= dh) {
        image_sensor_enlarge(src, NULL, sw, sh, dst, dw, dh, pitch, step,
                             mirror, flip, lut);
        return;
    }
    x0 = g_new(uint32_t, dw);
    for (uint32_t x = 0; x < dw; x++) {
        uint64_t m = mirror ? dw - 1 - x : x;

        x0[x] = m * sw / dw;
    }
    x1 = g_new(uint32_t, dw);
    col = g_new(uint32_t, sw);
    for (uint32_t x = 0; x < dw; x++) {
        uint64_t m = mirror ? dw - 1 - x : x;

        x1[x] = MAX((m + 1) * sw / dw, x0[x] + 1);
    }
    for (uint32_t y = 0; y < dh; y++) {
        uint64_t m = flip ? dh - 1 - y : y;
        uint32_t y0 = m * sh / dh, y1 = MAX((m + 1) * sh / dh, y0 + 1);
        uint8_t *out = dst + y * pitch;
        uint32_t last = 0, inv = 0;

        /* the rows' column sums first, a pass the compiler vectorizes */
        memset(col, 0, sw * sizeof(*col));
        for (uint32_t yy = y0; yy < y1; yy++) {
            const uint8_t *row = src + (size_t)yy * sw;

            for (uint32_t xx = 0; xx < sw; xx++) {
                col[xx] += row[xx];
            }
        }
        for (uint32_t x = 0; x < dw; x++) {
            uint32_t n = (x1[x] - x0[x]) * (y1 - y0);
            uint32_t sum = 0;

            for (uint32_t xx = x0[x]; xx < x1[x]; xx++) {
                sum += col[xx];
            }
            if (n != last) {
                last = n;
                inv = (65536 + n / 2) / n;      /* the mean as a multiply */
            }
            sum = n == 1 ? sum : (sum * inv + 32768) >> 16;
            out[x * step] = lut ? lut[(uint8_t)sum] : sum;
        }
    }
}

/*
 * The chroma planes @u and @v, @sw x @sh each, scaled as above to @dw x @dh
 * and interleaved from @dst, @pitch a row
 */
static void image_sensor_scale_uv(const uint8_t *u, const uint8_t *v,
                                  uint32_t sw, uint32_t sh, uint8_t *dst,
                                  uint32_t dw, uint32_t dh, size_t pitch,
                                  bool mirror, bool flip, const uint8_t *lut)
{
    bool same = sw == dw && sh == dh, half = sw == 2 * dw && sh == 2 * dh;

    if (!same && sw <= dw && sh <= dh) {
        image_sensor_enlarge(u, v, sw, sh, dst, dw, dh, pitch, 2, mirror,
                             flip, lut);
        return;
    }
    if (same && mirror) {
        g_autofree uint8_t *line = g_malloc(2 * dw);

        for (uint32_t y = 0; y < dh; y++) {
            size_t sy = flip ? dh - 1 - y : y;
            uint8_t *out = dst + y * pitch;

            IMAGE_SENSOR_KERNEL(reverse, line, u + sy * sw, dw);
            IMAGE_SENSOR_KERNEL(reverse, line + dw, v + sy * sw, dw);
            IMAGE_SENSOR_KERNEL(interleave, line, line + dw, out, dw);
            if (lut) {
                image_sensor_map(out, 2 * dw, lut);
            }
        }
        return;
    }
    if (mirror || !(same || half)) {
        image_sensor_scale(u, sw, sh, dst, dw, dh, pitch, 2, mirror, flip,
                           lut);
        image_sensor_scale(v, sw, sh, dst + 1, dw, dh, pitch, 2, mirror, flip,
                           lut);
        return;
    }
    for (uint32_t y = 0; y < dh; y++) {
        size_t sy = flip ? dh - 1 - y : y;
        uint8_t *out = dst + y * pitch;

        if (same) {
            IMAGE_SENSOR_KERNEL(interleave, u + sy * sw, v + sy * sw, out, dw);
        } else {
            size_t r = sy * 2 * sw;

            IMAGE_SENSOR_KERNEL(half_uv_row, u + r, u + r + sw, v + r,
                                v + r + sw, out, dw);
        }
        if (lut) {
            image_sensor_map(out, 2 * dw, lut);
        }
    }
}

/*
 * The scene's picture as NV12 planes @w x @h, mirrored and flipped, luma
 * put through @lut and chroma through @clut when they are given. The
 * renders of one frame (main, sub, raw) that ask the same size and
 * orientation share one scaling: scene_serial says which source frame a
 * cached picture is of. The cache keeps the scaling before the tables.
 */
static void image_sensor_scene_draw(ImageSensorState *s, uint32_t w,
                                    uint32_t h, uint8_t *luma, uint8_t *uv,
                                    bool mirror, bool flip,
                                    const uint8_t *lut, const uint8_t *clut)
{
    uint32_t sw = s->scene_cur_w, sh = s->scene_cur_h;
    uint32_t cw = (sw + 1) / 2, ch = (sh + 1) / 2;
    const uint8_t *cb = s->scene_cur + (size_t)sw * sh;
    size_t lsize = (size_t)w * h, usize = (size_t)w * (h / 2);
    ImageSensorSceneCache *c = NULL;

    bool copy = sw == w && sh == h;     /* no cheaper out of the cache */

    for (int i = 0; !copy && i < IMAGE_SENSOR_SCENE_CACHE; i++) {
        ImageSensorSceneCache *e = &s->scene_cache[i];

        if (e->buf && e->serial == s->scene_serial && e->w == w &&
            e->h == h && e->mirror == mirror && e->flip == flip) {
            image_sensor_put(luma, e->buf, lsize, lut);
            image_sensor_put(uv, e->buf + lsize, usize, clut);
            return;
        }
    }
    if (copy) {
        image_sensor_scale(s->scene_cur, sw, sh, luma, w, h, w, 1, mirror,
                           flip, lut);
        if (w >= 2 && h >= 2) {
            image_sensor_scale_uv(cb, cb + (size_t)cw * ch, cw, ch, uv, w / 2,
                                  h / 2, w, mirror, flip, clut);
        }
        return;
    }
    c = &s->scene_cache[s->scene_cache_next++ % IMAGE_SENSOR_SCENE_CACHE];
    c->buf = g_realloc(c->buf, lsize + usize);
    image_sensor_scale(s->scene_cur, sw, sh, c->buf, w, h, w, 1, mirror, flip,
                       NULL);
    if (w >= 2 && h >= 2) {
        image_sensor_scale_uv(cb, cb + (size_t)cw * ch, cw, ch,
                              c->buf + lsize, w / 2, h / 2, w, mirror, flip,
                              NULL);
    }
    image_sensor_put(luma, c->buf, lsize, lut);
    image_sensor_put(uv, c->buf + lsize, usize, clut);
    c->serial = s->scene_serial;
    c->w = w;
    c->h = h;
    c->mirror = mirror;
    c->flip = flip;
}

/* The light's tint over the scene's rows, 4:2:0 as the bars' rows are */
static void image_sensor_scene_tint(uint32_t w, uint32_t h, uint8_t *luma,
                                    uint8_t *uv, const double *g)
{
    g_autofree uint8_t *a = g_malloc0(w * 2);
    g_autofree uint8_t *b = g_malloc0(w * 2);

    for (uint32_t y = 0; y < h; y += 2) {
        bool chroma = y / 2 < h / 2, second = y + 1 < h;

        memcpy(a, luma + (size_t)y * w, w);
        memset(a + w, 128, w);
        if (chroma) {
            memcpy(a + w, uv + (size_t)(y / 2) * w, w);
        }
        memcpy(b + w, a + w, w);
        if (second) {
            memcpy(b, luma + (size_t)(y + 1) * w, w);
            image_sensor_tint_row(b, w, g);
            memcpy(luma + (size_t)(y + 1) * w, b, w);
        }
        image_sensor_tint_row(a, w, g);
        memcpy(luma + (size_t)y * w, a, w);
        if (chroma) {
            memcpy(uv + (size_t)(y / 2) * w, a + w, w);
        }
    }
}

/*
 * Mains flicker: the lamp's light pulses at twice the mains frequency as
 * 1 - d cos(W t), W = 2 pi 2 f, the mean light 1 whatever the depth d (a
 * rectified sine at d = 1: sin^2, the shape is a choice, lamps differ). A
 * line takes in the mean of it over its integration time T, which starts
 * at the frame's start plus the line's number times the line time, and
 * that has a closed form:
 *
 *   1 - d cos(W (t + T / 2)) sin(W T / 2) / (W T / 2)
 *
 * The factor is 1 where T is a whole number of the pulse's periods, and
 * bands everywhere else, which move from frame to frame as the frame
 * period is not a whole number of them. The tables for it are made for
 * the factor in steps of 1 / 256, as many as a frame's rows ask for.
 */
#define IMAGE_SENSOR_FLICKER_STEP 256

/*
 * The factor on the light of each of @h rows of the picture, whose
 * integration time is @it lines. The rows span the lines of the frame the
 * mode has, blanking included, and the line time is the model's; a model
 * that has neither spreads the frame period over the rows.
 */
static void image_sensor_flicker_rows(ImageSensorState *s, uint64_t frame,
                                      uint32_t h, double it, double *f)
{
    ImageSensorRawPart part = s->part;
    uint32_t rate = image_sensor_line_rate(s, part), fps;
    uint32_t nominal = image_sensor_mode_lines(s->model, part, &fps);
    double frame_s = (double)image_sensor_frame_ns(s, part) /
                     NANOSECONDS_PER_SECOND;
    double line_s = rate ? 1.0 / rate : frame_s / h;
    double lines = rate ? frame_s * rate : h;
    double w = 2 * M_PI * 2 * s->mains_hz;
    double half = w * it * line_s / 2;
    double amp = MIN(s->flicker_depth, 100) / 100.0 *
                 sin(half) / half;
    double t0 = frame * frame_s + it * line_s / 2;

    if (rate && nominal) {
        lines = MIN(lines, nominal);
    }
    for (uint32_t y = 0; y < h; y++) {
        f[y] = 1 - amp * cos(w * (t0 + y * lines / h * line_s));
    }
}

static unsigned image_sensor_flicker_step(double f)
{
    return MIN(lround(f * IMAGE_SENSOR_FLICKER_STEP),
               2 * IMAGE_SENSOR_FLICKER_STEP);
}

/*
 * The exposure tables through each row of the picture, by the factor
 * @f gives it on the light: @vis, @ir (of which @amb comes with the room's
 * light, the LEDs' IR is steady) and @fuse are the light of a steady one
 */
static void image_sensor_flicker_apply(uint32_t w, uint32_t h, uint8_t *luma,
                                       uint8_t *uv, const double *f,
                                       double vis, double ir, double amb,
                                       double fuse)
{
    enum { N = 2 * IMAGE_SENSOR_FLICKER_STEP + 1 };
    g_autofree uint8_t *tab = g_malloc((size_t)N * 512);
    bool built[N] = { false };

    for (uint32_t y = 0; y < h; y++) {
        unsigned q = image_sensor_flicker_step(f[y]);
        uint8_t *lut = tab + q * 512;

        if (!built[q]) {
            double k = (double)q / IMAGE_SENSOR_FLICKER_STEP;

            image_sensor_tables(vis * k, ir - amb + amb * k, fuse, lut,
                                lut + 256);
            built[q] = true;
        }
        image_sensor_map(luma + (size_t)y * w, w, lut);
        if (!(y & 1) && y / 2 < h / 2) {
            image_sensor_map(uv + (size_t)(y / 2) * w, w, lut + 256);
        }
    }
}

#include "image-sensor-lens.c.inc"

/* @sensor_noise: the sensor's noise on the luma, if the property is set */
static void image_sensor_draw(ImageSensorState *s, uint64_t frame, uint32_t w,
                              uint32_t h, uint8_t *luma, uint8_t *uv,
                              bool sensor_noise)
{
    g_autofree uint8_t *bar = g_malloc(w * 2);
    g_autofree uint8_t *ramp = g_malloc(w * 2);
    uint64_t t = s->motion ? frame : 0;
    uint32_t stripe = MAX(w / 64, 2);
    uint32_t x0 = t * w / (2 * image_sensor_fps(s, s->part)) % w;
    uint32_t bars_h = image_sensor_bars_rows(h);
    uint8_t lut[256], clut[256];
    double vis, ir, amb, it, fuse = 0;
    g_autofree double *rows = NULL;
    bool mirror = s->input & 1, flip = s->input & 2;
    bool expose, band;

    s->frame = frame;
    image_sensor_latch(s, frame);
    image_sensor_light(s, frame, &vis, &ir, &amb, &it);
    if (image_sensor_wdr(s)) {
        double r = image_sensor_wdr_ratio(s);

        if (s->exposure == IMAGE_SENSOR_SHORT) {
            vis /= r;
            ir /= r;
            amb /= r;
            it /= r;
        } else if (s->exposure == IMAGE_SENSOR_FUSED) {
            fuse = r;
        }
    }
    expose = s->model->exposure || vis != 1 || ir || fuse;
    /* the fused picture takes the long exposure's bands */
    band = s->mains_hz && s->flicker_depth && it > 0;
    if (expose) {
        image_sensor_expose(s, vis, ir, fuse, lut, clut);
    }
    if (band) {
        rows = g_new(double, h);
        image_sensor_flicker_rows(s, frame, h, it, rows);
    }
    if (!s->grey && image_sensor_scene_pick(s, frame)) {
        bool tint = image_sensor_tinted(s) && !s->untinted;
        /* the tables go in the copy of a picture that takes no tint */
        bool in_copy = expose && !s->noise && !band && !tint;

        image_sensor_scene_draw(s, w, h, luma, uv, mirror, flip,
                                in_copy && !image_sensor_identity(lut) ?
                                lut : NULL,
                                in_copy && !image_sensor_identity(clut) ?
                                clut : NULL);
        if (tint) {
            double g[3];

            image_sensor_tint(s->kelvin, g);
            image_sensor_scene_tint(w, h, luma, uv, g);
        }
        if (expose && !s->noise && !band && !in_copy) {
            image_sensor_map(luma, (size_t)w * h, lut);
            image_sensor_map(uv, (size_t)w * (h / 2), clut);
        }
        goto overlays;
    }
    for (uint32_t x = 0; x < w; x++) {
        uint32_t sx = mirror ? w - 1 - x : x;
        const uint8_t *c = image_sensor_bars[sx * 8 / w];
        bool lit = sx - x0 < stripe;

        bar[x] = lit ? 235 : c[0];
        ramp[x] = lit ? 235 : 16 + sx * 219 / w;
        bar[w + x] = lit ? 128 : c[1 + (x & 1)];
        ramp[w + x] = 128;
    }
    if (s->grey) {
        memset(bar, MIN(s->grey, 255), w);
        memset(ramp, MIN(s->grey, 255), w);
        memset(bar + w, 128, w);
    }
    if (image_sensor_tinted(s) && !s->untinted) {
        double g[3];

        image_sensor_tint(s->kelvin, g);
        image_sensor_tint_row(bar, w, g);
        image_sensor_tint_row(ramp, w, g);
    }
    /* without noise every row is one of these: expose them alone */
    if (expose && !s->noise && !band) {
        image_sensor_map(bar, w, lut);
        image_sensor_map(ramp, w, lut);
        image_sensor_map(bar + w, w, clut);
        image_sensor_map(ramp + w, w, clut);
    }
    for (uint32_t y = 0; y < h; y++) {
        uint32_t sy = flip ? h - 1 - y : y;

        memcpy(luma + y * w, sy < bars_h ? bar : ramp, w);
    }
    for (uint32_t y = 0; y < h / 2; y++) {
        uint32_t sy = flip ? h - 2 - y * 2 : y * 2;

        memcpy(uv + y * w, (sy < bars_h ? bar : ramp) + w, w);
    }
    if (s->texture && !s->grey) {
        image_sensor_texture_add(s, w, h, luma);
    }
    if (s->object) {
        /* across and back every 4 seconds, in the ramp's middle */
        uint32_t side = MIN(MAX(h / 6, 4), MIN(w, h - bars_h)) & ~1;
        uint64_t span = 2 * image_sensor_fps(s, s->part), at = t % (2 * span);
        uint32_t ox = (at < span ? at : 2 * span - at) * (w - side) / span;
        uint32_t oy = (bars_h + (h - bars_h - side) / 2) & ~1;
        bool mapped = expose && !s->noise && !band;

        ox = mirror ? w - side - ox : ox;
        oy = flip ? h - side - oy : oy;
        for (uint32_t y = oy; y < MIN(oy + side, h); y++) {
            memset(luma + y * w + ox, mapped ? lut[235] : 235, side);
        }
        for (uint32_t y = oy / 2; y < MIN((oy + side) / 2, h / 2); y++) {
            memset(uv + y * w + ox, mapped ? clut[128] : 128, side);
        }
    }
overlays:
    if (s->lens) {
        image_sensor_lens_blur(s, w, h, luma, uv);
    }
    if (s->noise) {
        for (uint32_t i = 0; i < w * h; i++) {
            uint32_t r = (i + 1) * 2654435761u ^ (uint32_t)frame * 40503u;

            r ^= r >> 15;
            r *= 2246822519u;
            r ^= r >> 13;
            luma[i] = MIN(MAX(luma[i] + (int)(r & 63) - 32, 0), 255);
        }
        if (expose && !band) {
            image_sensor_map(luma, (size_t)w * h, lut);
            image_sensor_map(uv, (size_t)w * (h / 2), clut);
        }
    }
    if (band) {
        image_sensor_flicker_apply(w, h, luma, uv, rows, vis, ir, amb, fuse);
    }
    if (sensor_noise && s->sensor_noise) {
        image_sensor_noise_luma(s, frame, w, h, luma);
    }
    if (s->stamp) {
        image_sensor_stamp(s, frame, w, h, luma, uv);
    }
    if (s->info && !s->measured) {
        image_sensor_info(s, frame, it, w, h, luma, uv);
    }
}

static inline int image_sensor_sample(const uint8_t *p, uint32_t w,
                                      uint32_t h, int x, int y)
{
    x = x < 0 ? 1 : x >= (int)w ? w - 2 : x;
    y = y < 0 ? 1 : y >= (int)h ? h - 2 : y;
    return p[(size_t)y * w + x];
}

/*
 * The picture's colours at (x, y) of a Bayer frame @raw in order @order: its
 * own sample, the neighbours' means else
 */
static void image_sensor_demosaic_at(const uint8_t *raw, uint32_t w,
                                     uint32_t h, ImageSensorBayer order,
                                     int x, int y, int *r, int *g, int *b)
{
    int p = image_sensor_sample(raw, w, h, x, y);
    int hor = (image_sensor_sample(raw, w, h, x - 1, y) +
               image_sensor_sample(raw, w, h, x + 1, y)) / 2;
    int ver = (image_sensor_sample(raw, w, h, x, y - 1) +
               image_sensor_sample(raw, w, h, x, y + 1)) / 2;
    int diag = (image_sensor_sample(raw, w, h, x - 1, y - 1) +
                image_sensor_sample(raw, w, h, x + 1, y - 1) +
                image_sensor_sample(raw, w, h, x - 1, y + 1) +
                image_sensor_sample(raw, w, h, x + 1, y + 1)) / 4;

    switch (image_sensor_bayer_at(order, x, y)) {
    case 0:
        *r = p;
        *g = (hor + ver) / 2;
        *b = diag;
        break;
    case 1:
        *r = hor;
        *g = p;
        *b = ver;
        break;
    case 2:
        *r = ver;
        *g = p;
        *b = hor;
        break;
    default:
        *r = diag;
        *g = (hor + ver) / 2;
        *b = p;
        break;
    }
}

static inline int image_sensor_clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * The picture @luma and @uv (NV12, @w apart) as a demosaic in order @to
 * makes it of the raw frame a sensor in order @from sends for it: each
 * pixel keeps the one colour its place gives it in @from, and takes the
 * others from its neighbours as @to says. A @to that puts the greens where
 * @from has red and blue takes the green from them (a magenta cast); one
 * that only swaps red and blue swaps them.
 */
static void image_sensor_demosaic_as(ImageSensorBayer from, ImageSensorBayer to,
                                     uint32_t w, uint32_t h, uint8_t *luma,
                                     uint8_t *uv)
{
    g_autofree uint8_t *raw = NULL;

    if (w < 2 || h < 2) {
        return;
    }
    raw = g_malloc((size_t)w * h);
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *c = uv + (size_t)(y / 2) * w;

        for (uint32_t x = 0; x < w; x++) {
            int l = 298 * (luma[(size_t)y * w + x] - 16);
            int u = c[x & ~1] - 128, v = (x | 1) < w ? c[x | 1] - 128 : 0;
            int at = image_sensor_bayer_at(from, x, y);

            raw[(size_t)y * w + x] = image_sensor_clamp8(
                at == 0 ? (l + 409 * v + 128) >> 8 :
                at == 3 ? (l + 516 * u + 128) >> 8 :
                          (l - 100 * u - 208 * v + 128) >> 8);
        }
    }
    for (uint32_t y = 0; y < h; y += 2) {
        for (uint32_t x = 0; x < w; x += 2) {
            int sr = 0, sg = 0, sb = 0, n = 0;

            for (uint32_t j = y; j < MIN(y + 2, h); j++) {
                for (uint32_t i = x; i < MIN(x + 2, w); i++) {
                    int r, g, b;

                    image_sensor_demosaic_at(raw, w, h, to, i, j, &r, &g, &b);
                    luma[(size_t)j * w + i] = image_sensor_clamp8(
                        16 + ((66 * r + 129 * g + 25 * b + 128) >> 8));
                    sr += r;
                    sg += g;
                    sb += b;
                    n++;
                }
            }
            sr /= n;
            sg /= n;
            sb /= n;
            uv[(size_t)(y / 2) * w + x] = image_sensor_clamp8(
                128 + ((-38 * sr - 74 * sg + 112 * sb + 128) >> 8));
            if (x + 1 < w) {
                uv[(size_t)(y / 2) * w + x + 1] = image_sensor_clamp8(
                    128 + ((112 * sr - 94 * sg - 18 * sb + 128) >> 8));
            }
        }
    }
}

void image_sensor_render_planes(ImageSensorState *s, uint64_t frame,
                                uint32_t w, uint32_t h, uint8_t *luma,
                                uint8_t *uv)
{
    image_sensor_draw(s, frame, w, h, luma, uv, true);
    if (s->isp_order >= 0) {
        ImageSensorBayer from = image_sensor_driver_bayer(s);

        if (s->isp_order != from) {
            image_sensor_demosaic_as(from, s->isp_order, w, h, luma, uv);
        }
    }
}

/* The orders the drivers give for the flip registers as they stand */
static unsigned image_sensor_driver_orders(const ImageSensorState *s)
{
    const ImageSensorModel *m = s->model;
    unsigned orders = 0;

    for (unsigned i = 0; !s->bayer_name && i < m->nflip; i++) {
        const ImageSensorFlipRow *r = &m->flip[i];

        for (unsigned k = 0; k < r->n; k++) {
            if ((s->regs[r->reg] & r->mask) == r->val[k]) {
                orders |= BIT(r->code[k]);
            }
        }
    }
    if (orders) {
        /*
         * Some drivers of a sensor flip it and keep the unflipped code
         * (the jxf37p's and os02n10's, the jxf23's and jxf22's in some
         * trees), so that one always counts as well
         */
        orders |= BIT(s->bayer);
    } else {
        orders = BIT(!s->bayer_name && m->drv_bayer ? m->drv_bayer - 1 :
                     s->bayer);
        if (!s->bayer_name && m->alt_bayer) {
            orders |= BIT(m->alt_bayer - 1);
        }
    }
    return orders;
}

ImageSensorBayer image_sensor_driver_bayer(const ImageSensorState *s)
{
    unsigned orders = image_sensor_driver_orders(s);

    return orders & BIT(s->bayer) ? s->bayer : ctz32(orders);
}

bool image_sensor_driver_says(const ImageSensorState *s, ImageSensorBayer order)
{
    return image_sensor_driver_orders(s) & BIT(order);
}

void image_sensor_set_demosaic(ImageSensorState *s, int order)
{
    s->isp_order = order;
}

/*
 * The picture's limited-range BT.601 YUV back to RGB, each pixel keeping
 * the colour its place in the sensor's Bayer order gives it
 */
void image_sensor_render_bayer(ImageSensorState *s, uint64_t frame,
                               uint32_t w, uint32_t h, uint16_t *raw)
{
    uint32_t uv_h = MAX(h / 2, 1);
    g_autofree uint8_t *luma = g_malloc((size_t)w * h);
    g_autofree uint8_t *uv = g_malloc((size_t)w * uv_h);

    double gain;
    double z[2] = { 0, 0 };

    image_sensor_latch(s, frame);
    gain = image_sensor_analog_gain(s);

    memset(uv, 128, (size_t)w * uv_h);
    image_sensor_draw(s, frame, w, h, luma, uv, false);
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *c = uv + (size_t)MIN(y / 2, uv_h - 1) * w;

        for (uint32_t x = 0; x < w; x++) {
            double l = 1.164 * (luma[(size_t)y * w + x] - 16);
            double u = c[x & ~1] - 128;
            double v = (x | 1) < w ? c[x | 1] - 128 : 0;
            double rgb;

            switch (image_sensor_bayer_at(s->bayer, x, y)) {
            case 0:
                rgb = l + 1.596 * v;
                break;
            case 3:
                rgb = l + 2.017 * u;
                break;
            default:
                rgb = l - 0.392 * u - 0.813 * v;
                break;
            }
            double sample = image_sensor_clamp(rgb) * 257;

            if (s->sensor_noise && gain > 0) {
                size_t i = (size_t)y * w + x;

                if (!(i & 1)) {
                    image_sensor_gauss(s, frame, i / 2, z);
                }
                sample += z[i & 1] * sqrt(image_sensor_noise_var(s, gain,
                                                                 sample));
            }
            raw[(size_t)y * w + x] = MIN(MAX(lround(sample), 0), 65535);
        }
    }
}

/* A latching IR-cut's pins: a pulse on the first puts it in, the second out */
static void image_sensor_ircut_pin(void *opaque, int n, int level)
{
    ImageSensorState *s = opaque;

    if (!level == s->ircut_low[n]) {
        if (s->hold) {
            s->ircut_late = n + 1;
        } else {
            s->filter_in = n == 0;
        }
    }
}

/*
 * thingino.json's pin tokens: a GPIO number, 'o' after it for active low
 * ('O' active high), or pwmN for a PWM channel where @pwm is allowed
 */
static int image_sensor_pins(const char *what, const char *spec, bool pwm,
                             int16_t *pin, bool *low, int max, Error **errp)
{
    g_auto(GStrv) tok = g_strsplit_set(spec, " ,", -1);
    int n = 0;

    for (int i = 0; tok[i]; i++) {
        const char *t = tok[i];
        size_t len = strlen(t);
        uint64_t v;

        if (!len) {
            continue;
        }
        if (n == max) {
            error_setg(errp, "image-sensor: %s takes %d pins at most", what,
                       max);
            return -1;
        }
        low[n] = t[len - 1] == 'o';
        if (pwm && g_str_has_prefix(t, "pwm") &&
            !qemu_strtou64(t + 3, NULL, 10, &v) && v < 16) {
            pin[n++] = -1 - v;
            continue;
        }
        if (t[len - 1] == 'o' || t[len - 1] == 'O') {
            len--;
        }
        g_autofree char *num = g_strndup(t, len);

        if (qemu_strtou64(num, NULL, 10, &v) || v >= 32 * 8) {
            error_setg(errp, "image-sensor: %s: bad pin '%s'", what, t);
            return -1;
        }
        pin[n++] = v;
    }
    return n;
}

static bool image_sensor_wire(ImageSensorState *s, Error **errp)
{
    int n;

    s->reset_pin = -1;
    s->gpio = object_resolve_path_type("", "ingenic-gpio", NULL);
    if (s->gpio) {
        /* the T10 to T31 CIMs' MCLK is PA15 on function 1; others: not known */
        g_autofree char *fam = object_property_get_str(s->gpio, "family",
                                                       NULL);
        static const char *const known[] = {
            "t10", "t20", "t21", "t23", "t30", "t31"
        };

        if (!fam || !*fam) {
            g_free(fam);
            fam = g_strdup("t31");
        }
        s->mclk_cpm = object_resolve_path_type("", "ingenic-t31-cpm", NULL);
        for (int i = 0; s->mclk_cpm && i < ARRAY_SIZE(known); i++) {
            if (s->mclk_gate && !strcmp(fam, known[i])) {
                s->mclk_gpio = s->gpio;
            }
        }
    }
    if (s->reset) {
        int16_t pin[1];
        bool low[1];

        if (!s->gpio) {
            error_setg(errp, "image-sensor: reset needs the SoC's GPIO");
            return false;
        }
        n = image_sensor_pins("reset", s->reset, false, pin, low, 1, errp);
        if (n < 0) {
            return false;
        }
        if (n == 1) {
            s->reset_pin = pin[0];
            s->reset_low = low[0];
        }
    }
    if (!s->ircut && !s->irled) {
        return true;
    }
    s->pwm = object_resolve_path_type("", "ingenic-pwm", NULL);
    if (!s->pwm) {
        s->pwm = object_resolve_path_type("", "ingenic-tcu", NULL);
    }
    if (!s->gpio) {
        error_setg(errp, "image-sensor: ircut and irled need the SoC's GPIO");
        return false;
    }
    if (s->irled) {
        n = image_sensor_pins("irled", s->irled, true, s->irled_pin,
                              s->irled_low, ARRAY_SIZE(s->irled_pin), errp);
        if (n < 0) {
            return false;
        }
        s->irleds = n;
    }
    if (!s->ircut) {
        return true;
    }
    n = image_sensor_pins("ircut", s->ircut, false, s->ircut_pin,
                          s->ircut_low, 2, errp);
    if (n < 0) {
        return false;
    }
    s->ircut_pins = n;
    if (n == 2) {
        qdev_init_gpio_in_named(DEVICE(s), image_sensor_ircut_pin, "ircut", 2);
        for (int i = 0; i < 2; i++) {
            DeviceState *gpio = DEVICE(s->gpio);

            if (qdev_get_gpio_out_connector(gpio, "pad", s->ircut_pin[i])) {
                error_setg(errp, "image-sensor: pin %d is wired already",
                           s->ircut_pin[i]);
                return false;
            }
            qdev_connect_gpio_out_named(gpio, "pad", s->ircut_pin[i],
                qdev_get_gpio_in_named(DEVICE(s), "ircut", i));
        }
    }
    return true;
}

static void image_sensor_realize(DeviceState *dev, Error **errp)
{
    ERRP_GUARD();
    ImageSensorState *s = IMAGE_SENSOR(dev);
    I2CSlave *i2c = I2C_SLAVE(dev);

    for (int i = 0; i < ARRAY_SIZE(image_sensor_models); i++) {
        if (s->model_name && !strcmp(s->model_name,
                                     image_sensor_models[i].name)) {
            s->model = &image_sensor_models[i];
        }
    }
    if (!s->model) {
        g_autoptr(GString) names = g_string_new(NULL);

        for (int i = 0; i < ARRAY_SIZE(image_sensor_models); i++) {
            g_string_append_printf(names, "%s%s", i ? ", " : "",
                                   image_sensor_models[i].name);
        }
        error_setg(errp, "image-sensor: model must be one of %s", names->str);
        return;
    }
    if (!i2c->address) {
        i2c->address = s->model->addr;
    }
    s->soft_reset = image_sensor_soft_reset_of(s->model);
    s->bayer = s->model->bayer;
    s->isp_order = -1;
    if (s->bayer_name) {
        static const char *const orders[] = { "rggb", "grbg", "gbrg",
                                              "bggr" };
        int i;

        for (i = 0; i < ARRAY_SIZE(orders); i++) {
            if (!g_ascii_strcasecmp(s->bayer_name, orders[i])) {
                break;
            }
        }
        if (i == ARRAY_SIZE(orders)) {
            error_setg(errp, "image-sensor: bayer must be rggb, grbg, gbrg "
                       "or bggr");
            return;
        }
        s->bayer = i;
    }
    if (s->input >= IMAGE_SENSOR_INPUTS) {
        error_setg(errp, "image-sensor: input must be below %d",
                   IMAGE_SENSOR_INPUTS);
        return;
    }
    if (image_sensor_inputs[s->input]) {
        error_setg(errp, "image-sensor: input %u has a sensor already; give "
                   "each its own input=", s->input);
        return;
    }
    if (!image_sensor_wire(s, errp)) {
        return;
    }
    if (s->scene) {
        image_sensor_scene_open(s, errp);
        if (*errp) {
            image_sensor_scene_close(s);
            return;
        }
    }
    image_sensor_inputs[s->input] = s;
}

static void image_sensor_unrealize(DeviceState *dev)
{
    ImageSensorState *s = IMAGE_SENSOR(dev);

    if (image_sensor_inputs[s->input] == s) {
        image_sensor_inputs[s->input] = NULL;
    }
    image_sensor_scene_close(s);
    image_sensor_lens_free(s);
}

static void image_sensor_reset_hold(Object *obj, ResetType type)
{
    ImageSensorState *s = IMAGE_SENSOR(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->filter_in = true;
    s->pointer = 0;
    s->addr_bytes = 0;
    s->page = 0;
    s->npend = 0;
    s->group_open = false;
    s->reset_busy_until = 0;
    s->latch_frame = 0;
    s->n_latches = s->n_held = s->n_writes = s->n_dropped = s->n_nacked = 0;
    s->n_late = s->n_frames = s->n_skipped = 0;
    s->in_w = s->in_h = 0;
    s->rate = 0;
    s->rate_last = 0;
    /* an empty entry ends the list: PixelPlus keeps its ID in register 0 */
    for (int i = 0; i < ARRAY_SIZE(s->model->id) &&
                    (s->model->id[i].reg || s->model->id[i].val); i++) {
        s->regs[s->model->id[i].reg] = s->model->id[i].val;
    }
}

static void image_sensor_get_light(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    ImageSensorState *s = IMAGE_SENSOR(obj);
    uint32_t light = image_sensor_light_at(s, s->frame);

    visit_type_uint32(v, name, &light, errp);
}

/* "light" sets it now, "light-to" starts a ramp from where it is */
static void image_sensor_set_light(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    ImageSensorState *s = IMAGE_SENSOR(obj);
    uint32_t val;

    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    if (!strcmp(name, "light")) {
        s->light = val;
        s->ramping = false;
        return;
    }
    s->ramp_from = image_sensor_light_at(s, s->frame);
    s->ramp_frame = s->frame;
    s->light_to = val;
    s->ramping = true;
}

/* "mains-hz": 0 (steady), 50 or 60; "flicker-depth": 0 to 100 */
static void image_sensor_set_flicker(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    uint32_t *p = opaque, val;

    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    if (p == &IMAGE_SENSOR(obj)->mains_hz ? val && val != 50 && val != 60 :
        val > 100) {
        error_setg(errp, "%s: %s", name,
                   p == &IMAGE_SENSOR(obj)->mains_hz ?
                   "0, 50 or 60 expected" : "0 to 100 expected");
        return;
    }
    *p = val;
}

static void image_sensor_get_flicker(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    visit_type_uint32(v, name, opaque, errp);
}

static void image_sensor_get_flag(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    visit_type_bool(v, name, opaque, errp);
}

static void image_sensor_set_flag(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    visit_type_bool(v, name, opaque, errp);
}

static void image_sensor_get_number(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    visit_type_number(v, name, opaque, errp);
}

static void image_sensor_set_number(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    double val;

    if (visit_type_number(v, name, &val, errp)) {
        if (val < 0) {
            error_setg(errp, "image-sensor: %s must not be negative", name);
            return;
        }
        *(double *)opaque = val;
    }
}

/*
 * The fault knobs, each an "nth" to count down from now, an "every", a
 * register or a frame count, and the counters of what they did
 */
static const struct {
    const char *name;
    size_t off;
} image_sensor_knobs[] = {
    { "latch-hold-nth", offsetof(ImageSensorState, latch_hold_nth) },
    { "latch-hold-every", offsetof(ImageSensorState, latch_hold_every) },
    { "latch-hold-frames", offsetof(ImageSensorState, latch_hold_frames) },
    { "drop-nth", offsetof(ImageSensorState, drop_nth) },
    { "drop-every", offsetof(ImageSensorState, drop_every) },
    { "drop-reg", offsetof(ImageSensorState, drop_reg) },
    { "late-reg", offsetof(ImageSensorState, late_reg) },
    { "late-frames", offsetof(ImageSensorState, late_frames) },
    { "skip-nth", offsetof(ImageSensorState, skip_nth) },
    { "skip-every", offsetof(ImageSensorState, skip_every) },
}, image_sensor_counters[] = {
    { "latches", offsetof(ImageSensorState, n_latches) },
    { "latches-held", offsetof(ImageSensorState, n_held) },
    { "writes", offsetof(ImageSensorState, n_writes) },
    { "writes-dropped", offsetof(ImageSensorState, n_dropped) },
    { "writes-nacked", offsetof(ImageSensorState, n_nacked) },
    { "writes-late", offsetof(ImageSensorState, n_late) },
    { "frames", offsetof(ImageSensorState, n_frames) },
    { "frames-skipped", offsetof(ImageSensorState, n_skipped) },
};

static void image_sensor_init(Object *obj)
{
    ImageSensorState *s = IMAGE_SENSOR(obj);

    s->light = 100;
    s->light_to = 100;
    s->light_secs = 10;
    s->ambient_ir = 50;
    s->ir = 100;
    s->flicker_depth = 100;
    s->motion = true;
    s->scene_fd = -1;
    s->latch = true;
    s->drop_reg = UINT32_MAX;
    s->late_reg = UINT32_MAX;
    s->late_frames = 1;
    s->latch_hold_frames = 1;
    object_property_add(obj, "latch", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->latch);
    object_property_add(obj, "nack", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->nack);
    for (int i = 0; i < ARRAY_SIZE(image_sensor_knobs); i++) {
        object_property_add_uint32_ptr(obj, image_sensor_knobs[i].name,
            (uint32_t *)((char *)s + image_sensor_knobs[i].off),
            OBJ_PROP_FLAG_READWRITE);
    }
    for (int i = 0; i < ARRAY_SIZE(image_sensor_counters); i++) {
        object_property_add_uint64_ptr(obj, image_sensor_counters[i].name,
            (uint64_t *)((char *)s + image_sensor_counters[i].off),
            OBJ_PROP_FLAG_READ);
    }
    object_property_add(obj, "light", "uint32",
                        &uint32_type_info, image_sensor_get_light,
                        image_sensor_set_light, NULL, NULL);
    object_property_add(obj, "light-to", "uint32", &uint32_type_info, NULL,
                        image_sensor_set_light, NULL, NULL);
    object_property_add_uint32_ptr(obj, "light-secs", &s->light_secs,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "kelvin", &s->kelvin,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "raw-r", &s->raw_r,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "raw-b", &s->raw_b,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "grey", &s->grey,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "ambient-ir", &s->ambient_ir,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "ir", &s->ir,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add(obj, "mains-hz", "uint32", &uint32_type_info,
                        image_sensor_get_flicker, image_sensor_set_flicker,
                        NULL, &s->mains_hz);
    object_property_add(obj, "flicker-depth", "uint32", &uint32_type_info,
                        image_sensor_get_flicker, image_sensor_set_flicker,
                        NULL, &s->flicker_depth);
    s->lens_blur = 150;
    s->blur = g_new0(ImageSensorBlur, LENS_BLUR_SLOTS);
    object_property_add(obj, "lens", "bool", &bool_type_info,
                        image_sensor_get_flag, image_sensor_set_flag, NULL,
                        &s->lens);
    object_property_add_uint32_ptr(obj, "focus", &s->focus,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "zoom", &s->zoom,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "subject-distance", &s->subject_mm,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "lens-blur", &s->lens_blur,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "texture", &s->texture,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add(obj, "object", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->object);
    object_property_add(obj, "motion", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->motion);
    object_property_add(obj, "stamp", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->stamp);
    object_property_add(obj, "info", "bool",
                        &bool_type_info, image_sensor_get_flag,
                        image_sensor_set_flag, NULL, &s->info);
    object_property_add(obj, "read-noise", "number",
                        &number_type_info, image_sensor_get_number,
                        image_sensor_set_number, NULL, &s->read_noise);
    object_property_add(obj, "shot-noise", "number",
                        &number_type_info, image_sensor_get_number,
                        image_sensor_set_number, NULL, &s->shot_noise);
}

static const VMStateDescription vmstate_image_sensor_pending = {
    .name = "image-sensor/pending",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(reg, ImageSensorPending),
        VMSTATE_UINT8(data, ImageSensorPending),
        VMSTATE_UINT8(old, ImageSensorPending),
        VMSTATE_BOOL(landed, ImageSensorPending),
        VMSTATE_BOOL_V(held, ImageSensorPending, 2),
        VMSTATE_UINT64(due, ImageSensorPending),
        VMSTATE_END_OF_LIST()
    }
};

static bool image_sensor_reset_busy_needed(void *opaque)
{
    ImageSensorState *s = opaque;

    return s->reset_busy_until != 0;
}

static const VMStateDescription vmstate_image_sensor_reset_busy = {
    .name = "image-sensor/reset-busy",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = image_sensor_reset_busy_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(reset_busy_until, ImageSensorState),
        VMSTATE_END_OF_LIST()
    }
};

static bool image_sensor_flicker_needed(void *opaque)
{
    ImageSensorState *s = opaque;

    return s->mains_hz != 0;
}

static const VMStateDescription vmstate_image_sensor_flicker = {
    .name = "image-sensor/flicker",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = image_sensor_flicker_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mains_hz, ImageSensorState),
        VMSTATE_UINT32(flicker_depth, ImageSensorState),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * The size and the rate are not saved: the next frame tells the one, those of
 * a second the other
 */
static bool image_sensor_info_needed(void *opaque)
{
    ImageSensorState *s = opaque;

    return s->info;
}

static const VMStateDescription vmstate_image_sensor_info = {
    .name = "image-sensor/info",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = image_sensor_info_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(info, ImageSensorState),
        VMSTATE_END_OF_LIST()
    }
};

static bool image_sensor_lens_needed(void *opaque)
{
    ImageSensorState *s = opaque;

    return s->lens || s->texture;
}

static const VMStateDescription vmstate_image_sensor_lens = {
    .name = "image-sensor/lens",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = image_sensor_lens_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(lens, ImageSensorState),
        VMSTATE_UINT32(focus, ImageSensorState),
        VMSTATE_UINT32(zoom, ImageSensorState),
        VMSTATE_UINT32(subject_mm, ImageSensorState),
        VMSTATE_UINT32(lens_blur, ImageSensorState),
        VMSTATE_UINT32(texture, ImageSensorState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_image_sensor = {
    .name = TYPE_IMAGE_SENSOR,
    .version_id = 5,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, ImageSensorState),
        VMSTATE_UINT8_ARRAY(regs, ImageSensorState, 65536),
        VMSTATE_UINT16(pointer, ImageSensorState),
        VMSTATE_UINT8(addr_bytes, ImageSensorState),
        VMSTATE_UINT8(page, ImageSensorState),
        VMSTATE_UINT32(light, ImageSensorState),
        VMSTATE_UINT32(light_to, ImageSensorState),
        VMSTATE_UINT32(light_secs, ImageSensorState),
        VMSTATE_UINT32(kelvin, ImageSensorState),
        VMSTATE_UINT32_V(raw_r, ImageSensorState, 4),
        VMSTATE_UINT32_V(raw_b, ImageSensorState, 4),
        VMSTATE_UINT32(ambient_ir, ImageSensorState),
        VMSTATE_UINT32(ir, ImageSensorState),
        VMSTATE_BOOL(object, ImageSensorState),
        VMSTATE_BOOL(motion, ImageSensorState),
        VMSTATE_BOOL(stamp, ImageSensorState),
        VMSTATE_UINT64(frame, ImageSensorState),
        VMSTATE_UINT64(ramp_frame, ImageSensorState),
        VMSTATE_UINT32(ramp_from, ImageSensorState),
        VMSTATE_BOOL(ramping, ImageSensorState),
        VMSTATE_BOOL(filter_in, ImageSensorState),
        VMSTATE_BOOL_V(latch, ImageSensorState, 5),
        VMSTATE_UINT32_V(npend, ImageSensorState, 5),
        VMSTATE_STRUCT_ARRAY(pend, ImageSensorState, IMAGE_SENSOR_PENDING, 5,
                             vmstate_image_sensor_pending,
                             ImageSensorPending),
        VMSTATE_BOOL_V(group_open, ImageSensorState, 5),
        VMSTATE_UINT64_V(latch_frame, ImageSensorState, 5),
        VMSTATE_UINT32_V(latch_hold_nth, ImageSensorState, 5),
        VMSTATE_UINT32_V(latch_hold_every, ImageSensorState, 5),
        VMSTATE_UINT32_V(latch_hold_frames, ImageSensorState, 5),
        VMSTATE_UINT32_V(drop_nth, ImageSensorState, 5),
        VMSTATE_UINT32_V(drop_every, ImageSensorState, 5),
        VMSTATE_UINT32_V(drop_reg, ImageSensorState, 5),
        VMSTATE_UINT32_V(late_reg, ImageSensorState, 5),
        VMSTATE_UINT32_V(late_frames, ImageSensorState, 5),
        VMSTATE_UINT32_V(skip_nth, ImageSensorState, 5),
        VMSTATE_UINT32_V(skip_every, ImageSensorState, 5),
        VMSTATE_BOOL_V(nack, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_latches, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_held, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_writes, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_dropped, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_nacked, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_late, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_frames, ImageSensorState, 5),
        VMSTATE_UINT64_V(n_skipped, ImageSensorState, 5),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_image_sensor_reset_busy,
        &vmstate_image_sensor_flicker,
        &vmstate_image_sensor_info,
        &vmstate_image_sensor_lens,
        NULL
    }
};

static const Property image_sensor_props[] = {
    DEFINE_PROP_STRING("model", ImageSensorState, model_name),
    DEFINE_PROP_UINT32("fps", ImageSensorState, fps, 0),
    DEFINE_PROP_UINT32("input", ImageSensorState, input, 0),
    DEFINE_PROP_BOOL("noise", ImageSensorState, noise, false),
    DEFINE_PROP_BOOL("sensor-noise", ImageSensorState, sensor_noise, false),
    DEFINE_PROP_STRING("ircut", ImageSensorState, ircut),
    DEFINE_PROP_STRING("irled", ImageSensorState, irled),
    DEFINE_PROP_STRING("scene", ImageSensorState, scene),
    DEFINE_PROP_STRING("bayer", ImageSensorState, bayer_name),
    DEFINE_PROP_STRING("reset", ImageSensorState, reset),
    DEFINE_PROP_STRING("vendor", ImageSensorState, vendor),
    DEFINE_PROP_STRING("soc", ImageSensorState, soc),
    DEFINE_PROP_BOOL("mclk-gate", ImageSensorState, mclk_gate, true),
    DEFINE_PROP_UINT32("reset-busy-us", ImageSensorState, reset_busy_us,
                       UINT32_MAX),
};

static void image_sensor_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Camera image sensor (I2C control)";
    dc->realize = image_sensor_realize;
    dc->unrealize = image_sensor_unrealize;
    dc->vmsd = &vmstate_image_sensor;
    rc->phases.hold = image_sensor_reset_hold;
    device_class_set_props(dc, image_sensor_props);
    k->event = image_sensor_event;
    k->send = image_sensor_send;
    k->recv = image_sensor_recv;
}

static const TypeInfo image_sensor_type_info = {
    .name = TYPE_IMAGE_SENSOR,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(ImageSensorState),
    .instance_init = image_sensor_init,
    .class_init = image_sensor_class_init,
};

static void image_sensor_register_types(void)
{
    type_register_static(&image_sensor_type_info);
}

type_init(image_sensor_register_types)
