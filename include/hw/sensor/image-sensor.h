/*
 * A camera image sensor's I2C control interface
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SENSOR_IMAGE_SENSOR_H
#define HW_SENSOR_IMAGE_SENSOR_H

#include "hw/i2c/i2c.h"
#include "qemu/thread.h"
#include "qom/object.h"

#define TYPE_IMAGE_SENSOR "image-sensor"
OBJECT_DECLARE_SIMPLE_TYPE(ImageSensorState, IMAGE_SENSOR)

/* The video inputs sensors can feed: VICs, or a MIPI switch's ports */
#define IMAGE_SENSOR_INPUTS 4

typedef struct ImageSensorModel ImageSensorModel;
typedef struct ImageSensorSoftReset ImageSensorSoftReset;
typedef struct ImageSensorRaw ImageSensorRaw;
typedef struct ImageSensorBlur ImageSensorBlur;

#define IMAGE_SENSOR_SCENE_CACHE 4

/* A scene picture scaled once: NV12 planes of w x h, of source frame serial */
typedef struct ImageSensorSceneCache {
    uint8_t *buf;
    uint64_t serial;
    uint32_t w, h;
    bool mirror, flip;
} ImageSensorSceneCache;

/*
 * A grey's raw R and B against its G, in 1/256ths, for a model with no
 * response of its own: an OS04D10's in daylight, and for the Apical parts
 * (T10, T20, T30) a JXF23's in a room lit by a white LED
 */
#define IMAGE_SENSOR_RAW_R 144
#define IMAGE_SENSOR_RAW_B 105
#define IMAGE_SENSOR_RAW_APICAL_R 129
#define IMAGE_SENSOR_RAW_APICAL_B 142

/*
 * The parts whose tuning files give a model its raw response; the same
 * sensor's differs from part to part. They also tell apart a sensor's modes
 * whose registers look alike under two SoCs' drivers (ImageSensorLineMode).
 */
typedef enum ImageSensorRawPart {
    IMAGE_SENSOR_PART_NONE,
    IMAGE_SENSOR_PART_T21,
    IMAGE_SENSOR_PART_T23,
    IMAGE_SENSOR_PART_T31,
    IMAGE_SENSOR_PART_T32,
    IMAGE_SENSOR_PART_T40,
    IMAGE_SENSOR_PART_T41,
    IMAGE_SENSOR_PART_T33,
    IMAGE_SENSOR_PART_T32PRO,
    IMAGE_SENSOR_PART_APICAL,       /* the T10, T20 and T30's files */
    IMAGE_SENSOR_PART_I6C,          /* SigmaStar Infinity6C drivers */
} ImageSensorRawPart;

/*
 * A Bayer order by its first two lines, numbered as the Apical core's
 * 0x80018 is: the sample at (x, y) has the colour of position
 * image_sensor_bayer_at() in an RGGB cell
 */
typedef enum ImageSensorBayer {
    IMAGE_SENSOR_RGGB,          /* R Gr / Gb B */
    IMAGE_SENSOR_GRBG,          /* Gr R / B Gb */
    IMAGE_SENSOR_GBRG,          /* Gb B / R Gr */
    IMAGE_SENSOR_BGGR,          /* B Gb / Gr R */
} ImageSensorBayer;

/* The position in an RGGB cell (0 R, 1 Gr, 2 Gb, 3 B) of @order's (x, y) */
static inline unsigned image_sensor_bayer_at(ImageSensorBayer order,
                                             uint32_t x, uint32_t y)
{
    return ((y & 1) << 1 | (x & 1)) ^ order;
}

/* ffmpeg's name for @order in 16-bit little-endian samples */
static inline const char *image_sensor_bayer_pixfmt(ImageSensorBayer order)
{
    static const char *const pixfmt[] = {
        "bayer_rggb16le", "bayer_grbg16le", "bayer_gbrg16le", "bayer_bggr16le",
    };

    return pixfmt[order & 3];
}

/* Which of a WDR sensor's exposures a picture shows */
typedef enum ImageSensorExposureSel {
    IMAGE_SENSOR_FUSED,         /* both, as the ISP fuses them */
    IMAGE_SENSOR_LONG,
    IMAGE_SENSOR_SHORT,
} ImageSensorExposureSel;

/*
 * A register write waiting for the frame boundary that applies it: @old is
 * what the register held before it, so that the picture can be taken from
 * the registers as the frame boundaries so far left them
 */
#define IMAGE_SENSOR_PENDING 32

typedef struct ImageSensorPending {
    uint16_t reg;
    uint8_t data;
    uint8_t old;
    bool landed;
    bool held;                  /* a fault has held it back once */
    uint64_t due;               /* the frame it lands at; ~0: not yet known */
} ImageSensorPending;

struct ImageSensorState {
    I2CSlave parent_obj;

    char *model_name;
    const ImageSensorModel *model;
    uint32_t fps;               /* "fps": the most it runs at, 0: no limit */
    uint32_t input;             /* the video input it feeds */
    bool noise;                 /* over the scene's luma, each frame anew */
    bool sensor_noise;          /* per Bayer sample, as a sensor's */
    double read_noise;          /* its sigma at 1x gain, 0: measured */
    double shot_noise;          /* its variance per level, 0: measured */
    uint32_t light;             /* the scene's brightness, percent */
    uint32_t light_to;          /* where a ramp from light goes */
    uint32_t light_secs;        /* in that many seconds of frames */
    uint32_t kelvin;            /* the light's colour, 0: as rendered */
    uint32_t raw_r;             /* a grey's raw R/G and B/G, 1/256ths, */
    uint32_t raw_b;             /* whatever the light: 0, the model's */
    uint32_t grey;              /* a flat grey of this luma, 0: the scene */
    uint32_t ambient_ir;        /* its IR, percent of its visible light */
    uint32_t ir;                /* the IR LEDs' at full power, percent */
    uint32_t mains_hz;          /* the light's mains: 50 or 60, 0: steady */
    uint32_t flicker_depth;     /* its swing, percent of the mean light */
    ImageSensorRawPart part;    /* the SoC part last asking its timing */
    bool object;                /* a square crossing the ramp */
    bool motion;                /* the stripe and the square move */
    bool stamp;                 /* the frame number in cells, top left */
    bool info;                  /* what it was taken from, in text */
    char *vendor;               /* the machine's, for the text */
    char *soc;
    uint32_t in_w, in_h;        /* what its video input takes, 0: not told */
    uint32_t rate;              /* measured, 1/1000 fps, 0: not yet */
    int64_t rate_since;         /* since this QEMU_CLOCK_VIRTUAL ns */
    int64_t rate_last;          /* the last frame's, 0: none yet */
    uint32_t rate_frames;
    char *ircut;                /* thingino.json's pins: one, or two */
    char *irled;                /* GPIOs, or pwmN channels */
    char *scene;                /* a YUV4MPEG2 file or FIFO, else the bars */
    bool lens;                  /* the picture blurs with the focus' error */
    uint32_t focus, zoom;       /* the lens' places, steps from its stop */
    uint32_t subject_mm;        /* the subject's distance, 0: infinity */
    uint32_t lens_blur;         /* milli-pixels of blur a focus step */
    uint32_t texture;           /* luma levels of texture on the bars */
    int8_t *tex_tile;
    ImageSensorBlur *blur;      /* the planes of a few sizes, kept */
    uint64_t blur_used;
    char *bayer_name;           /* "rggb" to "bggr", else the model's */
    ImageSensorBayer bayer;     /* the order its raw samples come in */
    int isp_order;              /* the order the ISP demosaics in, -1: its */
                                /* own (set by the ISP before each frame) */
    bool mclk_gate;             /* answer only with MCLK, if the pad is known */
    char *reset;                /* its reset pin as thingino.json gives it */

    int scene_fd;
    bool scene_stream;          /* a FIFO: the latest frame, else a loop */
    uint32_t scene_w, scene_h;  /* of the stream or file */
    size_t scene_fsize;         /* a frame's bytes, 4:2:0 planar */
    off_t scene_off;            /* a file's first frame */
    uint64_t scene_frames;      /* a file's frames */
    uint8_t *scene_cur;         /* the frame in use, or NULL */
    uint8_t *scene_acc;         /* a stream's frame filling up (its thread) */
    uint8_t *scene_ready;       /* the latest complete one, under scene_lock */
    uint32_t scene_ready_w, scene_ready_h;
    bool scene_ready_new;
    QemuMutex scene_lock;
    QemuThread scene_thread;
    bool scene_thread_up;
    bool scene_quit;
    uint32_t scene_cur_w, scene_cur_h;
    uint64_t scene_cur_idx;     /* a file's frame in scene_cur */
    uint64_t scene_polled;      /* the frame a stream was last read at */
    bool scene_polled_valid;
    int scene_state;            /* a stream's parser */
    size_t scene_fill;          /* bytes of the line or the body so far */
    char scene_line[256];
    uint64_t scene_serial;      /* counts the frames scene_cur has held */
    ImageSensorSceneCache scene_cache[IMAGE_SENSOR_SCENE_CACHE];
    unsigned scene_cache_next;
    /* the exposure tables last made, and the light (vis, ir, fuse) of them */
    double expose_key[3];
    uint8_t expose_lut[256], expose_clut[256];
    bool expose_valid;

    bool latch;                 /* writes land at frame boundaries */
    ImageSensorPending pend[IMAGE_SENSOR_PENDING];
    uint32_t npend;
    bool group_open;            /* between a group hold's open and close */
    uint64_t latch_frame;       /* the frame the boundary last ran for */
    /* fault knobs: an Nth is counted down from now, 0 is off */
    uint32_t latch_hold_nth, latch_hold_every, latch_hold_frames;
    uint32_t drop_nth, drop_every, drop_reg, late_reg, late_frames;
    uint32_t skip_nth, skip_every;
    bool nack;                  /* a dropped write is NACKed, else lost */
    const ImageSensorSoftReset *soft_reset;
    uint32_t reset_busy_us;     /* NACK this long after a soft reset */
    int64_t reset_busy_until;   /* in QEMU_CLOCK_VIRTUAL ns, 0: answering */
    /* what the knobs did */
    uint64_t n_latches, n_held, n_writes, n_dropped, n_nacked, n_late;
    uint64_t n_frames, n_skipped;

    uint8_t regs[65536];        /* by address, or page and address */
    unsigned hold;              /* image_sensor_hold()s in force */
    GArray *held;               /* the writes they keep back, in order */
    double held_leds;           /* the IR LEDs' power as the hold began */
    uint8_t ircut_late;         /* an IR-cut pulse during it: pin + 1 */
    uint16_t pointer;           /* the register the next byte goes to */
    uint8_t addr_bytes;         /* address bytes taken in this write */
    uint8_t page;               /* GalaxyCore's 0xfe */
    uint32_t traced_lines;      /* the exposure as last traced */
    uint32_t traced_gain;
    bool traced_filter;         /* the IR state as last traced */
    long traced_leds;
    long traced_light;

    ImageSensorExposureSel exposure;    /* what render puts out */
    bool untinted;                      /* without the light's tint */
    bool measured;                      /* for statistics: without the text */
    uint64_t frame;             /* the last frame rendered */
    uint64_t ramp_frame;        /* the frame a ramp started at */
    uint32_t ramp_from;
    bool ramping;
    bool filter_in;             /* the IR-cut filter blocks IR */
    Object *gpio;               /* the SoC's, for the pins' levels */
    Object *pwm;
    uint8_t ircut_pins;         /* 1: its level, 2: pulses, latched */
    int16_t ircut_pin[2];
    bool ircut_low[2];          /* active low */
    uint8_t irleds;
    /* where its MCLK comes from, on a SoC whose pad is known */
    Object *mclk_gpio;
    Object *mclk_cpm;
    int16_t reset_pin;          /* -1: none */
    bool reset_low;
    int16_t irled_pin[4];       /* a GPIO, or -1 - a PWM channel */
    bool irled_low[4];
};

/* The sensor on video input @input, or NULL */
ImageSensorState *image_sensor_find(unsigned input);

/*
 * Register writes over I2C wait while the sensor is held, reads see them,
 * and image_sensor_release() of the last hold stores them in order: a frame
 * drawn between the two sees one set of registers however the guest runs
 * meanwhile. Under the BQL, as the I2C bus is.
 */
void image_sensor_hold(ImageSensorState *s);
void image_sensor_release(ImageSensorState *s);

/*
 * A frame boundary: the writes due by @frame land. False if the sensor
 * puts this frame out no more (the skip-nth and skip-every knobs), which a
 * video input that counts frames calls once for each
 */
bool image_sensor_frame_start(ImageSensorState *s, uint64_t frame);

/* The size of the frames the video input takes, for the "info" text */
void image_sensor_set_size(ImageSensorState *s, uint32_t w, uint32_t h);

/* Out of standby: sending frames */
bool image_sensor_streaming(ImageSensorState *s);
/* Held (image_sensor_hold()) with a write waiting that puts it in standby */
bool image_sensor_stopping(ImageSensorState *s);

/*
 * Lines a second the sensor sends: the pixel clock over the line length, as
 * the registers the guest wrote to the sensor set them, for a model that
 * tells its modes (the frame length does not enter: blanking stretches for
 * a lower frame rate and the line rate stays). Else, or before the guest has
 * written a mode the model knows, the mode the driver of @part (the T21,
 * T23, else the T31) starts in: total lines times the nominal frame rate.
 * 0 for a model whose mode is not known
 */
uint32_t image_sensor_line_rate(ImageSensorState *s, ImageSensorRawPart part);
/*
 * The time between frames: the registers the guest has written (frame length
 * over line rate) give it, for a model that has a line_time and a mode that
 * matches, up to the rate that mode's row is set for (30 a second where it
 * is not set above that). Else 1/30 s. A given "fps" is the
 * shortest it gets: the frame rate never exceeds it.
 */
int64_t image_sensor_frame_ns(ImageSensorState *s, ImageSensorRawPart part);
/* The frame rate that is, rounded, at least 1 */
uint32_t image_sensor_fps(ImageSensorState *s, ImageSensorRawPart part);

/* In its two-exposure WDR mode */
bool image_sensor_wdr(ImageSensorState *s);

/*
 * Whether the picture follows the exposure and gain the guest writes to the
 * sensor. Without a table the scene renders at its reference whatever AE
 * writes, and AE's loop is open: its exposure and gain climb for as long as
 * the stream runs.
 */
bool image_sensor_exposure_modelled(ImageSensorState *s);

/*
 * Frame @frame of the scene as the ISP outputs it: NV12, @w x @h, packed;
 * in WDR mode its two exposures fused
 */
void image_sensor_render(ImageSensorState *s, uint64_t frame, uint32_t w,
                         uint32_t h, uint8_t *nv12);

/*
 * The same for the statistics, of one exposure alone in WDR mode: without
 * the "info" text, which a guest's AE and AWB would take for the scene
 */
void image_sensor_render_exposure(ImageSensorState *s, uint64_t frame,
                                  uint32_t w, uint32_t h, uint8_t *nv12,
                                  ImageSensorExposureSel exposure);

/* The same, its luma at @luma and chroma at @uv, both @w apart */
void image_sensor_render_planes(ImageSensorState *s, uint64_t frame,
                                uint32_t w, uint32_t h, uint8_t *luma,
                                uint8_t *uv);

/*
 * The order the guest's driver declares for @s's readout, for the flip
 * registers as they stand: the sensor's order, but where its driver starts
 * it flipped or switches the code with the flip. A model whose drivers give
 * more than one for the same registers (the 3.10 and 4.4 ones differ) has
 * image_sensor_driver_says() for each; image_sensor_driver_bayer() is the
 * order the raw frame is taken to be in.
 */
ImageSensorBayer image_sensor_driver_bayer(const ImageSensorState *s);
bool image_sensor_driver_says(const ImageSensorState *s,
                              ImageSensorBayer order);

/*
 * The ISP demosaics @s's frames in @order (-1: the sensor's own): its
 * pictures are what a demosaic in that order makes of the raw frame, which
 * stays the sensor's
 */
void image_sensor_set_demosaic(ImageSensorState *s, int order);

/*
 * The factors that take the linear light of the picture @s renders to the
 * raw signal its sensor gives for it on @part (R, G, B; G is 1): the
 * sensor's raw response in the scene's light, with the tint the light puts
 * on the picture taken out. False, @f untouched, for a model with no
 * response of its own on @part and no raw-r or raw-b: the caller's default.
 */
bool image_sensor_raw_factors(ImageSensorState *s, ImageSensorRawPart part,
                              double f[3]);

/*
 * The raw signal of a grey in the scene's light, as factors on the linear
 * light of the picture image_sensor_render_untinted() renders (R, G, B).
 * False, @f untouched, where image_sensor_raw_factors() is.
 */
bool image_sensor_raw_response(ImageSensorState *s, ImageSensorRawPart part,
                               double f[3]);

/* @n bytes of @src through the 256-byte table @lut into @dst */
void image_sensor_lookup(uint8_t *dst, const uint8_t *src, size_t n,
                         const uint8_t *lut);

/*
 * Frame @frame of one exposure with the light's tint left out, which the
 * 8-bit chroma of a dim picture cannot hold
 */
bool image_sensor_tinted(const ImageSensorState *s);
void image_sensor_render_untinted(ImageSensorState *s, uint64_t frame,
                                  uint32_t w, uint32_t h, uint8_t *nv12,
                                  ImageSensorExposureSel exposure);

/*
 * The same as the sensor sends it, before any ISP: one colour a pixel in
 * the sensor's Bayer order (bayer), each full scale at 0xffff
 */
void image_sensor_render_bayer(ImageSensorState *s, uint64_t frame,
                               uint32_t w, uint32_t h, uint16_t *raw);

#endif
