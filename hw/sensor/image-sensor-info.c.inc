/*
 * The image sensor's information overlay ("info"): what a still picture was
 * taken from, in text on a dark box over the ramp below the colour bars
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/* The smallest text is a font row for each of this many rows of the picture */
#define INFO_ROWS 360
#define INFO_LINES 6                    /* of the smallest text, at most */
/*
 * The columns of the smallest text, so that the box is as wide whatever the
 * numbers are (a frame's up to 7 digits), and where a line's second value goes
 */
#define INFO_COLS 45
#define INFO_TAB 32
#define INFO_BASE 12                    /* the font's rows above the line */

typedef struct ImageSensorInfo {
    struct {
        unsigned size;                  /* in the smallest text's */
        unsigned x, y;                  /* in the font's pixels */
        char text[INFO_COLS + 3];
    } run[5];
    unsigned n;
    unsigned cols, rows;                /* in the font's pixels */
} ImageSensorInfo;

static void G_GNUC_PRINTF(5, 6)
image_sensor_info_add(ImageSensorInfo *t, unsigned size, unsigned x,
                      unsigned y, const char *fmt, ...)
{
    char *text = t->run[t->n].text;
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(text, sizeof(t->run[0].text), fmt, ap);
    va_end(ap);
    t->run[t->n].size = size;
    t->run[t->n].x = x;
    t->run[t->n++].y = y;
    t->cols = MAX(t->cols, x + strlen(text) * size * FONT_WIDTH);
    t->rows = MAX(t->rows, y + size * FONT_HEIGHT);
}

/*
 * No frame for so long that the frames had stopped: a sensor in standby, a
 * video input or a streamer started again
 */
static bool image_sensor_info_paused(ImageSensorState *s, int64_t now)
{
    return now - s->rate_last > MAX(NANOSECONDS_PER_SECOND,
                                    4 * image_sensor_frame_ns(s, s->part));
}

/*
 * A frame put out: the frames of about the last second give the rate, such a
 * pause not counted in
 */
static void image_sensor_info_count(ImageSensorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool first = !s->rate_last || image_sensor_info_paused(s, now);

    s->rate_last = now;
    if (first) {
        s->rate = 0;
        s->rate_since = now;
        s->rate_frames = 0;
        return;
    }
    s->rate_frames++;
    if (now - s->rate_since >= NANOSECONDS_PER_SECOND) {
        s->rate = s->rate_frames * 1000 * NANOSECONDS_PER_SECOND /
                  (now - s->rate_since);
        s->rate_since = now;
        s->rate_frames = 0;
    }
}

/* What is known; @it is the integration time in lines, or 0 */
static void image_sensor_info_text(ImageSensorState *s, uint64_t frame,
                                   double it, ImageSensorInfo *t)
{
    double fps = (double)NANOSECONDS_PER_SECOND /
                 image_sensor_frame_ns(s, s->part);
    uint32_t rate = image_sensor_line_rate(s, s->part);
    /* without a video input, a UVC camera's guest sets a rate of its own */
    g_autofree char *mode = s->in_w && s->in_h ?
        g_strdup_printf("%s %ux%u %.4g fps", s->model->name, s->in_w, s->in_h,
                        fps) : g_strdup(s->model->name);

    if (s->vendor && s->vendor[0]) {
        image_sensor_info_add(t, 3, 0, 0, "%s", s->vendor);
    }
    if (s->soc && s->soc[0]) {
        g_autofree char *soc = g_ascii_strup(s->soc, -1);

        /* on the vendor's line */
        image_sensor_info_add(t, 2, t->n ? t->cols + 2 * FONT_WIDTH : 0,
                              t->n ? INFO_BASE : 0, "%s", soc);
    }
    image_sensor_info_add(t, 1, 0, t->rows, "%-*s frame %" PRIu64,
                          INFO_TAB - 1, mode, frame);
    if (s->rate &&
        !image_sensor_info_paused(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))) {
        image_sensor_info_add(t, 1, 0, t->rows, "measured %.2f fps",
                              s->rate / 1000.0);
    }
    if (it) {
        g_autofree char *ms = rate ? g_strdup_printf(" %.2f ms",
                                                     it * 1000 / rate) : NULL;
        g_autofree char *lines = g_strdup_printf("exposure %.5g lines%s", it,
                                                 ms ?: "");

        image_sensor_info_add(t, 1, 0, t->rows, "%-*s gain %.2fx",
                              INFO_TAB - 1, lines,
                              image_sensor_gain(s) / 1024.0);
    }
    t->cols = MAX(t->cols, INFO_COLS * FONT_WIDTH);
}

/*
 * The text over the picture, in the middle of the ramp: below the bars, or
 * between the stamp and the bars where the input's picture is upside down.
 * The place is the one for all of the lines, so that the box does not move
 * when one appears. In a picture too small for that the box reaches over the
 * bars, but starts below the stamp, and what does not fit is cut off at the
 * picture's edges.
 */
static void image_sensor_info(ImageSensorState *s, uint64_t frame, double it,
                              uint32_t w, uint32_t h, uint8_t *luma,
                              uint8_t *uv)
{
    const uint32_t full = INFO_LINES * FONT_HEIGHT + FONT_WIDTH;
    uint32_t bars_h = image_sensor_bars_rows(h);
    uint32_t cell = image_sensor_stamp_cell(w);
    bool flip = s->input & 2;
    uint32_t top = flip ? cell : bars_h, end = flip ? h - bars_h : h;
    uint32_t px = MAX(h / INFO_ROWS, 1);
    ImageSensorInfo t = { 0 };
    uint32_t bw, bh, room, x0, y0, x1, y1;

    image_sensor_info_text(s, frame, it, &t);
    /* a border of half a character's width */
    while (px > 1 && ((t.cols + FONT_WIDTH) * px > w ||
                      top + full * px > end)) {
        px--;
    }
    bw = (t.cols + FONT_WIDTH) * px;
    bh = (t.rows + FONT_WIDTH) * px;
    room = full * px;
    x0 = bw < w ? ((w - bw) / 2) & ~1 : 0;
    if (top + room <= end) {
        y0 = (top + (end - top - room) / 2 + 1) & ~1;
    } else {
        y0 = flip || cell + room > h ? cell : (h - room) & ~1;
    }
    x1 = MIN(x0 + bw, w) & ~1;
    y1 = MIN(y0 + bh, h) & ~1;
    for (uint32_t y = y0; y < y1; y++) {
        memset(luma + (size_t)y * w + x0, 16, x1 - x0);
        if (!(y & 1)) {
            memset(uv + (size_t)(y / 2) * w + x0, 128, x1 - x0);
        }
    }
    for (unsigned i = 0; i < t.n; i++) {
        uint32_t dot = t.run[i].size * px;
        uint32_t ty = y0 + (FONT_WIDTH / 2 + t.run[i].y) * px;

        for (uint32_t y = 0; y < FONT_HEIGHT * dot && ty + y < y1; y++) {
            uint8_t *row = luma + (size_t)(ty + y) * w;
            uint32_t x = x0 + (FONT_WIDTH / 2 + t.run[i].x) * px;

            for (const char *c = t.run[i].text; *c; c++) {
                uint8_t bits = vgafont16[(uint8_t)*c * FONT_HEIGHT + y / dot];

                for (int b = FONT_WIDTH - 1; b >= 0; b--, x += dot) {
                    if (extract32(bits, b, 1) && x + dot <= x1) {
                        memset(row + x, 235, dot);
                    }
                }
            }
        }
    }
}
