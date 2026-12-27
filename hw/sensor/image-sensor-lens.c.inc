/*
 * The image sensor's lens ("lens"): the picture is as sharp as the focus
 * is near the best one, which a zoom position and the subject's distance
 * set, and a "texture" for the focus to find
 *
 * Nothing here is measured on a lens: the numbers are those of a 4x
 * varifocal lens of the kind a pan and zoom camera has, and invented. Where
 * a stock autofocus must find its peak, the tracking curve below is fitted
 * to the places such a firmware drives its focus motor to along the zoom.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#define LENS_ZOOM_STEPS 400         /* the zoom's travel, in steps */
#define LENS_F_MIN      2.8         /* its focal lengths, mm */
#define LENS_F_MAX      12.0
/* the focus' steps for a millimetre of lens-to-sensor distance */
#define LENS_STEPS_MM   100.0
/*
 * The focus step that is sharp on a far subject, by the zoom's share u of its
 * travel: END + (START - END) * (1 - u ^ P). Fitted (to within 45 steps) to
 * where a Vanhua Z55D's stock autofocus first puts its focus motor after the
 * zoom stops, over the zoom's whole travel: flat over the wide third, then
 * falling to the end, as a varifocal lens' tracking curve does.
 */
#define LENS_TRACK_START    536.6
#define LENS_TRACK_END      8.0
#define LENS_TRACK_P        3.76
/* the picture's width the blur radius is counted at */
#define LENS_W_REF      1920

/* The focus step that is sharp for the zoom and the distance now */
static double image_sensor_lens_best(const ImageSensorState *s)
{
    double u = MIN(s->zoom, LENS_ZOOM_STEPS) / (double)LENS_ZOOM_STEPS;
    double f = LENS_F_MIN + (LENS_F_MAX - LENS_F_MIN) * u;
    double best = LENS_TRACK_END + (LENS_TRACK_START - LENS_TRACK_END) *
                 (1 - pow(u, LENS_TRACK_P));

    if (s->subject_mm) {
        /* a thin lens: the image sits f * f / (d - f) beyond its focus */
        best += LENS_STEPS_MM * f * f / MAX(s->subject_mm - f, f);
    }
    return best;
}

/* The blur's radius, in pixels of a picture @w wide, 0: sharp */
static double image_sensor_lens_radius(const ImageSensorState *s, uint32_t w)
{
    double u = MIN(s->zoom, LENS_ZOOM_STEPS) / (double)LENS_ZOOM_STEPS;
    double f = LENS_F_MIN + (LENS_F_MAX - LENS_F_MIN) * u;
    /* the circle grows with the focus' error, faster for a longer lens */
    double r = fabs(s->focus - image_sensor_lens_best(s)) *
               s->lens_blur / 1000.0 * sqrt(f / LENS_F_MIN);

    return MIN(r * w / LENS_W_REF, w / 16.0);
}

/*
 * "texture": blocks of random luma at cell sizes from 1 to 64 pixels, each
 * size's a hard-edged layer of its own, so that the picture has edges at
 * every scale, as a scene's objects do, and the focus' error shows in the
 * statistics over a long range. A tile repeating every 256 pixels.
 */
#define TEXTURE_TILE 256

static uint32_t image_sensor_hash(uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    return x ^ (x >> 16);
}

static const int8_t *image_sensor_texture_tile(ImageSensorState *s)
{
    if (!s->tex_tile) {
        int8_t *t = g_malloc(TEXTURE_TILE * TEXTURE_TILE);

        for (uint32_t y = 0; y < TEXTURE_TILE; y++) {
            for (uint32_t x = 0; x < TEXTURE_TILE; x++) {
                int sum = 0;

                for (unsigned o = 0; o < 7; o++) {
                    uint32_t cx = x >> o, cy = y >> o;

                    sum += (int)(image_sensor_hash(o << 24 | cy << 12 | cx) &
                                 0xff) - 128;
                }
                t[y * TEXTURE_TILE + x] = sum / 7;
            }
        }
        s->tex_tile = t;
    }
    return s->tex_tile;
}

/* Adds the texture, @s->texture levels at the most, to @luma, @w x @h */
static void image_sensor_texture_add(ImageSensorState *s, uint32_t w,
                                     uint32_t h, uint8_t *luma)
{
    const int8_t *t = image_sensor_texture_tile(s);
    int amp = MIN(s->texture, 127);

    for (uint32_t y = 0; y < h; y++) {
        const int8_t *row = t + (y % TEXTURE_TILE) * TEXTURE_TILE;
        uint8_t *l = luma + (size_t)y * w;

        for (uint32_t x = 0; x < w; x++) {
            int v = l[x] + row[x % TEXTURE_TILE] * amp / 128;

            l[x] = MIN(MAX(v, 0), 255);
        }
    }
}

/*
 * A box blur of radius @r (the two samples a step past the box, at the
 * fraction of it left over), along the rows: of the samples of @buf at every
 * @cstep'th byte from @c, @cols of them to a row of @stride bytes, @rows
 * rows, into @tmp. The edges repeat.
 */
static void image_sensor_box_rows(const uint8_t *buf, uint8_t *tmp,
                                  uint32_t cols, uint32_t rows,
                                  uint32_t stride, uint32_t cstep, uint32_t c,
                                  double r)
{
    uint32_t n = (uint32_t)r, pad = n + 1;
    float frac = r - n, inv = 1.0f / (2 * n + 1 + 2 * frac);
    g_autofree int32_t *sums = g_new(int32_t, cols + 2 * pad + 1);
    g_autofree uint8_t *line = g_malloc(cols + 2 * pad);
    g_autofree uint8_t *out = g_malloc(cols);

    for (uint32_t y = 0; y < rows; y++) {
        const uint8_t *src = buf + (size_t)y * stride + c;
        uint8_t *dst = tmp + (size_t)y * stride + c;
        int32_t sum = 0;

        if (cstep == 1) {
            memcpy(line + pad, src, cols);
        } else {
            for (uint32_t x = 0; x < cols; x++) {
                line[pad + x] = src[x * cstep];
            }
        }
        memset(line, line[pad], pad);
        memset(line + pad + cols, line[pad + cols - 1], pad);
        sums[0] = 0;
        for (uint32_t i = 0; i < cols + 2 * pad; i++) {
            sum += line[i];
            sums[i + 1] = sum;
        }
        if (cstep == 1) {
            IMAGE_SENSOR_KERNEL(box_h, sums, line, dst, cols, 2 * n + 2, frac,
                                inv);
        } else {
            IMAGE_SENSOR_KERNEL(box_h, sums, line, out, cols, 2 * n + 2, frac,
                                inv);
            for (uint32_t x = 0; x < cols; x++) {
                dst[x * cstep] = out[x];
            }
        }
    }
}

/* The same down the columns of @tmp, every byte alike, into @buf */
static void image_sensor_box_cols(uint8_t *buf, const uint8_t *tmp,
                                  uint32_t rows, uint32_t stride, double r)
{
    uint32_t n = (uint32_t)r;
    float frac = r - n, inv = 1.0f / (2 * n + 1 + 2 * frac);
    g_autofree int32_t *acc = g_new0(int32_t, stride);

    for (int32_t i = -(int32_t)n; i <= (int32_t)n; i++) {
        const uint8_t *row = tmp + (size_t)MIN(MAX(i, 0), rows - 1) * stride;

        for (uint32_t x = 0; x < stride; x++) {
            acc[x] += row[x];
        }
    }
    for (uint32_t y = 0; y < rows; y++) {
        const uint8_t *top = tmp + (size_t)MAX((int32_t)y - (int32_t)n - 1,
                                               0) * stride;
        const uint8_t *bot = tmp + (size_t)MIN(y + n + 1, rows - 1) * stride;
        const uint8_t *in = tmp + (size_t)MAX((int32_t)y - (int32_t)n, 0) *
                            stride;

        IMAGE_SENSOR_KERNEL(box_v, top, bot, in, acc,
                            buf + (size_t)y * stride, stride, frac, inv);
    }
}

/*
 * One plane's blur, kept: the plane as it came (@in) and as it went out
 * (@out), for as long as the next one of its size comes the same, which a
 * still scene with the lens at rest does. A picture is drawn at every size
 * of the cameras' streams and statistics in turn, so there is a place for
 * the planes of a few sizes, the least recently used one given up.
 */
struct ImageSensorBlur {
    uint8_t *in, *out;
    size_t len;
    uint32_t cols, rows, stride, cstep;
    double r;                       /* the radius it was made for */
    bool valid;
    uint64_t used;
};

#define LENS_BLUR_SLOTS 8           /* the luma and the chroma of 4 sizes */

/*
 * @plane, @cols samples of @cstep bytes to each of @rows rows of @stride
 * bytes, blurred by @r pixels of the plane's own
 */
static void image_sensor_blur_plane(ImageSensorState *s, uint8_t *plane,
                                    uint32_t cols, uint32_t rows,
                                    uint32_t stride, uint32_t cstep, double r)
{
    size_t len = (size_t)stride * rows;
    ImageSensorBlur *k = NULL;

    for (int i = 0; i < LENS_BLUR_SLOTS; i++) {
        ImageSensorBlur *c = &s->blur[i];

        if (c->len && c->cols == cols && c->rows == rows &&
            c->stride == stride && c->cstep == cstep) {
            k = c;
            break;
        }
        if (!k || c->used < k->used) {
            k = c;
        }
    }
    k->used = ++s->blur_used;
    if (k->len != len || k->cols != cols || k->rows != rows ||
        k->stride != stride || k->cstep != cstep) {
        if (k->len != len) {
            g_free(k->in);
            g_free(k->out);
            k->in = g_malloc(len);
            k->out = g_malloc(len);
            k->len = len;
        }
        k->cols = cols;
        k->rows = rows;
        k->stride = stride;
        k->cstep = cstep;
        k->valid = false;
    }
    if (k->valid && k->r == r && !memcmp(k->in, plane, len)) {
        memcpy(plane, k->out, len);
        return;
    }
    memcpy(k->in, plane, len);
    if (cols * cstep != stride) {
        /* the bytes of a row that no sample covers pass through */
        memcpy(k->out, plane, len);
    }
    /* k->out is the scratch until it takes the result */
    for (uint32_t c = 0; c < cstep; c++) {
        image_sensor_box_rows(plane, k->out, cols, rows, stride, cstep, c, r);
    }
    image_sensor_box_cols(plane, k->out, rows, stride, r);
    memcpy(k->out, plane, len);
    k->r = r;
    k->valid = true;
}

/* The lens' blur of a picture's luma and chroma */
static void image_sensor_lens_blur(ImageSensorState *s, uint32_t w,
                                   uint32_t h, uint8_t *luma, uint8_t *uv)
{
    double r = image_sensor_lens_radius(s, w);

    if (r <= 0 || !w || !h) {
        return;
    }
    image_sensor_blur_plane(s, luma, w, h, w, 1, r);
    /* a chroma sample covers two pixels each way */
    if (w >= 2 && h >= 2) {
        image_sensor_blur_plane(s, uv, w / 2, h / 2, w, 2, r / 2);
    }
}

static void image_sensor_lens_free(ImageSensorState *s)
{
    g_free(s->tex_tile);
    s->tex_tile = NULL;
    for (int i = 0; i < LENS_BLUR_SLOTS; i++) {
        g_free(s->blur[i].in);
        g_free(s->blur[i].out);
        s->blur[i] = (ImageSensorBlur){ };
    }
    g_free(s->blur);
    s->blur = NULL;
}
