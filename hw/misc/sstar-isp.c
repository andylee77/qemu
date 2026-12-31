/*
 * SigmaStar Infinity6C ISP: its control and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The ISP takes the VIF's frames in real time and passes YUV on to the
 * scaler. Its pipeline banks (0x1305 up) are RIU storage. This device is
 * banks isp0, isp1 and isp2 (0x1302 to 0x1304), storage except in isp0:
 *
 *   0x00     bit 0 en_isp: frames pass only while it is set
 *   0x03     bit 0 isp2sc_en: frames go on to the scaler
 *   0x0E     bit 8 reads bit 0 (the input mask's status); 0x0F the same
 *   0x26     frame counters: bits 6:0 frames begun, 14:8 frames done;
 *            writing bit 15 zeroes them
 *   0x28 + 4 (N - 1), N = 1 to 8: group N's mask (1 masks), force, clear
 *            (W1C, reads 0) and final status
 *   0x48 + N - 1  group N's raw status
 *
 * Final status latches every source, masked or not; the line (main intc
 * IRQ 25) is raised while a group has a source that is latched and not
 * masked, and a clear write drops it. Raw status is final status, with
 * group 1 bits 9 and 10 instead the busy state as a level: bit 9 while a
 * frame passes, bit 10 between frames.
 *
 * A frame, from the VIF's "frame" outputs:
 *
 *   start   group 1 bit 12 (P0_ISPIF_VSYNC, the frame start the driver
 *           acts on) and bit 9 (busy rising); frames begun + 1; then the
 *           scaler's start
 *   end     group 2 bit 14 (P0_SW_INT_OUTPUT_DONE, at the output line of
 *           register 0x1D: the last) and group 1 bit 10 (busy falling);
 *           frames done + 1; each of the ISP's CMDQ trigger-bus sources
 *           (ISP_CMDQ_DONE, ISP0_GP_INT1 to 4, CMDQ_ISP0_INT2) once; then
 *           the scaler's end
 *
 * A frame also goes to memory when the ISP's DMA (bank 0x134E, RIU storage)
 * has block 0 enabled at the frame's end: the picture, NV12, luma by block
 * 0 and, if it is enabled too, chroma by block 1, 0x20 registers apart,
 * through the MIU MMU's view. A block has the enable in reg 0x00 bit 0, the
 * line pitch in 16-byte units in 0x02, the lines in 0x03, the width in
 * bytes in 0x05 and the address >> 4 in 0x06 and 0x07, as the scaler's
 * ports do. The vendor's job sets the enables for a frame, waits, and
 * clears them. That frame's done is in a second set of registers, for CMDQ,
 * of which this models:
 *
 *   isp0 0x54  bit 15 masks the DMA's done from CMDQ
 *   isp0 0x56  its clear (W1C, reads 0)
 *   isp0 0x57  bit 15 the DMA's done, latched
 *   isp1 0x57  bit 12 the ISP is idle, a level: no frame passes
 *
 * ISP0_GP_INT0 is the DMA's done: it comes for each frame at whose end
 * block 0 is enabled, with the source not masked, and here also when nothing
 * could be written (no address or no size, or over 8192 a side, a limit of
 * this model's). The other CMDQ sources come at every frame's end. The rest
 * of the set (0x50 to 0x57 of isp0, isp1 and isp2) is storage. A frame whose
 * VIF channel is turned off before its end leaves the ISP busy, here, until
 * a later frame ends.
 *
 * The groups' other sources are never raised, though the driver leaves many
 * of them unmasked: a camera takes 10 of these interrupts a frame, and a
 * guest here 2.
 *
 * At a frame's end, before the output done, the ISP writes its 3A
 * statistics from the image sensor's picture of the frame, each when the
 * sta bank (0x131B, RIU storage) enables it in reg 0x02, at the base its
 * pair of registers gives (address bits 19:4, then bits 31:20 in 11:0),
 * through the MIU MMU's view:
 *
 *   AE (bit 0; regs 0x08, 0x09)   32 x 32 blocks of {R, G, B, Y}, a byte
 *            each, row-major; blocks of regs 0x30, 0x31 (size - 1) from
 *            regs 0x34, 0x35
 *   AWB (bit 4; regs 0x0A, 0x0B)  {R, G, B} for each of the blocks of
 *            regs 0x40 to 0x45 (size - 1, count - 1, offset)
 *   histogram (bits 8, 12; regs 0x0C, 0x0D)  two windows of 128 u16 bins
 *            at + 0 and + 0x100, little-endian, one count for each block of
 *            regs 0x61 to 0x66 (as AWB's) inside the window of regs 0x69
 *            to 0x6C, or 0x6D to 0x70 (offset, size - 1, in blocks,
 *            across then down), binned by its Y, two values to a bin
 *
 * Each value is a block's average in linear light, 255 the sensor's full
 * scale: the picture's gamma (2.2) undone. Y is the BT.601 luma of the
 * block's R, G and B. AE and the histogram take the picture with its
 * white balanced (taps 3 and 5, regs 0x03 and 0x05; the picture's own
 * balance stands for the gains the AWB set), AWB as the sensor gives it,
 * the image sensor's raw response on each colour (regs 0x04: taps 2 and
 * 4 are before the gains). The values so follow exposure x gain up to
 * the full scale, and the vendor AE can close its loop.
 *
 * The picture is drawn at a quarter of the input's size each way (isp1
 * regs 0x30, 0x31, else the AE grid's), a sample for each 4 x 4 pixels
 * at their centre, and each sample counts in the block its centre is in.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-isp.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "hw/sensor/image-sensor.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define R_EN            0x00
#define R_ISP2SC        0x03
#define R_P0_MASK       0x0e
#define R_P1_MASK       0x0f
#define R_FRM_CNT       0x26
#define R_GROUP(n)      (0x28 + 4 * ((n) - 1))
#define R_RAW(n)        (0x48 + (n) - 1)
#define R_CMDQ_MASK1    0x54        /* the second CMDQ interrupt set */
#define R_CMDQ_CLR1     0x56
#define R_CMDQ_FINAL1   0x57
#define G_MASK          0
#define G_FORCE         1
#define G_CLR           2
#define G_FINAL         3

#define EN_ISP          BIT(0)
#define ISP2SC_EN       BIT(0)
#define MASK_STATUS     BIT(8)
#define MASK_FRAME      BIT(0)
#define FRM_CLR         BIT(15)
#define CMDQ_DMA_DONE   BIT(15)     /* isp0's */
#define CMDQ_IDLE_RAW   BIT(12)     /* isp1's */
#define CMDQ_EV_DMA     1           /* ISP0_GP_INT0, after ISP_CMDQ_DONE */

/* The DMA's bank, and in each of its blocks: */
#define DMA_BANK        0x134e
#define DMA_BLOCK       0x20
#define DMA_CTRL        0x00
#define DMA_EN          BIT(0)
#define DMA_PITCH       0x02
#define DMA_LINES       0x03
#define DMA_WIDTH       0x05
#define DMA_ADDR_LO     0x06
#define DMA_ADDR_HI     0x07
#define DMA_MAX_SIDE    8192        /* this model's, as the scaler's */

/* The statistics bank */
#define STA_BANK        0x131b
#define STA_EN          0x02
#define STA_AE_EN       BIT(0)
#define STA_AWB_EN      BIT(4)
#define STA_HIST0_EN    BIT(8)
#define STA_HIST1_EN    BIT(12)
#define STA_AE_TAP      0x03
#define STA_HIST_TAP    0x05
#define STA_AE_BASE     0x08
#define STA_AWB_BASE    0x0a
#define STA_HIST_BASE   0x0c
#define STA_AE_BLK      0x30        /* x, y size - 1 */
#define STA_AE_OFF      0x34        /* x, y */
#define STA_AWB_BLK     0x40        /* x, y size - 1; 0x42 counts - 1 */
#define STA_AWB_OFF     0x44
#define STA_HIST_BLK    0x61        /* the same as AWB's, from here */
#define STA_HIST_OFF    0x65
#define STA_HIST_WIN    0x69        /* x off, x size - 1, y off, y size - 1 */

#define AE_BLOCKS       32
#define AWB_MAX_X       128
#define AWB_MAX_Y       90
#define HIST_BINS       128
#define HIST_WIN1       0x100
#define STATS_SUB       4           /* the sampling step, in pixels */

/* isp1's input size */
#define R1_WIDTH_M1     0x30
#define R1_HEIGHT_M1    0x31

#define G1_BUSY_RISE    BIT(9)
#define G1_BUSY_FALL    BIT(10)
#define G1_VSYNC        BIT(12)
#define G2_OUTPUT_DONE  BIT(14)

static void isp_update(SStarIspState *s)
{
    bool level = false;

    for (int n = 1; n <= SSTAR_ISP_NUM_GROUPS; n++) {
        level |= (s->status[n - 1] & ~s->regs[0][R_GROUP(n) + G_MASK]) != 0;
    }
    qemu_set_irq(s->irq, level);
}

static void isp_count(SStarIspState *s, int shift)
{
    uint16_t *r = &s->regs[0][R_FRM_CNT];

    *r = deposit32(*r, shift, 7, extract32(*r, shift, 7) + 1);
}

static uint16_t isp_riu(SStarIspState *s, int bank, int reg)
{
    return address_space_lduw_le(&s->bus_as,
                                 s->riu_base + bank * 0x200 + reg * 4,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint16_t isp_sta(SStarIspState *s, int reg)
{
    return isp_riu(s, STA_BANK, reg);
}

/* A value in 0 to 255 as the picture has it, in linear light in 1/256ths */
static uint32_t isp_linear[256];

typedef uint64_t IspSum[3];

/* A grid of blocks; each column and row of samples' block, or -1 */
typedef struct IspGrid {
    uint32_t nx, ny;
    int *col, *row;
    IspSum *sum;                /* R, G, B in 1/256ths, as weighted */
    uint32_t *n;
} IspGrid;

static uint64_t isp_sta_addr(SStarIspState *s, int reg)
{
    return (uint64_t)isp_sta(s, reg) << 4 |
           (uint64_t)(isp_sta(s, reg + 1) & 0xfff) << 20;
}

/*
 * @nx x @ny blocks of @bw x @bh pixels from @x0, @y0, over samples @sw x
 * @sh of a @fw x @fh frame
 */
static void isp_grid_init(IspGrid *g, uint32_t nx, uint32_t ny,
                          uint32_t bw, uint32_t bh, uint32_t x0, uint32_t y0,
                          uint32_t sw, uint32_t sh, uint32_t fw, uint32_t fh)
{
    g->nx = nx;
    g->ny = ny;
    g->col = g_new(int, sw);
    g->row = g_new(int, sh);
    g->sum = g_new0(IspSum, nx * ny);
    g->n = g_new0(uint32_t, nx * ny);
    for (uint32_t x = 0; x < sw; x++) {
        uint32_t px = ((uint64_t)2 * x + 1) * fw / (2 * sw);

        g->col[x] = px >= x0 && (px - x0) / bw < nx ? (px - x0) / bw : -1;
    }
    for (uint32_t y = 0; y < sh; y++) {
        uint32_t py = ((uint64_t)2 * y + 1) * fh / (2 * sh);

        g->row[y] = py >= y0 && (py - y0) / bh < ny ? (py - y0) / bh : -1;
    }
}

static void isp_grid_free(IspGrid *g)
{
    g_free(g->col);
    g_free(g->row);
    g_free(g->sum);
    g_free(g->n);
}

/* Block @i's average of colour @c, in 1/256ths */
static double isp_grid_avg(const IspGrid *g, unsigned i, int c)
{
    return g->n[i] ? (double)g->sum[i][c] / g->n[i] : 0;
}

static uint8_t isp_level(double v)
{
    return MIN(lround(v / 256), 255);
}

/* A block's Y: the BT.601 luma of its averages before they are rounded */
static uint8_t isp_grid_luma(const IspGrid *g, unsigned i)
{
    return isp_level(0.299 * isp_grid_avg(g, i, 0) +
                     0.587 * isp_grid_avg(g, i, 1) +
                     0.114 * isp_grid_avg(g, i, 2));
}

/* The picture's samples into each grid, @raw[] the sensor's response */
static void isp_sample(const uint8_t *luma, const uint8_t *uv, uint32_t sw,
                       uint32_t sh, IspGrid *const *grids, const bool *wb,
                       int ngrids, const uint32_t raw[3])
{
    for (uint32_t y = 0; y < sh; y++) {
        const uint8_t *l = luma + (size_t)y * sw;
        const uint8_t *c = uv + (size_t)(y / 2) * sw;

        for (uint32_t x = 0; x < sw; x++) {
            int yy = 298 * (l[x] - 16) + 128;
            int u = c[x & ~1u] - 128, v = c[x | 1] - 128;
            uint32_t lin[3] = {
                isp_linear[MIN(MAX((yy + 409 * v) >> 8, 0), 255)],
                isp_linear[MIN(MAX((yy - 100 * u - 208 * v) >> 8, 0), 255)],
                isp_linear[MIN(MAX((yy + 516 * u) >> 8, 0), 255)],
            };

            for (int k = 0; k < ngrids; k++) {
                IspGrid *g = grids[k];
                int bx = g->col[x], by = g->row[y];
                unsigned i;

                if (bx < 0 || by < 0) {
                    continue;
                }
                i = by * g->nx + bx;
                for (int ch = 0; ch < 3; ch++) {
                    g->sum[i][ch] += wb[k] ? lin[ch] :
                                     ((uint64_t)lin[ch] * raw[ch]) >> 16;
                }
                g->n[i]++;
            }
        }
    }
}

/* A histogram window of 128 bins over the grid's blocks, by their Y */
static void isp_hist_window(SStarIspState *s, const IspGrid *g, int reg,
                            uint16_t *bins)
{
    uint32_t x0 = isp_sta(s, reg) & 0x7f;
    uint32_t x1 = x0 + (isp_sta(s, reg + 1) & 0x7f);
    uint32_t y0 = isp_sta(s, reg + 2) & 0x7f;
    uint32_t y1 = y0 + (isp_sta(s, reg + 3) & 0x7f);

    memset(bins, 0, HIST_BINS * sizeof(*bins));
    for (uint32_t y = y0; y <= MIN(y1, g->ny - 1); y++) {
        for (uint32_t x = x0; x <= MIN(x1, g->nx - 1); x++) {
            uint16_t *b = &bins[isp_grid_luma(g, y * g->nx + x) >> 1];

            *b = MIN(*b + 1, UINT16_MAX);
        }
    }
    for (int i = 0; i < HIST_BINS; i++) {
        bins[i] = cpu_to_le16(bins[i]);
    }
}

static void isp_put(SStarIspState *s, uint64_t addr, const void *p, size_t n)
{
    if (addr) {
        address_space_write(&s->miu_as, addr, MEMTXATTRS_UNSPECIFIED, p, n);
    }
}

/* Taps 3 and 5 are after the white-balance gains, 2 and 4 before */
static bool isp_tap_balanced(uint16_t tap)
{
    tap &= 0xf;
    return tap == 3 || tap == 5;
}

/* The input's size as the guest set it, false until it has */
static bool isp_input_size(SStarIspState *s, uint32_t *w, uint32_t *h)
{
    *w = s->regs[1][R1_WIDTH_M1] & 0x1fff;
    *h = s->regs[1][R1_HEIGHT_M1] & 0x1fff;
    if (!*w || !*h) {
        return false;
    }
    ++*w;
    ++*h;
    return true;
}

static void isp_statistics(SStarIspState *s)
{
    ImageSensorState *sensor = image_sensor_find(0);
    uint16_t en;
    uint32_t fw, fh, sw, sh;
    uint32_t aw, ah, wbx, wby, hbx, hby;
    double f[3] = {
        IMAGE_SENSOR_RAW_R / 256.0, 1, IMAGE_SENSOR_RAW_B / 256.0,
    };
    uint32_t raw[3];
    IspGrid ae = { 0 }, awb = { 0 }, hist = { 0 };
    IspGrid *grids[3];
    bool wb[3];
    int n = 0;
    g_autofree uint8_t *pic = NULL;

    if (!s->miu || !sensor) {
        return;
    }
    en = isp_sta(s, STA_EN);
    if (!(en & (STA_AE_EN | STA_AWB_EN | STA_HIST0_EN | STA_HIST1_EN))) {
        return;
    }
    aw = (isp_sta(s, STA_AE_BLK) & 0x7f) + 1;
    ah = (isp_sta(s, STA_AE_BLK + 1) & 0x7f) + 1;
    wbx = MIN((isp_sta(s, STA_AWB_BLK + 2) & 0x7f) + 1, AWB_MAX_X);
    wby = MIN((isp_sta(s, STA_AWB_BLK + 3) & 0x7f) + 1, AWB_MAX_Y);
    hbx = MIN((isp_sta(s, STA_HIST_BLK + 2) & 0x7f) + 1, AWB_MAX_X);
    hby = MIN((isp_sta(s, STA_HIST_BLK + 3) & 0x7f) + 1, AWB_MAX_Y);

    /* else what the AE grid spans */
    if (!isp_input_size(s, &fw, &fh)) {
        fw = (isp_sta(s, STA_AE_OFF) & 0xfff) + AE_BLOCKS * aw;
        fh = (isp_sta(s, STA_AE_OFF + 1) & 0xfff) + AE_BLOCKS * ah;
    }
    sw = MAX(fw / STATS_SUB, 2) & ~1u;
    sh = MAX(fh / STATS_SUB, 2) & ~1u;
    pic = g_malloc((size_t)sw * sh * 3 / 2);
    image_sensor_render_exposure(sensor, sensor->frame, sw, sh, pic,
                                 IMAGE_SENSOR_FUSED);

    image_sensor_raw_factors(sensor, IMAGE_SENSOR_PART_NONE, f);
    for (int i = 0; i < 3; i++) {
        raw[i] = lround(f[i] * 65536);
    }
    if (en & STA_AE_EN) {
        isp_grid_init(&ae, AE_BLOCKS, AE_BLOCKS, aw, ah,
                      isp_sta(s, STA_AE_OFF) & 0xfff,
                      isp_sta(s, STA_AE_OFF + 1) & 0xfff, sw, sh, fw, fh);
        wb[n] = isp_tap_balanced(isp_sta(s, STA_AE_TAP));
        grids[n++] = &ae;
    }
    if (en & STA_AWB_EN) {
        isp_grid_init(&awb, wbx, wby,
                      (isp_sta(s, STA_AWB_BLK) & 0x3ff) + 1,
                      (isp_sta(s, STA_AWB_BLK + 1) & 0x3ff) + 1,
                      isp_sta(s, STA_AWB_OFF) & 0xfff,
                      isp_sta(s, STA_AWB_OFF + 1) & 0xfff, sw, sh, fw, fh);
        wb[n] = false;
        grids[n++] = &awb;
    }
    if (en & (STA_HIST0_EN | STA_HIST1_EN)) {
        isp_grid_init(&hist, hbx, hby,
                      (isp_sta(s, STA_HIST_BLK) & 0x3ff) + 1,
                      (isp_sta(s, STA_HIST_BLK + 1) & 0x3ff) + 1,
                      isp_sta(s, STA_HIST_OFF) & 0xfff,
                      isp_sta(s, STA_HIST_OFF + 1) & 0xfff, sw, sh, fw, fh);
        wb[n] = isp_tap_balanced(isp_sta(s, STA_HIST_TAP));
        grids[n++] = &hist;
    }
    isp_sample(pic, pic + (size_t)sw * sh, sw, sh, grids, wb, n, raw);

    if (en & STA_AE_EN) {
        uint8_t rec[AE_BLOCKS * AE_BLOCKS][4];
        uint32_t sum = 0;

        for (unsigned i = 0; i < AE_BLOCKS * AE_BLOCKS; i++) {
            for (int c = 0; c < 3; c++) {
                rec[i][c] = isp_level(isp_grid_avg(&ae, i, c));
            }
            rec[i][3] = isp_grid_luma(&ae, i);
            sum += rec[i][3];
        }
        isp_put(s, isp_sta_addr(s, STA_AE_BASE), rec, sizeof(rec));
        trace_sstar_isp_statistics(sensor->frame,
                                   sum / (AE_BLOCKS * AE_BLOCKS));
        isp_grid_free(&ae);
    }
    if (en & STA_AWB_EN) {
        g_autofree uint8_t *rec = g_malloc(wbx * wby * 3);

        for (unsigned i = 0; i < wbx * wby; i++) {
            for (int c = 0; c < 3; c++) {
                rec[i * 3 + c] = isp_level(isp_grid_avg(&awb, i, c));
            }
        }
        isp_put(s, isp_sta_addr(s, STA_AWB_BASE), rec, wbx * wby * 3);
        isp_grid_free(&awb);
    }
    if (en & (STA_HIST0_EN | STA_HIST1_EN)) {
        uint64_t base = isp_sta_addr(s, STA_HIST_BASE);
        uint16_t bins[HIST_BINS];

        for (int w = 0; w < 2; w++) {
            if (en & (w ? STA_HIST1_EN : STA_HIST0_EN)) {
                isp_hist_window(s, &hist, STA_HIST_WIN + 4 * w, bins);
                isp_put(s, base ? base + w * HIST_WIN1 : 0, bins,
                        sizeof(bins));
            }
        }
        isp_grid_free(&hist);
    }
}

static bool isp_dma_enabled(SStarIspState *s, int k)
{
    return isp_riu(s, DMA_BANK, k * DMA_BLOCK + DMA_CTRL) & DMA_EN;
}

/* DMA block @k gets the plane @p, @w bytes by @h lines */
static void isp_dma_put(SStarIspState *s, int k, const uint8_t *p, uint32_t w,
                        uint32_t h)
{
    int r = k * DMA_BLOCK;
    uint64_t addr = ((uint64_t)isp_riu(s, DMA_BANK, r + DMA_ADDR_HI) << 16 |
                     isp_riu(s, DMA_BANK, r + DMA_ADDR_LO)) << 4;
    uint32_t pitch = (isp_riu(s, DMA_BANK, r + DMA_PITCH) & 0x1fff) * 16;
    uint32_t width = MIN(isp_riu(s, DMA_BANK, r + DMA_WIDTH), w);
    uint32_t lines = MIN(isp_riu(s, DMA_BANK, r + DMA_LINES), h);

    if (!addr || !isp_dma_enabled(s, k)) {
        return;
    }
    pitch = MAX(pitch, width);
    for (uint32_t y = 0; y < lines; y++) {
        sstar_miu_write(&s->miu_as, addr + (hwaddr)y * pitch,
                        p + (size_t)y * w, width);
    }
}

/* The frame into memory, if the DMA is on: false if it is not */
static bool isp_dma(SStarIspState *s)
{
    ImageSensorState *sensor = image_sensor_find(0);
    g_autofree uint8_t *pic = NULL;
    uint32_t w, h;

    if (!s->miu || !isp_dma_enabled(s, 0)) {
        return false;
    }
    w = isp_riu(s, DMA_BANK, DMA_WIDTH) & ~1u;
    h = isp_riu(s, DMA_BANK, DMA_LINES) & ~1u;
    if (w > DMA_MAX_SIDE || h > DMA_MAX_SIDE) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-isp: DMA: %ux%u is over %u a "
                      "side, not written\n", w, h, DMA_MAX_SIDE);
    } else if (sensor && w && h) {
        pic = g_malloc((size_t)w * h * 3 / 2);
        image_sensor_render(sensor, sensor->frame, w, h, pic);
        isp_dma_put(s, 0, pic, w, h);
        isp_dma_put(s, 1, pic + (size_t)w * h, w, h / 2);
        trace_sstar_isp_dma(sensor->frame, w, h);
    }
    return true;
}

static void isp_frame(void *opaque, int n, int level)
{
    SStarIspState *s = opaque;
    ImageSensorState *sensor = image_sensor_find(0);
    uint32_t w, h;
    bool to_scl, dma_done;

    if (!level) {
        return;
    }
    if (n == 0) {
        s->in_frame = s->regs[0][R_EN] & EN_ISP;
        if (!s->in_frame) {
            return;
        }
        if (sensor && isp_input_size(s, &w, &h)) {
            image_sensor_set_size(sensor, w, h);
        }
        trace_sstar_isp_frame("start");
        s->busy = true;
        s->status[0] |= G1_VSYNC | G1_BUSY_RISE;
        isp_count(s, 0);
        isp_update(s);
        if (s->regs[0][R_ISP2SC] & ISP2SC_EN) {
            qemu_irq_pulse(s->out[0]);
        }
        return;
    }
    if (!s->in_frame) {
        return;
    }
    s->in_frame = false;
    trace_sstar_isp_frame("end");
    to_scl = s->regs[0][R_ISP2SC] & ISP2SC_EN;
    s->busy = false;
    s->status[0] |= G1_BUSY_FALL;
    s->status[1] |= G2_OUTPUT_DONE;
    isp_count(s, 8);
    isp_statistics(s);
    dma_done = isp_dma(s);
    if (dma_done) {
        s->regs[0][R_CMDQ_FINAL1] |= CMDQ_DMA_DONE;
        dma_done = !(s->regs[0][R_CMDQ_MASK1] & CMDQ_DMA_DONE);
    }
    isp_update(s);
    /* not confirmed on silicon: which of these come at the frame's end */
    for (int i = 0; i < SSTAR_ISP_NUM_CMDQ_EV; i++) {
        if (i != CMDQ_EV_DMA || dma_done) {
            qemu_irq_pulse(s->cmdq[i]);
        }
    }
    if (to_scl) {
        qemu_irq_pulse(s->out[1]);
    }
}

static uint16_t isp0_read(SStarIspState *s, unsigned reg)
{
    uint16_t v = s->regs[0][reg];

    switch (reg) {
    case R_P0_MASK:
    case R_P1_MASK:
        return deposit32(v, 8, 1, v & MASK_FRAME);
    case R_CMDQ_CLR1:
        return 0;
    }
    if (reg >= R_GROUP(1) && reg < R_GROUP(SSTAR_ISP_NUM_GROUPS + 1)) {
        int g = (reg - R_GROUP(1)) / 4;

        switch ((reg - R_GROUP(1)) % 4) {
        case G_CLR:
            return 0;
        case G_FINAL:
            return s->status[g];
        }
    } else if (reg >= R_RAW(1) && reg <= R_RAW(SSTAR_ISP_NUM_GROUPS)) {
        int g = reg - R_RAW(1);

        v = s->status[g];
        if (g == 0) {
            v &= ~(G1_BUSY_RISE | G1_BUSY_FALL);
            v |= s->busy ? G1_BUSY_RISE : G1_BUSY_FALL;
        }
    }
    return v;
}

static uint16_t isp1_read(SStarIspState *s, unsigned reg)
{
    uint16_t v = s->regs[1][reg];

    if (reg == R_CMDQ_FINAL1) {
        v = s->busy ? v & ~CMDQ_IDLE_RAW : v | CMDQ_IDLE_RAW;
    }
    return v;
}

static void isp0_write(SStarIspState *s, hwaddr addr, unsigned size,
                       uint64_t value)
{
    unsigned reg = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[0][reg], addr, size, value);

    switch (reg) {
    case R_FRM_CNT:
        s->regs[0][reg] = v & FRM_CLR ? 0 : s->regs[0][reg];
        return;
    case R_CMDQ_CLR1:
        s->regs[0][R_CMDQ_FINAL1] &= ~sstar_riu_slot_write(0, addr, size,
                                                           value);
        return;
    case R_CMDQ_FINAL1:
        return;
    }
    if (reg >= R_GROUP(1) && reg < R_GROUP(SSTAR_ISP_NUM_GROUPS + 1)) {
        int g = (reg - R_GROUP(1)) / 4;

        switch ((reg - R_GROUP(1)) % 4) {
        case G_CLR:
            /* Either byte clears the bits it holds */
            s->status[g] &= ~sstar_riu_slot_write(0, addr, size, value);
            return;
        case G_FINAL:
            return;
        }
    } else if (reg >= R_RAW(1) && reg <= R_RAW(SSTAR_ISP_NUM_GROUPS)) {
        return;
    }
    s->regs[0][reg] = v;
}

static uint64_t isp_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarIspState *s = SSTAR_ISP(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);
    int b = idx / SSTAR_ISP_NUM_REGS;
    unsigned reg = idx % SSTAR_ISP_NUM_REGS;
    uint16_t v = b == 0 ? isp0_read(s, reg) :
                 b == 1 ? isp1_read(s, reg) : s->regs[b][reg];

    return sstar_riu_slot_read(v, addr, size);
}

static void isp_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarIspState *s = SSTAR_ISP(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);
    int b = idx / SSTAR_ISP_NUM_REGS;
    unsigned reg = idx % SSTAR_ISP_NUM_REGS;

    if (b == 0) {
        isp0_write(s, addr % (SSTAR_ISP_NUM_REGS * 4), size, value);
        isp_update(s);
    } else {
        s->regs[b][reg] = sstar_riu_slot_write(s->regs[b][reg], addr, size,
                                               value);
    }
}

static const MemoryRegionOps isp_ops = {
    .read = isp_read,
    .write = isp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void isp_reset_hold(Object *obj, ResetType type)
{
    SStarIspState *s = SSTAR_ISP(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->status, 0, sizeof(s->status));
    /* not confirmed on silicon: every source masked */
    for (int n = 1; n <= SSTAR_ISP_NUM_GROUPS; n++) {
        s->regs[0][R_GROUP(n) + G_MASK] = 0xffff;
    }
    s->busy = false;
    s->in_frame = false;
}

static void isp_reset_exit(Object *obj, ResetType type)
{
    isp_update(SSTAR_ISP(obj));
}

static void isp_realize(DeviceState *dev, Error **errp)
{
    SStarIspState *s = SSTAR_ISP(dev);

    if (!s->miu != !s->bus) {
        error_setg(errp, "the 'miu' and 'bus' links go together");
        return;
    }
    if (s->miu) {
        address_space_init(&s->miu_as, s->miu, "sstar-isp-miu");
        address_space_init(&s->bus_as, s->bus, "sstar-isp-riu");
    }
}

static void isp_init(Object *obj)
{
    SStarIspState *s = SSTAR_ISP(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &isp_ops, s, TYPE_SSTAR_ISP,
                          SSTAR_ISP_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), isp_frame, "frame", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->out, "out", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->cmdq, "cmdq",
                             SSTAR_ISP_NUM_CMDQ_EV);
}

static const VMStateDescription vmstate_sstar_isp = {
    .name = TYPE_SSTAR_ISP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarIspState, SSTAR_ISP_NUM_BANKS,
                               SSTAR_ISP_NUM_REGS),
        VMSTATE_UINT16_ARRAY(status, SStarIspState, SSTAR_ISP_NUM_GROUPS),
        VMSTATE_BOOL(busy, SStarIspState),
        VMSTATE_BOOL(in_frame, SStarIspState),
        VMSTATE_END_OF_LIST()
    }
};

/* Without the links (a bare device) no statistics are written */
static const Property isp_props[] = {
    DEFINE_PROP_LINK("miu", SStarIspState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("bus", SStarIspState, bus, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("riu-base", SStarIspState, riu_base, 0x1f000000),
};

static void isp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = isp_realize;
    device_class_set_props(dc, isp_props);
    dc->vmsd = &vmstate_sstar_isp;
    rc->phases.hold = isp_reset_hold;
    rc->phases.exit = isp_reset_exit;
    for (int i = 0; i < 256; i++) {
        isp_linear[i] = lrint(255.0 * 256 * pow(i / 255.0, 2.2));
    }
}

static const TypeInfo isp_type_info = {
    .name = TYPE_SSTAR_ISP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarIspState),
    .instance_init = isp_init,
    .class_init = isp_class_init,
};

static void isp_register_types(void)
{
    type_register_static(&isp_type_info);
}

type_init(isp_register_types)
