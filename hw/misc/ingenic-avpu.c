/*
 * Ingenic AVPU: the Allegro video encoder of the T31, T40 and T41
 *
 * libimp runs Allegro's encoder control software in user space and reaches
 * the AVPU through the avpu driver's register ioctls. The T31's and T40's
 * EL150 is described here; the T41's EL200 has the same cores with its
 * registers elsewhere (ingenic_avpu_el200). The registers sit at 0x8000:
 * the IP's identity, the interrupt mask (0x8014) and the pending
 * interrupts (0x8018, write 1 to clear), and per core (video 0, JPEG 1)
 * at 0x8200 + core * 0x200 a register zone, the command list address
 * (+0x1e0), the start (+0x1e4: 2 runs the command list, 8 its entropy pass,
 * 1 the JPEG zone), a reset (+0x1f0), a clock gate (+0x1f4) and the busy
 * flags (+0x1f8).
 *
 * A command list is a run of 512-byte entries, one per slice, the last
 * flagged in bit 31 of its first word. The AVPU codes slices in whole
 * rows of macroblocks (H.264) or CTBs (H.265) (measured on a T31: words 5
 * and 6 give the first and last block, x | y << 12, and word 0x1e the
 * blocks less one; a slice that starts inside a row is coded from the row's
 * start, which the model follows for H.265, while an H.264 slice's data is
 * cut to the blocks counted, which it does not). Each entry has
 * its own data offset and status words, the settings are the first entry's,
 * and the list raises one interrupt. A slice never refers to another's
 * blocks. Word 4 bit 18 leaves the reference of P pictures unfiltered (H.265
 * measured, a decoder with the filter off keeps in step; for H.264 taken to
 * be the same, not measured). The T31's libimp asks for the whole
 * encode in the first pass: the entry's first 0x100 bytes say what to
 * encode, and the AVPU writes the slice data into the stream buffer at the
 * entry's offset, then fills the entry's status words (0x40-0x5f) and
 * raises interrupt core * 4. For H.264 libimp has put the slice header in
 * front already, and as a CAVLC one need not end on a byte, it puts only
 * the header's first bytes there and hands the AVPU the bits after them,
 * which it writes first: how many in bits 28:24 of entry word 0x1e, the
 * bits themselves in word 0x1f. For H.265 libimp writes its headers in
 * front afterwards. The layout is libimp's (its CmdRegsEnc1ToSliceParam
 * and EncodingStatusRegsToSliceStatus) checked against a real T31.
 *
 * The AVPU picks the QP of each macroblock (H.264) or CTB (H.265) itself.
 * It scores a block by the absolute differences between each luma sample
 * and its right and lower neighbours, over all but the block's last row
 * and column, the picture extended by repeating its last row and column.
 * With auto QP on (entry word 9 bit 26), a score below the u16 thresholds
 * of the EP2 header (at entry word 0x23) at 4, 2 or 0, tested in that
 * order, lowers the slice QP by header byte 14, 13 or 12, and one above
 * those at 10, 8 or 6 raises it by byte 17, 16 or 15; the thresholds are
 * for 16x16 and scale with the block's area. The QP then stays within
 * bytes 18 and 19. Status word 0x4c sums the scores, 0x4d the QPs of the
 * 8x8 blocks, 0x4e holds the largest and smallest. The AVPU's own rate
 * control (entry words 0x14-0x18, word 9 bit 16) never moved a block's QP
 * on a real T31, and is not modelled.
 *
 * The JPEG core takes its job from its zone: 0x00 the mode (bits 1:0, 1 for
 * 4:2:0, 13:12 APP0's density units, 31:16 the MCUs between restart
 * markers, 0 for none), 0x04 the width and height less one
 * (bits 31:16, 15:0), 0x08 APP0's x and y density (same halves), 0x0c the
 * stride, 0x10 and 0x14 the NV12 planes, 0x18 the table buffer (luma and
 * chroma quantization first, zigzag order), 0x1c the output buffer, 0x24
 * the offset to write at and 0x28 the room there. It reports at 0x30 how
 * many Huffman codes the scan holds (a real T31's count is of the same
 * order; libimp only traces it), at 0x34 the bytes written, and in bit 1
 * of 0x38 an overflow.
 *
 * On the T41 in direct mode a picture's planes are the IVDC's, 0x80000000
 * and 0x81000000: it comes straight from the ISP, which draws a source
 * with address bit 31 set (the "isp" link).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "block/thread-pool.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "qemu/aio-wait.h"
#include "qemu/error-report.h"
#include "system/runstate.h"
#include "system/qtest.h"
#include "exec/icount.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "hw/misc/ingenic-avpu.h"
#include "hw/misc/ingenic-hold.h"
#include "trace.h"
#include "hw/misc/ingenic-enc-capture.h"
#include "hw/misc/ingenic-enc-tap.h"

#define AVPU_UID            0x00    /* from the layout's base */
#define AVPU_HW_ID          0x04
#define AVPU_DATE           0x08
#define AVPU_REV            0x0c
#define AVPU_AXI            0x10
#define AVPU_INT_MASK       0x14
#define AVPU_INT            0x18
#define AVPU_TOP_CTRL       0x54

#define START_ENC1          2
#define START_ENC2          8
#define START_JPEG          1

#define AVPU_IVDC_ADDR      BIT(31)     /* a source address over IVDC */

#define JPEG_OVERFLOW       BIT(1)

#define CL_LAST             BIT(31)
#define CL_ENTRY_MAX        0x1000
#define CL_STATUS           0x40    /* the EL150's status words, in an entry */
#define CL_STATUS_WORDS     0x20

#define EP2_HEADER          20      /* auto QP's thresholds, steps, range */

/* A JPEG core's registers, in its zone; codes and status 0 for none */
typedef struct AvpuJpegRegs {
    hwaddr mode, size, ystride, cstride, y, uv, tables;
    hwaddr out, out_off, room;      /* where the file goes */
    hwaddr density;                 /* APP0's, x << 16 | y */
    hwaddr codes, bytes, status;
} AvpuJpegRegs;

/*
 * Where a model has its registers, from its base: the IP's, then a zone per
 * core with the command list address, the start and a busy flag, core 1
 * the JPEG core. The T31's EL150 also has a clock gate that reads back with
 * bit 16; the T41's EL200 takes the address the status words go to.
 */
typedef struct AvpuSlice AvpuSlice;

/*
 * How long a job takes in guest time with silicon-time on: the part's own
 * busy time from START to the interrupt, by the picture's macroblocks (16x16),
 * linear between the measured sizes
 */
typedef struct AvpuTimePoint {
    uint32_t mbs;
    uint32_t ns[2];                 /* a P and an I picture */
} AvpuTimePoint;

typedef struct AvpuTimes {
    const AvpuTimePoint *h264, *h265;
    unsigned n264, n265;
} AvpuTimes;

struct IngenicAvpuLayout {
    hwaddr base;
    hwaddr core, core_stride;
    hwaddr cl_addr, start, reset, clock, busy, status;
    uint32_t busy_idle, busy_running;
    hwaddr busy_en;                 /* bit 0 there sets busy_en_bit */
    uint32_t busy_en_bit;
    unsigned cores;
    unsigned irq_stride;            /* interrupt bits per core */
    hwaddr writes;                  /* counts the memory writes down */
    hwaddr axi, mirror;             /* the AXI identity; where the zone */
    unsigned axi_ver, mirror_words; /* shows the first entry, its words */
    size_t entry;                   /* bytes of a command list entry */
    void (*decode)(IngenicAvpuJob *j);
    void (*slice)(AvpuSlice *sl, const uint32_t *w);    /* an entry's slice */
    const AvpuJpegRegs *jpeg;
    const AvpuTimes *times;         /* measured job times, NULL if none */
};

#define R(off)              (s->regs[(off) / 4])
#define CORE(l, c, reg)     ((l)->core + (c) * (l)->core_stride + (l)->reg)

#define AVPU_MAX_SLICES     64

/* A command list entry's share of a picture, and what came of it */
struct AvpuSlice {
    uint32_t first, rows;       /* in rows of macroblocks or CTBs */
    uint32_t stream, offset, room;  /* where the slice data goes */
    uint32_t size;              /* EL150: the stream buffer's, from its base */
    uint32_t hdr_tail;
    int hdr_tail_bits;
    uint32_t score, qp_sum;
    int qp_min, qp_max;
    GByteArray *data;
    IngenicAvpuStats st;
};

/* A video core's encoder state, by the channel buffer in entry word 0x23 */
typedef struct AvpuChan {
    IngenicAvpuH264 *h264;
    IngenicAvpuHevc *hevc;
} AvpuChan;

struct IngenicAvpuJob {
    IngenicAvpuState *s;        /* NULL once the device has reset */
    IngenicAvpuState *dev;      /* the same, reset or not */
    int core;
    bool jpeg;
    uint8_t units;              /* APP0's density */
    uint16_t xdensity, ydensity;
    uint16_t restart;           /* MCUs between RSTn, 0 for none */
    uint8_t qt[2][64];
    uint16_t recip[2][64];
    uint32_t codes;
    uint32_t cl;
    uint32_t w[CL_ENTRY_MAX / 4];
    IngenicAvpuPic pic;
    uint32_t chan;
    uint32_t src_y, src_uv, ep1_addr, ep2_addr;
    uint32_t mv_addr;           /* the motion vectors' buffer, EL150 */
    bool el150;                 /* its stream buffer limits are measured */
    GByteArray *data;           /* the first slice's, and JPEG's */
    int nsl;                    /* the entries of the list, a slice each */
    AvpuSlice sl[AVPU_MAX_SLICES];
    IngenicAvpuH264 *h264;      /* the channel's, while this encodes */
    IngenicAvpuHevc *hevc;
    uint8_t *y, *uv;
    uint32_t stride, cstride;
    uint8_t ep2[EP2_HEADER];
    uint8_t *qps;               /* by block, see IngenicAvpuPic.block_qp */
    uint8_t *force_kind;        /* the h264-types property, by macroblock */
    uint8_t *mb_kind;           /* what each macroblock coded as, to capture */
    bool ok;
    int64_t t_submit;           /* host time of the START write */
    int64_t t_start;            /* host time the coding began */
    int64_t vt_submit;          /* virtual time of the START write */
    int64_t vt_due;             /* silicon-time: when the guest sees it done */
    int64_t t_done;             /* host time the coding ended */
    int64_t t_up;               /* host time its time was up, 0 before it */
    uint32_t host_delay_ms;     /* tests: the host is this slow */
    QEMUTimer *due;             /* silicon-time: the job's time is up */
    bool coded;                 /* the host has finished coding it */
    bool late;                  /* its time was up before it was coded */
    bool held;                  /* the guest's clock waits for it */
    bool wait_isp;              /* its picture waits for the ISP's frame */
};

static const IngenicAvpuLayout *avpu_layout(IngenicAvpuState *s)
{
    return INGENIC_AVPU_GET_CLASS(s)->layout;
}

static void avpu_update(IngenicAvpuState *s)
{
    qemu_set_irq(s->irq, !!(R(AVPU_INT) & R(AVPU_INT_MASK)));
}

static void avpu_chan_free(gpointer p)
{
    AvpuChan *ch = p;

    ingenic_avpu_h264_free(ch->h264);
    ingenic_avpu_hevc_free(ch->hevc);
    g_free(ch);
}

static void avpu_job_free(IngenicAvpuJob *j)
{
    timer_free(j->due);
    ingenic_avpu_h264_free(j->h264);
    ingenic_avpu_hevc_free(j->hevc);
    g_free(j->y);
    g_free(j->uv);
    g_free(j->qps);
    g_free(j->force_kind);
    g_free(j->mb_kind);
    for (int i = 0; i < j->nsl; i++) {
        g_byte_array_unref(j->sl[i].data);
    }
    g_free(j);
}

static int32_t sext(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/* The low @bits bits of @v; @bits may be 0 */
static uint32_t low_bits(uint32_t v, int bits)
{
    return v & ((1u << bits) - 1);
}

/* The settings of an encode, from an EL150 entry's command words */
static void avpu_decode_el150(IngenicAvpuJob *j)
{
    const uint32_t *w = j->w;
    IngenicAvpuPic *pic = &j->pic;

    pic->width = (extract32(w[1], 0, 11) + 1) * 8;
    pic->height = (extract32(w[1], 12, 11) + 1) * 8;
    pic->hevc = extract32(w[0], 28, 2) == 1;
    pic->transform_8x8 = extract32(w[0], 10, 1);
    pic->scaling_list = extract32(w[9], 30, 2) == 3;
    pic->cabac = extract32(w[2], 10, 1);
    pic->cabac_init_idc = extract32(w[2], 8, 2);
    pic->transform_skip = extract32(w[2], 31, 1);
    pic->intra = extract32(w[3], 28, 2) == 2;
    pic->qp = extract32(w[3], 16, 8);
    pic->chroma_qp_offset = sext(extract32(w[3], 0, 5), 5);
    pic->cr_qp_offset = sext(extract32(w[3], 8, 5), 5);
    pic->hdr_tail_bits = extract32(w[0x1e], 24, 5);
    pic->hdr_tail = low_bits(w[0x1f], pic->hdr_tail_bits);
    pic->beta_div2 = sext(extract32(w[4], 0, 5), 5);
    pic->alpha_c0_div2 = sext(extract32(w[4], 8, 6), 6);
    pic->no_deblock = extract32(w[4], 18, 1);
    pic->auto_qp = extract32(w[9], 26, 1);
    /*
     * The EL200's I picture coding, its rounding too (MEASURED, a T31's 65
     * I pictures: every level of a luma or chroma block is floor(x + 1/3)
     * for x the coefficient in steps, at every block QP from 12 to 44, every
     * transform size and every kind of picture; the chroma levels do so for
     * 99.5% of the coefficients). The T40's EL150, a later build (ID
     * 0x72000760, 2020-03-11), codes the same pictures byte for byte, so it
     * takes these values as well; its P pictures differ on some textures,
     * which the model does not follow.
     * The P blocks are the EL200's (a T31's CU logs show skip or merge with
     * levels, AMVP for a vector no candidate has), skipped below one step
     * as its are. A block that keeps a level rounds all its levels at 87
     * (MEASURED, T31, 61k P blocks, the coefficients scaled by the default
     * inter list the levels follow: levels start at 0.83 of a step for
     * 99.3% of the luma and 99.0% of the Cb coefficients of the blocks that
     * have one), and one whose chroma has no level is skipped though its
     * luma has levels of one (93.7% of the blocks classified against 87% by
     * none at one step in any plane)
     */
    pic->intra_nxn = pic->hevc;
    pic->intra_split = pic->hevc;
    pic->intra_rd = pic->hevc;
    pic->ts_pick = pic->hevc;
    pic->el200_p = pic->hevc;
    pic->p_level_round = pic->hevc ? 87 : 0;
    pic->p_chroma_skip = pic->hevc;
    /*
     * MEASURED on a T31X (gc2053, raptor's 1920x1080 and 640x360 H.265
     * streams, 300 pictures each, HM's merge lists): as on the T41, no
     * merged or skipped block of 2.3 million takes merge_idx 3 or 4, while
     * 2915 AMVP blocks carry exactly the vector in slot 3 or 4
     */
    pic->merge_tried = pic->hevc ? 3 : 0;
    pic->intra4_coarse = pic->hevc;
    j->src_y = w[0x20];
    j->src_uv = w[0x21];
    j->stride = w[0x22];
    j->ep1_addr = w[0x27];
    j->ep2_addr = w[0x23];
    j->sl[0].stream = w[0x30];
    j->sl[0].offset = w[0x32];
    j->sl[0].room = w[0x33];
    j->sl[0].size = w[0x31];
    j->el150 = true;
    j->mv_addr = w[0x2e];
}

/*
 * The EL200 packs the same fields elsewhere (libimp T41's
 * SliceParamToCmdRegsEnc1, against a real T41NQ): codec in word 0 bits 2:0,
 * the size with the height at bit 16, the tools word 152 holding word 9's
 * bits 31:26 (scaling lists 7:6, auto QP 1), and the entropy pass's words at
 * entry byte 0x800, where the slice header bits left for the AVPU share a
 * word with their count (bits 28:24).
 */
static void avpu_decode_el200(IngenicAvpuJob *j)
{
    const uint32_t *w = j->w;
    const uint32_t *e = j->w + 0x800 / 4;
    IngenicAvpuPic *pic = &j->pic;

    pic->width = (extract32(w[1], 0, 11) + 1) * 8;
    pic->height = (extract32(w[1], 16, 11) + 1) * 8;
    pic->hevc = extract32(w[0], 0, 3) == 1;
    pic->transform_8x8 = extract32(w[0], 10, 2) == 1;
    pic->scaling_list = extract32(w[152], 6, 2) == 3;
    pic->cabac = extract32(w[3], 10, 1);
    pic->cabac_init_idc = extract32(w[3], 8, 2);
    pic->transform_skip = extract32(w[3], 31, 1);
    pic->intra = extract32(w[24], 28, 2) == 2;
    pic->qp = extract32(w[24], 16, 8);
    pic->chroma_qp_offset = sext(extract32(w[24], 0, 5), 5);
    pic->cr_qp_offset = sext(extract32(w[24], 8, 5), 5);
    pic->hdr_tail_bits = extract32(e[5], 24, 5);
    pic->hdr_tail = low_bits(e[5], pic->hdr_tail_bits);
    pic->beta_div2 = sext(extract32(w[25], 0, 5), 5);
    pic->alpha_c0_div2 = sext(extract32(w[25], 8, 6), 6);
    pic->auto_qp = extract32(w[152], 1, 1);
    pic->no_qp_delta = pic->hevc && !pic->auto_qp;
    /* I levels round at the default third at every QP and transform size */
    pic->intra_nxn = pic->hevc;
    pic->intra_split = pic->hevc;
    pic->intra_rd = pic->hevc;
    pic->el200_p = pic->hevc;
    /*
     * MEASURED on a T41NQ (os04d10, raptor's 2560x1440 and 640x360 H.265
     * streams, 250 pictures each, HM's merge lists): no merged or skipped
     * block of 2.1 million takes merge_idx 3 or 4, while 6072 AMVP blocks
     * carry exactly the vector in slot 3 or 4
     */
    pic->merge_tried = pic->hevc ? 3 : 0;
    pic->el200_i = pic->hevc;
    j->src_y = w[40];
    j->src_uv = w[42];
    j->stride = w[52];
    j->ep2_addr = w[154];
    j->sl[0].stream = w[136];
    j->sl[0].offset = w[140];
    j->sl[0].room = w[141];
}

static uint32_t avpu_score(const uint8_t *y, uint32_t stride, uint32_t w,
                           uint32_t h, uint32_t x0, uint32_t y0, int n)
{
    uint32_t score = 0;

    for (int i = 0; i < n - 1; i++) {
        const uint8_t *row = y + MIN(y0 + i, h - 1) * stride;
        const uint8_t *below = y + MIN(y0 + i + 1, h - 1) * stride;

        for (int k = 0; k < n - 1; k++) {
            uint32_t x = MIN(x0 + k, w - 1), right = MIN(x0 + k + 1, w - 1);

            score += abs(row[right] - row[x]) + abs(below[x] - row[x]);
        }
    }
    return score;
}

static int avpu_qp_step(const uint8_t *ep2, uint32_t score, uint32_t area)
{
    for (int i = 2; i >= 0; i--) {
        if (score < lduw_le_p(ep2 + 2 * i) * area) {
            return -ep2[12 + i];
        }
    }
    for (int i = 5; i >= 3; i--) {
        if (score > lduw_le_p(ep2 + 2 * i) * area) {
            return ep2[12 + i];
        }
    }
    return 0;
}

/* Each block's QP, and the sums of status words 0x4c-0x4e */
static void avpu_block_qps(IngenicAvpuJob *j)
{
    const IngenicAvpuPic *pic = &j->pic;
    uint32_t n = pic->hevc ? 32 : 16;
    uint32_t bw = DIV_ROUND_UP(pic->width, n);
    uint32_t bh = DIV_ROUND_UP(pic->height, n);

    j->qps = g_malloc(bw * bh);
    for (int i = 0; i < j->nsl; i++) {
        j->sl[i].qp_min = INT_MAX;
        j->sl[i].qp_max = INT_MIN;
    }
    for (uint32_t by = 0; by < bh; by++) {
        AvpuSlice *last = &j->sl[0];

        for (int i = 0; i < j->nsl; i++) {
            if (by >= j->sl[i].first && by < j->sl[i].first + j->sl[i].rows) {
                last = &j->sl[i];
            }
        }
        for (uint32_t bx = 0; bx < bw; bx++) {
            uint32_t score = 0;
            int qp = pic->qp;
            /* H.264 counts a macroblock's 8x8 blocks, H.265 the picture's */
            uint32_t blocks = pic->hevc ?
                MIN(n, pic->width - bx * n) / 8 *
                (MIN(n, pic->height - by * n) / 8) : 4;

            /* without auto QP the AVPU scores nothing, and reports 0 */
            if (pic->auto_qp) {
                score = avpu_score(j->y, j->stride, pic->width, pic->height,
                                   bx * n, by * n, n);
                qp += avpu_qp_step(j->ep2, score, n * n / 256);
            }
            qp = MIN(MAX(qp, j->ep2[18]), j->ep2[19]);
            j->qps[by * bw + bx] = qp;
            for (int i = 0; i < j->nsl; i++) {
                AvpuSlice *sl = &j->sl[i];

                /*
                 * H.265 slices that overlap each count the rows they share
                 * (measured on a T31); an H.264 block is the last slice's
                 */
                if (pic->hevc ? sl != last &&
                    !(by >= sl->first && by < sl->first + sl->rows) :
                    sl != last) {
                    continue;
                }
                sl->score += score;
                sl->qp_sum += qp * blocks;
                sl->qp_min = MIN(sl->qp_min, qp);
                sl->qp_max = MAX(sl->qp_max, qp);
            }
        }
    }
    j->pic.block_qp = j->qps;
}

bool ingenic_enc_in_ram(hwaddr addr, hwaddr len)
{
    hwaddr xlat, l = len;
    MemoryRegion *mr;

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, addr, &xlat, &l,
                                 false, MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && l == len;
}

/* What a plane's last line takes: a JPEG's whole MCUs, past the stride too */
static size_t avpu_line(const IngenicAvpuJob *j, uint32_t stride)
{
    return j->jpeg ? MAX(stride, ROUND_UP(j->pic.width, 16)) : stride;
}

static size_t avpu_ylen(const IngenicAvpuJob *j)
{
    return (size_t)j->stride * (j->pic.height - 1) + avpu_line(j, j->stride);
}

static size_t avpu_uvlen(const IngenicAvpuJob *j)
{
    uint32_t cstride = j->jpeg ? j->cstride : j->stride;

    return (size_t)cstride * ((j->pic.height + 1) / 2 - 1) +
           avpu_line(j, cstride);
}

/*
 * The picture from memory, as the core reads it: during the job, and not
 * while START's store holds up the guest's CPU
 */
static void avpu_fetch(IngenicAvpuJob *j)
{
    size_t ylen = avpu_ylen(j), uvlen = avpu_uvlen(j);

    j->y = g_malloc(ylen);
    j->uv = g_malloc(uvlen);
    address_space_read(&address_space_memory, j->src_y,
                       MEMTXATTRS_UNSPECIFIED, j->y, ylen);
    address_space_read(&address_space_memory, j->src_uv,
                       MEMTXATTRS_UNSPECIFIED, j->uv, uvlen);
}

static void avpu_code(IngenicAvpuJob *j)
{
    if (!j->y) {
        rcu_register_thread();          /* the pool's threads are not */
        avpu_fetch(j);
        rcu_unregister_thread();
    }
    if (j->jpeg) {
        j->codes = ingenic_avpu_jpeg_encode(j->y, j->stride, j->uv,
                                            j->cstride, j->pic.width,
                                            j->pic.height, j->qt, j->recip,
                                            j->units, j->xdensity,
                                            j->ydensity, j->restart, j->data);
        j->ok = true;
        return;
    }
    avpu_block_qps(j);
    if (j->nsl > 1) {
        IngenicAvpuSlice sl[AVPU_MAX_SLICES];

        for (int i = 0; i < j->nsl; i++) {
            sl[i] = (IngenicAvpuSlice){
                .first = j->sl[i].first,
                .rows = j->sl[i].rows,
                .hdr_tail = j->sl[i].hdr_tail,
                .hdr_tail_bits = j->sl[i].hdr_tail_bits,
                .out = j->sl[i].data,
            };
        }
        if (j->pic.hevc) {
            j->ok = ingenic_avpu_hevc_encode_slices(j->hevc, &j->pic, j->y,
                                                    j->uv, j->stride, sl,
                                                    j->nsl);
        } else {
            j->ok = ingenic_avpu_h264_encode_slices(j->h264, &j->pic, j->y,
                                                    j->uv, j->stride, sl,
                                                    j->nsl);
        }
        for (int i = 0; i < j->nsl; i++) {
            j->sl[i].st = sl[i].st;
        }
        return;
    }
    if (j->pic.hevc) {
        j->ok = ingenic_avpu_hevc_encode(j->hevc, &j->pic, j->y, j->uv,
                                         j->stride, j->sl[0].data,
                                         &j->sl[0].st);
        return;
    }
    j->ok = ingenic_avpu_h264_encode(j->h264, &j->pic, j->y, j->uv,
                                     j->stride, j->sl[0].data, &j->sl[0].st);
}

/* On a worker thread, which stamps when the coding ended */
static int avpu_work(void *opaque)
{
    IngenicAvpuJob *j = opaque;

    j->t_start = g_get_monotonic_time();
    if (j->host_delay_ms) {
        g_usleep(j->host_delay_ms * 1000);
    }
    avpu_code(j);
    j->t_done = g_get_monotonic_time();
    return 0;
}

/*
 * What a slice writes of its data. The EL150 writes 32 bytes at a time, the
 * last zero padded, and stops at the stream buffer's end, whichever of the
 * entry's room (word 0x33) and the buffer's size less the offset (0x31)
 * comes first, on a 32 byte boundary; a limit under 32 is not one. It
 * does not flag the overrun: the length word keeps the whole length, the
 * rest of the status words are as without, and the interrupt is the same
 * (measured on a T31, rooms and sizes from 0 to 8 KiB). The EL200's room
 * cuts the data and, taken from libimp's reader, flags bit 31 of the length.
 */
static size_t avpu_written(const IngenicAvpuJob *j, const AvpuSlice *sl)
{
    size_t len = sl->data->len, limit;

    if (!j->el150) {
        return MIN(len, sl->room);
    }
    limit = ROUND_UP(len, 32);
    if (sl->room >= 32) {
        limit = MIN(limit, ROUND_DOWN(sl->room, 32));
    }
    if (sl->size > sl->offset && sl->size - sl->offset >= 32) {
        limit = MIN(limit, ROUND_DOWN(sl->size - sl->offset, 32));
    }
    return limit;
}

/* The slice's own bytes that get written */
static size_t avpu_kept(const IngenicAvpuJob *j, const AvpuSlice *sl)
{
    return MIN(sl->data->len, avpu_written(j, sl));
}

/* The slice data as written, zero padded */
static uint8_t *avpu_slice_bytes(const IngenicAvpuJob *j, const AvpuSlice *sl,
                                 size_t *n)
{
    size_t w = avpu_written(j, sl);
    uint8_t *buf = g_malloc0(w + 1);        /* never a zero size */

    memcpy(buf, sl->data->data, MIN(w, sl->data->len));
    *n = w;
    return buf;
}

/* The status words of an entry, as the T31's AVPU leaves them */
static void avpu_status(IngenicAvpuJob *j, const AvpuSlice *sl, uint32_t *st)
{
    uint32_t len = sl->data->len;
    uint32_t avail = sl->room;

    memset(st, 0, CL_STATUS_WORDS * 4);
    if (j->el150) {
        st[0x41 - CL_STATUS] = len;
    } else {
        st[0x41 - CL_STATUS] = MIN(len, avail) | (len > avail ? BIT(31) : 0);
    }
    st[0x4c - CL_STATUS] = sl->score;
    st[0x4d - CL_STATUS] = sl->qp_sum;
    st[0x4e - CL_STATUS] = sl->qp_max << 8 | sl->qp_min;
    if (j->pic.hevc) {
        /* the picture's 8x8 blocks, or the slice's rows of them, not skipped */
        uint32_t ctb_h = 32, first = MIN(sl->first * ctb_h, j->pic.height);
        uint32_t rows = MIN(sl->rows, DIV_ROUND_UP(j->pic.height, ctb_h));

        rows = MIN(rows * ctb_h, j->pic.height - first);
        st[0x42 - CL_STATUS] = sl->st.bins;
        st[0x44 - CL_STATUS] = sl->st.coded_4x4;
        st[0x45 - CL_STATUS] = (j->pic.width / 8) * (rows / 8) -
                               sl->st.skip_8x8;     /* intra 8x8 blocks */
        st[0x47 - CL_STATUS] = sl->st.skip_8x8;     /* skipped 8x8 blocks */
        st[0x48 - CL_STATUS] = sl->st.cus[0];       /* 8x8 coding units */
        st[0x49 - CL_STATUS] = sl->st.cus[1];       /* 16x16 */
        st[0x4a - CL_STATUS] = sl->st.cus[2];       /* 32x32 */
        return;
    }
    st[0x42 - CL_STATUS] = sl->st.bins;
    st[0x45 - CL_STATUS] = sl->st.intra_mbs * 4;    /* intra 8x8 blocks */
    st[0x47 - CL_STATUS] = sl->st.skip_mbs * 4;     /* skipped 8x8 blocks */
    st[0x48 - CL_STATUS] = sl->st.cus[0];
    st[0x49 - CL_STATUS] = sl->st.cus[1];
}

/* What the job wrote out, its source and settings, with "capture" set */
static void avpu_capture(IngenicAvpuState *s, IngenicAvpuJob *j, size_t len)
{
    g_autoptr(GString) info = g_string_new(NULL);
    g_autofree uint8_t *frame = NULL;

    if (!ingenic_enc_capture_on(&s->capture)) {
        return;
    }
    g_string_append_printf(info, "core %d\n", j->core);
    if (j->jpeg) {
        g_string_append_printf(info, "codec jpeg\nrestart %u\nunits %u\n"
                               "density %u %u\n", j->restart, j->units,
                               j->xdensity, j->ydensity);
        for (int t = 0; t < 2; t++) {
            g_string_append_printf(info, "qt%d", t);
            for (int k = 0; k < 64; k++) {
                g_string_append_printf(info, " %u", j->qt[t][k]);
            }
            g_string_append_c(info, '\n');
        }
    } else {
        ingenic_enc_capture_pic(info, &j->pic);
        if (j->mb_kind && !j->pic.hevc) {
            size_t n = DIV_ROUND_UP(j->pic.width, 16) *
                       DIV_ROUND_UP(j->pic.height, 16);

            g_string_append(info, "mb_kind ");
            for (size_t i = 0; i < n; i++) {
                g_string_append_printf(info, "%x", j->mb_kind[i]);
            }
            g_string_append_c(info, '\n');
        }
        if (j->nsl > 1) {
            g_string_append(info, "slices");
            for (int i = 0; i < j->nsl; i++) {
                g_string_append_printf(info, " %u:%u:%zu", j->sl[i].first,
                                       j->sl[i].rows,
                                       avpu_kept(j, &j->sl[i]));
            }
            g_string_append_c(info, '\n');
        }
        g_string_append_printf(info, "out slice-data\n");
        ingenic_enc_capture_regs(info, "cl", j->w, ARRAY_SIZE(j->w));
    }
    frame = ingenic_enc_capture_frame(&s->capture, j->y, j->stride, j->uv,
                                      j->cstride ?: j->stride, j->pic.width,
                                      j->pic.height);
    if (!j->jpeg && j->ok) {
        AvpuChan *ch = g_hash_table_lookup(s->chans,
                                           GUINT_TO_POINTER(j->chan));
        g_autofree uint8_t *rec = NULL;

        if (j->pic.hevc) {
            IngenicAvpuHevc *h = j->hevc ?: ch ? ch->hevc : NULL;

            rec = h ? ingenic_avpu_hevc_recon_nv12(h, j->pic.width,
                                                   j->pic.height) : NULL;
        } else {
            IngenicAvpuH264 *h = j->h264 ?: ch ? ch->h264 : NULL;

            rec = h ? ingenic_avpu_h264_recon_nv12(h, j->pic.width,
                                                   j->pic.height) : NULL;
        }
        ingenic_enc_capture_rec(&s->capture, "avpu", rec, j->pic.width,
                                j->pic.height);
    }
    if (j->nsl > 1) {
        g_autoptr(GByteArray) all = g_byte_array_new();

        for (int i = 0; i < j->nsl; i++) {
            g_byte_array_append(all, j->sl[i].data->data,
                                avpu_kept(j, &j->sl[i]));
        }
        ingenic_enc_capture(&s->capture, "avpu", "bin", all->data, all->len,
                            frame, j->pic.width, j->pic.height, info);
        return;
    }
    ingenic_enc_capture(&s->capture, "avpu", j->jpeg ? "jpg" : "bin",
                        j->data->data, len, frame, j->pic.width,
                        j->pic.height, info);
}

/* The picture a job coded, for the stream tap */
static void avpu_tap(IngenicAvpuState *s, IngenicAvpuJob *j, size_t len,
                     hwaddr at)
{
    IngenicEncTapAu au = {
        .name = "avpu",
        .stream = j->jpeg ? at : j->chan,
        .codec = j->jpeg ? INGENIC_TAP_JPEG :
                 j->pic.hevc ? INGENIC_TAP_H265 : INGENIC_TAP_H264,
        .width = j->pic.width,
        .height = j->pic.height,
        .data = j->data->data,
        .len = len,
        .at = at,
        .header_after = j->pic.hevc,
    };

    ingenic_enc_tap_au(&s->tap, &au);
}

static void avpu_jpeg_done(IngenicAvpuState *s, IngenicAvpuJob *j)
{
    const IngenicAvpuLayout *l = avpu_layout(s);
    const AvpuJpegRegs *r = l->jpeg;
    hwaddr zone = l->core + j->core * l->core_stride;
    uint32_t room = R(zone + r->room);

    address_space_write(&address_space_memory,
                        R(zone + r->out) + R(zone + r->out_off),
                        MEMTXATTRS_UNSPECIFIED, j->data->data,
                        MIN(j->data->len, room));
    avpu_capture(s, j, MIN(j->data->len, room));
    avpu_tap(s, j, MIN(j->data->len, room),
             R(zone + r->out) + R(zone + r->out_off));
    if (r->codes) {
        R(zone + r->codes) = j->codes;
    }
    R(zone + r->bytes) = MIN(j->data->len, room);
    if (r->status) {
        R(zone + r->status) = j->data->len > room ? JPEG_OVERFLOW : 0;
    }
    s->job[j->core] = NULL;
    R(AVPU_INT) |= BIT(j->core * l->irq_stride);
    avpu_update(s);
    avpu_job_free(j);
}

static bool avpu_due_cancel(IngenicAvpuState *s, unsigned core);

/*
 * The bursts a video job writes to memory, which the EL200's 0x840 counts
 * down in its high half; it holds between jobs and wraps. MEASURED on a
 * T41NQ, 240 jobs, twice, through libimp's YUV encoder, 256x128 to
 * 1280x720, H.264 and H.265, I and P, QP 25 and 45, of flat, noisy and ramp
 * pictures: the reconstruction in 256 bytes, one for each macroblock or
 * 32x32 block, the stream in 128 bytes (to one burst) and 19 more. Reads do
 * not count. Not checked on a camera's streams (2507 to 2515 for 640x360,
 * their lengths not noted), nor for the JPEG core.
 */
static uint32_t avpu_writes(const IngenicAvpuJob *j)
{
    uint32_t block = j->pic.hevc ? 32 : 16, unit = j->pic.hevc ? 8 : 16;
    uint32_t w = ROUND_UP(j->pic.width, unit);
    uint32_t h = ROUND_UP(j->pic.height, unit);
    uint32_t n = 19 + w * h * 3 / 2 / 256 +
                 DIV_ROUND_UP(w, block) * DIV_ROUND_UP(h, block);

    for (int k = 0; k < j->nsl; k++) {
        n += avpu_kept(j, &j->sl[k]) / 128;
    }
    return n;
}

/* The job's results reach the guest and its interrupt rises */
static void avpu_complete(IngenicAvpuJob *j)
{
    IngenicAvpuState *s = j->s;
    uint32_t st[CL_STATUS_WORDS];
    IngenicAvpuH264 *h264;
    AvpuChan *ch;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    trace_ingenic_avpu_done(j->core, j->pic.width, j->pic.height, now,
        now - j->vt_submit, j->t_start - j->t_submit, j->t_done - j->t_start);
    if (trace_event_get_state_backends(TRACE_INGENIC_AVPU_LATE) && j->t_done) {
        int64_t host = g_get_monotonic_time();

        trace_ingenic_avpu_late(j->core, j->vt_due ? now - j->vt_due : 0,
            j->t_up ? host - j->t_up : 0, host - j->t_done);
    }
    if (j->jpeg) {
        avpu_jpeg_done(s, j);
        return;
    }
    ch = g_hash_table_lookup(s->chans, GUINT_TO_POINTER(j->chan));
    if (ch && !ch->h264) {
        ch->h264 = g_steal_pointer(&j->h264);
    }
    if (ch && !ch->hevc) {
        ch->hevc = g_steal_pointer(&j->hevc);
    }
    if (!j->ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-avpu: encode failed\n");
        for (int i = 0; i < j->nsl; i++) {
            g_byte_array_set_size(j->sl[i].data, 0);
        }
    }
    for (int i = 0; i < j->nsl; i++) {
        AvpuSlice *sl = &j->sl[i];

        g_autofree uint8_t *buf = NULL;
        size_t n;

        buf = avpu_slice_bytes(j, sl, &n);
        address_space_write(&address_space_memory, sl->stream + sl->offset,
                            MEMTXATTRS_UNSPECIFIED, buf, n);
    }
    h264 = j->h264 ?: ch ? ch->h264 : NULL;
    if (j->mv_addr && j->ok && !j->pic.hevc && h264) {
        const uint32_t *mv = ingenic_avpu_h264_mvrec(h264);
        size_t n = DIV_ROUND_UP(j->pic.width, 16) *
                   DIV_ROUND_UP(j->pic.height, 16) * 8;

        if (mv && HOST_BIG_ENDIAN) {
            g_autofree uint32_t *le = g_new(uint32_t, n);

            for (size_t i = 0; i < n; i++) {
                le[i] = cpu_to_le32(mv[i]);
            }
            address_space_write(&address_space_memory, j->mv_addr,
                                MEMTXATTRS_UNSPECIFIED, le, n * 4);
        } else if (mv) {
            address_space_write(&address_space_memory, j->mv_addr,
                                MEMTXATTRS_UNSPECIFIED, mv, n * 4);
        }
    }
    if (j->mv_addr && j->ok && j->pic.hevc && j->pic.h265_search &&
        !j->pic.intra && ch && ch->hevc) {
        size_t n;
        const uint32_t *mv = ingenic_avpu_hevc_mvrec(ch->hevc, &n);

        if (mv && HOST_BIG_ENDIAN) {
            g_autofree uint32_t *le = g_new(uint32_t, n);

            for (size_t i = 0; i < n; i++) {
                le[i] = cpu_to_le32(mv[i]);
            }
            address_space_write(&address_space_memory, j->mv_addr,
                                MEMTXATTRS_UNSPECIFIED, le, n * 4);
        } else if (mv) {
            address_space_write(&address_space_memory, j->mv_addr,
                                MEMTXATTRS_UNSPECIFIED, mv, n * 4);
        }
    }
    avpu_capture(s, j, avpu_kept(j, &j->sl[0]));
    avpu_tap(s, j, avpu_kept(j, &j->sl[0]),
             j->sl[0].stream + j->sl[0].offset);
    if (avpu_layout(s)->status) {
        /*
         * the EL200's status: the same words from 0x41, without 0x46, a
         * slice's at its entry's offset from the first's
         */
        for (int k = 0; k < j->nsl; k++) {
            uint32_t out[CL_STATUS_WORDS - 2];

            avpu_status(j, &j->sl[k], st);
            for (int i = 0; i < ARRAY_SIZE(out); i++) {
                out[i] = cpu_to_le32(st[i < 5 ? i + 1 : i + 2]);
            }
            address_space_write(&address_space_memory,
                                R(CORE(avpu_layout(s), j->core, status)) +
                                k * avpu_layout(s)->entry,
                                MEMTXATTRS_UNSPECIFIED, out, sizeof(out));
        }
    } else {
        for (int k = 0; k < j->nsl; k++) {
            avpu_status(j, &j->sl[k], st);
            for (int i = 0; i < CL_STATUS_WORDS; i++) {
                st[i] = cpu_to_le32(st[i]);
            }
            address_space_write(&address_space_memory,
                                j->cl + k * avpu_layout(s)->entry +
                                CL_STATUS * 4,
                                MEMTXATTRS_UNSPECIFIED, st, sizeof(st));
        }
    }
    if (avpu_layout(s)->writes && j->ok) {
        R(avpu_layout(s)->writes) -= avpu_writes(j) << 16;
    }
    s->job[j->core] = NULL;
    R(AVPU_INT) |= BIT(j->core * avpu_layout(s)->irq_stride);
    avpu_update(s);
    if (avpu_due_cancel(s, j->core)) {
        ingenic_hold_release();         /* done before avpu_due_bh came */
    }
    avpu_job_free(j);
}

/*
 * silicon-time holds the guest's clock while the host codes a job that is
 * past its time: the virtual clock is stopped, at once, without a run state
 * change, so nothing else sees a stop. The vCPUs run on, which gives back a
 * little of what TCG takes longer than the part: paused, the T31X SDK demo's
 * guest missed frames (measured, 18.7 to 20.8 fps for 24.7).
 *
 * Under -icount, whose clock is the vCPUs' instructions, they are paused. As
 * pause_all_vcpus() waits for the timers' callbacks to return, a timer's
 * callback cannot do it: it schedules a bottom half.
 */
static void avpu_hold_bh(void *opaque)
{
    ingenic_hold_pause();
}

/* The job completes, and the hold it had on the guest's clock ends */
static void avpu_finish(IngenicAvpuJob *j)
{
    bool held = j->held;

    avpu_complete(j);
    if (held) {
        ingenic_hold_release();
    }
}

/* The job's time is up; held, the guest's clock already waits for it */
static void avpu_time_up(IngenicAvpuJob *j, bool held)
{
    j->t_up = held ? j->s->due[j->core].t_up : g_get_monotonic_time();
    if (j->coded) {
        avpu_complete(j);
        if (held) {
            ingenic_hold_release();
        }
        return;
    }
    j->late = true;
    j->held = true;
    if (!held) {
        ingenic_hold();
    }
    if (!j->s->due_ctx) {
        qemu_bh_schedule(j->s->hold_bh);
    }
}

static void avpu_due(void *opaque)
{
    avpu_time_up(opaque, false);
}

/*
 * With the guest's clock on the host's, a timer of the main loop comes as
 * late as the main loop is busy (10 to 20 ms behind an ISP frame pass), and
 * so does the end of a host job. So a thread of the device's own, with an
 * AioContext of its own, has both: the coding's end is reaped there, and the
 * job's time is watched there and holds the guest's clock as it comes. A job
 * whose time is up and which is coded completes on that thread, under the
 * BQL, which an ISP pass releases while its bands run.
 *
 * The timer's callback takes no BQL, as pause_all_vcpus() waits with it for
 * the virtual clock's timer callbacks: a bottom half does. Under qtest and
 * icount the clock waits for the main loop's timers, and those keep the
 * job's time.
 */
static void avpu_due_fire(void *opaque)
{
    IngenicAvpuDue *d = opaque;
    IngenicAvpuState *s = d->s;

    qemu_mutex_lock(&s->due_lock);
    if (d->armed) {
        d->armed = false;
        d->held = true;
        ingenic_hold();
        d->t_up = g_get_monotonic_time();
        qemu_bh_schedule(s->due_bh);
    }
    qemu_mutex_unlock(&s->due_lock);
}

/* The due thread's, from unrealize: avpu_due_main() returns */
static void avpu_due_stop(void *opaque)
{
    IngenicAvpuState *s = opaque;

    bql_lock();
    s->due_stop = true;
    qemu_cond_broadcast(&s->idle);
    bql_unlock();
}

/* Runs until unrealize; the device is not unrealized at exit */
static void *avpu_due_main(void *opaque)
{
    IngenicAvpuState *s = opaque;

    rcu_register_thread();
    qemu_set_current_aio_context(s->due_ctx);
    while (!s->due_stop) {
        aio_poll(s->due_ctx, true);
    }
    rcu_unregister_thread();
    return NULL;
}

static void avpu_due_arm(IngenicAvpuState *s, unsigned core, int64_t at)
{
    qemu_mutex_lock(&s->due_lock);
    s->due[core].armed = true;
    qemu_mutex_unlock(&s->due_lock);
    timer_mod(s->due[core].timer, at);
}

/* The core's job is done or gone: true if its time held the clock */
static bool avpu_due_cancel(IngenicAvpuState *s, unsigned core)
{
    IngenicAvpuDue *d = &s->due[core];
    bool held;

    if (!s->due_ctx) {
        return false;
    }
    qemu_mutex_lock(&s->due_lock);
    held = d->held;
    d->armed = d->held = false;
    qemu_mutex_unlock(&s->due_lock);
    timer_del(d->timer);
    return held;
}

/* The host has coded the job: it completes, unless its time is to come */
static void avpu_coded(IngenicAvpuJob *j)
{
    if (j->vt_due && !j->late && runstate_is_running() &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < j->vt_due) {
        return;                         /* its time is not up: avpu_due */
    }
    avpu_finish(j);
}

/* What the due thread found, under the BQL: jobs coded, or their time up */
static void avpu_due_run(IngenicAvpuState *s)
{
    for (unsigned c = 0; c < INGENIC_AVPU_CORES; c++) {
        IngenicAvpuDue *d = &s->due[c];
        IngenicAvpuJob *j = s->job[c];
        bool held;

        qemu_mutex_lock(&s->due_lock);
        held = d->held;
        d->held = false;
        qemu_mutex_unlock(&s->due_lock);
        if (held && j) {
            avpu_time_up(j, true);
        } else if (held) {
            ingenic_hold_release();
        } else if (j && j->coded) {
            avpu_coded(j);
        }
    }
}

static void avpu_due_bh(void *opaque)
{
    IngenicAvpuState *s = opaque;

    if (s->due_stop) {
        return;                 /* unrealize waits, with the BQL */
    }
    bql_lock();
    avpu_due_run(s);
    bql_unlock();
}

static void avpu_done(void *opaque, int ret)
{
    IngenicAvpuJob *j = opaque;

    if (!j->s) {
        avpu_job_free(j);
        return;
    }
    j->coded = true;
    avpu_coded(j);
}

/* avpu_done() on the due thread, whose thread pool job this was */
static void avpu_due_done(void *opaque, int ret)
{
    IngenicAvpuJob *j = opaque;
    IngenicAvpuState *s = j->dev;

    bql_lock();
    s->in_pool--;
    if (j->s) {
        j->coded = true;
        avpu_due_run(s);
    } else {
        avpu_job_free(j);
    }
    qemu_cond_broadcast(&s->idle);
    bql_unlock();
}

/* A pool's job is reaped in the AioContext it was submitted from */
static void avpu_due_submit(void *opaque)
{
    thread_pool_submit_aio(avpu_work, opaque, avpu_due_done, opaque);
}

/*
 * The part's own job time in guest time (see AvpuTimes); 0 for a job that has
 * none measured
 */
static int64_t avpu_silicon_ns(IngenicAvpuState *s, const IngenicAvpuJob *j)
{
    const AvpuTimes *t = avpu_layout(s)->times;
    const AvpuTimePoint *p;
    unsigned n, i;
    uint32_t mbs = DIV_ROUND_UP(j->pic.width, 16) *
                   DIV_ROUND_UP(j->pic.height, 16);
    int k = j->pic.intra;

    if (!t || j->jpeg) {
        return 0;
    }
    p = j->pic.hevc ? t->h265 : t->h264;
    n = j->pic.hevc ? t->n265 : t->n264;
    if (mbs <= p[0].mbs) {
        return (int64_t)p[0].ns[k] * mbs / p[0].mbs;
    }
    for (i = 1; i < n - 1 && mbs > p[i].mbs; i++) {
    }
    /* between two points, or past the last one on its slope */
    return p[i - 1].ns[k] + ((int64_t)p[i].ns[k] - p[i - 1].ns[k]) *
           ((int64_t)mbs - p[i - 1].mbs) / (p[i].mbs - p[i - 1].mbs);
}

static void avpu_submit(IngenicAvpuState *s, IngenicAvpuJob *j)
{
    int64_t ns = s->silicon_time ? avpu_silicon_ns(s, j) : 0;

    trace_ingenic_avpu_start(j->core, j->pic.width, j->pic.height);
    if (!j->y && !(ingenic_enc_in_ram(j->src_y, avpu_ylen(j)) &&
                   ingenic_enc_in_ram(j->src_uv, avpu_uvlen(j)))) {
        avpu_fetch(j);
    }
    j->host_delay_ms = s->host_delay_ms;
    if (ns) {
        j->vt_due = j->vt_submit + ns;
        if (s->due_ctx) {
            avpu_due_arm(s, j->core, j->vt_due);
        } else {
            j->due = timer_new_ns(QEMU_CLOCK_VIRTUAL, avpu_due, j);
            timer_mod(j->due, j->vt_due);
        }
    }
    if (s->due_ctx) {
        j->dev = s;
        s->in_pool++;
        aio_bh_schedule_oneshot(s->due_ctx, avpu_due_submit, j);
    } else {
        thread_pool_submit_aio(avpu_work, j, avpu_done, j);
    }
}

/*
 * The H.264 mode decisions' lambda by QP: byte 2 of each QP's word in the
 * EL150's EP1 (entry word 0x27), libimp's own table where there is none
 */
static void avpu_lambda(IngenicAvpuJob *j)
{
    static const uint8_t libimp[52] = {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 2, 2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 7, 8, 8, 10, 11, 12, 14, 16, 17,
        20, 22, 25, 28, 32, 35, 40,
    };
    /* what EP1's bytes 1 and 3 hold in a P picture */
    static const uint8_t libimp_p[52] = {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2,
        2, 3, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 21, 23, 26, 30, 33, 37,
        42, 47, 53, 60, 67, 75, 85, 95, 107,
    };
    uint8_t ep1[52 * 4];

    memcpy(j->pic.lambda, libimp, sizeof(libimp));
    for (int qp = 0; qp < 52; qp++) {
        j->pic.lambda_p[qp][0] = j->pic.lambda_p[qp][1] = libimp_p[qp];
    }
    if (j->ep1_addr &&
        address_space_read(&address_space_memory, j->ep1_addr,
                           MEMTXATTRS_UNSPECIFIED, ep1, sizeof(ep1)) ==
        MEMTX_OK) {
        for (int qp = 0; qp < 52; qp++) {
            j->pic.lambda[qp] = ep1[4 * qp + 2];
            j->pic.lambda_p[qp][0] = ep1[4 * qp + 1];
            j->pic.lambda_p[qp][1] = ep1[4 * qp + 3];
        }
    }
}

/*
 * A picture over IVDC, as the ISP draws it. A JPEG's lines are made whole
 * MCUs, the last sample repeated (what the part takes there is not known)
 */
static void avpu_ivdc_source(IngenicAvpuState *s, IngenicAvpuJob *j)
{
    uint32_t w = j->pic.width, h = ROUND_UP(j->pic.height, 2);
    uint32_t stride = avpu_line(j, w);

    j->stride = j->cstride = stride;
    j->y = g_malloc0((size_t)stride * h);
    j->uv = g_malloc0((size_t)stride * h / 2);
    if (s->isp) {
        g_autofree uint8_t *nv12 = g_malloc((size_t)w * h * 3 / 2);

        ingenic_isp_render(s->isp, w, h, nv12);
        for (uint32_t y = 0; y < h * 3 / 2; y++) {
            uint8_t *d = y < h ? j->y + (size_t)y * stride
                               : j->uv + (size_t)(y - h) * stride;

            memcpy(d, nv12 + (size_t)y * w, w);
            for (uint32_t x = w; x < stride; x++) {
                d[x] = d[x - (y < h ? 1 : 2)];
            }
        }
    }
}

/* While a frame is in a pass the job, busy to the guest, waits for its end */
static void avpu_ivdc_start(IngenicAvpuState *s, IngenicAvpuJob *j)
{
    j->wait_isp = s->isp && ingenic_isp_in_pass(s->isp);
    if (j->wait_isp) {
        qemu_bh_schedule(s->isp_bh);
        return;
    }
    avpu_ivdc_source(s, j);
    avpu_submit(s, j);
}

static void avpu_isp_bh(void *opaque)
{
    IngenicAvpuState *s = opaque;

    for (int c = 0; c < INGENIC_AVPU_CORES; c++) {
        if (s->job[c] && s->job[c]->wait_isp) {
            avpu_ivdc_start(s, s->job[c]);
        }
    }
}

/*
 * The macroblock kinds the capture reports (0 I4x4, 1 I8x8, 2 I16x16,
 * 3 P16x16, 4 skipped, plus 8 for 8x8 transforms), and with h264-types
 * the intra kinds to code, a digit a macroblock in raster order
 */
static void avpu_h264_kinds(IngenicAvpuState *s, IngenicAvpuJob *j)
{
    size_t n = DIV_ROUND_UP(j->pic.width, 16) * DIV_ROUND_UP(j->pic.height, 16);

    if (j->pic.hevc) {
        return;
    }
    if (ingenic_enc_capture_on(&s->capture)) {
        j->mb_kind = g_malloc0(n);
        j->pic.mb_kind = j->mb_kind;
    }
    if (s->h264_types && *s->h264_types) {
        j->force_kind = g_malloc(n);
        memset(j->force_kind, 0xff, n);
        for (size_t i = 0; i < n && s->h264_types[i]; i++) {
            j->force_kind[i] = s->h264_types[i] - '0';
        }
        j->pic.force_kind = j->force_kind;
    }
}

/*
 * An EL150 entry's slice: word 5 has the first block's position, 6 the last,
 * and the data goes where words 0x30 to 0x33 say
 */
static void avpu_slice_el150(AvpuSlice *sl, const uint32_t *w)
{
    uint32_t first = extract32(w[5], 12, 10), last = extract32(w[6], 12, 10);

    sl->first = first;
    sl->rows = last >= first ? last - first + 1 : 1;
    sl->stream = w[0x30];
    sl->offset = w[0x32];
    sl->room = w[0x33];
    sl->size = w[0x31];
    sl->hdr_tail_bits = extract32(w[0x1e], 24, 5);
    sl->hdr_tail = low_bits(w[0x1f], sl->hdr_tail_bits);
}

/*
 * The EL200's (measured on a T41NQ): the first block's position in word 0x1a
 * and the last's in 0x1b, x | y << 12, the blocks less one in word 5; the
 * data goes where words 0x88 to 0x8d say, and the header bits left for the
 * AVPU are in the entropy pass's words at 0x800
 */
static void avpu_slice_el200(AvpuSlice *sl, const uint32_t *w)
{
    uint32_t first = extract32(w[0x1a], 12, 10);
    uint32_t last = extract32(w[0x1b], 12, 10);

    sl->first = first;
    sl->rows = last >= first ? last - first + 1 : 1;
    sl->stream = w[0x88];
    sl->size = w[0x8b];
    sl->offset = w[0x8c];
    sl->room = w[0x8d];
    sl->hdr_tail_bits = extract32(w[0x800 / 4 + 5], 24, 5);
    sl->hdr_tail = low_bits(w[0x800 / 4 + 5], sl->hdr_tail_bits);
}

/*
 * The command list is a run of entries, one a slice, the last flagged. A
 * slice starts at a row of blocks; the entry says which rows, how many
 * blocks the entropy pass takes and where its data goes (avpu_slice_*); the
 * rest of the settings are the first entry's. Returns false if the list has
 * no last entry.
 */
static bool avpu_more_slices(IngenicAvpuJob *j, const IngenicAvpuLayout *l)
{
    l->slice(&j->sl[0], j->w);
    if (j->w[0] & CL_LAST) {
        return true;
    }
    for (int k = 1; k < AVPU_MAX_SLICES; k++) {
        uint32_t w[CL_ENTRY_MAX / 4];
        AvpuSlice *sl = &j->sl[k];

        address_space_read(&address_space_memory, j->cl + k * l->entry,
                           MEMTXATTRS_UNSPECIFIED, w, l->entry);
        for (int i = 0; i < l->entry / 4; i++) {
            w[i] = le32_to_cpu(w[i]);
        }
        sl->data = g_byte_array_new();
        j->nsl = k + 1;
        l->slice(sl, w);
        if (w[0] & CL_LAST) {
            return true;
        }
    }
    return false;
}

static void avpu_enc1(IngenicAvpuState *s, int core)
{
    const IngenicAvpuLayout *l = avpu_layout(s);
    IngenicAvpuJob *j = g_new0(IngenicAvpuJob, 1);
    AvpuChan *ch;

    j->s = s;
    j->core = core;
    j->t_submit = g_get_monotonic_time();
    j->vt_submit = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    j->cl = R(CORE(l, core, cl_addr));
    j->nsl = 1;
    j->data = j->sl[0].data = g_byte_array_new();
    address_space_read(&address_space_memory, j->cl, MEMTXATTRS_UNSPECIFIED,
                       j->w, l->entry);
    for (int i = 0; i < l->entry / 4; i++) {
        j->w[i] = le32_to_cpu(j->w[i]);
    }
    l->decode(j);
    j->sl[0].hdr_tail = j->pic.hdr_tail;
    j->sl[0].hdr_tail_bits = j->pic.hdr_tail_bits;
    j->sl[0].rows = ~0u;
    j->pic.threads = s->h265_threads;
    j->pic.h264_search = !g_strcmp0(s->h264_motion, "search");
    j->pic.h264_fast = !g_strcmp0(s->h264_motion, "fast");
    j->pic.h265_fast = !g_strcmp0(s->h265_motion, "fast");
    j->pic.h265_search = j->pic.h265_fast ||
                         !g_strcmp0(s->h265_motion, "search");
    if (j->pic.h264_search) {
        j->pic.threads = s->h264_threads;
    }
    if (j->ep2_addr) {
        address_space_read(&address_space_memory, j->ep2_addr,
                           MEMTXATTRS_UNSPECIFIED, j->ep2, sizeof(j->ep2));
    } else {
        j->ep2[19] = 51;                /* no steps, and any QP */
    }
    avpu_lambda(j);
    avpu_h264_kinds(s, j);
    s->job[core] = j;
    if ((l->decode == avpu_decode_el150 ? extract32(j->w[0], 28, 2)
                                        : extract32(j->w[0], 0, 3)) > 1) {
        qemu_log_mask(LOG_UNIMP, "ingenic-avpu: only H.264 and H.265 "
                      "command lists are modelled (word 0 0x%08x)\n",
                      j->w[0]);
        avpu_done(j, 0);
        return;
    }
    if (!(j->w[0] & CL_LAST) && !avpu_more_slices(j, l)) {
        qemu_log_mask(LOG_UNIMP, "ingenic-avpu: a command list of several "
                      "slices has no last entry (word 0 0x%08x)\n", j->w[0]);
        avpu_done(j, 0);
        return;
    }
    j->chan = j->ep2_addr;
    ch = g_hash_table_lookup(s->chans, GUINT_TO_POINTER(j->chan));
    if (!ch) {
        ch = g_new0(AvpuChan, 1);
        g_hash_table_insert(s->chans, GUINT_TO_POINTER(j->chan), ch);
    }
    if (j->pic.hevc) {
        j->hevc = g_steal_pointer(&ch->hevc);
        if (!j->hevc) {
            j->hevc = ingenic_avpu_hevc_new();
        }
        goto source;
    }
    j->h264 = g_steal_pointer(&ch->h264);
    if (j->h264 && !ingenic_avpu_h264_matches(j->h264, &j->pic)) {
        ingenic_avpu_h264_free(j->h264);
        j->h264 = NULL;
    }
    if (!j->h264) {
        j->h264 = ingenic_avpu_h264_new(&j->pic);
    }

source:
    if (j->src_y & AVPU_IVDC_ADDR) {
        avpu_ivdc_start(s, j);
        return;
    }
    avpu_submit(s, j);
}

static void avpu_jpeg(IngenicAvpuState *s, int core)
{
    const IngenicAvpuLayout *l = avpu_layout(s);
    const AvpuJpegRegs *r = l->jpeg;
    IngenicAvpuJob *j = g_new0(IngenicAvpuJob, 1);
    hwaddr zone = l->core + core * l->core_stride;
    uint32_t size = R(zone + r->size);
    uint32_t mode = R(zone + r->mode);

    j->s = s;
    j->core = core;
    j->t_submit = g_get_monotonic_time();
    j->vt_submit = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    j->jpeg = true;
    j->units = extract32(mode, 12, 2);
    j->restart = mode >> 16;
    j->xdensity = R(zone + r->density) >> 16;
    j->ydensity = R(zone + r->density);
    j->nsl = 1;
    j->data = j->sl[0].data = g_byte_array_new();
    j->pic.width = (size >> 16) + 1;
    j->pic.height = (size & 0xffff) + 1;
    j->stride = R(zone + r->ystride) & 0xffff;
    j->cstride = R(zone + r->cstride) & 0xffff;
    s->job[core] = j;
    if ((mode & 3) != 1 || j->stride < j->pic.width ||
        j->cstride < j->pic.width) {
        qemu_log_mask(LOG_UNIMP, "ingenic-avpu: only 4:2:0 JPEG is "
                      "modelled (mode 0x%08x)\n", mode);
        avpu_jpeg_done(s, j);
        return;
    }
    /* the quantizers, then their reciprocals */
    address_space_read(&address_space_memory, R(zone + r->tables),
                       MEMTXATTRS_UNSPECIFIED, j->qt, sizeof(j->qt));
    address_space_read(&address_space_memory,
                       R(zone + r->tables) + sizeof(j->qt),
                       MEMTXATTRS_UNSPECIFIED, j->recip, sizeof(j->recip));
    for (int i = 0; i < 2; i++) {
        for (int k = 0; k < 64; k++) {
            j->recip[i][k] = le16_to_cpu(j->recip[i][k]);
        }
    }
    if (R(zone + r->y) & AVPU_IVDC_ADDR) {
        avpu_ivdc_start(s, j);
        return;
    }
    j->src_y = R(zone + r->y);
    j->src_uv = R(zone + r->uv);
    avpu_submit(s, j);
}

static void avpu_start(IngenicAvpuState *s, int core, uint32_t v)
{
    if (s->job[core]) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-avpu: core %d started while "
                      "busy\n", core);
        return;
    }
    if (core == 0 && v == START_ENC1) {
        avpu_enc1(s, core);
        return;
    }
    if (core == 1 && v == START_JPEG && avpu_layout(s)->cores > 1) {
        avpu_jpeg(s, core);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "ingenic-avpu: core %d start 0x%x not modelled\n",
                  core, v);
}

/* The core a register belongs to and its offset in the core's, or -1 */
static int avpu_core_reg(const IngenicAvpuLayout *l, hwaddr off, hwaddr *reg)
{
    int core;

    if (off < l->core) {
        return -1;
    }
    core = (off - l->core) / l->core_stride;
    *reg = (off - l->core) % l->core_stride;
    return core < l->cores ? core : -1;
}

static uint64_t ingenic_avpu_read(void *opaque, hwaddr addr, unsigned size)
{
    IngenicAvpuState *s = INGENIC_AVPU(opaque);
    const IngenicAvpuLayout *l = avpu_layout(s);
    hwaddr off = addr - l->base, reg;
    int core;

    if (addr < l->base || off >= INGENIC_AVPU_REGS_SIZE) {
        qemu_log_mask(LOG_UNIMP, "%s: 0x%05" HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
    switch (off) {
    case AVPU_UID:
        return 0x30ab6e51;
    case AVPU_HW_ID:
        return s->hw_id;
    case AVPU_DATE:
        return s->date;
    case AVPU_REV:
        return s->rev;
    case AVPU_AXI:
    case AVPU_TOP_CTRL:
        return 0;
    }
    core = avpu_core_reg(l, off, &reg);
    if (core >= 0) {
        if (reg == l->start || (l->reset && reg == l->reset)) {
            return 0;
        }
        if (l->clock && reg == l->clock) {
            return s->clock[core] ? 0x00010001 : 0;
        }
        if (reg == l->busy) {
            uint32_t v = s->job[core] ? l->busy_running : l->busy_idle;

            if (l->busy_en && (R(off - reg + l->busy_en) & 1)) {
                v |= l->busy_en_bit;
            }
            return v;
        }
        /* a video job's first entry, as the core loads it */
        if (s->zone_mirror && core == 0 && s->job[0] &&
            reg >= l->mirror && reg < l->mirror + 4 * l->mirror_words) {
            return s->job[0]->w[(reg - l->mirror) / 4];
        }
    }
    return R(off);
}

static void ingenic_avpu_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    IngenicAvpuState *s = INGENIC_AVPU(opaque);
    const IngenicAvpuLayout *l = avpu_layout(s);
    hwaddr off = addr - l->base, reg;
    uint32_t v = value;
    int core;

    if (addr < l->base || off >= INGENIC_AVPU_REGS_SIZE) {
        qemu_log_mask(LOG_UNIMP, "%s: 0x%05" HWADDR_PRIx " = 0x%08x\n",
                      __func__, addr, v);
        return;
    }
    switch (off) {
    case AVPU_UID:
    case AVPU_HW_ID:
    case AVPU_DATE:
    case AVPU_REV:
        return;
    case AVPU_INT:
        R(AVPU_INT) &= ~v;
        avpu_update(s);
        return;
    case AVPU_INT_MASK:
        R(AVPU_INT_MASK) = v;
        avpu_update(s);
        return;
    }
    core = avpu_core_reg(l, off, &reg);
    if (core >= 0) {
        if (reg == l->start) {
            avpu_start(s, core, v);
            return;
        }
        if (reg == l->busy || (l->reset && reg == l->reset)) {
            return;
        }
        if (l->clock && reg == l->clock) {
            s->clock[core] = v & 1;
            return;
        }
    }
    R(off) = v;
}

static const MemoryRegionOps ingenic_avpu_ops = {
    .read = ingenic_avpu_read,
    .write = ingenic_avpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void avpu_drop_jobs(IngenicAvpuState *s)
{
    for (int c = 0; c < INGENIC_AVPU_CORES; c++) {
        IngenicAvpuJob *j = s->job[c];

        if (avpu_due_cancel(s, c)) {
            ingenic_hold_release();
        }
        if (j) {
            if (j->due) {
                timer_del(j->due);
            }
            if (j->held) {
                ingenic_hold_release();
            }
            if (j->coded || j->wait_isp) {
                avpu_job_free(j);
            } else {
                j->s = NULL;        /* its completion just frees it */
            }
            s->job[c] = NULL;
        }
    }
}

static void ingenic_avpu_reset_hold(Object *obj, ResetType type)
{
    IngenicAvpuState *s = INGENIC_AVPU(obj);

    avpu_drop_jobs(s);
    for (int c = 0; c < INGENIC_AVPU_CORES; c++) {
        s->clock[c] = false;
    }
    memset(s->regs, 0, sizeof(s->regs));
    if (s->axi_id) {
        R(avpu_layout(s)->axi) = s->axi_id;
        R(avpu_layout(s)->axi + 0xc) = avpu_layout(s)->axi_ver;
    }
    g_hash_table_remove_all(s->chans);
}

static void ingenic_avpu_reset_exit(Object *obj, ResetType type)
{
    avpu_update(INGENIC_AVPU(obj));
}

static void ingenic_avpu_init(Object *obj)
{
    IngenicAvpuState *s = INGENIC_AVPU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ingenic_avpu_ops, s,
                          TYPE_INGENIC_AVPU, INGENIC_AVPU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->chans = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL,
                                     avpu_chan_free);
    qemu_cond_init(&s->idle);
}

static void ingenic_avpu_finalize(Object *obj)
{
    g_hash_table_destroy(INGENIC_AVPU(obj)->chans);
    qemu_cond_destroy(&INGENIC_AVPU(obj)->idle);
}

static bool avpu_busy(IngenicAvpuState *s)
{
    return s->job[0] || s->job[1];
}

/*
 * A stop lets the encodes in flight finish, into RAM not yet saved. With the
 * clock stopped a coded job's time never comes: it completes now
 */
static void avpu_vm_change(void *opaque, bool running, RunState state)
{
    IngenicAvpuState *s = opaque;

    if (!running) {
        ingenic_hold_stopped();
        avpu_isp_bh(s);
        for (int c = 0; c < INGENIC_AVPU_CORES; c++) {
            if (s->job[c] && s->job[c]->coded) {
                avpu_finish(s->job[c]);
            }
        }
        if (!s->due_ctx) {
            AIO_WAIT_WHILE(NULL, avpu_busy(s));
        }
        /* the due thread takes the BQL to complete them */
        while (avpu_busy(s)) {
            qemu_cond_wait_bql(&s->idle);
        }
    }
}

/* The h264-motion and h265-motion properties: "off" (or unset) or one of two */
bool ingenic_avpu_motion_parse(const char *name, const char *v, Error **errp)
{
    if (v && strcmp(v, "off") && strcmp(v, "fast") && strcmp(v, "search")) {
        error_setg(errp, "%s is \"off\", \"fast\" or \"search\", not \"%s\"",
                   name, v);
        return false;
    }
    return true;
}

static void ingenic_avpu_realize(DeviceState *dev, Error **errp)
{
    IngenicAvpuState *s = INGENIC_AVPU(dev);

    if (!ingenic_avpu_motion_parse("h264-motion", s->h264_motion, errp) ||
        !ingenic_avpu_motion_parse("h265-motion", s->h265_motion, errp)) {
        return;
    }
    if (s->silicon_time && !avpu_layout(s)->times) {
        error_setg(errp, "silicon-time: no job time is measured for this "
                   "encoder");
        return;
    }
    s->hold_bh = qemu_bh_new(avpu_hold_bh, s);
    s->isp_bh = aio_bh_new(iohandler_get_aio_context(), avpu_isp_bh, s);
    if (s->silicon_time && !qtest_enabled() && !icount_enabled()) {
        s->due_ctx = aio_context_new(errp);
        if (!s->due_ctx) {
            return;
        }
        qemu_mutex_init(&s->due_lock);
        for (unsigned c = 0; c < INGENIC_AVPU_CORES; c++) {
            s->due[c] = (IngenicAvpuDue){
                .s = s,
                .core = c,
                .timer = aio_timer_new(s->due_ctx, QEMU_CLOCK_VIRTUAL,
                                       SCALE_NS, avpu_due_fire, &s->due[c]),
            };
        }
        s->due_bh = aio_bh_new(s->due_ctx, avpu_due_bh, s);
        qemu_thread_create(&s->due_thread, "avpu-due", avpu_due_main, s,
                           QEMU_THREAD_JOINABLE);
    }
    qdev_add_vm_change_state_handler(dev, avpu_vm_change, NULL, dev);
}

static void ingenic_avpu_unrealize(DeviceState *dev)
{
    IngenicAvpuState *s = INGENIC_AVPU(dev);

    if (!s->due_ctx) {
        return;
    }
    avpu_drop_jobs(s);
    while (s->in_pool) {
        qemu_cond_wait_bql(&s->idle);
    }
    aio_bh_schedule_oneshot(s->due_ctx, avpu_due_stop, s);
    while (!s->due_stop) {
        qemu_cond_wait_bql(&s->idle);
    }
    qemu_thread_join(&s->due_thread);
    for (unsigned c = 0; c < INGENIC_AVPU_CORES; c++) {
        /* a time that came as its job was dropped may hold the clock */
        if (avpu_due_cancel(s, c)) {
            ingenic_hold_release();
        }
        timer_free(s->due[c].timer);
    }
    qemu_bh_delete(s->due_bh);
    qemu_mutex_destroy(&s->due_lock);
    aio_context_unref(s->due_ctx);
    s->due_ctx = NULL;
    s->due_stop = false;
}

/* The channels: an H.264 or H.265 coder each, with its reference picture */
static int avpu_chans_put(QEMUFile *f, void *pv, size_t size,
                          const VMStateField *field, JSONWriter *vmdesc)
{
    GHashTable *chans = *(GHashTable **)pv;
    GHashTableIter it;
    gpointer key, value;

    qemu_put_be32(f, g_hash_table_size(chans));
    g_hash_table_iter_init(&it, chans);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        AvpuChan *ch = value;

        qemu_put_be32(f, GPOINTER_TO_UINT(key));
        qemu_put_byte(f, (ch->h264 ? 1 : 0) | (ch->hevc ? 2 : 0));
        if (ch->h264) {
            ingenic_avpu_h264_put(f, ch->h264);
        }
        if (ch->hevc) {
            ingenic_avpu_hevc_put(f, ch->hevc);
        }
    }
    return 0;
}

static int avpu_chans_get(QEMUFile *f, void *pv, size_t size,
                          const VMStateField *field)
{
    GHashTable *chans = *(GHashTable **)pv;
    uint32_t n = qemu_get_be32(f);

    g_hash_table_remove_all(chans);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t key = qemu_get_be32(f);
        uint8_t has = qemu_get_byte(f);
        AvpuChan *ch = g_new0(AvpuChan, 1);

        g_hash_table_replace(chans, GUINT_TO_POINTER(key), ch);
        if (has & 1) {
            ch->h264 = ingenic_avpu_h264_get(f);
            if (!ch->h264) {
                return -EINVAL;
            }
        }
        if (has & 2) {
            ch->hevc = ingenic_avpu_hevc_get(f);
            if (!ch->hevc) {
                return -EINVAL;
            }
        }
    }
    return qemu_file_get_error(f);
}

static const VMStateInfo avpu_chans_info = {
    .name = "ingenic-avpu-chans",
    .get = avpu_chans_get,
    .put = avpu_chans_put,
};

static int ingenic_avpu_pre_save(void *opaque)
{
    if (avpu_busy(opaque)) {
        error_report("ingenic-avpu: an encode is still in flight");
        return -EBUSY;
    }
    return 0;
}

static const VMStateDescription vmstate_ingenic_avpu = {
    .name = TYPE_INGENIC_AVPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = ingenic_avpu_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicAvpuState,
                             INGENIC_AVPU_REGS_SIZE / 4),
        VMSTATE_BOOL_ARRAY(clock, IngenicAvpuState, INGENIC_AVPU_CORES),
        VMSTATE_SINGLE(chans, IngenicAvpuState, 0, avpu_chans_info,
                       GHashTable *),
        VMSTATE_END_OF_LIST()
    }
};

static const AvpuJpegRegs avpu_jpeg_el150 = {
    .mode = 0x00,
    .size = 0x04,
    .density = 0x08,
    .ystride = 0x0c,
    .cstride = 0x0c,
    .y = 0x10,
    .uv = 0x14,
    .tables = 0x18,
    .out = 0x1c,
    .out_off = 0x24,
    .room = 0x28,
    .codes = 0x30,
    .bytes = 0x34,
    .status = 0x38,
};

/*
 * The EL200's JPEG core takes the EL150's settings as libimp T41's
 * JpegParamToCtrlRegs packs them, written straight into its zone (words 0-2
 * at 0x40, 6-27 at 0x58), with a stride per plane. A real T41NQ reports
 * only the bytes, and leaves 0x600 0.
 */
static const AvpuJpegRegs avpu_jpeg_el200 = {
    .mode = 0x40,
    .size = 0x44,
    .density = 0x48,
    .tables = 0x58,
    .out = 0x60,
    .out_off = 0x6c,
    .room = 0x70,
    .ystride = 0x74,
    .cstride = 0x78,
    .y = 0x80,
    .uv = 0x88,
    .bytes = 0x604,
};

/*
 * MEASURED on a T31X (Z55, a GC4653 sensor, raptor's streams at 30 fps and
 * 3 Mbit/s), reading the core's busy flag from user space: the median of
 * about 440 P pictures and 8 I pictures a size. An I picture is not slower
 * than a P one (H.264 1440p 23.5 ms against 25.5). H.265 at 1440p was not
 * taken: with both streams in H.265 the core was not steady (33 to 100 ms).
 * H.265 at 360p has no I picture: it takes the P time. Between sizes the
 * time is linear, which is not exact (a macroblock takes 2.3 us at 3600
 * macroblocks, 2.0 at 8160 and 1.8 at 14400).
 */
static const AvpuTimePoint avpu_times_h264[] = {
    {   900, { 1540000, 1750000 } },
    {  3600, { 8190000, 8630000 } },
    {  8160, { 16240000, 14970000 } },
    { 14400, { 25470000, 23500000 } },
};

static const AvpuTimePoint avpu_times_h265[] = {
    {   900, { 1990000, 1990000 } },
    {  3600, { 9820000, 10230000 } },
    {  8160, { 19220000, 20290000 } },
};

static const AvpuTimes avpu_times_el150 = {
    .h264 = avpu_times_h264, .n264 = ARRAY_SIZE(avpu_times_h264),
    .h265 = avpu_times_h265, .n265 = ARRAY_SIZE(avpu_times_h265),
};

static const IngenicAvpuLayout ingenic_avpu_el150 = {
    .base = 0x8000,
    .core = 0x200,
    .core_stride = 0x200,
    .cl_addr = 0x1e0,
    .start = 0x1e4,
    .reset = 0x1f0,
    .clock = 0x1f4,
    .busy = 0x1f8,
    .busy_running = 3,
    .cores = 2,
    .irq_stride = 4,
    .axi = 0x100,
    .axi_ver = 1,
    .mirror = 0,
    .mirror_words = 0x78,
    .entry = 0x200,
    .decode = avpu_decode_el150,
    .slice = avpu_slice_el150,
    .jpeg = &avpu_jpeg_el150,
    .times = &avpu_times_el150,
};

static const IngenicAvpuLayout ingenic_avpu_el200 = {
    .base = 0,
    .core = 0x1000,
    .core_stride = 0x1000,
    .cl_addr = 0x0,
    .status = 0x8,
    .start = 0x18,
    /*
     * MEASURED on a T41NQ (os04d10, raptor's streams), a core's busy word
     * read from user space every 3.3 us: 0 idle, 0x80000003 while a job
     * codes, and 0x80000000 from the driver's 1 in +0x2c until the start
     * and for a moment after the job (bit 1 alone seen briefly). The
     * driver reads it once, between that 1 and the start.
     */
    .busy = 0x1c,
    .busy_running = BIT(31) | 3,
    .busy_en = 0x2c,
    .busy_en_bit = BIT(31),
    .cores = 2,
    .irq_stride = 2,
    /*
     * Not modelled, as a T41NQ reads it: +0x808 holds small codes only
     * while a core codes
     */
    .writes = 0x840,
    .axi = 0x800,
    .axi_ver = 3,
    .mirror = 0x40,
    .mirror_words = 0xf0,
    .entry = CL_ENTRY_MAX,
    .decode = avpu_decode_el200,
    .slice = avpu_slice_el200,
    .jpeg = &avpu_jpeg_el200,
};

/* The identity a T31 reads (libimp checks the hardware ID), and the ISP */
static const Property ingenic_avpu_properties[] = {
    DEFINE_PROP_UINT32("hw-id", IngenicAvpuState, hw_id, 0x72000460),
    DEFINE_INGENIC_ENC_CAPTURE_PROPERTY(IngenicAvpuState, capture),
    DEFINE_INGENIC_ENC_TAP_PROPERTY(IngenicAvpuState, tap),
    DEFINE_PROP_UINT32("h265-threads", IngenicAvpuState, h265_threads, 0),
    DEFINE_PROP_STRING("h264-motion", IngenicAvpuState, h264_motion),
    DEFINE_PROP_STRING("h265-motion", IngenicAvpuState, h265_motion),
    DEFINE_PROP_STRING("x-h264-types", IngenicAvpuState, h264_types),
    DEFINE_PROP_UINT32("h264-threads", IngenicAvpuState, h264_threads, 1),
    DEFINE_PROP_UINT32("date", IngenicAvpuState, date, 0x20190326),
    DEFINE_PROP_UINT32("rev", IngenicAvpuState, rev, 0x5de5a975),
    DEFINE_PROP_UINT32("axi-id", IngenicAvpuState, axi_id, 0),
    DEFINE_PROP_BOOL("zone-mirror", IngenicAvpuState, zone_mirror, false),
    DEFINE_PROP_BOOL("silicon-time", IngenicAvpuState, silicon_time, false),
    DEFINE_PROP_UINT32("x-host-delay-ms", IngenicAvpuState, host_delay_ms, 0),
    DEFINE_PROP_LINK("isp", IngenicAvpuState, isp, TYPE_INGENIC_ISP,
                     IngenicIspState *),
};

static void ingenic_avpu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Ingenic AVPU video encoder";
    device_class_set_props(dc, ingenic_avpu_properties);
    dc->realize = ingenic_avpu_realize;
    dc->unrealize = ingenic_avpu_unrealize;
    dc->vmsd = &vmstate_ingenic_avpu;
    rc->phases.hold = ingenic_avpu_reset_hold;
    rc->phases.exit = ingenic_avpu_reset_exit;
    INGENIC_AVPU_CLASS(oc)->layout = &ingenic_avpu_el150;
}

static void ingenic_t41_avpu_class_init(ObjectClass *oc, const void *data)
{
    INGENIC_AVPU_CLASS(oc)->layout = &ingenic_avpu_el200;
}

static const TypeInfo ingenic_avpu_types[] = {
    {
        .name = TYPE_INGENIC_AVPU,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IngenicAvpuState),
        .instance_init = ingenic_avpu_init,
        .instance_finalize = ingenic_avpu_finalize,
        .class_size = sizeof(IngenicAvpuClass),
        .class_init = ingenic_avpu_class_init,
    }, {
        .name = TYPE_INGENIC_T41_AVPU,
        .parent = TYPE_INGENIC_AVPU,
        .class_init = ingenic_t41_avpu_class_init,
    },
};

DEFINE_TYPES(ingenic_avpu_types)
