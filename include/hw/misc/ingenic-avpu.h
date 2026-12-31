/*
 * Ingenic AVPU (Allegro video encoder: the T31's and T40's EL150, the T41's
 * EL200)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_AVPU_H
#define HW_MISC_INGENIC_AVPU_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/thread.h"
#include "hw/misc/ingenic-isp.h"
#include "hw/misc/ingenic-enc-capture.h"
#include "hw/misc/ingenic-enc-tap.h"

#define TYPE_INGENIC_AVPU "ingenic-avpu"
#define TYPE_INGENIC_T41_AVPU "ingenic-t41-avpu"
OBJECT_DECLARE_TYPE(IngenicAvpuState, IngenicAvpuClass, INGENIC_AVPU)

/* The VPU's 1 MiB also holds the TCSM and SRAM, at 0xc0000 and 0xf0000 */
#define INGENIC_AVPU_IOSIZE     0x10000
#define INGENIC_AVPU_REGS_SIZE  0x3000  /* from the layout's base */
#define INGENIC_AVPU_CORES      2       /* video, JPEG */

typedef struct IngenicAvpuJob IngenicAvpuJob;
typedef struct IngenicAvpuLayout IngenicAvpuLayout;

/* silicon-time: a core's job time, watched by the due thread */
typedef struct IngenicAvpuDue {
    IngenicAvpuState *s;
    QEMUTimer *timer;           /* on the due thread's AioContext */
    unsigned core;
    bool armed;                 /* the job's time is to come */
    bool held;                  /* it came, and holds the guest's clock */
    int64_t t_up;               /* the host time it came at */
} IngenicAvpuDue;

struct IngenicAvpuClass {
    SysBusDeviceClass parent_class;
    const IngenicAvpuLayout *layout;
};

struct IngenicAvpuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t regs[INGENIC_AVPU_REGS_SIZE / 4];
    bool clock[INGENIC_AVPU_CORES];
    IngenicAvpuJob *job[INGENIC_AVPU_CORES];   /* in flight */
    GHashTable *chans;          /* encoder state, by a channel's buffer */
    uint32_t hw_id, date, rev, axi_id;
    bool zone_mirror;
    bool silicon_time;          /* a job takes the part's time in guest time */
    uint32_t host_delay_ms;     /* tests: the host codes this slowly */
    QEMUBH *hold_bh;
    QEMUBH *isp_bh;             /* a job waits for the ISP's frame */
    AioContext *due_ctx;        /* the due thread's, NULL without it */
    QemuThread due_thread;
    bool due_stop;              /* the due thread's: unrealize stops it */
    QemuMutex due_lock;         /* due[].armed and .held */
    QEMUBH *due_bh;             /* the due thread's: a job's time is up */
    unsigned in_pool;           /* the due thread's host jobs, reset or not */
    QemuCond idle;              /* a job has ended, or the due thread */
    IngenicAvpuDue due[INGENIC_AVPU_CORES];
    IngenicIspState *isp;       /* whose channel 0 comes over IVDC */
    IngenicEncCapture capture;
    IngenicEncTap tap;
    uint32_t h265_threads;      /* host threads for an H.265 picture */
    char *h264_motion;          /* "off" or "search" */
    char *h265_motion;          /* "off" or "search" */
    uint32_t h264_threads;      /* host threads for the vector search */
    char *h264_types;           /* tests: the intra macroblock kinds to force */
};

/*
 * What an H.265 stream's parameter sets and slice header fix for its slice
 * data, beyond what the core never codes (tiles, wavefronts). libimp's AVPU
 * streams: CTBs of 32, transform trees one level deep, transform skip,
 * cu_qp_delta per CTB, five merge candidates, no SAO, no sign hiding.
 */
typedef struct IngenicAvpuHevcSyntax {
    int log2_ctb;               /* CtbLog2SizeY, 5 or 6 */
    int tu_depth;               /* max_transform_hierarchy_depth_intra */
    bool transform_skip;        /* transform_skip_enabled_flag */
    int qp_delta_depth;         /* diff_cu_qp_delta_depth, -1 for none */
    bool sao_luma, sao_chroma;  /* slice_sao_luma_flag, slice_sao_chroma_flag */
    bool sign_hiding;           /* sign_data_hiding_enabled_flag */
    bool strong_smoothing;      /* strong_intra_smoothing_enabled_flag */
    int merge_cands;            /* MaxNumMergeCand */
    bool no_temporal_mvp;       /* sps_temporal_mvp_enabled_flag is 0 */
    bool p_by_bits;             /* P blocks chosen as a T32LQ's are */
} IngenicAvpuHevcSyntax;

/* An encode's settings, from a command list entry */
typedef struct IngenicAvpuPic {
    uint32_t width, height;
    int qp;
    bool hevc;
    bool intra;
    bool cabac;
    bool transform_8x8;
    bool scaling_list;          /* the default matrices, else flat */
    int cabac_init_idc;         /* H.265: cabac_init_flag */
    bool transform_skip;        /* H.265 AVPU: transform_skip_enabled_flag */
    const IngenicAvpuHevcSyntax *syntax;    /* H.265; NULL for the AVPU's */
    /* H.264 Intra and Inter Y 8x8 lists, zigzag; NULL for scaling_list's */
    const uint8_t *scale8[2];
    bool raw;                   /* the RBSP, no emulation prevention */
    bool no_deblock;            /* H.264: the reference left unfiltered */
    int alpha_c0_div2, beta_div2;
    int chroma_qp_offset;       /* H.264's, or H.265's Cb */
    int cr_qp_offset;
    uint32_t hdr_tail;          /* slice header bits the AVPU writes first */
    int hdr_tail_bits;
    bool auto_qp;
    /* H.265: no cu_qp_delta in the slice data (the T41's without auto QP) */
    bool no_qp_delta;
    /*
     * The QP of each 16x16 (H.264) block or CTB (H.265), raster order; NULL
     * for the slice QP throughout
     */
    const uint8_t *block_qp;
    /*
     * H.265: the QP of each 16x16 of luma, raster order, @qg_stride bytes a
     * row, for a coding block to take (a block of more than one takes the
     * mean); NULL for block_qp's or the slice QP
     */
    const uint8_t *qg_qp;
    uint32_t qg_stride;
    /*
     * H.265: the rounding, in 512ths of a level, of the levels of an intra
     * or an inter block in a P picture; 0 for the I picture's (171, a third)
     */
    int p_intra_round;
    /*
     * H.265 I pictures: levels of an intra block rounded this much less, /512,
     * for each QP of the block above 24; 0 for none
     */
    int round_slope;
    /* H.265 I pictures: coding blocks of 32, 16 or 8, split by their levels */
    bool intra_split;
    /* intra_split: by rate and distortion, not by the levels of a block */
    bool intra_rd;
    /*
     * H.265 I pictures (the T41's EL200 and the T31's EL150): a coding block
     * of 8 may be four intra 4x4 blocks, each with a mode and the 4x4 DST,
     * and mode 34 is searched
     */
    bool intra_nxn;
    /*
     * H.265 P pictures (the T41's EL200): a coding block is skipped or merges
     * with a residual, whichever vector it takes, and a vector no merge
     * candidate has is coded as AMVP with a residual (see hevc_pcu_el200)
     */
    bool el200_p;
    /*
     * el200_p: the rounding /512 of the levels of a block that keeps one
     * (the one-step test that skips a block stays the EL200's); 0 keeps it
     */
    int p_level_round;
    /*
     * el200_p: a block with no chroma level is skipped though its luma has
     * levels of one
     */
    bool p_chroma_skip;
    /*
     * el200_p: only the first this many merge candidates are tried; a
     * vector the list has only further down is coded as AMVP. 0: all
     */
    int merge_tried;
    /*
     * H.265 I pictures with transform_skip_enabled (the T31's EL150): a 4x4
     * luma block of four skips the transform where that leaves less error in
     * its levels
     */
    bool ts_pick;
    /* H.265 I pictures (the T41's EL200): the quadtree's RD lambda */
    bool el200_i;
    /*
     * H.265 I pictures (the T31's and T40's EL150): the 4x4 luma blocks of an
     * NxN coding block take planar, DC or every fourth angle (2, 6 ... 34),
     * by the SATD and the bits of the mode (see nxn_mode_lambda)
     */
    bool intra4_coarse;
    uint8_t lambda[52];         /* H.264 mode decisions' lambda, by QP */
    /* a P picture's search and decisions: EP1 bytes 1 and 3; 0 for lambda */
    uint8_t lambda_p[52][2];
    /*
     * H.264: where to write the vectors, as the AVPU's motion vector buffer
     * has them (8 words a macroblock, raster order), and for tests the kind
     * of each macroblock (0 I4x4, 1 I8x8, 2 I16x16, 3 P16x16, 4 skipped,
     * plus 8 for 8x8 transforms); either may be NULL
     */
    uint32_t *mv_out;
    uint8_t *mb_kind;
    /*
     * Tests: the kind of each macroblock of an intra picture to code, 0 I4x4,
     * 1 I8x8, 2 I16x16, and anything else for the mode decision's own
     */
    const uint8_t *force_kind;
    int threads;                /* host threads: H.265 0 auto, H.264 search 1 */
    /*
     * H.264 P pictures: search for motion as a T31 does, every place of its
     * window, or fast, by a walk from the vectors round the macroblock, with
     * the same decisions after; else a macroblock is skipped, coded with no
     * motion or intra. The property is h264-motion, "search", "fast" or
     * "off" (the default); h264-threads (default 1) spreads the search.
     */
    bool h264_search;
    bool h264_fast;
    /*
     * H.265 P pictures: search for motion as a T31 does; else a block
     * is skipped, intra or merged with the last picture with a residual.
     * The property is h265-motion, "search", "fast" (h265_fast as well: a
     * walk in place of the whole-sample scan) or "off" (the default). The
     * search leaves the AVPU's H.265 motion vector records for
     * ingenic_avpu_hevc_mvrec(): four words for each 16x16 unit, the CTBs in
     * raster order and the units of each in Z order
     */
    bool h265_search;
    bool h265_fast;
} IngenicAvpuPic;

/* What the hardware counts while it encodes */
typedef struct IngenicAvpuStats {
    uint32_t intra_mbs, inter_mbs, skip_mbs;    /* H.264 macroblocks */
    uint32_t i16_mbs, i8_mbs;   /* of intra_mbs, 16x16 and 8x8 */
    /*
     * H.265 coding units of 8, 16 and 32; H.264 the 8x8 blocks of
     * macroblocks split smaller, then the macroblocks left whole
     */
    uint32_t cus[3];
    uint32_t skip_8x8;          /* H.265 8x8 blocks of skipped units */
    uint32_t coded_4x4;         /* H.265 4x4 coefficient groups not all 0 */
    uint32_t intra_modes[35];   /* H.265 luma modes of the intra units */
    uint32_t chroma_modes[5];   /* and their chroma modes: planar, vertical,
                                   horizontal, DC, as the luma */
    uint32_t bins;              /* CABAC bins; with CAVLC, bits */
} IngenicAvpuStats;

/*
 * A slice of a picture: whole rows of macroblocks (H.264) or CTBs (H.265)
 * from row @first, the header bits the AVPU writes first, the slice data
 * appended to @out and what the hardware counted of it
 */
typedef struct IngenicAvpuSlice {
    uint32_t first, rows;
    uint32_t hdr_tail;
    int hdr_tail_bits;
    GByteArray *out;
    IngenicAvpuStats st;
} IngenicAvpuSlice;

typedef struct IngenicAvpuH264 IngenicAvpuH264;
typedef struct IngenicAvpuHevc IngenicAvpuHevc;

/*
 * The coder's bit writer, for a caller that writes its own headers: bits
 * go out most significant first, whole bytes appended to @out as they
 * fill; @n bits (0 to 7) wait in @acc
 */
typedef struct IngenicAvpuBits {
    GByteArray *out;
    uint32_t acc;
    int n;
} IngenicAvpuBits;

/* The low @n bits of @v; ue(v) and se(v), the Exp-Golomb codes */
void ingenic_avpu_put_bits(IngenicAvpuBits *b, uint32_t v, int n);
void ingenic_avpu_put_ue(IngenicAvpuBits *b, uint32_t v);
void ingenic_avpu_put_se(IngenicAvpuBits *b, int v);

/* Append @p to @out with emulation prevention bytes, as in a NAL unit */
void ingenic_avpu_escape(GByteArray *out, const uint8_t *p, size_t n);

/*
 * The H.265 slice data of one frame (NV12, @stride for both planes), to
 * follow libimp's slice segment header, emulation-prevented unless @pic is
 * raw. A P picture refers to the last picture @h encoded, or the one put in
 * ingenic_avpu_hevc_ref(); @h then keeps this one. Returns false if the
 * frame could not be encoded.
 */
IngenicAvpuHevc *ingenic_avpu_hevc_new(void);
bool ingenic_avpu_hevc_encode(IngenicAvpuHevc *h, const IngenicAvpuPic *pic,
                              const uint8_t *y, const uint8_t *uv,
                              uint32_t stride, GByteArray *out,
                              IngenicAvpuStats *st);

/*
 * The same picture as @nsl slices, each of whole rows of CTBs: its own
 * entropy coder, QP prediction and neighbours (nothing above its first row),
 * the picture's loop filters running across the edges as one picture's.
 * The picture is coded on the calling thread alone.
 */
bool ingenic_avpu_hevc_encode_slices(IngenicAvpuHevc *h,
                                     const IngenicAvpuPic *pic,
                                     const uint8_t *y, const uint8_t *uv,
                                     uint32_t stride, IngenicAvpuSlice *sl,
                                     int nsl);
/*
 * The picture a P picture of @width x @height refers to: Y, then Cb and Cr
 * at half size. A caller may fill it in for the next encode; an encode
 * leaves its own picture there, deblocked.
 */
uint8_t *ingenic_avpu_hevc_ref(IngenicAvpuHevc *h, uint32_t width,
                               uint32_t height);
void ingenic_avpu_hevc_free(IngenicAvpuHevc *h);
/*
 * Forget what @h's last picture left besides the picture itself: its motion,
 * which the next one's search begins from
 */
void ingenic_avpu_hevc_forget(IngenicAvpuHevc *h);
/* Whether @h's last picture was of this size */
bool ingenic_avpu_hevc_matches(const IngenicAvpuHevc *h, uint32_t width,
                               uint32_t height);
/*
 * Run @fn for the items from 0 to @items, in no order, on up to @threads of
 * the coder's threads (0: as many as it codes a picture with) and this one
 */
void ingenic_avpu_hevc_par(int threads, uint32_t items,
                           void (*fn)(void *opaque, uint32_t item),
                           void *opaque);

/*
 * The QP of each 16x16 of luma of a picture the T32 gives a slice QP of
 * @qp, as its QP generator does: the slice QP and an offset by the mean
 * deviation of the block's luma. @out has (@w + 15) / 16 bytes a row.
 */
void ingenic_avpu_hevc_qpg(const uint8_t *y, uint32_t stride, uint32_t w,
                           uint32_t h, int qp, int threads, uint8_t *out);
/*
 * The motion vector records of the last picture @h encoded with a search,
 * four words a 16x16 unit (IngenicAvpuPic's h265_search), or NULL; @n has
 * how many words
 */
const uint32_t *ingenic_avpu_hevc_mvrec(IngenicAvpuHevc *h, size_t *n);
/*
 * The size of each coding block of the last picture @h encoded, log2 of its
 * side, by 8x8 of luma in raster order; NULL before one
 */
const uint8_t *ingenic_avpu_hevc_cu_map(const IngenicAvpuHevc *h);
/* ingenic_avpu_h264_recon_nv12() for the H.265 coder */
uint8_t *ingenic_avpu_hevc_recon_nv12(IngenicAvpuHevc *h, uint32_t width,
                                      uint32_t height);
/* A coder's state to a migration stream and back; NULL for a bad one */
void ingenic_avpu_hevc_put(QEMUFile *f, IngenicAvpuHevc *h);
IngenicAvpuHevc *ingenic_avpu_hevc_get(QEMUFile *f);

/*
 * A baseline 4:2:0 JPEG of the NV12 frame, laid out and computed as the
 * JPEG core does it: @qt (luma, chroma, zigzag order) goes into the DQT
 * segments, @recip (natural order) quantizes, APP0 carries @units,
 * @xdensity and @ydensity, and a @restart interval of MCUs, if not 0, DRI
 * and the RSTn markers. Returns how many Huffman codes the scan holds.
 */
uint32_t ingenic_avpu_jpeg_encode(const uint8_t *y, uint32_t ystride,
                                  const uint8_t *uv, uint32_t cstride,
                                  uint32_t width, uint32_t height,
                                  const uint8_t qt[2][64],
                                  const uint16_t recip[2][64], uint8_t units,
                                  uint16_t xdensity, uint16_t ydensity,
                                  uint16_t restart, GByteArray *out);

/*
 * The same picture in the file a T32's JPEG engine writes: SOI, the luma
 * DQT, the chroma one twice (both as table 1), DRI for a @restart
 * interval, SOF0, the four tables, SOS, the scan and EOI, with no APP0
 * and no padding. Its own DCT's coefficient c quantizes to (c * mul +
 * 32768) >> 16, @mul in natural order.
 */
uint32_t ingenic_avpu_jpeg_encode_bare(const uint8_t *y, uint32_t ystride,
                                       const uint8_t *uv, uint32_t cstride,
                                       uint32_t width, uint32_t height,
                                       const uint8_t qt[2][64],
                                       const uint32_t mul[2][64],
                                       uint16_t restart, GByteArray *out);

/* A Huffman code by symbol: the code, and its length (0 for none) */
typedef struct IngenicAvpuJpegHuff {
    uint16_t code[256];
    uint8_t size[256];
} IngenicAvpuJpegHuff;

/* The Annex K codes: luma DC, luma AC, chroma DC, chroma AC */
void ingenic_avpu_jpeg_annex_k(IngenicAvpuJpegHuff huff[4]);

/*
 * The scan alone of that JPEG, stuffed and filled with ones, without
 * markers but a @restart interval's RSTn: a
 * coefficient c (8 times the DCT's) quantizes to (c * mul + half) >>
 * shift, natural order, luma then chroma, and codes with @huff. Returns how
 * many Huffman codes it holds.
 */
uint32_t ingenic_avpu_jpeg_scan(const uint8_t *y, uint32_t ystride,
                                const uint8_t *uv, uint32_t cstride,
                                uint32_t width, uint32_t height,
                                const uint32_t mul[2][64],
                                const uint8_t shift[2][64],
                                const IngenicAvpuJpegHuff huff[4],
                                uint16_t restart, GByteArray *out);

/*
 * The same scan of a 4:2:2 picture (NV16: @uv has a row for each row of
 * @y), with 16x8 MCUs of two luma blocks, then Cb, then Cr: the reference
 * coder, a block at a time
 */
uint32_t ingenic_avpu_jpeg_scan_422(const uint8_t *y, uint32_t ystride,
                                    const uint8_t *uv, uint32_t cstride,
                                    uint32_t width, uint32_t height,
                                    const uint32_t mul[2][64],
                                    const uint8_t shift[2][64],
                                    const IngenicAvpuJpegHuff huff[4],
                                    uint16_t restart, GByteArray *out);

/*
 * The same scan with the T32 JPEG engine's DCT, whose c is the coefficient
 * itself: the T41's HELIX's
 */
uint32_t ingenic_avpu_jpeg_scan_t32(const uint8_t *y, uint32_t ystride,
                                    const uint8_t *uv, uint32_t cstride,
                                    uint32_t width, uint32_t height,
                                    const uint32_t mul[2][64],
                                    const uint8_t shift[2][64],
                                    const IngenicAvpuJpegHuff huff[4],
                                    uint16_t restart, GByteArray *out);

/*
 * The same scans in parts: @bands bands of MCU rows, each of which codes
 * its own part of the scan (DCT, quantizer and Huffman codes) and may run
 * at once with the others on another thread, then the parts joined in
 * order. @y, @uv and what @mul, @shift and @huff hold are read or copied
 * by the time job_new() returns; @t32 chooses the DCT. A @restart interval
 * allows one band.
 */
typedef struct IngenicAvpuJpegJob IngenicAvpuJpegJob;
IngenicAvpuJpegJob *ingenic_avpu_jpeg_job_new(const uint8_t *y,
                                              uint32_t ystride,
                                              const uint8_t *uv,
                                              uint32_t cstride,
                                              uint32_t width, uint32_t height,
                                              bool t32,
                                              const uint32_t mul[2][64],
                                              const uint8_t shift[2][64],
                                              const IngenicAvpuJpegHuff huff[4],
                                              uint16_t restart,
                                              unsigned bands);
/* Band @band of the job's bands; the source must still be there */
void ingenic_avpu_jpeg_job_band(IngenicAvpuJpegJob *j, unsigned band);
/* The scan, as ingenic_avpu_jpeg_scan() returns it; frees @j */
uint32_t ingenic_avpu_jpeg_job_finish(IngenicAvpuJpegJob *j, GByteArray *out);
/* Drop @j without coding it */
void ingenic_avpu_jpeg_job_free(IngenicAvpuJpegJob *j);

/*
 * The inverse of that DCT, a HELIX decoder's: 8x8 dequantized coefficients
 * (natural order) to samples, @stride apart in @out
 */
void ingenic_avpu_jpeg_idct_t32(const int32_t coef[64], uint8_t *out,
                                int stride);

/*
 * The H.264 slice data of one frame (NV12, @stride for both planes), to
 * follow libimp's slice header, emulation-prevented unless @pic is raw. A
 * P picture refers to the last picture @h encoded; @h then keeps this one.
 */
IngenicAvpuH264 *ingenic_avpu_h264_new(const IngenicAvpuPic *pic);
bool ingenic_avpu_h264_matches(IngenicAvpuH264 *h, const IngenicAvpuPic *pic);
bool ingenic_avpu_h264_encode(IngenicAvpuH264 *h, const IngenicAvpuPic *pic,
                              const uint8_t *y, const uint8_t *uv,
                              uint32_t stride, GByteArray *out,
                              IngenicAvpuStats *st);
/*
 * The same picture as @nsl slices, each of whole macroblock rows, in
 * order: a macroblock never refers to one of an earlier slice, and the
 * coder starts afresh (header bits, QP, entropy state) with each
 */
bool ingenic_avpu_h264_encode_slices(IngenicAvpuH264 *h,
                                     const IngenicAvpuPic *pic,
                                     const uint8_t *y, const uint8_t *uv,
                                     uint32_t stride, IngenicAvpuSlice *sl,
                                     int nsl);
/*
 * The picture the last encode left, as the next P picture refers to it
 * (deblocked), as NV12 of @width x @height for the capture, to g_free();
 * NULL if there is none
 */
uint8_t *ingenic_avpu_h264_recon_nv12(IngenicAvpuH264 *h, uint32_t width,
                                      uint32_t height);
/*
 * The picture a P picture refers to: Y, then Cb and Cr at half size, whole
 * macroblocks. A caller may fill them in for the next encode; an encode
 * leaves its own picture there, deblocked, in new planes.
 */
/* The vectors of the last picture the coder encoded, 8 words a macroblock */
const uint32_t *ingenic_avpu_h264_mvrec(IngenicAvpuH264 *h);
/* Whether @v, the value of property @name, is "off" (or unset) or "search" */
bool ingenic_avpu_motion_parse(const char *name, const char *v, Error **errp);
uint8_t *const *ingenic_avpu_h264_ref(IngenicAvpuH264 *h);
/*
 * The vectors the next P picture's search starts from (8 words a
 * macroblock, as the AVPU writes them): what the last encode left, or these
 */
void ingenic_avpu_h264_set_mvrec(IngenicAvpuH264 *h, const uint32_t *rec);
void ingenic_avpu_h264_free(IngenicAvpuH264 *h);
void ingenic_avpu_h264_put(QEMUFile *f, IngenicAvpuH264 *h);
IngenicAvpuH264 *ingenic_avpu_h264_get(QEMUFile *f);

/*
 * Whether [@addr, @addr + @len) is plain RAM, which a job may read on a
 * thread of its own: a device's registers take the BQL, and a VM stop waits
 * for the job with it held.
 */
bool ingenic_enc_in_ram(hwaddr addr, hwaddr len);

#endif /* HW_MISC_INGENIC_AVPU_H */
