/*
 * SigmaStar Infinity6C video encoder's host interface (Wave5 family)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The H.264 and HEVC encoder is a Chips&Media WAVE521 core running its own
 * firmware. The host talks to it through 32-bit registers at 0x1F34D000;
 * the firmware cannot run here, so this device answers the host protocol
 * in its place, and codes H.264 and H.265 pictures with the AVPU's coders:
 *
 *   0x004  VCPU_CUR_PC: 0 until the core is started, then moving
 *   0x020  FIO control: a write starts an indirect access (bit 16 a write
 *          of 0x024, else a read into 0x024); reads have bit 31 (ready)
 *   0x034  VPU_VINT_REASON_CLR: clears those reason bits
 *   0x03C  VPU_VINT_CLEAR: ends the interrupt
 *   0x044  VPU_VPU_INT_STS: 1 while an interrupt is up
 *   0x04C  VPU_VINT_REASON: bit 8 (ENC_PIC) when a picture is done
 *   0x054  VPU_RESET_STATUS: reads 0, the reset done
 *   0x06C  VPU_REMAP_CORE_START: 1 starts the core
 *   0x070  VPU_BUSY_STATUS: the host sets it; each command clears it
 *   0x098  VPU_RET_VPU_CONFIG0, 0x09C CONFIG1: a camera's values
 *   0x100  COMMAND: runs a register-path command at once: 0x108
 *          (RET_SUCCESS) = 1, 0x10C (RET_FAIL_REASON) = 0, 0x070 = 0, and
 *          for a query the values it returns
 *   0x1E8  the instance word of a done picture: slot A the instance, its
 *          valid bit (24) set; the host takes it
 *   0x1F4  command-ring read index: follows 0x1F8, the ring's doorbell
 *
 * The SigmaStar bridge, bank 0x162A (16-bit RIU registers), is storage;
 * its reg 0x06 holds the base in MiB that every base-relative address of
 * the protocol (code, buffers, the ring, the result blocks, the
 * bitstream) is an offset from. All of them, and the sources, are MIU
 * addresses through the MIU MMU.
 *
 * INIT_VPU's boot parameters 0x16C and 0x170 give the command ring: 16
 * slots of 256 bytes, each an image of registers 0x100-0x1FF. When the
 * doorbell moves, the slots from the read index to it are taken, up to
 * the 16 this device holds, and run in order, one picture at a time. The
 * read index stays at the first slot not taken, which the host must not
 * write; it goes on as pictures end. An ENC_PIC (0x100) reads its
 * source (0x148 Y, 0x14C CbCr, NV12, 0x154 the strides), codes it on a
 * worker thread into the bitstream buffer (0x118, size 0x11C), writes
 * the instance's result block (CREATE_INSTANCE's 0x14C) and raises
 * reason bit 8 with the instance in 0x1E8. The next picture waits for
 * the host to end that interrupt. Other ring commands (parameter
 * changes) are taken and dropped. A command with no bitstream buffer
 * (size 0, which the MI layer sends when its output queue is full) is
 * answered with no picture and no change to the stream, and so is a
 * picture too big for its buffer even as an IDR at QP 51, after which
 * the next is an IDR. The QP steps by one a picture towards the bit
 * rate's share of a picture (ENC_SET_PARAM's 0x154), from 30, within
 * 22 to 44.
 *
 * An instance's standard is CREATE_INSTANCE's (0x110 bits 31:16): 3, AVC,
 * or 1, HEVC. An AVC stream is H.264 Annex B, High profile, CABAC: an IDR
 * picture with the SPS and PPS in front of it every GOP (ENC_SET_PARAM's
 * 0x150), P pictures referring to the picture before, at the size
 * ENC_SET_PARAM gave (0x11C, width in bits 15:0, height in 31:16). An HEVC
 * stream is H.265 Annex B, Main profile, in the same pattern: an IDR
 * picture (IDR_W_RADL) with the VPS, SPS and PPS in front of it, then P
 * pictures (TRAIL_R) referring to the picture before. Its pictures are
 * coded in whole 8x8 blocks, the edge samples repeated, and the SPS's
 * conformance window crops them to the size. A source taller
 * than that size is scaled down to it. A source at the base of the
 * scaler's ring (the "scl" link) is the frame the scaler last put in the
 * ring, whole, whatever the ring's depth.
 *
 * A second stream can be bound to the first one's output, so that its
 * channel codes the first channel's picture. The MI driver keeps a pointer
 * to the previous and to the next channel in each instance, and passes
 * both on in an ENC_PIC's word 0x144:
 *
 *   bits     field              unused
 *   15:0     source index
 *   23:16    next channel       0xFF
 *   31:24    previous channel   0xFF
 *
 * What vpu_source() returns to code:
 *
 *   a previous channel       the source its latest command with a next
 *                            channel had; no picture if there was none
 *   else, the ring's base    the scaler's ring frame
 *   else                     the NV12 picture at 0x148 and 0x14C
 *
 * With a previous channel, 0x148 and 0x14C are not looked at. If the core
 * itself writes the first picture there is not confirmed on silicon.
 *
 * The FIO bus-status registers (0x88F4 without a backbone, 0x8E14, 0x9E14
 * and 0xFE14 with one) read 0x3F, the bus idle: the driver waits on them
 * with no timeout.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/aio-wait.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "block/thread-pool.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-vpu.h"
#include "hw/misc/ingenic-avpu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "trace.h"

#define R(off)              ((off) / 4)
#define S(off)              (((off) - 0x100) / 4)  /* a slot's word */

#define VCPU_CUR_PC         0x004
#define FIO_CTRL            0x020
#define FIO_DATA            0x024
#define VINT_REASON_CLR     0x034
#define VINT_CLEAR          0x03c
#define VPU_INT_STS         0x044
#define VINT_ENABLE         0x048
#define VINT_REASON         0x04c
#define RESET_STATUS        0x054
#define REMAP_CORE_START    0x06c
#define BUSY_STATUS         0x070
#define RET_VPU_CONFIG0     0x098
#define RET_VPU_CONFIG1     0x09c
#define COMMAND             0x100
#define QUERY_OPTION        0x104
#define RET_SUCCESS         0x108
#define RET_FAIL_REASON     0x10c
#define INSTANCE_INFO       0x110
#define INST_PIC_DONE       0x1e8
#define RING_RD             0x1f4
#define RING_WR             0x1f8

/* INIT_VPU's boot parameters */
#define BOOT_RING           0x16c
#define BOOT_RING_SIZE      0x170

/* CREATE_INSTANCE's arguments */
#define CREATE_RESULT       0x14c
#define CREATE_RESULT_SIZE  0x150

/* ENC_SET_PARAM's arguments */
#define SEQ_SIZE            0x11c
#define SEQ_GOP             0x150   /* not confirmed on silicon */
#define SEQ_BITRATE         0x154   /* not confirmed on silicon */

/* An ENC_PIC command's fields, in a ring slot or the registers */
#define PIC_BS_ADDR         0x118
#define PIC_BS_SIZE         0x11c
#define PIC_SRC_IDX         0x144   /* and the cascade, bits 31:16 */
#define PIC_SRC_Y           0x148
#define PIC_SRC_C           0x14c
#define PIC_STRIDE          0x154
#define PIC_SRC_HI          0x1a8
#define PIC_TAG             0x1c0

#define FIO_READY           BIT(31)
#define FIO_WRITE           BIT(16)
#define FIO_BUS_IDLE        0x3f

#define CMD_INIT_VPU        0x0001
#define CMD_CREATE_INSTANCE 0x0008
#define CMD_DESTROY_INSTANCE 0x0020
#define CMD_ENC_PIC         0x0100
#define CMD_ENC_SET_PARAM   0x0200
#define CMD_QUERY           0x4000

#define Q_GET_VPU_INFO      0x00
#define Q_GET_SEQ_INFO      0x40

#define REASON_ENC_PIC      BIT(8)

#define STD_HEVC            1
#define STD_AVC             3

#define MAX_SIDE            8192            /* the largest picture coded */
#define RING_SLOTS          SSTAR_VPU_RING_SLOTS
#define SLOT_SIZE           0x100

/* The H.264 NAL unit types the stream carries */
#define NAL_SLICE           1
#define NAL_IDR             5
#define NAL_SPS             7
#define NAL_PPS             8

#define LOG2_MAX_FRAME_NUM  8

/* The H.265 NAL unit types the stream carries */
#define HEVC_NAL_TRAIL_R    1
#define HEVC_NAL_IDR_W_RADL 19
#define HEVC_NAL_VPS        32
#define HEVC_NAL_SPS        33
#define HEVC_NAL_PPS        34

#define LOG2_MAX_POC_LSB    8

/*
 * The rate: the QP starts here and steps towards the bit rate's share of
 * a picture at this frame rate (ENC_SET_PARAM's frame rate is not
 * decoded); not confirmed on silicon
 */
#define DEFAULT_BITRATE     2000000
#define DEFAULT_FPS         25
#define QP_START            30
#define QP_MIN              22
#define QP_MAX              44

/* A picture to code, from the main loop to a worker and back */
typedef struct SStarVpuJob {
    SStarVpuState *s;
    uint32_t gen;               /* the device's, at submission */
    uint32_t slot[SLOT_SIZE / 4];
    unsigned inst;
    IngenicAvpuH264 *coder;     /* an AVC instance's, else NULL */
    IngenicAvpuHevc *hevc;      /* an HEVC instance's, else NULL */
    /* the source, packed NV12 planes @sw wide */
    uint8_t *y, *uv;
    uint32_t sw, sh;
    /* the picture, and for HEVC its size in whole 8x8 blocks */
    uint32_t w, h;
    uint32_t cw, ch;
    bool idr;
    int qp;
    uint32_t frame_num, idr_id;
    uint32_t cap;               /* the bitstream buffer's size */
    GByteArray *out;
    bool none;                  /* cascaded, with no picture to take yet */
    bool lost;                  /* coded, but too big for the buffer */
    bool drop;                  /* nobody waits for it now (atomic) */
} SStarVpuJob;

static uint32_t vpu_base(SStarVpuState *s)
{
    return (uint32_t)s->bridge[SSTAR_VPU_BRIDGE_BASE] << 20;
}

/* A base-relative address as a MIU address; the offset wraps at 4 GiB */
static uint64_t vpu_addr(SStarVpuState *s, uint32_t off)
{
    return (uint32_t)(vpu_base(s) + off);
}

static bool vpu_fio_status(uint32_t addr)
{
    return addr == 0x88f4 || addr == 0x8e14 || addr == 0x9e14 ||
           addr == 0xfe14;
}

static uint32_t vpu_fio_read(SStarVpuState *s, uint32_t addr)
{
    if (vpu_fio_status(addr)) {
        return FIO_BUS_IDLE;
    }
    for (int i = 0; i < SSTAR_VPU_NUM_FIO; i++) {
        if (s->fio_addr[i] == addr) {
            return s->fio_data[i];
        }
    }
    return 0;
}

static void vpu_fio_write(SStarVpuState *s, uint32_t addr, uint32_t data)
{
    int free = -1;

    for (int i = 0; i < SSTAR_VPU_NUM_FIO; i++) {
        if (s->fio_addr[i] == addr) {
            s->fio_data[i] = data;
            return;
        }
        if (free < 0 && !s->fio_addr[i] && !s->fio_data[i]) {
            free = i;
        }
    }
    if (free >= 0) {
        s->fio_addr[free] = addr;
        s->fio_data[free] = data;
    }
}

/* H.264 headers */

static int vpu_level(uint32_t w, uint32_t h)
{
    uint32_t mbs = DIV_ROUND_UP(w, 16) * DIV_ROUND_UP(h, 16);

    return mbs <= 1620 ? 30 : mbs <= 3600 ? 31 : mbs <= 8192 ? 40 :
           mbs <= 22080 ? 50 : 51;
}

/* The RBSP's stop bit and alignment */
static void vpu_trailing(IngenicAvpuBits *b)
{
    ingenic_avpu_put_bits(b, 1, 1);
    if (b->n) {
        ingenic_avpu_put_bits(b, 0, 8 - b->n);
    }
}

/* A NAL unit: start code, header byte and the escaped RBSP */
static void vpu_nal(GByteArray *out, int ref_idc, int type,
                    const uint8_t *rbsp, size_t n)
{
    uint8_t head[5] = { 0, 0, 0, 1, ref_idc << 5 | type };

    g_byte_array_append(out, head, sizeof(head));
    ingenic_avpu_escape(out, rbsp, n);
}

static void vpu_sps(GByteArray *out, uint32_t w, uint32_t h)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };
    uint32_t mbw = DIV_ROUND_UP(w, 16), mbh = DIV_ROUND_UP(h, 16);
    bool crop = w % 16 || h % 16;

    ingenic_avpu_put_bits(&b, 100, 8);         /* profile_idc: High */
    ingenic_avpu_put_bits(&b, 0, 8);           /* constraint flags */
    ingenic_avpu_put_bits(&b, vpu_level(w, h), 8);
    ingenic_avpu_put_ue(&b, 0);                /* seq_parameter_set_id */
    ingenic_avpu_put_ue(&b, 1);                /* chroma_format_idc 4:2:0 */
    ingenic_avpu_put_ue(&b, 0);                /* bit_depth_luma_minus8 */
    ingenic_avpu_put_ue(&b, 0);                /* bit_depth_chroma_minus8 */
    ingenic_avpu_put_bits(&b, 0, 1);           /* transform bypass */
    ingenic_avpu_put_bits(&b, 0, 1);           /* no scaling matrix */
    ingenic_avpu_put_ue(&b, LOG2_MAX_FRAME_NUM - 4);
    ingenic_avpu_put_ue(&b, 2);                /* pic_order_cnt_type */
    ingenic_avpu_put_ue(&b, 1);                /* max_num_ref_frames */
    ingenic_avpu_put_bits(&b, 0, 1);           /* gaps in frame_num */
    ingenic_avpu_put_ue(&b, mbw - 1);
    ingenic_avpu_put_ue(&b, mbh - 1);
    ingenic_avpu_put_bits(&b, 1, 1);           /* frame_mbs_only_flag */
    ingenic_avpu_put_bits(&b, 1, 1);           /* direct_8x8_inference */
    ingenic_avpu_put_bits(&b, crop, 1);        /* frame_cropping_flag */
    if (crop) {
        ingenic_avpu_put_ue(&b, 0);
        ingenic_avpu_put_ue(&b, (mbw * 16 - w) / 2);
        ingenic_avpu_put_ue(&b, 0);
        ingenic_avpu_put_ue(&b, (mbh * 16 - h) / 2);
    }
    ingenic_avpu_put_bits(&b, 0, 1);           /* no VUI */
    vpu_trailing(&b);
    vpu_nal(out, 3, NAL_SPS, rbsp->data, rbsp->len);
}

static void vpu_pps(GByteArray *out)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };

    ingenic_avpu_put_ue(&b, 0);                /* pic_parameter_set_id */
    ingenic_avpu_put_ue(&b, 0);                /* seq_parameter_set_id */
    ingenic_avpu_put_bits(&b, 1, 1);           /* CABAC */
    ingenic_avpu_put_bits(&b, 0, 1);           /* bottom_field_pic_order */
    ingenic_avpu_put_ue(&b, 0);                /* one slice group */
    ingenic_avpu_put_ue(&b, 0);                /* num_ref_idx_l0 - 1 */
    ingenic_avpu_put_ue(&b, 0);                /* num_ref_idx_l1 - 1 */
    ingenic_avpu_put_bits(&b, 0, 1);           /* weighted_pred_flag */
    ingenic_avpu_put_bits(&b, 0, 2);           /* weighted_bipred_idc */
    ingenic_avpu_put_se(&b, 0);                /* pic_init_qp_minus26 */
    ingenic_avpu_put_se(&b, 0);                /* pic_init_qs_minus26 */
    ingenic_avpu_put_se(&b, 0);                /* chroma_qp_index_offset */
    ingenic_avpu_put_bits(&b, 0, 1);           /* deblocking control */
    ingenic_avpu_put_bits(&b, 0, 1);           /* constrained_intra_pred */
    ingenic_avpu_put_bits(&b, 0, 1);           /* redundant_pic_cnt */
    ingenic_avpu_put_bits(&b, 1, 1);           /* transform_8x8_mode */
    ingenic_avpu_put_bits(&b, 0, 1);           /* no scaling matrix */
    ingenic_avpu_put_se(&b, 0);                /* second chroma offset */
    vpu_trailing(&b);
    vpu_nal(out, 3, NAL_PPS, rbsp->data, rbsp->len);
}

/* The slice header, its last bits left in @b for the coder to write */
static void vpu_slice_header(IngenicAvpuBits *b, const SStarVpuJob *j)
{
    ingenic_avpu_put_ue(b, 0);                 /* first_mb_in_slice */
    ingenic_avpu_put_ue(b, j->idr ? 7 : 5);    /* slice_type: I or P */
    ingenic_avpu_put_ue(b, 0);                 /* pic_parameter_set_id */
    ingenic_avpu_put_bits(b, j->frame_num, LOG2_MAX_FRAME_NUM);
    if (j->idr) {
        ingenic_avpu_put_ue(b, j->idr_id);
        ingenic_avpu_put_bits(b, 0, 1);        /* no_output_of_prior_pics */
        ingenic_avpu_put_bits(b, 0, 1);        /* long_term_reference */
    } else {
        ingenic_avpu_put_bits(b, 0, 1);        /* no ref_idx override */
        ingenic_avpu_put_bits(b, 0, 1);        /* no list modification */
        ingenic_avpu_put_bits(b, 0, 1);        /* sliding window */
        ingenic_avpu_put_ue(b, 0);             /* cabac_init_idc */
    }
    ingenic_avpu_put_se(b, j->qp - 26);        /* slice_qp_delta */
}

/* H.265 headers */

/* A NAL unit: start code, the two header bytes and the escaped RBSP */
static void vpu_hevc_nal(GByteArray *out, int type, const uint8_t *rbsp,
                         size_t n)
{
    /* nuh_layer_id 0, nuh_temporal_id_plus1 1 */
    uint8_t head[6] = { 0, 0, 0, 1, type << 1, 1 };

    g_byte_array_append(out, head, sizeof(head));
    ingenic_avpu_escape(out, rbsp, n);
}

/* general_level_idc: the lowest level whose MaxLumaPs holds the picture */
static int vpu_hevc_level(uint32_t w, uint32_t h)
{
    static const struct {
        uint32_t ps;
        int idc;
    } lv[] = {
        { 36864, 30 }, { 122880, 60 }, { 245760, 63 }, { 552960, 90 },
        { 983040, 93 }, { 2228224, 120 }, { 8912896, 150 },
    };
    uint64_t ps = (uint64_t)w * h;

    for (int i = 0; i < ARRAY_SIZE(lv); i++) {
        if (ps <= lv[i].ps) {
            return lv[i].idc;
        }
    }
    return 180;
}

/* profile_tier_level() of one sub-layer: Main profile, Main tier */
static void vpu_hevc_ptl(IngenicAvpuBits *b, uint32_t w, uint32_t h)
{
    ingenic_avpu_put_bits(b, 0, 2);            /* general_profile_space */
    ingenic_avpu_put_bits(b, 0, 1);            /* general_tier_flag */
    ingenic_avpu_put_bits(b, 1, 5);            /* general_profile_idc */
    ingenic_avpu_put_bits(b, 0x60000000, 32);  /* Main and Main 10 */
    ingenic_avpu_put_bits(b, 1, 1);            /* progressive_source */
    ingenic_avpu_put_bits(b, 0, 1);            /* interlaced_source */
    ingenic_avpu_put_bits(b, 0, 1);            /* non_packed_constraint */
    ingenic_avpu_put_bits(b, 1, 1);            /* frame_only_constraint */
    ingenic_avpu_put_bits(b, 0, 32);           /* 43 reserved bits ... */
    ingenic_avpu_put_bits(b, 0, 12);           /* ... and inbld_flag */
    ingenic_avpu_put_bits(b, vpu_hevc_level(w, h), 8);
}

static void vpu_hevc_vps(GByteArray *out, uint32_t w, uint32_t h)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };

    ingenic_avpu_put_bits(&b, 0, 4);           /* vps_video_parameter_set_id */
    ingenic_avpu_put_bits(&b, 1, 1);           /* base_layer_internal */
    ingenic_avpu_put_bits(&b, 1, 1);           /* base_layer_available */
    ingenic_avpu_put_bits(&b, 0, 6);           /* vps_max_layers_minus1 */
    ingenic_avpu_put_bits(&b, 0, 3);           /* vps_max_sub_layers_minus1 */
    ingenic_avpu_put_bits(&b, 1, 1);           /* temporal_id_nesting */
    ingenic_avpu_put_bits(&b, 0xffff, 16);     /* vps_reserved_0xffff_16bits */
    vpu_hevc_ptl(&b, w, h);
    ingenic_avpu_put_bits(&b, 1, 1);           /* sub_layer_ordering_info */
    ingenic_avpu_put_ue(&b, 1);                /* max_dec_pic_buffering - 1 */
    ingenic_avpu_put_ue(&b, 0);                /* max_num_reorder_pics */
    ingenic_avpu_put_ue(&b, 0);                /* max_latency_increase + 1 */
    ingenic_avpu_put_bits(&b, 0, 6);           /* vps_max_layer_id */
    ingenic_avpu_put_ue(&b, 0);                /* vps_num_layer_sets_minus1 */
    ingenic_avpu_put_bits(&b, 0, 1);           /* no timing info */
    ingenic_avpu_put_bits(&b, 0, 1);           /* vps_extension_flag */
    vpu_trailing(&b);
    vpu_hevc_nal(out, HEVC_NAL_VPS, rbsp->data, rbsp->len);
}

/*
 * The SPS of what the AVPU's H.265 coder codes: CTBs of 32, coding blocks
 * of 8 to 32, transform blocks of 4 to 32 one level deep, flat scaling, no
 * AMP, SAO, PCM or temporal vector prediction, strong intra smoothing; one
 * short-term reference picture set, the picture before
 */
static void vpu_hevc_sps(GByteArray *out, uint32_t w, uint32_t h)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };
    uint32_t cw = ROUND_UP(w, 8), ch = ROUND_UP(h, 8);
    bool crop = cw != w || ch != h;

    ingenic_avpu_put_bits(&b, 0, 4);           /* sps_video_parameter_set_id */
    ingenic_avpu_put_bits(&b, 0, 3);           /* sps_max_sub_layers_minus1 */
    ingenic_avpu_put_bits(&b, 1, 1);           /* temporal_id_nesting */
    vpu_hevc_ptl(&b, cw, ch);
    ingenic_avpu_put_ue(&b, 0);                /* sps_seq_parameter_set_id */
    ingenic_avpu_put_ue(&b, 1);                /* chroma_format_idc 4:2:0 */
    ingenic_avpu_put_ue(&b, cw);               /* pic_width_in_luma_samples */
    ingenic_avpu_put_ue(&b, ch);               /* pic_height_in_luma_samples */
    ingenic_avpu_put_bits(&b, crop, 1);        /* conformance_window_flag */
    if (crop) {
        ingenic_avpu_put_ue(&b, 0);            /* in chroma samples */
        ingenic_avpu_put_ue(&b, (cw - w) / 2);
        ingenic_avpu_put_ue(&b, 0);
        ingenic_avpu_put_ue(&b, (ch - h) / 2);
    }
    ingenic_avpu_put_ue(&b, 0);                /* bit_depth_luma_minus8 */
    ingenic_avpu_put_ue(&b, 0);                /* bit_depth_chroma_minus8 */
    ingenic_avpu_put_ue(&b, LOG2_MAX_POC_LSB - 4);
    ingenic_avpu_put_bits(&b, 1, 1);           /* sub_layer_ordering_info */
    ingenic_avpu_put_ue(&b, 1);                /* max_dec_pic_buffering - 1 */
    ingenic_avpu_put_ue(&b, 0);                /* max_num_reorder_pics */
    ingenic_avpu_put_ue(&b, 0);                /* max_latency_increase + 1 */
    ingenic_avpu_put_ue(&b, 0);                /* log2_min_luma_cb - 3: 8 */
    ingenic_avpu_put_ue(&b, 2);                /* CTB 32 */
    ingenic_avpu_put_ue(&b, 0);                /* log2_min_luma_tb - 2: 4 */
    ingenic_avpu_put_ue(&b, 3);                /* largest TB 32 */
    ingenic_avpu_put_ue(&b, 1);                /* max_transform_depth_inter */
    ingenic_avpu_put_ue(&b, 1);                /* max_transform_depth_intra */
    ingenic_avpu_put_bits(&b, 0, 1);           /* scaling_list_enabled_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* amp_enabled_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* sample_adaptive_offset */
    ingenic_avpu_put_bits(&b, 0, 1);           /* pcm_enabled_flag */
    ingenic_avpu_put_ue(&b, 1);                /* num_short_term_ref_pic_sets */
    ingenic_avpu_put_ue(&b, 1);                /* num_negative_pics */
    ingenic_avpu_put_ue(&b, 0);                /* num_positive_pics */
    ingenic_avpu_put_ue(&b, 0);                /* delta_poc_s0_minus1: -1 */
    ingenic_avpu_put_bits(&b, 1, 1);           /* used_by_curr_pic_s0_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* long_term_ref_pics */
    ingenic_avpu_put_bits(&b, 0, 1);           /* sps_temporal_mvp_enabled */
    ingenic_avpu_put_bits(&b, 1, 1);           /* strong_intra_smoothing */
    ingenic_avpu_put_bits(&b, 0, 1);           /* no VUI */
    ingenic_avpu_put_bits(&b, 0, 1);           /* sps_extension_present */
    vpu_trailing(&b);
    vpu_hevc_nal(out, HEVC_NAL_SPS, rbsp->data, rbsp->len);
}

/* The PPS: CABAC with no init flag, cu_qp_delta per CTB, the rest off */
static void vpu_hevc_pps(GByteArray *out)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };

    ingenic_avpu_put_ue(&b, 0);                /* pps_pic_parameter_set_id */
    ingenic_avpu_put_ue(&b, 0);                /* pps_seq_parameter_set_id */
    ingenic_avpu_put_bits(&b, 0, 1);           /* dependent_slice_segments */
    ingenic_avpu_put_bits(&b, 0, 1);           /* output_flag_present */
    ingenic_avpu_put_bits(&b, 0, 3);           /* num_extra_slice_header_bits */
    ingenic_avpu_put_bits(&b, 0, 1);           /* sign_data_hiding */
    ingenic_avpu_put_bits(&b, 0, 1);           /* cabac_init_present */
    ingenic_avpu_put_ue(&b, 0);                /* num_ref_idx_l0_default - 1 */
    ingenic_avpu_put_ue(&b, 0);                /* num_ref_idx_l1_default - 1 */
    ingenic_avpu_put_se(&b, 0);                /* init_qp_minus26 */
    ingenic_avpu_put_bits(&b, 0, 1);           /* constrained_intra_pred */
    ingenic_avpu_put_bits(&b, 0, 1);           /* transform_skip_enabled */
    ingenic_avpu_put_bits(&b, 1, 1);           /* cu_qp_delta_enabled_flag */
    ingenic_avpu_put_ue(&b, 0);                /* diff_cu_qp_delta_depth */
    ingenic_avpu_put_se(&b, 0);                /* pps_cb_qp_offset */
    ingenic_avpu_put_se(&b, 0);                /* pps_cr_qp_offset */
    ingenic_avpu_put_bits(&b, 0, 1);           /* slice_chroma_qp_offsets */
    ingenic_avpu_put_bits(&b, 0, 1);           /* weighted_pred_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* weighted_bipred_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* transquant_bypass */
    ingenic_avpu_put_bits(&b, 0, 1);           /* tiles_enabled_flag */
    ingenic_avpu_put_bits(&b, 0, 1);           /* entropy_coding_sync */
    ingenic_avpu_put_bits(&b, 0, 1);           /* loop_filter_across_slices */
    ingenic_avpu_put_bits(&b, 0, 1);           /* deblocking_filter_control */
    ingenic_avpu_put_bits(&b, 0, 1);           /* pps_scaling_list_data */
    ingenic_avpu_put_bits(&b, 0, 1);           /* lists_modification_present */
    ingenic_avpu_put_ue(&b, 0);                /* log2_parallel_merge - 2 */
    ingenic_avpu_put_bits(&b, 0, 1);           /* slice_header_extension */
    ingenic_avpu_put_bits(&b, 0, 1);           /* pps_extension_present */
    vpu_trailing(&b);
    vpu_hevc_nal(out, HEVC_NAL_PPS, rbsp->data, rbsp->len);
}

/* Too big for its buffer, and worth another try at a coarser QP */
static bool vpu_retry(SStarVpuJob *j)
{
    return j->out->len > j->cap && j->qp < 51 && !qatomic_read(&j->drop);
}

/* The slice segment header, to its byte alignment */
static void vpu_hevc_slice_header(IngenicAvpuBits *b, const SStarVpuJob *j)
{
    ingenic_avpu_put_bits(b, 1, 1);            /* first_slice_segment_in_pic */
    if (j->idr) {
        ingenic_avpu_put_bits(b, 0, 1);        /* no_output_of_prior_pics */
    }
    ingenic_avpu_put_ue(b, 0);                 /* slice_pic_parameter_set_id */
    ingenic_avpu_put_ue(b, j->idr ? 2 : 1);    /* slice_type: I or P */
    if (!j->idr) {
        ingenic_avpu_put_bits(b, j->frame_num, LOG2_MAX_POC_LSB);
        ingenic_avpu_put_bits(b, 1, 1);        /* the SPS's ref pic set */
        ingenic_avpu_put_bits(b, 0, 1);        /* num_ref_idx override */
        ingenic_avpu_put_ue(b, 0);             /* five_minus_max_merge_cand */
    }
    ingenic_avpu_put_se(b, j->qp - 26);        /* slice_qp_delta */
    vpu_trailing(b);                           /* byte_alignment() */
}

/* One H.265 picture: VPS, SPS and PPS before an IDR, then its slice */
static bool vpu_code_hevc(SStarVpuJob *j, const uint8_t *y, const uint8_t *uv)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };
    IngenicAvpuPic pic = {
        .width = j->cw,
        .height = j->ch,
        .qp = j->qp,
        .hevc = true,
        .intra = j->idr,
        .raw = true,
    };
    IngenicAvpuStats st;

    g_byte_array_set_size(j->out, 0);
    if (j->idr) {
        vpu_hevc_vps(j->out, j->w, j->h);
        vpu_hevc_sps(j->out, j->w, j->h);
        vpu_hevc_pps(j->out);
    }
    vpu_hevc_slice_header(&b, j);
    if (!ingenic_avpu_hevc_encode(j->hevc, &pic, y, uv, j->cw, rbsp, &st)) {
        g_byte_array_set_size(j->out, 0);
        return false;
    }
    vpu_hevc_nal(j->out, j->idr ? HEVC_NAL_IDR_W_RADL : HEVC_NAL_TRAIL_R,
                 rbsp->data, rbsp->len);
    trace_sstar_vpu_pass(j->inst, j->qp, j->out->len);
    return true;
}

/* NV12 of @w x @h as @cw x @ch, its last column and row repeated */
static void vpu_pad(const uint8_t *y, const uint8_t *uv, uint32_t w,
                    uint32_t h, uint8_t *py, uint8_t *puv, uint32_t cw,
                    uint32_t ch)
{
    for (uint32_t r = 0; r < ch; r++) {
        const uint8_t *s = y + (size_t)MIN(r, h - 1) * w;
        uint8_t *d = py + (size_t)r * cw;

        memcpy(d, s, w);
        memset(d + w, s[w - 1], cw - w);
    }
    for (uint32_t r = 0; r < ch / 2; r++) {
        const uint8_t *s = uv + (size_t)MIN(r, h / 2 - 1) * w;
        uint8_t *d = puv + (size_t)r * cw;

        memcpy(d, s, w);
        for (uint32_t x = w; x < cw; x += 2) {
            d[x] = s[w - 2];
            d[x + 1] = s[w - 1];
        }
    }
}

/*
 * The mode decisions' lambda by QP, after the H.264 reference model's
 * sqrt(0.85 * 2^((QP - 12) / 3)) for SATD costs
 */
static void vpu_lambda(IngenicAvpuPic *pic)
{
    for (int qp = 0; qp < 52; qp++) {
        double l = sqrt(0.85 * pow(2.0, (qp - 12) / 3.0));

        pic->lambda[qp] = MAX(1, MIN(255, (int)(l + 0.5)));
    }
}

/* Area-averaged scaling of a plane of @n interleaved components */
static void vpu_scale_plane(const uint8_t *src, uint32_t sw, uint32_t sh,
                            uint32_t sstride, uint8_t *dst, uint32_t dw,
                            uint32_t dh, int n)
{
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t y0 = (uint64_t)y * sh / dh;
        uint32_t y1 = MAX((uint64_t)(y + 1) * sh / dh, y0 + 1);

        for (uint32_t x = 0; x < dw; x++) {
            uint32_t x0 = (uint64_t)x * sw / dw;
            uint32_t x1 = MAX((uint64_t)(x + 1) * sw / dw, x0 + 1);
            uint32_t area = (x1 - x0) * (y1 - y0);

            for (int c = 0; c < n; c++) {
                uint32_t sum = 0;

                for (uint32_t yy = y0; yy < y1; yy++) {
                    const uint8_t *r = src + (size_t)yy * sstride;

                    for (uint32_t xx = x0; xx < x1; xx++) {
                        sum += r[xx * n + c];
                    }
                }
                dst[((size_t)y * dw + x) * n + c] = (sum + area / 2) / area;
            }
        }
    }
}

/* One picture: SPS and PPS before an IDR, then its slice */
static void vpu_code(SStarVpuJob *j, const uint8_t *y, const uint8_t *uv)
{
    g_autoptr(GByteArray) rbsp = g_byte_array_new();
    g_autoptr(GByteArray) data = g_byte_array_new();
    IngenicAvpuBits b = { .out = rbsp };
    IngenicAvpuPic pic = {
        .width = j->w,
        .height = j->h,
        .qp = j->qp,
        .intra = j->idr,
        .cabac = true,
        .transform_8x8 = true,
        .raw = true,
    };
    IngenicAvpuStats st;

    vpu_lambda(&pic);
    g_byte_array_set_size(j->out, 0);
    if (j->idr) {
        vpu_sps(j->out, j->w, j->h);
        vpu_pps(j->out);
    }
    vpu_slice_header(&b, j);
    pic.hdr_tail = b.acc;
    pic.hdr_tail_bits = b.n;
    ingenic_avpu_h264_encode(j->coder, &pic, y, uv, j->w, data, &st);
    g_byte_array_append(rbsp, data->data, data->len);
    vpu_nal(j->out, j->idr ? 3 : 2, j->idr ? NAL_IDR : NAL_SLICE,
            rbsp->data, rbsp->len);
    trace_sstar_vpu_pass(j->inst, j->qp, j->out->len);
}

/* vpu_work() for an HEVC instance's picture of @w x @h at @y and @uv */
static int vpu_work_hevc(SStarVpuJob *j, const uint8_t *y, const uint8_t *uv)
{
    g_autofree uint8_t *py = NULL;
    g_autofree uint8_t *puv = NULL;
    bool ok;

    if (j->cw != j->w || j->ch != j->h) {
        py = g_malloc((size_t)j->cw * j->ch);
        puv = g_malloc((size_t)j->cw * (j->ch / 2));
        vpu_pad(y, uv, j->w, j->h, py, puv, j->cw, j->ch);
        y = py;
        uv = puv;
    }
    ok = vpu_code_hevc(j, y, uv);
    /* as vpu_work()'s: an IDR at a coarser QP */
    while (ok && vpu_retry(j)) {
        j->qp = MIN(j->qp + 8, 51);
        j->idr = true;
        j->frame_num = 0;
        ok = vpu_code_hevc(j, y, uv);
    }
    j->lost = !ok || j->out->len > j->cap;
    return 0;
}

static int vpu_work(void *opaque)
{
    SStarVpuJob *j = opaque;
    g_autofree uint8_t *sy = NULL;
    g_autofree uint8_t *suv = NULL;
    const uint8_t *y = j->y, *uv = j->uv;

    if (!j->cap) {
        return 0;                   /* no buffer: the picture is skipped */
    }
    if (j->sw != j->w || j->sh != j->h) {
        sy = g_malloc((size_t)j->w * j->h);
        suv = g_malloc((size_t)j->w * (j->h / 2));
        vpu_scale_plane(j->y, j->sw, j->sh, j->sw, sy, j->w, j->h, 1);
        vpu_scale_plane(j->uv, j->sw / 2, j->sh / 2, j->sw, suv, j->w / 2,
                        j->h / 2, 2);
        y = sy;
        uv = suv;
    }
    if (j->hevc) {
        return vpu_work_hevc(j, y, uv);
    }
    vpu_code(j, y, uv);
    /* too big for its buffer: an IDR at a coarser QP, which needs no ref */
    while (vpu_retry(j)) {
        j->qp = MIN(j->qp + 8, 51);
        j->idr = true;
        j->frame_num = 0;
        vpu_code(j, y, uv);
    }
    j->lost = j->out->len > j->cap;
    return 0;
}

static void vpu_update_irq(SStarVpuState *s)
{
    qemu_set_irq(s->irq, s->regs[R(VPU_INT_STS)] &&
                 (s->regs[R(VINT_REASON)] & s->regs[R(VINT_ENABLE)]));
}

static void vpu_job_free(SStarVpuJob *j)
{
    g_free(j->y);
    g_free(j->uv);
    if (j->out) {
        g_byte_array_unref(j->out);
    }
    g_free(j);
}

static const void *vpu_inst_coder(const SStarVpuInst *in)
{
    return in->coder ? (const void *)in->coder : (const void *)in->hevc;
}

/* A job's coder, either kind */
static void vpu_job_coder_free(SStarVpuJob *j)
{
    ingenic_avpu_h264_free(j->coder);
    ingenic_avpu_hevc_free(j->hevc);
}

/* Nobody waits for @j's stream any more: it is not tried again */
static void vpu_job_drop(SStarVpuJob *j)
{
    qatomic_set(&j->drop, true);
}

/* An instance's coder goes; the one in the core goes when it is done */
static void vpu_coder_free(SStarVpuState *s, SStarVpuInst *in)
{
    const void *c = vpu_inst_coder(in);

    if (c && s->busy && c == s->busy_coder) {
        s->busy_orphan = true;
        vpu_job_drop(s->job);
    } else {
        ingenic_avpu_h264_free(in->coder);
        ingenic_avpu_hevc_free(in->hevc);
    }
    in->coder = NULL;
    in->hevc = NULL;
}

/* Destroy an instance */
static void vpu_inst_clear(SStarVpuState *s, SStarVpuInst *in)
{
    vpu_coder_free(s, in);
    g_free(in->casc);
    memset(in, 0, sizeof(*in));
}

/* The result block of a done picture, as the firmware writes it */
static void vpu_result(SStarVpuState *s, SStarVpuJob *j, uint32_t len)
{
    SStarVpuInst *in = &s->inst[j->inst];
    uint32_t r[SLOT_SIZE / 4] = { 0 };

    r[S(0x100)] = j->slot[S(PIC_TAG)];
    r[S(RET_SUCCESS)] = 1;
    r[S(INSTANCE_INFO)] = j->slot[S(INSTANCE_INFO)];
    r[S(0x114)] = j->slot[S(PIC_BS_ADDR)];          /* read pointer */
    r[S(0x118)] = j->slot[S(PIC_BS_ADDR)] + len;    /* write pointer */
    r[S(0x124)] = j->idr ? 0 : 1;                   /* picture type */
    r[S(0x128)] = j->hevc ? j->frame_num : j->frame_num * 2;   /* POC */
    /* the reconstruction's index; negative: no picture */
    r[S(0x12c)] = len ? 0 : -1;
    r[S(0x14c)] = len;
    r[S(0x154)] = j->slot[S(PIC_SRC_IDX)];
    r[S(0x158)] = in->pics;
    if (j->hevc) {
        r[S(0x15c)] = j->idr ? HEVC_NAL_IDR_W_RADL : HEVC_NAL_TRAIL_R;
    } else {
        r[S(0x15c)] = j->idr ? NAL_IDR : NAL_SLICE;
    }
    r[S(0x1dc)] = 1;
    for (int i = 0; i < ARRAY_SIZE(r); i++) {
        r[i] = cpu_to_le32(r[i]);
    }
    address_space_write(&s->miu_as, in->result, MEMTXATTRS_UNSPECIFIED, r,
                        MIN(sizeof(r), in->result_size));
}

static void vpu_kick(SStarVpuState *s);

static void vpu_done(void *opaque, int ret)
{
    SStarVpuJob *j = opaque;
    SStarVpuState *s = j->s;
    SStarVpuInst *in = &s->inst[j->inst];
    uint32_t len = j->lost ? 0 : j->out->len;

    s->job = NULL;
    if (j->gen != s->gen) {
        /* dropped by a reset: its coder is no instance's now */
        vpu_job_coder_free(j);
        vpu_job_free(j);
        vpu_kick(s);
        return;
    }
    s->busy = false;
    s->busy_coder = NULL;
    if (s->busy_orphan) {
        s->busy_orphan = false;
        vpu_job_coder_free(j);
        vpu_job_free(j);
        vpu_kick(s);
        return;
    }
    in->pics++;
    if (len) {
        sstar_miu_write(&s->miu_as, vpu_addr(s, j->slot[S(PIC_BS_ADDR)]),
                        j->out->data, len);
        in->since_idr = j->idr ? 1 : in->since_idr + 1;
        if (j->idr) {
            in->idr_id++;
        }
        /* the rate: the QP steps towards the bit rate's share of a picture */
        if (len > 2 * in->target && in->qp < QP_MAX) {
            in->qp++;
        } else if (len < in->target / 2 && in->qp > QP_MIN) {
            in->qp--;
        }
    } else if (j->lost) {
        in->since_idr = 0;          /* its reference was never sent */
    }
    vpu_result(s, j, len);
    trace_sstar_vpu_picture(j->inst, in->pics, j->idr, j->qp, len);

    s->regs[R(VINT_REASON)] |= REASON_ENC_PIC;
    s->regs[R(INST_PIC_DONE)] = BIT(24) | 0x00ffff00 | j->inst;
    s->regs[R(VPU_INT_STS)] = 1;
    vpu_job_free(j);
    vpu_update_irq(s);
}

/* @rows of @width bytes at MIU @a, @stride apart, to @p packed */
static void vpu_rows(SStarVpuState *s, uint64_t a, uint32_t stride,
                     uint8_t *p, uint32_t width, uint32_t rows)
{
    for (uint32_t r = 0; r < rows; r++) {
        sstar_miu_read(&s->miu_as, a + (uint64_t)r * stride,
                       p + (size_t)r * width, width);
    }
}

/* A copy of @j's source for the instance cascaded from its own, if any */
static void vpu_save_for_next(SStarVpuState *s, const SStarVpuJob *j)
{
    SStarVpuInst *in = &s->inst[j->inst];
    unsigned next = j->slot[S(PIC_SRC_IDX)] >> 16 & 0xff;
    size_t luma = (size_t)j->sw * j->sh;

    if (next >= SSTAR_VPU_INSTANCES || next == j->inst) {
        return;
    }
    g_free(in->casc);
    in->casc = g_malloc(luma * 3 / 2);
    memcpy(in->casc, j->y, luma);
    memcpy(in->casc + luma, j->uv, luma / 2);
    in->casc_w = j->sw;
    in->casc_h = j->sh;
}

/*
 * The source of an ENC_PIC: the picture of the instance it is cascaded
 * from, the scaler's ring frame while its ring holds that, or the picture
 * at the slot's addresses
 */
static bool vpu_source(SStarVpuState *s, SStarVpuJob *j)
{
    SStarVpuInst *in = &s->inst[j->inst];
    uint64_t ya = j->slot[S(PIC_SRC_Y)] |
                  (uint64_t)(j->slot[S(PIC_SRC_HI)] >> 12) << 32;
    uint64_t ca = j->slot[S(PIC_SRC_C)];
    uint32_t ys = j->slot[S(PIC_STRIDE)] >> 16;
    uint32_t cs = j->slot[S(PIC_STRIDE)] & 0xffff;
    unsigned prev = j->slot[S(PIC_SRC_IDX)] >> 24;
    uint32_t rows = 0, rw, rh;
    const uint8_t *pic = NULL;

    if (prev < SSTAR_VPU_INSTANCES && prev != j->inst) {
        const SStarVpuInst *from = &s->inst[prev];

        if (!from->casc) {
            j->none = true;
            return true;
        }
        pic = from->casc;
        rw = from->casc_w;
        rh = from->casc_h;
    } else if (s->scl) {
        /* not confirmed on silicon: the ring's frame reaches the core whole */
        sstar_scl_ring_picture(s->scl, ya, &rw, &rh, &pic);
    }
    if (pic) {
        size_t luma = (size_t)rw * rh;

        j->sw = rw;
        j->sh = rh;
        j->y = g_memdup2(pic, luma);
        j->uv = g_memdup2(pic + luma, luma / 2);
        vpu_save_for_next(s, j);
        return true;
    }
    if (!ys) {
        ys = in->width;
    }
    if (!cs) {
        cs = ys;
    }
    if (ca > ya && (ca - ya) % ys == 0) {
        rows = (ca - ya) / ys;
    }
    /* a source taller than the picture, by more than alignment, is scaled */
    if (rows > ROUND_UP(in->height, 16) && ys > in->width) {
        j->sw = ys & ~1u;
        j->sh = rows & ~1u;
    } else {
        j->sw = in->width;
        j->sh = in->height;
    }
    if (ys < j->sw || cs < j->sw || j->sw > MAX_SIDE || j->sh > MAX_SIDE) {
        return false;
    }
    j->y = g_malloc((size_t)j->sw * j->sh);
    j->uv = g_malloc((size_t)j->sw * j->sh / 2);
    vpu_rows(s, ya, ys, j->y, j->sw, j->sh);
    vpu_rows(s, ca, cs, j->uv, j->sw, j->sh / 2);
    vpu_save_for_next(s, j);
    return true;
}

/* Take the ring's slots up to the doorbell, as far as there is room */
static void vpu_take(SStarVpuState *s)
{
    uint32_t rd = s->regs[R(RING_RD)] % RING_SLOTS;
    uint32_t wr = s->regs[R(RING_WR)] % RING_SLOTS;

    if (s->ring_size < RING_SLOTS * SLOT_SIZE) {
        return;
    }
    while (rd != wr && s->queued < RING_SLOTS) {
        uint32_t *q = s->queue[(s->q_head + s->queued) % RING_SLOTS];

        address_space_read(&s->miu_as, vpu_addr(s, s->ring) + rd * SLOT_SIZE,
                           MEMTXATTRS_UNSPECIFIED, q, SLOT_SIZE);
        for (int i = 0; i < SLOT_SIZE / 4; i++) {
            q[i] = le32_to_cpu(q[i]);
        }
        s->queued++;
        rd = (rd + 1) % RING_SLOTS;
    }
    s->regs[R(RING_RD)] = rd;
}

/*
 * Start the next ENC_PIC of the ring, if the core is free. A picture that a
 * reset dropped is still on its worker: the next waits for that too. While
 * the VM is stopped nothing starts; vpu_vm_change() goes on from here
 */
static void vpu_kick(SStarVpuState *s)
{
    if (!runstate_is_running()) {
        return;
    }
    while (!s->job && !s->regs[R(VPU_INT_STS)] && s->queued) {
        SStarVpuJob *j = g_new0(SStarVpuJob, 1);
        IngenicAvpuPic size;
        SStarVpuInst *in;

        memcpy(j->slot, s->queue[s->q_head], sizeof(j->slot));
        s->q_head = (s->q_head + 1) % RING_SLOTS;
        s->queued--;
        vpu_take(s);
        j->inst = j->slot[S(INSTANCE_INFO)] & 0xffff;
        trace_sstar_vpu_slot(j->slot[S(COMMAND)], j->inst);
        in = j->inst < SSTAR_VPU_INSTANCES ? &s->inst[j->inst] : NULL;
        if (j->slot[S(COMMAND)] != CMD_ENC_PIC || !in || !in->used ||
            (in->std != STD_AVC && in->std != STD_HEVC) ||
            in->width < 16 || in->height < 16 || !vpu_source(s, j)) {
            vpu_job_free(j);
            continue;
        }
        j->s = s;
        j->gen = s->gen;
        j->w = in->width;
        j->h = in->height;
        if (in->std == STD_HEVC) {
            j->cw = ROUND_UP(j->w, 8);
            j->ch = ROUND_UP(j->h, 8);
            if (in->hevc && (in->hevc_w != j->cw || in->hevc_h != j->ch)) {
                vpu_coder_free(s, in);
            }
            if (!in->hevc) {
                in->hevc = ingenic_avpu_hevc_new();
                in->hevc_w = j->cw;
                in->hevc_h = j->ch;
                in->since_idr = 0;
            }
            j->hevc = in->hevc;
        } else {
            size = (IngenicAvpuPic) { .width = j->w, .height = j->h };
            if (in->coder && !ingenic_avpu_h264_matches(in->coder, &size)) {
                vpu_coder_free(s, in);
            }
            if (!in->coder) {
                in->coder = ingenic_avpu_h264_new(&size);
                in->since_idr = 0;
            }
            j->coder = in->coder;
        }
        j->idr = !in->since_idr || (in->gop && in->since_idr >= in->gop);
        j->frame_num = j->idr ? 0 : in->since_idr % (1 << LOG2_MAX_FRAME_NUM);
        j->idr_id = in->idr_id & 0xffff;
        j->qp = in->qp;
        j->cap = j->none ? 0 : j->slot[S(PIC_BS_SIZE)];
        j->out = g_byte_array_new();
        s->busy = true;
        s->job = j;
        s->busy_coder = vpu_inst_coder(in);
        thread_pool_submit_aio(vpu_work, j, vpu_done, j);
    }
}

static void vpu_kick_bh(void *opaque)
{
    vpu_kick(opaque);
}

/*
 * A stop waits for the picture in the core, so that its stream reaches RAM
 * and its result the registers before either is saved. A start runs what
 * the ring's queue holds, after a load too
 */
static void vpu_vm_change(void *opaque, bool running, RunState state)
{
    SStarVpuState *s = opaque;

    if (running) {
        vpu_kick(s);
    } else {
        AIO_WAIT_WHILE(NULL, s->job);
    }
}

/* The doorbell */
static void vpu_ring(SStarVpuState *s, uint32_t wr)
{
    trace_sstar_vpu_ring(wr % RING_SLOTS);
    if (s->ring_size < RING_SLOTS * SLOT_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-vpu: a command ring of 0x%x "
                      "bytes, 0x%x needed\n", s->ring_size,
                      RING_SLOTS * SLOT_SIZE);
        return;
    }
    vpu_take(s);
    vpu_kick(s);
}

static void vpu_query(SStarVpuState *s, uint32_t option)
{
    uint32_t *r = s->regs;

    switch (option) {
    case Q_GET_VPU_INFO:
        /* not confirmed on silicon: every value of the core's identity */
        r[R(0x118)] = 0x00010000;   /* firmware version */
        r[R(0x11c)] = 0x57353231;   /* name, "W521" */
        r[R(0x120)] = 0x00005210;   /* product version */
        r[R(0x124)] = 0;            /* def0 */
        r[R(0x128)] = BIT(1);       /* def1: the AVC encoder */
        r[R(0x12c)] = 0;            /* feature */
        r[R(0x130)] = 0x20241203;   /* date */
        r[R(0x134)] = 0x00028e20;   /* revision */
        r[R(0x138)] = 0;            /* type */
        r[R(0x140)] = 0;            /* customer id */
        break;
    case Q_GET_SEQ_INFO:
        /* not confirmed on silicon: the buffer counts and sizes */
        r[R(0x1dc)] = 1;            /* the sequence is good */
        r[R(0x11c)] = 2;            /* frame buffers needed */
        r[R(0x120)] = 1;            /* source buffers at least */
        r[R(0x16c)] = 0;
        r[R(0x1b0)] = 0x10000;      /* VLC buffer */
        r[R(0x1b4)] = 0x10000;      /* parameter buffer */
        break;
    }
}

/*
 * A header-only ENC_PIC through the registers: the SPS and the PPS, and
 * for HEVC the VPS before them
 */
static void vpu_header(SStarVpuState *s, SStarVpuInst *in)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t bs = s->regs[R(PIC_BS_ADDR)];
    uint32_t len;

    if (in->std == STD_HEVC) {
        vpu_hevc_vps(out, in->width, in->height);
        vpu_hevc_sps(out, in->width, in->height);
        vpu_hevc_pps(out);
    } else {
        vpu_sps(out, in->width, in->height);
        vpu_pps(out);
    }
    len = MIN(out->len, s->regs[R(PIC_BS_SIZE)]);
    address_space_write(&s->miu_as, vpu_addr(s, bs), MEMTXATTRS_UNSPECIFIED,
                        out->data, len);
    s->regs[R(0x114)] = bs;
    s->regs[R(0x118)] = bs + len;
    s->regs[R(0x12c)] = -3;         /* header only */
    s->regs[R(0x14c)] = len;
}

static void vpu_command(SStarVpuState *s, uint32_t cmd)
{
    uint32_t info = s->regs[R(INSTANCE_INFO)];
    unsigned idx = info & 0xffff;
    SStarVpuInst *in = idx < SSTAR_VPU_INSTANCES ? &s->inst[idx] : NULL;
    uint32_t size = s->regs[R(SEQ_SIZE)];

    trace_sstar_vpu_command(cmd, s->regs[R(QUERY_OPTION)]);
    switch (cmd) {
    case CMD_INIT_VPU:
        s->ring = s->regs[R(BOOT_RING)];
        s->ring_size = s->regs[R(BOOT_RING_SIZE)];
        break;
    case CMD_QUERY:
        vpu_query(s, s->regs[R(QUERY_OPTION)]);
        break;
    case CMD_CREATE_INSTANCE:
        if (in) {
            vpu_inst_clear(s, in);
            in->used = true;
            in->std = info >> 16;
            in->result = vpu_addr(s, s->regs[R(CREATE_RESULT)]);
            in->result_size = s->regs[R(CREATE_RESULT_SIZE)];
            in->qp = QP_START;
            in->target = DEFAULT_BITRATE / 8 / DEFAULT_FPS;
        }
        break;
    case CMD_ENC_SET_PARAM:
        /* the call that carries the size: both halves at least 16 */
        if (in && (size & 0xffff) >= 16 && (size >> 16) >= 16) {
            in->width = MIN(size & 0xffff, MAX_SIDE) & ~1u;
            in->height = MIN(size >> 16, MAX_SIDE) & ~1u;
            in->gop = s->regs[R(SEQ_GOP)];
            if (s->regs[R(SEQ_BITRATE)]) {
                in->target = s->regs[R(SEQ_BITRATE)] / 8 / DEFAULT_FPS;
            }
        }
        break;
    case CMD_ENC_PIC:
        if (in && in->used && in->width) {
            vpu_header(s, in);
        }
        break;
    case CMD_DESTROY_INSTANCE:
        if (in) {
            vpu_inst_clear(s, in);
        }
        break;
    }
    s->regs[R(RET_SUCCESS)] = 1;
    s->regs[R(RET_FAIL_REASON)] = 0;
    s->regs[R(BUSY_STATUS)] = 0;
}

static uint64_t vpu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);

    switch (addr) {
    case VCPU_CUR_PC:
        if (s->pc) {
            s->pc = 0x1000 + ((s->pc + 0x2468) & 0xfffe);
        }
        return s->pc;
    case FIO_CTRL:
        return s->regs[R(addr)] | FIO_READY;
    case RESET_STATUS:
        return 0;
    }
    return s->regs[R(addr)];
}

static void vpu_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);

    switch (addr) {
    case VPU_INT_STS:
    case VINT_REASON:
    case RING_RD:
        return;                     /* the core's */
    case VINT_REASON_CLR:
        s->regs[R(VINT_REASON)] &= ~value;
        vpu_update_irq(s);
        return;
    }
    s->regs[R(addr)] = value;
    switch (addr) {
    case FIO_CTRL:
        if (value & FIO_WRITE) {
            vpu_fio_write(s, value & 0xffff, s->regs[R(FIO_DATA)]);
        } else {
            s->regs[R(FIO_DATA)] = vpu_fio_read(s, value & 0xffff);
        }
        break;
    case VINT_ENABLE:
        vpu_update_irq(s);
        break;
    case VINT_CLEAR:
        s->regs[R(VPU_INT_STS)] = 0;
        vpu_update_irq(s);
        qemu_bh_schedule(s->kick_bh);
        break;
    case REMAP_CORE_START:
        if (value & 1) {
            s->pc = 0x1000;
        }
        break;
    case COMMAND:
        vpu_command(s, value);
        if (value == CMD_INIT_VPU && !s->pc) {
            s->pc = 0x1000;
        }
        break;
    case RING_WR:
        vpu_ring(s, value);
        break;
    }
}

static const MemoryRegionOps vpu_ops = {
    .read = vpu_read,
    .write = vpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t vpu_bridge_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);

    return sstar_riu_slot_read(s->bridge[SSTAR_RIU_REG(addr)], addr, size);
}

static void vpu_bridge_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    SStarVpuState *s = SSTAR_VPU(opaque);
    uint16_t *r = &s->bridge[SSTAR_RIU_REG(addr)];

    *r = sstar_riu_slot_write(*r, addr, size, value);
}

static const MemoryRegionOps vpu_bridge_ops = {
    .read = vpu_bridge_read,
    .write = vpu_bridge_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* Everything queued and in flight goes; a job in flight is dropped */
static void vpu_drop(SStarVpuState *s)
{
    for (int i = 0; i < SSTAR_VPU_INSTANCES; i++) {
        SStarVpuInst *in = &s->inst[i];

        if (!(s->busy && vpu_inst_coder(in) == s->busy_coder)) {
            ingenic_avpu_h264_free(in->coder);
            ingenic_avpu_hevc_free(in->hevc);
        }
        g_free(in->casc);
        memset(in, 0, sizeof(*in));
    }
    if (s->job) {
        vpu_job_drop(s->job);
    }
    s->gen++;
    s->busy = s->busy_orphan = false;
    s->busy_coder = NULL;
    s->queued = s->q_head = 0;
}

static void vpu_reset_hold(Object *obj, ResetType type)
{
    SStarVpuState *s = SSTAR_VPU(obj);

    vpu_drop(s);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->bridge, 0, sizeof(s->bridge));
    memset(s->fio_addr, 0, sizeof(s->fio_addr));
    memset(s->fio_data, 0, sizeof(s->fio_data));
    s->pc = 0;
    s->ring = s->ring_size = 0;
    s->regs[R(RET_VPU_CONFIG0)] = 0x004f0908;
    s->regs[R(RET_VPU_CONFIG1)] = 0xc8e18003;
}

static void vpu_reset_exit(Object *obj, ResetType type)
{
    qemu_irq_lower(SSTAR_VPU(obj)->irq);
}

static void vpu_init(Object *obj)
{
    SStarVpuState *s = SSTAR_VPU(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &vpu_ops, s, TYPE_SSTAR_VPU,
                          SSTAR_VPU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    memory_region_init_io(&s->bridge_mem, obj, &vpu_bridge_ops, s,
                          TYPE_SSTAR_VPU "-bridge", SSTAR_VPU_BRIDGE_IOSIZE);
    sysbus_init_mmio(sbd, &s->bridge_mem);
    sysbus_init_irq(sbd, &s->irq);
}

static void vpu_realize(DeviceState *dev, Error **errp)
{
    SStarVpuState *s = SSTAR_VPU(dev);

    if (!s->miu) {
        error_setg(errp, "the 'miu' link must be set");
        return;
    }
    address_space_init(&s->miu_as, s->miu, "sstar-vpu-miu");
    s->kick_bh = qemu_bh_new(vpu_kick_bh, s);
    qdev_add_vm_change_state_handler(dev, vpu_vm_change, NULL, s);
}

static bool vpu_side_ok(uint32_t n)
{
    return n >= 16 && n <= MAX_SIDE && !(n & 1);
}

/*
 * No coder is migrated: each instance starts again at an IDR. Nor is the
 * picture kept for a cascade: the next one of its instance replaces it
 */
static int vpu_post_load(void *opaque, int version_id)
{
    SStarVpuState *s = opaque;

    if (s->q_head >= RING_SLOTS || s->queued > RING_SLOTS) {
        return -EINVAL;
    }
    for (int i = 0; i < SSTAR_VPU_INSTANCES; i++) {
        const SStarVpuInst *in = &s->inst[i];

        /* as CREATE_INSTANCE and ENC_SET_PARAM leave them */
        if (((in->width || in->height) &&
             !(vpu_side_ok(in->width) && vpu_side_ok(in->height))) ||
            (in->used && (in->qp < QP_MIN || in->qp > QP_MAX))) {
            return -EINVAL;
        }
    }
    for (int i = 0; i < SSTAR_VPU_INSTANCES; i++) {
        s->inst[i].coder = NULL;
        s->inst[i].hevc = NULL;
        s->inst[i].since_idr = 0;
        s->inst[i].casc = NULL;
    }
    s->busy = s->busy_orphan = false;
    s->busy_coder = NULL;
    return 0;
}

static const VMStateDescription vmstate_sstar_vpu_inst = {
    .name = TYPE_SSTAR_VPU "-inst",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(used, SStarVpuInst),
        VMSTATE_UINT32(std, SStarVpuInst),
        VMSTATE_UINT64(result, SStarVpuInst),
        VMSTATE_UINT32(result_size, SStarVpuInst),
        VMSTATE_UINT32(width, SStarVpuInst),
        VMSTATE_UINT32(height, SStarVpuInst),
        VMSTATE_UINT32(gop, SStarVpuInst),
        VMSTATE_UINT32(target, SStarVpuInst),
        VMSTATE_INT32(qp, SStarVpuInst),
        VMSTATE_UINT32(pics, SStarVpuInst),
        VMSTATE_UINT32(idr_id, SStarVpuInst),
        VMSTATE_END_OF_LIST()
    }
};

/* No picture is in the core here: see vpu_vm_change() */
static const VMStateDescription vmstate_sstar_vpu = {
    .name = TYPE_SSTAR_VPU,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = vpu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, SStarVpuState, SSTAR_VPU_IOSIZE / 4),
        VMSTATE_UINT16_ARRAY(bridge, SStarVpuState, SSTAR_VPU_BRIDGE_REGS),
        VMSTATE_UINT32_ARRAY(fio_addr, SStarVpuState, SSTAR_VPU_NUM_FIO),
        VMSTATE_UINT32_ARRAY(fio_data, SStarVpuState, SSTAR_VPU_NUM_FIO),
        VMSTATE_UINT32(pc, SStarVpuState),
        VMSTATE_UINT32(ring, SStarVpuState),
        VMSTATE_UINT32(ring_size, SStarVpuState),
        VMSTATE_UINT32_2DARRAY(queue, SStarVpuState, SSTAR_VPU_RING_SLOTS,
                               SLOT_SIZE / 4),
        VMSTATE_UINT32(q_head, SStarVpuState),
        VMSTATE_UINT32(queued, SStarVpuState),
        VMSTATE_STRUCT_ARRAY(inst, SStarVpuState, SSTAR_VPU_INSTANCES, 1,
                             vmstate_sstar_vpu_inst, SStarVpuInst),
        VMSTATE_END_OF_LIST()
    }
};

static const Property vpu_props[] = {
    DEFINE_PROP_LINK("miu", SStarVpuState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("scl", SStarVpuState, scl, TYPE_SSTAR_SCL,
                     SStarSclState *),
};

static void vpu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = vpu_realize;
    dc->vmsd = &vmstate_sstar_vpu;
    device_class_set_props(dc, vpu_props);
    rc->phases.hold = vpu_reset_hold;
    rc->phases.exit = vpu_reset_exit;
}

static const TypeInfo vpu_type_info = {
    .name = TYPE_SSTAR_VPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarVpuState),
    .instance_init = vpu_init,
    .class_init = vpu_class_init,
};

static void vpu_register_types(void)
{
    type_register_static(&vpu_type_info);
}

type_init(vpu_register_types)
