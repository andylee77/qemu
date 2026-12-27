/*
 * Ingenic ISP (Tiziano) and VIC: the frame path
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_ISP_H
#define HW_MISC_INGENIC_ISP_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "qom/object.h"
#include "hw/misc/ingenic-isp-hldc.h"
#include "hw/misc/ingenic-isp-ldc.h"
#include "hw/misc/ingenic-ldc.h"
#include "hw/misc/ingenic-t20-isp.h"
#include "hw/misc/ingenic-t30-ncu.h"
#include "hw/sensor/image-sensor.h"

#define TYPE_INGENIC_ISP "ingenic-isp"
OBJECT_DECLARE_TYPE(IngenicIspState, IngenicIspClass, INGENIC_ISP)

#define TYPE_INGENIC_T21_ISP "ingenic-t21-isp"
#define TYPE_INGENIC_T23_ISP "ingenic-t23-isp"
#define TYPE_INGENIC_T30_MSCALER "ingenic-t30-mscaler"
#define TYPE_INGENIC_T31_ISP "ingenic-t31-isp"
#define TYPE_INGENIC_T32_ISP "ingenic-t32-isp"
#define TYPE_INGENIC_T33_ISP "ingenic-t33-isp"
#define TYPE_INGENIC_T32PRO_ISP "ingenic-t32pro-isp"
#define TYPE_INGENIC_T40_ISP "ingenic-t40-isp"
#define TYPE_INGENIC_T41_ISP "ingenic-t41-isp"

#define INGENIC_ISP_IOSIZE  0x100000
#define INGENIC_ISP_PIPES   2
#define INGENIC_ISP_CHANS   3
#define INGENIC_ISP_MASKS   4               /* privacy masks a channel */
#define INGENIC_ISP_VICS    3
#define INGENIC_ISP_FIFO    16
#define INGENIC_ISP_RAISED      8       /* status words a frame raises */
#define INGENIC_ISP_SENSORS 4
#define INGENIC_ISP_LATCHED 128     /* words that wait for a latch */
#define INGENIC_ISP_SHD_RAM 512     /* the T41's shadow port's pairs */
#define INGENIC_ISP_SHADOW  512     /* pairs a T23's or T40's port holds */
#define INGENIC_ISP_LCE_BLOCKS 45   /* T40, T41: LCE's 5 x 9 blocks */
#define INGENIC_ISP_LCE_BINS   32
#define INGENIC_ISP_RAM_PORTS  8    /* T41: statistics RAM ports */
#define INGENIC_ISP_RAW_FIFO   4    /* T41: raw WDMA and RDMA FIFOs */
#define T32_LSC_WORDS           3456    /* 1152 entries of three */
#define T32_GAMMA_WORDS         128
#define INGENIC_ISP_MDMA_FIFO 4     /* T32 Pro: raw queue depth, chosen */

typedef struct IngenicIspChan {
    /* Buffers queued for the next frames, and the ones filled */
    uint32_t y[INGENIC_ISP_FIFO], uv[INGENIC_ISP_FIFO];
    uint32_t y_rd, y_n, uv_rd, uv_n;
    uint32_t done_y[INGENIC_ISP_FIFO], done_uv[INGENIC_ISP_FIFO];
    uint32_t done_frame[INGENIC_ISP_FIFO];
    uint32_t done_rd, done_n;
    uint32_t popped_uv, popped_frame;   /* of the entry the Y read popped */
    uint8_t done_pp;                    /* the done and push FIFOs' read */
    uint8_t y_pp, uv_pp;                /* pointers, mod 5 on a T31 */
    bool late;                          /* a frame put out, its done waits */
    uint32_t late_y, late_uv, late_frame;
} IngenicIspChan;

typedef struct IngenicIspLayout IngenicIspLayout;
typedef struct IspPool IspPool;

/* A VIC's frames, from the sensor on its input and at that sensor's rate */
typedef struct IngenicIspVic {
    IngenicIspState *isp;
    QEMUTimer *timer;
    uint32_t frame;
    unsigned n;
    const char *waiting;                /* why it last waited, traced */
    int64_t served;                     /* when the guest served its last */
                                        /* frame behind a MIPI switch */
    int64_t polled;                     /* when it last looked, holding */
    uint32_t away;                      /* looks that did not count */
    int64_t next;                       /* when the next frame is due, traced */
    uint32_t sub;                       /* T32: which of its two inputs */
} IngenicIspVic;

struct IngenicIspClass {
    SysBusDeviceClass parent_class;
    const IngenicIspLayout *layout;
};

/* A picture of a frame the ISP's passes share: see isp_pic_keep() */
typedef struct IngenicIspPic {
    const void *sensor;
    uint32_t frame, w, h;
    uint8_t *buf;                       /* the picture: own, or one lent */
    uint8_t *own;
    size_t cap;
    bool valid;
} IngenicIspPic;

/* A call that came while a pass ran, to be made when the frame ends */
typedef struct IngenicIspHeld {
    void (*line)(void *opaque, int n, int level);   /* NULL: a write */
    hwaddr off;                         /* of the write; the line's n */
    uint32_t val;                       /* what it writes; the line's level */
} IngenicIspHeld;

/* The core frame the T32's LDC corrected last, for all that draw from it */
typedef struct IngenicIspLdcPic {
    uint8_t *pic;
    const ImageSensorState *sensor;
    uint32_t frame, w, h, gen;
} IngenicIspLdcPic;

struct IngenicIspState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    IngenicFrameTap tap;
    qemu_irq isp_irq;
    qemu_irq ldc_irq;                   /* T33, T32 Pro: IRQ_LDC */
    qemu_irq vic_irq[INGENIC_ISP_VICS];
    qemu_irq ivdc_frame[INGENIC_ISP_SENSORS];  /* frames sent over IVDC */
    IngenicIspVic vic[INGENIC_ISP_VICS];

    uint32_t regs[INGENIC_ISP_IOSIZE / 4];
    IngenicIspChan chan[INGENIC_ISP_PIPES][INGENIC_ISP_CHANS];
    uint32_t vic_running;               /* a bit per VIC */
    uint32_t shadow_value;
    bool shadow_pending;
    /* T41: what the latched words take next, and the port's RAM */
    uint32_t latch[INGENIC_ISP_LATCHED];
    /* the MSCA's coefficient RAMs: 33 phases of 8 taps, a pair of axes */
    int16_t msca_ram[2 * 33 * 8];
    uint16_t msca_ram_n[2];             /* words streamed in so far */
    int16_t poly_tab[256 * 4];          /* the T30's MSCA's, by phase */
    const uint8_t *mem_pic;             /* the frame it takes from memory */
    uint32_t mem_w, mem_h;
    uint32_t shd_val[INGENIC_ISP_SHD_RAM], shd_off[INGENIC_ISP_SHD_RAM];
    uint32_t shd_n;                     /* the next entry written */
    uint32_t shd_run;                   /* entries to write out, if armed */
    bool shd_open;
    bool core_idle;                     /* T41: idle requested */
    bool core_wait;                     /* the core waits for a latch */
    int64_t core_resumed;               /* restarted at */
    bool shadow_open;                   /* a run being queued */
    bool shadow_done;                   /* a run written since it opened */
    uint32_t shadow_n;                  /* pairs queued */
    uint32_t shadow_due;                /* pairs waiting for the frame end */
    uint32_t shadow_first;              /* the entry they start at */
    uint32_t shadow_val[INGENIC_ISP_SHADOW], shadow_off[INGENIC_ISP_SHADOW];
    int64_t shadow_idle_until;          /* the MSCA between frames until */
    int64_t msca_busy_at[INGENIC_ISP_PIPES];    /* its busy bits set at */
    bool rcfg_running;                  /* in a register list */
    uint32_t cut;                       /* the statistics being made are of */
                                        /* so much of a frame; 0: all */
    bool gated;                         /* its clock is off */
    int64_t gated_at;                   /* since */
    int64_t vic_due[INGENIC_ISP_VICS];  /* a VIC's next frame as it was */
    uint32_t mdma_slot[INGENIC_ISP_VICS];   /* its raw capture's next */
    uint32_t mdma_kick[INGENIC_ISP_VICS];   /* buffers queued, count 0 */
    /*
     * T32 Pro: each VIC's raw capture takes its buffers from a Y and a UV
     * queue, and puts the filled ones in a done FIFO of each
     */
    uint32_t mdma_q[INGENIC_ISP_VICS * 2][INGENIC_ISP_MDMA_FIFO];
    uint32_t mdma_done[INGENIC_ISP_VICS * 2][INGENIC_ISP_MDMA_FIFO];
    uint8_t mdma_qn[INGENIC_ISP_VICS][2], mdma_dn[INGENIC_ISP_VICS][2];
    uint32_t bus_last;                  /* the last word read */
    uint8_t bus_count[2];               /* T41: accesses at a too fast clock */
    bool bus_hung;                      /* an access that never completes */
    bool clk_hang;                      /* a clock above its limit hangs it */
    bool clk_logged[2];                 /* the core's and the MSCA's logged */
    /*
     * T41: the raw WDMA's queue of buffers for frames, its done FIFO, the
     * RDMA's, whether the WDMA takes the raw frame (else the IR channel's)
     * and the RDMA has been started, and the frame the RDMA feeds the core
     */
    uint32_t wdma_q[INGENIC_ISP_RAW_FIFO], wdma_done[INGENIC_ISP_RAW_FIFO];
    uint32_t rdma_done[INGENIC_ISP_RAW_FIFO];
    uint32_t wdma_head;
    uint8_t wdma_n, wdma_done_n, rdma_done_n;
    bool wdma_raw, rdma_start;
    uint32_t raw_in_addr, raw_in_stride, raw_in_bpp;    /* bpp 0: none */
    uint8_t *raw_in_v8;         /* the RDMA frame's samples, top 8 bits */
    /* T32, T33: the raw WDMA's two queues, pushes counted past their depth */
    uint32_t w32_q[2][INGENIC_ISP_RAW_FIFO];
    uint32_t w32_n[2];
    uint8_t w32_c[2];           /* frames done and not read, 3 bits */
    bool w32_en;
    bool w32_pend;              /* off, its queues kept till a frame */
    /*
     * The RDMA's: a ring of addresses (an NV12 frame's second plane beside
     * the first), whose count of three bits goes past it; the first is under
     * way since w32_in_at, and the WDMA has had it (w32_in_out)
     */
    uint32_t w32_in_q[INGENIC_ISP_RAW_FIFO][2];
    uint8_t w32_in_n, w32_in_rd, w32_in_wr;
    bool w32_in_out;
    int64_t w32_in_at;
    QEMUTimer *w32_in_timer;
    uint32_t msca_chans[INGENIC_ISP_PIPES];     /* the frame's channels, */
    bool msca_latched[INGENIC_ISP_PIPES];       /* once it reached the MSCA */
                                                /* (after it, T31: those */
                                                /* that dropped it) */
    /*
     * Each channel's frame in its frame-drop window, and of the frame that
     * reached the MSCA, the channels whose drop it decided and those it
     * dropped
     */
    uint8_t drop_pos[INGENIC_ISP_PIPES][INGENIC_ISP_CHANS];
    uint32_t drop_decided[INGENIC_ISP_PIPES];
    uint32_t drop_skip[INGENIC_ISP_PIPES];
    /*
     * T31, T40: channel 0's frame in flight, put out from ch0_from over
     * ch0_span (0: none), and what its line counter reads without one
     */
    int64_t ch0_from, ch0_span;
    uint32_t ch0_rest;
    /* T31: channel 0 had a buffer as the frame reached the MSCA */
    bool ch0_latched;
    /* the channels that had no buffer queued until the next frame had begun */
    uint8_t push_late[INGENIC_ISP_PIPES];
    /* T31: each mask's position and size written, for the next load */
    uint32_t mask_next[INGENIC_ISP_CHANS][INGENIC_ISP_MASKS * 2];
    bool bayer_set;                     /* the guest wrote the Bayer order */
    bool bayer_flip;                    /* and changed it while streaming */
    uint8_t bayer_code;                 /* its last */
    bool csi_reset;                     /* its CSI receiver is held */
    bool csi_up;                        /* and has been let go since reset */
    bool mclk_stopped;                  /* the sensor has no clock */
    bool switched;                      /* VIC 0 behind a MIPI switch */
    bool lq_limits;                     /* a T41LQ's MSCA limits */
    bool nn_limits;                     /* a T40NN's MSCA limits */
    uint32_t awb_cols_max;              /* T32: the AWB columns it takes */
    bool mdns_avx2;                     /* x-mdns-avx2: false, only the */
                                        /* default build of the filters */
    uint32_t mipi_switch;               /* its position: the input seen */
    uint32_t vic_switch;                /* the position VIC 0 drives it to */
    uint32_t chans_set;                 /* channels the driver set up for */
                                        /* the next frame behind it */
    int64_t ready_at;                   /* when it began to, */
    int64_t ready_by;                   /* in time for the frame up to then */
    uint32_t ivdc_input;                /* whose frame IVDC last carried */
    uint32_t ivdc_sent[INGENIC_ISP_SENSORS];     /* each ring sensor's last */
    uint32_t ivdc_frame_no[INGENIC_ISP_SENSORS]; /* input and frame number */
    uint32_t ivdc_taken[2];             /* the ring sensor each VPU took */
    /* T32 with several sensors: the core takes their frames in turn */
    QEMUTimer *core_timer;
    /*
     * T31: the frame in flight, its data in memory from the MSCA, ends at
     * late_timer: the done, the frame end and the busy bits wait for it
     */
    QEMUTimer *late_timer;
    bool late_pending, late_ch0;
    bool defer_done;                    /* a frame's channels are working */
    uint32_t late_chans, late_done, late_rest;
    int64_t late_due;                   /* when it ends, held by the gate */
    /* T31: the core's frame start, due a while after the VIC's bit */
    QEMUTimer *start_timer;
    int64_t start_at;                   /* when, or -1: none waits */
    bool start_waits;                   /* for the guest to serve the VIC */
    bool hold_stats;                    /* a frame's statistics are made */
    uint32_t held_stats;                /* their bits, for its end */
    /* the status bits a frame's code raised, shown as isp_update() runs */
    struct {
        hwaddr off;
        uint32_t bits;
    } raised[INGENIC_ISP_RAISED];
    unsigned raised_n;
    bool raising;                       /* isp_raise() takes effect */
    bool ending;                        /* T31: a frame's end raises its bits */
    /* the last frame's interrupts, where they rise in steps */
    QEMUTimer *step_timer;
    uint32_t step;                      /* the next one; past them: none */
    uint32_t step_new[5];               /* the bits, core, modules, DMAs, */
    uint32_t step_bits[5];              /* VIC and channels: a new frame's, */
                                        /* this one's */
    bool step_whole;                    /* a frame that has no steps */
    unsigned frame_vic;                 /* whose frame it is: 0's alone do */
    int64_t frame_at, step_at;          /* the new frame's time, the step's */
    int64_t steps_at;                   /* when the first of them came */
    int64_t step_line, step_blank;      /* its sensor's line and blanking */
    int64_t served_at;                  /* the guest served the last then */
    bool step_waits;                    /* or it waits for it to */
    bool vic_started, core_started;     /* the next frame's starts have come */
    bool core_kicked;                   /* the driver lets it take the next */
    bool core_busy;                     /* took one whose end is unserved */
    uint32_t core_turn;                 /* the input whose turn it is */
    uint32_t ipc_ready;                 /* inputs with a frame waiting */
    uint32_t in_frame[INGENIC_ISP_SENSORS];     /* each input's frames */
    uint32_t vic_closed;                /* T32 Pro: inputs kept off the core */
    bool ivdc_paced;                    /* the T32's HERA in silicon-time */
    uint32_t ivdc_next;                 /* sensors' frames to start on IVDC */
                                        /* once this one is out */
    bool ivdc_coding;                   /* an encoder codes an IVDC frame */
    bool ivdc_waiting;                  /* the IVDC's waits for one */
    int64_t ivdc_held;                  /* VIC 0 waits on it since */
    bool ch0_ivdc;                      /* channel 0's last frame: IVDC */
    int64_t ivdc_unserved;              /* its driver's interrupt, since */
    bool osd_stalled;                   /* logged */
    bool isp_level;                     /* the interrupts as last traced */
    uint32_t vic_level;
    IngenicIspHldc hldc[2];             /* its lens correction; T40's two */
    /* T40, T41: GSM's and LCE's statistics RAMs, and where each port reads */
    uint32_t gsm[2][256];
    uint32_t lce[2][INGENIC_ISP_LCE_BLOCKS * (INGENIC_ISP_LCE_BINS + 1)];
    uint32_t ram_at[INGENIC_ISP_RAM_PORTS];
    uint32_t lce_bank;                  /* the bank the next frame fills */
    bool gsm_armed;                     /* a write of 1 to 0x1b000 */
    uint8_t ram_new;                    /* filled, their flags yet to rise */
    bool hldc_stalled;                  /* logged */
    IngenicIspLdc ldc;                  /* T33, T32 Pro */
    QEMUTimer *ldc_timer;               /* the end of its job */
    IngenicLdcState *ldc_eng;           /* T32: the engine beside it */
    IngenicIspLdcPic ldc_pic;           /* the last frame it corrected */
    IngenicT30NcuState *ncu;            /* T30: the noise reducer before it */
    Object *cpm;                        /* the CPM: the clock the ISP runs at */
    uint32_t keep_acc;                  /* frames let through, in 1/1000ths */
    IngenicT20IspState *core;           /* T30: the Apical core before that */
    /* T23, T31: the frame its 3D noise reducer put out last */
    uint8_t *mdns_pic;
    size_t mdns_pic_len;
    bool mdns_pic_rec;                  /* a coded reference's filtered frame */
    const uint8_t *mdns_out;            /* what the channels take: that, or */
                                        /* a coded reference's frame */
    uint32_t mdns_w, mdns_h, mdns_frame;
    struct IspYdns *ydns_due;           /* to run once a channel takes it */
    void *mdns_work[25];                /* its scratch, kept; 7 and 8 */
    size_t mdns_work_len[25];           /* the luma of the frames before */
    uint64_t mdns_post_key;             /* its last filtered frame's */
    bool mdns_post_ok;                  /* settings; the rest: work 15-17 */
    IspPool *pool;                      /* the threads that band a pass */
    /*
     * A frame whose passes run without the BQL: see isp_par(). The calls
     * that reach the ISP meanwhile (register writes, lines) wait in held;
     * txn counts the frames' entries nested
     */
    QemuCond idle;                      /* a frame has ended */
    unsigned txn;
    bool unlocked;                      /* a pass runs, the BQL released */
    int64_t out_us;                     /* a frame's host time so, traced */
    bool flushing;
    GArray *held;                       /* IngenicIspHeld, in arrival order */
    QEMUBH *bh;                         /* runs the frames the timers came */
    uint32_t due;                       /* for: a bit each VIC, the core's */
    bool frame_bh;                      /* x-frame-bh: in a qtest too */
    bool sensors_held;
    ImageSensorState *held_sensor[IMAGE_SENSOR_INPUTS];
    uint32_t nbands;                    /* x-bands */
    bool stats_cache;                   /* x-stats-cache: keep the sums */
    void *stats_hits;                   /* of the pictures it has seen, */
    unsigned stats_hit_next;            /* the oldest replaced first */
    uint16_t awb_seq[2];                /* T32: the frames AWB has counted */
    uint8_t awb_kind[2];                /* in the kind of grid it has */
    uint16_t ae_seq[2];                 /* T32: the frames AE has counted */
    uint32_t ae_key[2];                 /* in the grid it has: columns, rows */
    bool x_held;                        /* x-held: the BQL stays held */
    bool x_cpu_away;                    /* x-cpu-away, for the qtest */
    bool cpu_asked;                     /* its thread has yet to answer */
    bool cpu_masked;                    /* it had interrupts off, it said */
    QEMUTimer *dones_timer;             /* looks while dones are unserved: */
    uint32_t dones_ran;                 /* how often the CPU had run, */
    uint32_t dones_waited;              /* and VIC 0's frame waited */
    uint32_t auto_bands;                /* the host's, once looked up */
    uint32_t khz[2], khz_cdr[2];        /* the clocks as the frame began */
    bool khz_ok;
    bool hold_pass;                     /* this frame keeps the BQL */
    bool from_loop;                     /* it is the main loop's own */
    /* tests: x-poke, x-pass-delay-ms, x-act, and what they counted */
    char *poke;
    char *act;                          /* "save" or "reset" in a pass */
    bool act_started;
    uint32_t pass_delay_ms;
    uint32_t poke_passes, poke_misses, act_done, act_bad, quiesce_waits;
    IngenicIspPic pic[2];               /* what a frame's passes share */
    unsigned pic_next;
    bool pic_scope;
    uint32_t mdns_hist;                 /* how many of those it holds, */
    int mdns_hist_input;                /* of this sensor */
    int mdns_input;                     /* -1: none */
    uint32_t mdns_count;                /* T21: the frames it took */
    /* T32: the tables behind its ports, and the words since each's start */
    uint32_t t32_lsc[T32_LSC_WORDS];
    uint32_t t32_gamma[3][T32_GAMMA_WORDS];
    uint16_t t32_port_n[4];
};

/*
 * Whether another thread's frame is in a pass, with the BQL released: a
 * picture asked for waits for its end and lets the BQL go for that, which a
 * register access must not (the device's other accesses are refused while
 * one is under way). A bottom half of the iohandler context comes after it.
 */
bool ingenic_isp_in_pass(IngenicIspState *s);

/*
 * The picture channel 0 sends over IVDC, as the ISP draws it, top-left in
 * an NV12 buffer w x h (both even); past the channel's own size its last
 * row and column repeat. With two sensors on one ring it is the scene of
 * whichever sent the last frame, as a late job on silicon reads it
 */
void ingenic_isp_render(IngenicIspState *s, uint32_t w, uint32_t h,
                        uint8_t *nv12);

/*
 * The same, of the frame the IVDC's encoder @vpu (0: video, 1: JPEG) took
 * last, as its "taken" output names it; before any, ingenic_isp_render()
 */
void ingenic_isp_render_vpu(IngenicIspState *s, unsigned vpu, uint32_t w,
                            uint32_t h, uint8_t *nv12);

/* An encoder starts (@on) or ends coding the frame channel 0 sent over IVDC */
void ingenic_isp_ivdc_coding(IngenicIspState *s, bool on);

/*
 * White-balance gains on an NV12 picture, the planes w x h and w apart:
 * @f the factors on the linear light of its R, G and B, 1.0 for none
 */
void ingenic_isp_wb_picture(uint8_t *luma, uint8_t *uv, uint32_t w,
                            uint32_t h, const double f[3]);

#endif /* HW_MISC_INGENIC_ISP_H */
