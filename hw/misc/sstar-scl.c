/*
 * SigmaStar Infinity6C scaler (SCL): its top and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The scaler takes the ISP's output in real time. The HAL runs four
 * instances (0 for MI device 0, which takes the ISP; 1, 2 and 3 for
 * devices 2 and 1) and programs them through CMDQ jobs that wait for an
 * instance's frame done on the CMDQ trigger bus (SC_LV_TRIG0 to 3). Its
 * other banks (the DMA, size and output address banks, the job banks
 * with the fence and done flags the jobs write) are RIU storage. This
 * device is the top bank 0x1210 and the interrupt bank 0x1211, storage
 * except:
 *
 *   0x1210 0x20, 0x22, 0x28, 0x2A   instance 0-3's CMDQ trigger mask: bit 2
 *                                   clear lets its frame done reach CMDQ
 *   0x1210 0x21, 0x23, 0x29, 0x2B   instance 0-3's status in bits 7:0 (bit
 *                                   0 frame start, bit 2 frame done); a
 *                                   write clears the bits its bits 15:8 name
 *   0x1211 0x40-0x42                clear: 48 bits, W1C, read 0
 *   0x1211 0x43-0x45, 0x4C-0x4E,    instance 0-3's masks of the 48 sources
 *          0x57-0x59, 0x60-0x62     (1 masks)
 *   0x1211 0x49-0x4B, 0x52-0x54,    the sources pending, as instance 0-3
 *          0x5D-0x5F, 0x66-0x68     read them: every instance sees all 48
 *   0x1211 0x10                     the VENC and JPE ring locks
 *
 * Each instance has a line (instance 0 on main intc IRQ 20), raised while
 * a source is pending that its mask leaves open. The sources of a frame
 * are type 0 (start) and type 1 (done): bits 0 and 2 for instance 0, 1
 * and 3 for instance 1, 24 and 4 for instance 2, 25 and 5 for instance 3.
 *
 * Instance 0's frames are the ISP's, from the "frame" inputs. At a frame's
 * end it writes the picture out, then sets source 2 and status bit 2 and
 * pulses SC_LV_TRIG0, which completes the waiting job.
 *
 * Instance 2 (MI device 1, channel 0) takes a frame from memory, where the
 * ISP's DMA put it, when its job starts it:
 *
 *   0x1210 0x50   bit 0 starts it (taken as reading 0)
 *   0x1210 0x06   bit p: output port p is fed from memory, and is not
 *                 instance 0's
 *   0x1251        the input: blocks 0 and 1, NV12 luma and chroma, laid out
 *                 as an output port's
 *
 * It then sets source 4 and its status bit 2 and pulses SC_LV_TRIG2, as
 * instance 0 does. What regs 0x06 and 0x50 do is inferred from the vendor's
 * jobs, the time a frame takes (5 ms) is this model's, and none of it is
 * confirmed on silicon. Instances 1 and 3 are not fed.
 *
 * Instance 0's picture is the image sensor's scene, drawn at each output
 * port's size; instance 2's is the picture in memory, scaled to it, without
 * the crop a port may have. Output port p (0-3) has its address blocks in
 * bank 0x1253 + p, which are RIU storage the jobs write; block k's registers
 * are 0x20 * k apart, block 0 the luma and block 1 the chroma of an NV12
 * frame:
 *
 *   0x00   bits 0 and 4 the block's enable, bit 15 set on the ring port
 *   0x02   the line pitch in 16-byte units
 *   0x03   the lines
 *   0x05   the width in bytes
 *   0x06   the buffer's address >> 4, bits 15:0 (0x07: bits 31:16)
 *   0x18   the block's ring length >> 4, bits 15:0 (0x19 bits 7:0: bits
 *          23:16); 0x19 bit 15 set on each block of the ring port
 *   0x1C   the block's last 16-byte slot, its address >> 4, bits 15:0
 *          (0x1D: bits 31:16)
 *
 * A port whose luma block is enabled (reg 0x00 bit 0) and has an address,
 * a width and lines is written, through the MIU MMU's view of memory, at
 * each frame's end; its chroma block too if that is enabled. The jobs
 * write a port's blocks and set their enables for the frame they wait
 * for, and clear the enables of a port that has no buffer for it. A port
 * wider or taller than 8192, what the encoders take, is left unwritten
 * and logged: that limit is this model's, not the hardware's. The
 * frame ports (raptor's JPEG snapshot takes port 1) get each frame the
 * job gives them whole, in the buffer its blocks name.
 *
 * No overlay is drawn: the guest sets up its on-screen regions without an
 * error, and the pictures come without them. The privacy cover is not
 * drawn either: the guest reports it on, the vendor module lists its
 * region as attached, and the streams still show the whole picture.
 *
 * Port 0 feeds the encoder through a ring. A port is the ring when block
 * 0 has bit 15 of reg 0x00 or of reg 0x19: one HAL sets both, another
 * only the latter. The HAL sizes the ring as a whole frame or as a
 * fraction of one, a quarter unless asked otherwise. Its luma part runs
 * from block 0's address up to block 1's (the chroma), and its chroma
 * part from block 1's address up to block 2's, where the IFC side data
 * sits; block 2 is never written. A block with no higher block after it
 * ends at its ring length, or else after its last slot. On silicon the
 * ring is written and read at the same time while a frame is in
 * progress. This model works per frame instead: frame line y goes to ring
 * line y modulo the ring's depth, so a ring shallower than the frame ends
 * up holding the frame's final lines and no byte lands past the ring's
 * end. The complete frame is also stored; when an encoder job names the
 * ring's base as its source, sstar_scl_ring_picture() hands over that
 * stored frame, whatever the ring's depth, as long as the ring in memory
 * holds the frame's final lines. Once anything else has been written there
 * (the port may be off, moved or a frame port by then), the encoder reads
 * the memory as it is. That hand-over is not confirmed on silicon.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-miu-mmu.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-scl.h"
#include "hw/sensor/image-sensor.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define BANK_TOP        0
#define BANK_IRQ        1

#define TOP_STS_START   BIT(0)
#define TOP_STS_DONE    BIT(2)
#define TOP_TRIG_MASK   BIT(2)

#define R_PORT_MEM      0x06        /* the top bank's */
#define R_MEM_START     0x50
#define MEM_START       BIT(0)
#define MEM_INST        2
#define MEM_FRAME_NS    (5 * SCALE_MS)

#define R_LOCK          0x10
#define R_CLEAR         0x40

/* The output ports' address blocks */
#define PORT_BANK       0x1253
#define PORT_BLOCK      0x20
#define PORT_IN         (0x1251 - PORT_BANK)    /* the input's, for "port" */
#define P_CTRL          0x00
#define P_EN            BIT(0)      /* not confirmed on silicon */
#define P_PITCH         0x02
#define P_LINES         0x03
#define P_WIDTH         0x05
#define P_ADDR_LO       0x06
#define P_ADDR_HI       0x07
#define P_RING          BIT(15)     /* in P_CTRL or P_RING_LEN_HI */
#define P_RING_LEN_LO   0x18
#define P_RING_LEN_HI   0x19
#define P_RING_LAST_LO  0x1c
#define P_RING_LAST_HI  0x1d

/* The largest picture drawn: the JPE's and the encoder's own limit */
#define MAX_SIDE        8192

static const uint8_t top_mask_reg[SSTAR_SCL_INSTANCES] = {
    0x20, 0x22, 0x28, 0x2a,
};
static const uint8_t irq_mask_reg[SSTAR_SCL_INSTANCES] = {
    0x43, 0x4c, 0x57, 0x60,
};
static const uint8_t irq_status_reg[SSTAR_SCL_INSTANCES] = {
    0x49, 0x52, 0x5d, 0x66,
};
static const uint8_t src_start[SSTAR_SCL_INSTANCES] = { 0, 1, 24, 25 };
static const uint8_t src_done[SSTAR_SCL_INSTANCES] = { 2, 3, 4, 5 };

static uint64_t scl_get48(SStarSclState *s, uint8_t reg)
{
    uint16_t *r = &s->regs[BANK_IRQ][reg];

    return r[0] | (uint64_t)r[1] << 16 | (uint64_t)r[2] << 32;
}

static void scl_update(SStarSclState *s)
{
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        qemu_set_irq(s->irq[i],
                     (s->pending & ~scl_get48(s, irq_mask_reg[i])) != 0);
    }
}

static uint16_t scl_port_reg(SStarSclState *s, int port, int reg)
{
    hwaddr a = s->riu_base + (PORT_BANK + port) * 0x200 + reg * 4;

    return address_space_lduw_le(&s->bus_as, a, MEMTXATTRS_UNSPECIFIED,
                                 NULL);
}

/* The address block @k of port @port names, enabled or not */
static uint64_t scl_block_addr(SStarSclState *s, int port, int k)
{
    int r = k * PORT_BLOCK;

    return ((uint64_t)scl_port_reg(s, port, r + P_ADDR_HI) << 16 |
            scl_port_reg(s, port, r + P_ADDR_LO)) << 4;
}

/* Port @port is the encoder's ring */
static bool scl_port_is_ring(SStarSclState *s, int port)
{
    return (scl_port_reg(s, port, P_CTRL) & P_RING) ||
           (scl_port_reg(s, port, P_RING_LEN_HI) & P_RING);
}

/*
 * The end of ring block @k of port @port, which starts at @addr: @next
 * (the next block's address) if it is above @addr, else the block's ring
 * length, else the end of its last slot; 0 if none is set (no bound).
 * Not confirmed on silicon: the order of the three, and bits 14:8 of reg
 * 0x19, taken as no part of the length.
 */
static uint64_t scl_ring_end(SStarSclState *s, int port, int k,
                             uint64_t addr, uint64_t next)
{
    int r = k * PORT_BLOCK;
    uint64_t len, last;

    if (next > addr) {
        return next;
    }
    len = (uint64_t)(scl_port_reg(s, port, r + P_RING_LEN_HI) & 0xff) << 16;
    len = (len | scl_port_reg(s, port, r + P_RING_LEN_LO)) << 4;
    if (len) {
        return addr + len;
    }
    last = ((uint64_t)scl_port_reg(s, port, r + P_RING_LAST_HI) << 16 |
            scl_port_reg(s, port, r + P_RING_LAST_LO)) << 4;
    return last >= addr ? last + 16 : 0;
}

/* Block @k of port @port: false if it is not enabled or has no buffer */
static bool scl_block(SStarSclState *s, int port, int k, uint64_t *addr,
                      uint32_t *pitch, uint32_t *width, uint32_t *lines)
{
    int r = k * PORT_BLOCK;

    if (!(scl_port_reg(s, port, r + P_CTRL) & P_EN)) {
        return false;
    }
    *addr = scl_block_addr(s, port, k);
    *pitch = scl_port_reg(s, port, r + P_PITCH) * 16;
    *width = scl_port_reg(s, port, r + P_WIDTH);
    *lines = scl_port_reg(s, port, r + P_LINES);
    *pitch = MAX(*pitch, *width);
    return *addr && *width && *lines;
}

/* @lines of @width bytes at @p, @stride apart, to @addr, @pitch apart */
static void scl_put(SStarSclState *s, uint64_t addr, uint32_t pitch,
                    const uint8_t *p, uint32_t stride, uint32_t width,
                    uint32_t lines)
{
    if (pitch == width && stride == width) {
        sstar_miu_write(&s->miu_as, addr, p, (hwaddr)width * lines);
        return;
    }
    for (uint32_t y = 0; y < lines; y++) {
        sstar_miu_write(&s->miu_as, addr + (hwaddr)y * pitch,
                        p + (size_t)y * stride, width);
    }
}

/*
 * @lines of a plane into a ring of the lines that fit below @end (none: the
 * whole plane), line y at ring line y modulo its depth. @r is that place
 */
static void scl_put_ring(SStarSclState *s, SStarSclRing *r, uint64_t addr,
                         uint64_t end, uint32_t pitch, const uint8_t *p,
                         uint32_t stride, uint32_t width, uint32_t lines)
{
    uint64_t depth = end > addr ? (end - addr) / pitch : lines;

    *r = (SStarSclRing) {
        .addr = addr,
        .pitch = pitch,
        .width = width,
        .lines = lines,
        .depth = MIN(depth, lines),
    };
    if (depth >= lines) {
        scl_put(s, addr, pitch, p, stride, width, lines);
        return;
    }
    for (uint32_t y = 0; y < lines && depth; y++) {
        sstar_miu_write(&s->miu_as, addr + (hwaddr)(y % depth) * pitch,
                        p + (size_t)y * stride, width);
    }
}

/* Ring plane @r in memory still has the last lines of the plane @p */
static bool scl_ring_holds(SStarSclState *s, const SStarSclRing *r,
                           const uint8_t *p, uint32_t stride)
{
    g_autofree uint8_t *row = g_malloc(r->width);

    for (uint32_t y = r->lines - r->depth; y < r->lines; y++) {
        sstar_miu_read(&s->miu_as, r->addr + (hwaddr)(y % r->depth) * r->pitch,
                       row, r->width);
        if (memcmp(row, p + (size_t)y * stride, r->width)) {
            return false;
        }
    }
    return true;
}

static void scl_drop_ring(SStarSclState *s)
{
    g_free(s->ring_pic);
    s->ring_pic = NULL;
    s->ring_w = s->ring_h = 0;
    memset(s->ring, 0, sizeof(s->ring));
}

/* The ring port's frame, kept whole for the encoder */
static void scl_keep_ring(SStarSclState *s, const uint8_t *luma,
                          const uint8_t *uv, uint32_t w, uint32_t h)
{
    size_t n = (size_t)w * h;

    if (s->ring_w != w || s->ring_h != h) {
        g_free(s->ring_pic);
        s->ring_pic = g_malloc(n * 3 / 2);
        s->ring_w = w;
        s->ring_h = h;
    }
    memcpy(s->ring_pic, luma, n);
    memcpy(s->ring_pic + n, uv, n / 2);
    memset(s->ring, 0, sizeof(s->ring));
}

bool sstar_scl_ring_picture(SStarSclState *s, uint64_t y_addr, uint32_t *w,
                            uint32_t *h, const uint8_t **pic)
{
    if (!s->ring_pic || s->ring[0].addr != y_addr || !s->ring[0].depth ||
        !scl_ring_holds(s, &s->ring[0], s->ring_pic, s->ring_w) ||
        !scl_ring_holds(s, &s->ring[1],
                        s->ring_pic + (size_t)s->ring_w * s->ring_h,
                        s->ring_w)) {
        return false;
    }
    *w = s->ring_w;
    *h = s->ring_h;
    *pic = s->ring_pic;
    return true;
}

/*
 * The NV12 picture @src, @sw x @sh, to @luma and @uv, @dw x @dh: for each
 * sample the one of @src its centre is in
 */
static void scl_scale(const uint8_t *src, uint32_t sw, uint32_t sh,
                      uint8_t *luma, uint8_t *uv, uint32_t dw, uint32_t dh)
{
    const uint8_t *suv = src + (size_t)sw * sh;
    g_autofree uint32_t *at = g_new(uint32_t, dw);

    if (sw == dw && sh == dh) {
        memcpy(luma, src, (size_t)sw * sh);
        memcpy(uv, suv, (size_t)sw * sh / 2);
        return;
    }
    for (uint32_t x = 0; x < dw; x++) {
        at[x] = (2 * x + 1) * sw / (2 * dw);
    }
    for (uint32_t y = 0; y < dh; y++) {
        const uint8_t *p = src + (size_t)((2 * y + 1) * sh / (2 * dh)) * sw;
        uint8_t *d = luma + (size_t)y * dw;

        for (uint32_t x = 0; x < dw; x++) {
            d[x] = p[at[x]];
        }
    }
    dw /= 2;
    dh /= 2;
    sw /= 2;
    sh /= 2;
    for (uint32_t x = 0; x < dw; x++) {
        at[x] = (2 * x + 1) * sw / (2 * dw) * 2;
    }
    for (uint32_t y = 0; y < dh; y++) {
        const uint8_t *p = suv + (size_t)((2 * y + 1) * sh / (2 * dh)) * sw * 2;
        uint8_t *d = uv + (size_t)y * dw * 2;

        for (uint32_t x = 0; x < dw; x++) {
            d[2 * x] = p[at[x]];
            d[2 * x + 1] = p[at[x] + 1];
        }
    }
}

/* Instance 2's input frame, NV12, or NULL if it has none */
static uint8_t *scl_input(SStarSclState *s, uint32_t *w, uint32_t *h)
{
    uint64_t addr[2];
    uint32_t pitch[2], width[2], lines[2];
    uint8_t *pic, *p;

    for (int k = 0; k < 2; k++) {
        if (!scl_block(s, PORT_IN, k, &addr[k], &pitch[k], &width[k],
                       &lines[k])) {
            return NULL;
        }
    }
    *w = width[0] & ~1u;
    *h = lines[0] & ~1u;
    if (*w < 2 || *h < 2 || *w > MAX_SIDE || *h > MAX_SIDE ||
        width[1] < *w || lines[1] < *h / 2) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-scl: input of %ux%u and "
                      "%ux%u, not read\n", width[0], lines[0], width[1],
                      lines[1]);
        return NULL;
    }
    p = pic = g_malloc((size_t)*w * *h * 3 / 2);
    for (int k = 0; k < 2; k++) {
        for (uint32_t y = 0; y < (k ? *h / 2 : *h); y++, p += *w) {
            sstar_miu_read(&s->miu_as, addr[k] + (hwaddr)y * pitch[k], p, *w);
        }
    }
    return pic;
}

/*
 * Each of instance @inst's output ports with a buffer gets the frame, NV12
 * at its size
 */
static void scl_output(SStarSclState *s, int inst)
{
    ImageSensorState *sensor = image_sensor_find(0);
    g_autofree uint8_t *in = NULL;
    uint32_t iw = 0, ih = 0;

    if (!s->miu) {
        return;
    }
    if (inst == MEM_INST) {
        in = scl_input(s, &iw, &ih);
    }
    if (inst == MEM_INST ? !in : !sensor) {
        return;
    }
    for (int port = 0; port < SSTAR_SCL_PORTS; port++) {
        uint64_t ya, ca;
        uint32_t yp, yw, yl, cp, cw, cl;
        g_autofree uint8_t *luma = NULL;
        g_autofree uint8_t *uv = NULL;

        if (!!(s->regs[BANK_TOP][R_PORT_MEM] & BIT(port)) !=
            (inst == MEM_INST) ||
            !scl_block(s, port, 0, &ya, &yp, &yw, &yl)) {
            continue;
        }
        yw &= ~1u;
        yl &= ~1u;
        if (yw < 2 || yl < 2) {
            continue;
        }
        if (yw > MAX_SIDE || yl > MAX_SIDE) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-scl: port %d: %ux%u is "
                          "over %u a side, not written\n", port, yw, yl,
                          MAX_SIDE);
            continue;
        }
        luma = g_malloc((size_t)yw * yl);
        uv = g_malloc((size_t)yw * yl / 2);
        if (in) {
            scl_scale(in, iw, ih, luma, uv, yw, yl);
        } else {
            /* the sensor's frame number: a lower one is a restart */
            image_sensor_render_planes(sensor, sensor->frame, yw, yl, luma,
                                       uv);
        }
        trace_sstar_scl_output(port, yw, yl, ya);
        if (!scl_port_is_ring(s, port)) {
            if (ya == s->ring[0].addr) {
                scl_drop_ring(s);       /* a frame port where the ring was */
            }
            scl_put(s, ya, yp, luma, yw, yw, yl);
            if (scl_block(s, port, 1, &ca, &cp, &cw, &cl)) {
                scl_put(s, ca, cp, uv, yw, MIN(cw, yw), MIN(cl, yl / 2));
            }
            continue;
        }
        scl_keep_ring(s, luma, uv, yw, yl);
        if (scl_block(s, port, 1, &ca, &cp, &cw, &cl)) {
            scl_put_ring(s, &s->ring[0], ya,
                         scl_ring_end(s, port, 0, ya, ca), yp, luma,
                         yw, yw, yl);
            scl_put_ring(s, &s->ring[1], ca,
                         scl_ring_end(s, port, 1, ca,
                                      scl_block_addr(s, port, 2)),
                         cp, uv, yw, MIN(cw, yw), MIN(cl, yl / 2));
        } else {
            scl_put_ring(s, &s->ring[0], ya,
                         scl_ring_end(s, port, 0, ya, 0), yp, luma,
                         yw, yw, yl);
        }
    }
}

static void scl_start(SStarSclState *s, int inst)
{
    s->pending |= BIT_ULL(src_start[inst]);
    s->regs[BANK_TOP][top_mask_reg[inst] + 1] |= TOP_STS_START;
    scl_update(s);
}

static void scl_done(SStarSclState *s, int inst)
{
    scl_output(s, inst);
    s->pending |= BIT_ULL(src_done[inst]);
    s->regs[BANK_TOP][top_mask_reg[inst] + 1] |= TOP_STS_DONE;
    scl_update(s);
    if (!(s->regs[BANK_TOP][top_mask_reg[inst]] & TOP_TRIG_MASK)) {
        qemu_irq_pulse(s->trig[inst]);
    }
}

/* Instance 0: the ISP's frames */
static void scl_frame(void *opaque, int n, int level)
{
    SStarSclState *s = opaque;

    if (!level) {
        return;
    }
    if (n == 0) {
        trace_sstar_scl_frame(0, s->frames + 1, "start");
        scl_start(s, 0);
        return;
    }
    s->frames++;
    trace_sstar_scl_frame(0, s->frames, "done");
    scl_done(s, 0);
}

/* Instance 2: a frame from memory, begun by its job */
static void scl_mem_start(SStarSclState *s)
{
    trace_sstar_scl_mem("start");
    scl_start(s, MEM_INST);
    timer_mod(s->mem_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MEM_FRAME_NS);
}

static void scl_mem_done(void *opaque)
{
    trace_sstar_scl_mem("done");
    scl_done(opaque, MEM_INST);
}

/* Register @reg's place in the 48-bit sets: the set's first register */
static int scl_set_of(unsigned reg, const uint8_t *first, int n)
{
    for (int i = 0; i < n; i++) {
        if (reg >= first[i] && reg < first[i] + 3) {
            return i;
        }
    }
    return -1;
}

static bool scl_is_top_status(unsigned reg)
{
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        if (reg == top_mask_reg[i] + 1u) {
            return true;
        }
    }
    return false;
}

static uint16_t scl_reg_read(SStarSclState *s, int b, unsigned reg)
{
    if (b == BANK_TOP) {
        return s->regs[b][reg];
    }
    if (reg >= R_CLEAR && reg < R_CLEAR + 3) {
        return 0;
    }
    if (scl_set_of(reg, irq_status_reg, SSTAR_SCL_INSTANCES) >= 0) {
        int k = (reg - irq_status_reg[scl_set_of(reg, irq_status_reg,
                                                 SSTAR_SCL_INSTANCES)]);

        return s->pending >> (16 * k);
    }
    return s->regs[b][reg];
}

static void scl_reg_write(SStarSclState *s, int b, unsigned reg,
                          hwaddr addr, unsigned size, uint64_t value)
{
    uint16_t v = sstar_riu_slot_write(s->regs[b][reg], addr, size, value);
    uint16_t bits = sstar_riu_slot_write(0, addr, size, value);

    if (b == BANK_TOP) {
        if (scl_is_top_status(reg)) {
            s->regs[b][reg] &= ~(bits >> 8) & 0xff;
        } else if (reg == R_MEM_START) {
            s->regs[b][reg] = v & ~MEM_START;
            if (bits & MEM_START) {
                scl_mem_start(s);
            }
        } else {
            s->regs[b][reg] = v;
        }
        return;
    }
    if (reg >= R_CLEAR && reg < R_CLEAR + 3) {
        s->pending &= ~((uint64_t)bits << (16 * (reg - R_CLEAR)));
        return;
    }
    if (scl_set_of(reg, irq_status_reg, SSTAR_SCL_INSTANCES) >= 0) {
        return;
    }
    s->regs[b][reg] = v;
}

static uint64_t scl_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarSclState *s = SSTAR_SCL(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);

    return sstar_riu_slot_read(scl_reg_read(s, idx / SSTAR_SCL_NUM_REGS,
                                            idx % SSTAR_SCL_NUM_REGS),
                               addr, size);
}

static void scl_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    SStarSclState *s = SSTAR_SCL(opaque);
    unsigned idx = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    scl_reg_write(s, idx / SSTAR_SCL_NUM_REGS, idx % SSTAR_SCL_NUM_REGS,
                  addr, size, value);
    scl_update(s);
}

static const MemoryRegionOps scl_ops = {
    .read = scl_read,
    .write = scl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void scl_reset_hold(Object *obj, ResetType type)
{
    SStarSclState *s = SSTAR_SCL(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->pending = 0;
    s->frames = 0;
    timer_del(s->mem_timer);
    scl_drop_ring(s);
    /* not confirmed on silicon: everything masked */
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        s->regs[BANK_TOP][top_mask_reg[i]] = 0x00ff;
        for (int k = 0; k < 3; k++) {
            s->regs[BANK_IRQ][irq_mask_reg[i] + k] = 0xffff;
        }
    }
    /*
     * Not confirmed on silicon either: not read on a camera. The driver
     * reads the locks once as it sets the scaler up. With all ones it says
     * "jpe set lock fail, already be used [15]"; with 0 it does not, and
     * the streams run.
     */
    s->regs[BANK_IRQ][R_LOCK] = 0;
}

static void scl_reset_exit(Object *obj, ResetType type)
{
    scl_update(SSTAR_SCL(obj));
}

static void scl_realize(DeviceState *dev, Error **errp)
{
    SStarSclState *s = SSTAR_SCL(dev);

    if (!s->miu != !s->bus) {
        error_setg(errp, "the 'miu' and 'bus' links go together");
        return;
    }
    if (s->miu) {
        address_space_init(&s->miu_as, s->miu, "sstar-scl-miu");
        address_space_init(&s->bus_as, s->bus, "sstar-scl-riu");
    }
}

static void scl_finalize(Object *obj)
{
    timer_free(SSTAR_SCL(obj)->mem_timer);
}

static void scl_init(Object *obj)
{
    SStarSclState *s = SSTAR_SCL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    s->mem_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, scl_mem_done, s);

    memory_region_init_io(&s->iomem, obj, &scl_ops, s, TYPE_SSTAR_SCL,
                          SSTAR_SCL_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int i = 0; i < SSTAR_SCL_INSTANCES; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    qdev_init_gpio_in_named(DEVICE(obj), scl_frame, "frame", 2);
    qdev_init_gpio_out_named(DEVICE(obj), s->trig, "trig",
                             SSTAR_SCL_INSTANCES);
}

/*
 * The ring's frame is not migrated: until the next frame's end the encoder
 * reads the ring in memory
 */
static int scl_post_load(void *opaque, int version_id)
{
    SStarSclState *s = opaque;

    scl_drop_ring(s);
    if (version_id < 2) {
        s->regs[BANK_TOP][R_MEM_START] &= ~MEM_START;   /* was storage */
    }
    return s->pending >> 48 ? -EINVAL : 0;      /* 48 sources */
}

static const VMStateDescription vmstate_sstar_scl = {
    .name = TYPE_SSTAR_SCL,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = scl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_2DARRAY(regs, SStarSclState, SSTAR_SCL_NUM_BANKS,
                               SSTAR_SCL_NUM_REGS),
        VMSTATE_UINT64(pending, SStarSclState),
        VMSTATE_UINT64(frames, SStarSclState),
        VMSTATE_TIMER_PTR_V(mem_timer, SStarSclState, 2),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * Without the links (a bare device) the frame events run and nothing is
 * written
 */
static const Property scl_props[] = {
    DEFINE_PROP_LINK("miu", SStarSclState, miu, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("bus", SStarSclState, bus, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("riu-base", SStarSclState, riu_base, 0x1f000000),
};

static void scl_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = scl_realize;
    device_class_set_props(dc, scl_props);
    dc->vmsd = &vmstate_sstar_scl;
    rc->phases.hold = scl_reset_hold;
    rc->phases.exit = scl_reset_exit;
}

static const TypeInfo scl_type_info = {
    .name = TYPE_SSTAR_SCL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarSclState),
    .instance_init = scl_init,
    .instance_finalize = scl_finalize,
    .class_init = scl_class_init,
};

static void scl_register_types(void)
{
    type_register_static(&scl_type_info);
}

type_init(scl_register_types)
