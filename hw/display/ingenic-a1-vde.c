/*
 * Ingenic A1 VDE: the video display engine (mixer and output timing)
 *
 * The 512 KiB at 0x13300000: TOP (0x0), DMA (0x10000), MIXER (0x20000),
 * DSC (0x30000, the output timing) and INTP (0x60000, interrupts). The
 * HDMI controller at VDE + 0x80000 is ingenic-a1-hdmi. Registers keep what
 * they are given except:
 *
 *  - TOP_SHADOW_SET0/1 (0x10, 0x14): a bit the driver sets asks for a latch
 *    and stays set (a write only adds bits) until a frame's end applies it
 *    and clears it, or TOP_MODULE_EN's bit 0 goes from 0 to 1.
 *  - TOP_RST (0x30) bit 0 clears DMA_STOP_ON (0x10000) and the output
 *    enable (0x30000), and reads 0; DMA_STOP_STATE (0x1000c) reads 1, as an
 *    A1N's does.
 *  - INTP 0x60020 + 0x10n (n = 0..4) enable, +4 clear (write one to clear
 *    the status), +8 the status; the interrupt is any status & enable. A
 *    status bit sets only where its enable is set at the event.
 *
 * Frames run while TOP_MODULE_EN (0x40) bit 0 is set, a DSC output is
 * enabled (0x30000 bits 0, 4, 8) and DSC_SIZE (0x30010) is set, at the
 * rate of the DSC_TOTAL (0x30020) timing's standard mode, or the
 * refresh-hz property. A frame sets INTP0 bits in four steps, as an A1N
 * does (measured at 1080p60; the frame is 16.667 ms): bit 0 (mixer done)
 * 150 us before the frame's end, bits 28 to 31 134 us before it, bits 1 to 3
 * (DSC done, the latch) at it, and bits 24 to 27 vde_st lines (the low half
 * of DSC 0x30038, 42 at 1080p60, 622 us) after it. Nothing comes at half a
 * frame. The two early steps are taken as fixed times in every mode (their
 * 10.125 and 9.04 lines are no whole line count); the late one as lines of
 * the programmed timing. A stalled engine (below) still raises bits 1 to 3,
 * without the latch, and with them INTP1 bit 0 (underflow), and none of the
 * two early steps.
 *
 * What the engine shows is what a latch gave it. While frames run, a write
 * to a register of the layers or the mixer waits for a frame's end that finds
 * the bit of its group in TOP_SHADOW_SET0/1 set: SET0 bits 16 to 31 and SET1
 * bits 0 to 19 for the windows of V0, SET0 bits 8 and 9 for those of V1, and
 * bit 0 or bit 4 for all others: the vendor's driver sets bit 4 for G and
 * TOP_LAYER_EN, another one bit 0, and an A1N takes either. TOP_LAYER_EN,
 * MIXER_ENABLE (0x20004) and the windows' words read back what was latched,
 * not what was written last (measured); all others here what was written.
 *
 * The console, composed when the display asks, has the background (0x20008,
 * YUV), and over it V0 (TOP_LAYER_EN 0x44 bit 0; 36 windows from 0xf0, 0x20
 * apart), V1 (bit 4; 2 windows from 0x590), G (bit 8, the framebuffer: format
 * 0x624, address 0x63c, stride 0x640) and M (bit 12, the cursor: 0x5e0
 * format, 0x5e4 address, 0x5e8 stride, 0x5ec position, 0x5f0 size), each over
 * the one before (measured). A window is NV12, NV21, NV16 or NV61 (0x80 and
 * 0x580 bits 2:0, 0, 4, 1, 5; V0 keeps no more of the low byte, so SDK's
 * 0x20 and 0x24 read back as 0 and 4) at the screen position and size
 * its registers give; YUV goes to RGB by the mixer's matrix (0x202a0 on)
 * and offsets (0x202b4).
 *
 * V0 is a canvas: its windows lie on it, cut at the area 0x84 (end << 16 |
 * start of the columns) and 0x88 (of the rows). With MIXER_ENABLE bit 8 a
 * crop of it (0x2000c its size, 0x20010 its start) is zoomed to the size of
 * the screen (0x20014 has to be that size). Without it the canvas is the
 * screen, whatever crop and zoom size say, unless v0-size-check is on (see
 * vde_v0_sizes_fit()).
 * The zoom goes up only, by up to 8 on each axis, by the ratios in 0x20018
 * (crop / screen in 14 bits, columns above rows), through a table of 257
 * positions up to half a pixel and four 13-bit taps that sum to 2048, which
 * 0x20030 (rows) and 0x20034 (columns) take two words a position, bit 31
 * going back to the first; positions beyond the half are those before it
 * turned round. Position and rounding are the IPU's, whose scaler this is
 * like: an A1N's zoom was seen by its edges only.
 *
 * A zoom by more than 8 stalls the engine: no latch comes, the picture stays
 * and nothing but the power brings an A1N back, TOP_RST does not. Here the
 * machine's reset does, for want of a power switch in the guest's reach.
 *
 * G and M are one of 24 ARGB orders. Their alpha is straight and inverted:
 * a pixel gives (255 - a) / 255 of itself and leaves a / 255 of what is
 * below, 0 is opaque (measured). Bits 17:16 of 0x202d4 (G) and 0x202e0 (M)
 * choose it: 0 the global one (0x202c0 bits 15:8 for G, 0x202c8 7:0 for
 * M), 1 the pixel's, 2 the pixel's times the global one, 3 none, opaque. A
 * one-bit alpha picks one of two values (0x202bc, alpha0 below alpha1, G's
 * half below M's). The colour key (0x202c0, c4, d0, d4, d8 for G and c8, cc,
 * dc, e0, e4 for M) compares R, G, B and alpha, each under its mask, with a
 * range: a pixel in all four is not there. It is off with keys of 255 and
 * masks of 0; the reset values, which a boot loader leaves, are a key on
 * black with alpha 0 (all measured, but that the two copies of a key are a
 * range's ends). M's address has no bits 2:0, and M is cut at the right and
 * lower edge; a position is unsigned, so a negative one is off the screen.
 *
 * With CPM CLKGR0 bit 28 (gate_vde) set the whole window, DSC and the mixer
 * included, reads 0 and takes no write, as an A1N's does. Open, it reads
 * the version 0x20210731 (+0x0) and 0x11111111 (+0x4), and every register
 * resets to the value, and keeps the bits, the vde_regs table gives (all
 * measured on an A1N). The words of the top block from 0x60 to 0x700, the
 * DMA block's to 0x10300, the mixer's to 0x20400, the DSC's to 0x30140 and
 * INTP's to 0x60080 that the table does not list read 0 and keep nothing; a
 * window's words +0x18 and +0x1c, and the stride words +0xc and +0x14 beyond
 * 16 bits, likewise. TOP_LAYER_EN keeps 0x11111, and reads 0 and keeps
 * nothing until TOP_MODULE_EN's bit 0 is set. +0x800 to +0x84c mirror the
 * active configuration and are read-only.
 *
 * Not modelled: the output scaler (0x20300), the BCSH (brightness, contrast,
 * saturation, hue) and sharpening stages, underflows by load or by a slow
 * work clock, DMA descriptors, the VGA and TFT pins.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ui/console.h"
#include "hw/display/ingenic-a1-vde.h"
#include "hw/misc/ingenic-a1-cpm.h"
#include "trace.h"

#define V_VERSION       0x000
#define V_SHADOW0       0x010
#define V_SHADOW1       0x014
#define V_RST           0x030
#define V_MODULE_EN     0x040
#define V_LAYER_EN      0x044
#define V_GATE_REG      0x30    /* CPM CLKGR0 */
#define V_GATE_VDE      (1u << 28)
#define V_V0_SIZE       0x050
#define V_V0_FMT        0x080
#define V_V0_AREA_X     0x084
#define V_V0_AREA_Y     0x088
#define V_V0_WIN        0x0f0
#define V_V1_WIN        0x590
#define V_MIRROR        0x800
#define V_MIRROR_END    0x850
#define V_V1_FMT        0x580
#define V_G_FMT         0x624
#define V_G_ADDR        0x63c
#define V_G_STRIDE      0x640
#define V_M_FMT         0x5e0
#define V_STOP_ON       0x10000
#define V_STOP_STATE    0x1000c
#define V_MIXER         0x20000
#define V_MIXER_EN      0x20004
#define MIXER_ZOOM      (1 << 8)
#define V_BG0           0x20008
#define V_CROP_SIZE     0x2000c
#define V_CROP_START    0x20010
#define V_ZOOM_SIZE     0x20014
#define V_ZOOM_RATIO    0x20018
#define V_ZOOM_RAM_V    0x20030
#define V_ZOOM_RAM_H    0x20034
#define ZOOM_RAM_FIRST  (1u << 31)
#define ZOOM_MAX        8
#define VDE_MAX_DIM     4096
#define V_CSC           0x202a0
#define V_CSC_OFFSET    0x202b4
#define V_G_PARA0       0x202c0
#define V_G_PARA3       0x202d4
#define V_DSC_ENABLE    0x30000
#define V_DSC_SIZE      0x30010
#define V_DSC_TOTAL     0x30020
#define V_DSC_VDE       0x30038
#define V_INTP_CTRL     0x60000
#define V_INTP_EN(n)    (0x60020 + 0x10 * (n))

#define LAYER_V0        (1 << 0)
#define LAYER_V1        (1 << 4)
#define LAYER_G         (1 << 8)
#define LAYER_M         (1 << 12)

#define INT0_MIXER_DONE (1 << 0)
#define INT0_FRAME_END  0xe             /* DSC done, bit 2, HDMI start */
#define INT0_EARLY      0xf0000000
#define INT0_LATE       0x0f000000
#define INT1_UNDERFLOW  (1 << 0)

#define SHADOW_OTHER    (1 << 0 | 1 << 4)
#define SHADOW_V1(k)    (1 << (8 + (k)))
#define SHADOW_V0_LOW   16              /* SET0's bit of V0's window 0 */

/* Measured at 1080p60 */
#define MIXER_LEAD_NS   150000
#define EARLY_LEAD_NS   134000

/* The standard modes' totals: htotal, vtotal, Hz */
static const struct {
    uint16_t h, v, hz;
} vde_modes[] = {
    { 2200, 1125, 60 }, { 2750, 1125, 24 }, { 2640, 1125, 50 },
    { 1650, 750, 60 }, { 1980, 750, 50 }, { 858, 525, 60 },
    { 864, 625, 50 }, { 800, 525, 60 }, { 1344, 806, 60 },
    { 1056, 628, 60 }, { 1688, 1066, 60 }, { 1560, 805, 60 },
    { 1904, 932, 60 }, { 1792, 795, 60 }, { 1440, 933, 60 },
};

static const char vde_argb8888[12][5] = {
    "ARGB", "ARBG", "AGBR", "AGRB", "ABGR", "ABRG",
    "RGBA", "RBGA", "GBRA", "GRBA", "BGRA", "BRGA",
};

/*
 * The registers that reset to something and the bits they keep; a mask of 0
 * is a register no write changes. Not listed: reset 0, all 32 bits kept.
 */
static const struct {
    uint32_t off, val, keep;
} vde_regs[] = {
    { 0x00000, 0x20210731, 0x0 }, { 0x00004, 0x11111111, 0x0 },
    { 0x00040, 0x0, 0x1 }, { 0x00044, 0x0, 0x00011111 },
    { 0x00048, 0x0, 0x0 },
    { 0x00050, 0x04380780, ~0u }, { 0x00054, 0x04380780, ~0u },
    { 0x00058, 0x04380780, ~0u }, { 0x0005c, 0x00200020, ~0u },
    { 0x00080, 0x00200001, 0xffff0007 }, { 0x00084, 0x07800000, ~0u },
    { 0x00088, 0x04380000, ~0u }, { 0x00800, 0x07800000, 0x0 },
    { 0x00804, 0x04380000, 0x0 }, { 0x0080c, 0x20, 0x0 },
    { 0x00818, 0x08000004, 0x0 }, { 0x00820, 0x07800000, 0x0 },
    { 0x00824, 0x04380000, 0x0 }, { 0x0082c, 0x20, 0x0 },
    { 0x00838, 0x08000004, 0x0 }, { 0x00844, 0x02001001, 0x0 },
    { 0x00848, 0x100, 0x0 }, { 0x0084c, 0x01000000, 0x0 },
    { 0x10000, 0x0, ~0u }, { 0x10004, 0x2, 0x3 }, { 0x10008, 0x1, ~0u },
    { 0x1000c, 0x1, 0x0 },
    { 0x10098, 0xf1, 0xf1 }, { 0x10100, 0x00ff0300, 0x00ff0311 },
    { 0x10104, 0x0, 0x33333333 }, { 0x10108, 0x0, 0x800000ff },
    { 0x10120, 0x03000000, 0xf3ff0307 }, { 0x10124, 0x0, 0x33333333 },
    { 0x10140, 0x0, 0xffff3ff1 }, { 0x10200, 0x1, 0x1 },
    { 0x10210, 0x01900100, ~0u }, { 0x10214, 0x320, 0xffff },
    { 0x10218, 0x01900100, ~0u }, { 0x1021c, 0x320, 0xffff },
    { 0x10220, 0x01900100, ~0u }, { 0x10224, 0x320, 0xffff },
    { 0x10228, 0x01000080, ~0u }, { 0x1022c, 0x1f4, 0xffff },
    { 0x10240, 0x3333, 0x7777 }, { 0x10280, 0x3ff, 0x3ff },
    { 0x20000, 0x0, 0x1 }, { 0x20004, 0x14015000, 0x17055557 },
    { 0x20008, 0x00808000, ~0u }, { 0x2000c, 0x01e00280, ~0u },
    { 0x20010, 0x0, ~0u }, { 0x20014, 0x01e00280, ~0u },
    { 0x20018, 0x40004000, ~0u }, { 0x2001c, 0x0, 0x01001111 },
    { 0x20020, 0x0, 0x03ff03ff }, { 0x20024, 0x8080, 0xf1ffffff },
    { 0x20028, 0x0, 0x1 }, { 0x20040, 0x80fffff9, 0x0 },
    { 0x20044, 0x83fefdd9, 0x0 }, { 0x20048, 0x835fdf4b, 0x0 },
    { 0x2004c, 0x8378fe5a, 0x0 }, { 0x20050, 0x0, 0x31 },
    { 0x20090, 0x0, ~0u }, { 0x20094, 0x0, ~0u }, { 0x20098, 0x0, ~0u },
    { 0x2009c, 0x0, ~0u }, { 0x200a0, 0x0, ~0u }, { 0x200a4, 0x0, ~0u },
    { 0x200a8, 0x0, ~0u }, { 0x200ac, 0x0, ~0u }, { 0x200b0, 0x0, ~0u },
    { 0x200b4, 0x0, ~0u }, { 0x200b8, 0x0, ~0u }, { 0x200bc, 0x0, ~0u },
    { 0x200c0, 0x0, ~0u }, { 0x200c4, 0x0, ~0u }, { 0x200c8, 0x0, ~0u },
    { 0x200cc, 0x0, ~0u }, { 0x200d0, 0x0, ~0u }, { 0x200d4, 0x0, ~0u },
    { 0x200d8, 0x0408175e, 0x1f7df7df }, { 0x200dc, 0x765a3300, ~0u },
    { 0x200e0, 0xbaaf9f8c, 0xeffffd7f }, { 0x200e4, 0xe1d8cec4, ~0u },
    { 0x200e8, 0xfbf6f0e9, ~0u }, { 0x200ec, 0xf8ffffff, ~0u },
    { 0x200f0, 0x6ea0cee8, ~0u }, { 0x200f4, 0x1220364e, ~0u },
    { 0x200f8, 0x207, ~0u }, { 0x200fc, 0x010000ff, 0x01ffffff },
    { 0x20100, 0x01000000, ~0u }, { 0x20104, 0x170c0602, ~0u },
    { 0x20108, 0x51413224, ~0u }, { 0x2010c, 0x92837362, ~0u },
    { 0x20110, 0xd7cbba9e, ~0u }, { 0x20114, 0xf2ede7e0, ~0u },
    { 0x20118, 0xfefcf8f6, ~0u }, { 0x20120, 0xf9fdffff, ~0u },
    { 0x20124, 0xaec6dcee, ~0u }, { 0x20128, 0x415c7595, ~0u },
    { 0x2012c, 0x00061528, ~0u }, { 0x20130, 0xff, 0xffff },
    { 0x20144, 0x0, 0x1 }, { 0x20148, 0x0, ~0u }, { 0x2014c, 0x0, 0x1 },
    { 0x20150, 0xffff0000, 0x0 }, { 0x20154, 0xf3ec0000, 0x0 },
    { 0x20160, 0x0, 0x1 }, { 0x20164, 0x0, 0x1 }, { 0x20168, 0x0, 0x1ff },
    { 0x2016c, 0x0, 0x1 }, { 0x20170, 0x009c8500, 0x0 },
    { 0x20174, 0x000416c8, 0x0 }, { 0x20178, 0x0, ~0u },
    { 0x2017c, 0x0, ~0u }, { 0x20180, 0x0, ~0u }, { 0x20184, 0x0, ~0u },
    { 0x20188, 0x0, ~0u }, { 0x2018c, 0x0, ~0u }, { 0x20190, 0x0, ~0u },
    { 0x20194, 0x0, ~0u }, { 0x20198, 0x0, ~0u }, { 0x2019c, 0x0, ~0u },
    { 0x201a0, 0x0, 0xffffffef }, { 0x201a4, 0x0, ~0u },
    { 0x201a8, 0x0, ~0u }, { 0x201ac, 0x0, ~0u }, { 0x201b0, 0x0, ~0u },
    { 0x201b4, 0x0, ~0u }, { 0x201b8, 0x0, ~0u }, { 0x201bc, 0x0, ~0u },
    { 0x20200, 0x3ff, 0x03ff03ff }, { 0x20204, 0x3ff, 0x03ff03ff },
    { 0x20208, 0x3ff, 0x03ff03ff }, { 0x2020c, 0x3ff, 0x03ff03ff },
    { 0x20210, 0x3ff, 0x03ff03ff }, { 0x20214, 0x3ff, 0x03ff03ff },
    { 0x20218, 0x04000400, 0x07ff07ff },
    { 0x2021c, 0x04000400, 0x07ff07ff },
    { 0x20220, 0x04000400, 0x07ff07ff }, { 0x20224, 0x400, 0x3fff3fff },
    { 0x20228, 0x0, 0x3fff3fff }, { 0x2022c, 0x400, 0x3fff3fff },
    { 0x20230, 0x0, 0x3fff3fff }, { 0x20234, 0x400, 0x3fff },
    { 0x20254, 0x00010000, 0x7fff0001 },
    { 0x20258, 0x00010400, 0x7fff7fff },
    { 0x2025c, 0x03ff0000, 0x03ff03ff },
    { 0x20260, 0x03ff0000, 0x03ff03ff }, { 0x20264, 0x0, 0x1fff0001 },
    { 0x20268, 0x00210001, 0x03ff03ff },
    { 0x2026c, 0x04000400, 0x1fff1fff }, { 0x20270, 0x00808000, ~0u },
    { 0x202a0, 0x400, 0x3fff3fff }, { 0x202a4, 0x0400064d, 0x3fff3fff },
    { 0x202a8, 0x3e213f40, 0x3fff3fff },
    { 0x202ac, 0x076c0400, 0x3fff3fff }, { 0x202b0, 0x0, 0x3fff },
    { 0x202b4, 0x8000, ~0u }, { 0x202b8, 0xff00ff00, ~0u },
    { 0x202bc, 0xff00ff00, ~0u }, { 0x202c0, 0x0, ~0u },
    { 0x202c4, 0x0, ~0u }, { 0x202c8, 0x0, 0xffff00ff },
    { 0x202cc, 0x0, ~0u }, { 0x202d0, 0x00ff00ff, 0x11ff11ff },
    { 0x202d4, 0xff, 0x000311ff }, { 0x202d8, 0xff, ~0u },
    { 0x202dc, 0x00ff00ff, ~0u }, { 0x202e0, 0xff, ~0u },
    { 0x202e4, 0xff, ~0u }, { 0x20300, 0x01e00280, ~0u },
    { 0x20304, 0x40004000, ~0u }, { 0x20308, 0x0, 0x01001111 },
    { 0x2030c, 0x0, 0x03ff03ff }, { 0x20310, 0x8080, ~0u },
    { 0x20314, 0x0, 0x1 }, { 0x20330, 0x8123d9b5, 0x0 },
    { 0x20334, 0x819dfa2b, 0x0 }, { 0x20338, 0x83de0a56, 0x0 },
    { 0x2033c, 0x812fec4f, 0x0 }, { 0x20380, 0x0, 0x33 },
    { 0x30000, 0x0, 0x00011111 }, { 0x30010, 0x04380780, ~0u },
    { 0x30020, 0x04650898, ~0u }, { 0x30024, 0x002d0001, ~0u },
    { 0x30028, 0x00060001, ~0u }, { 0x3002c, 0x002d0001, ~0u },
    { 0x30030, 0x00060001, ~0u }, { 0x30034, 0x084100c1, ~0u },
    { 0x30038, 0x0462002a, ~0u }, { 0x3003c, 0x0, 0x00111111 },
    { 0x30040, 0x76c, 0xfff }, { 0x30044, 0x3025, 0x71ff },
    { 0x30050, 0x02dc00da, 0x3fff3fff },
    { 0x30054, 0x3f8b004a, 0x3fff3fff },
    { 0x30058, 0x02003e75, 0x3fff3fff },
    { 0x3005c, 0x3e2f0200, 0x3fff3fff }, { 0x30060, 0x3fd1, 0x3fff },
    { 0x30064, 0x80000000, ~0u }, { 0x30068, 0xff00ff00, ~0u },
    { 0x30080, 0x0, 0xff }, { 0x30084, 0x0, 0x3 }, { 0x30090, 0x1, 0x1 },
    { 0x300a0, 0x0, 0x111 }, { 0x300a4, 0x210, 0x333 },
    { 0x300ac, 0x210, 0x333 }, { 0x300b0, 0x0, 0x00ffffff },
    { 0x300b4, 0x0, 0x7 }, { 0x30100, 0x05dc0500, 0x0fff0fff },
    { 0x30104, 0x708, 0xfff }, { 0x30110, 0x03c00010, 0x0fff0011 },
    { 0x30120, 0x0, ~0u }, { 0x30124, 0x0, ~0u }, { 0x30128, 0x0, ~0u },
    { 0x3012c, 0x0, ~0u }, { 0x60000, 0x0, 0x1f }, { 0x60020, 0x0, ~0u },
    { 0x6002c, 0x0, ~0u }, { 0x60030, 0x0, ~0u }, { 0x6003c, 0x0, ~0u },
    { 0x60040, 0x0, ~0u }, { 0x6004c, 0x0, ~0u }, { 0x60050, 0x0, ~0u },
    { 0x6005c, 0x0, ~0u }, { 0x60060, 0x0, ~0u }, { 0x6006c, 0x0, ~0u },
};

/* The bits of a window's words (0x20 apart) that keep a write */
static uint32_t vde_win_keep(uint32_t off)
{
    switch (off / 4 % 8) {
    case 3:
    case 5:
        return 0xffff;
    case 6:
    case 7:
        return 0;
    default:
        return ~0u;
    }
}

/* What the top block's words from 0x60 on (windows, V1, M and G) keep */
static uint32_t vde_top_keep(uint32_t off)
{
    if (off < 0x80 || (off >= 0x8c && off < 0xf0)) {
        return 0;
    } else if (off >= 0xf0 && off < 0x570) {
        return vde_win_keep(off - 0xf0);
    } else if (off == 0x580) {
        return 7;
    } else if (off >= 0x590 && off < 0x5d0) {
        return vde_win_keep(off - 0x590);
    } else if (off == 0x5e0) {
        return 0x111f;
    } else if (off >= 0x5e4 && off < 0x5f4) {
        return off == 0x5e8 ? 0xffff : ~0u;
    } else if (off == 0x624) {
        return 0x1f;
    } else if (off >= 0x62c && off < 0x644) {
        return off == 0x638 ? 0xfdbcffff : ~0u;
    } else if (off >= 0x570 && off < 0x700) {
        return 0;
    }
    return ~0u;
}

/*
 * The bits a write to off keeps. Where an A1N was swept, a word no table
 * entry lists reads 0 and keeps nothing; elsewhere it keeps all 32 bits
 */
static uint32_t vde_keep(uint32_t off)
{
    for (int i = 0; i < ARRAY_SIZE(vde_regs); i++) {
        if (vde_regs[i].off == off) {
            return vde_regs[i].keep;
        }
    }
    if (off >= 0x60 && off < 0x700) {
        return vde_top_keep(off);
    }
    if ((off >= 0x10000 && off < 0x10300) ||
        (off >= 0x20000 && off < 0x20400) ||
        (off >= 0x30000 && off < 0x30140) ||
        (off >= 0x60000 && off < 0x60080)) {
        return 0;
    }
    return ~0u;
}

static bool vde_gated(IngenicA1VdeState *s)
{
    return s->cpm && (s->cpm->regs[V_GATE_REG / 4] & V_GATE_VDE);
}

static uint32_t vde_reg(IngenicA1VdeState *s, uint32_t off)
{
    return s->regs[off / 4];
}

/* A layer's or the mixer's register as the last latch left it */
static uint32_t *vde_live(IngenicA1VdeState *s, uint32_t off)
{
    return off < V_MIXER ? &s->live_top[off / 4] :
                           &s->live_mixer[(off - V_MIXER) / 4];
}

static bool vde_latched(uint32_t off)
{
    return (off >= V_MODULE_EN && off < sizeof_field(IngenicA1VdeState,
                                                     live_top)) ||
           (off >= V_MIXER && off < V_MIXER +
            sizeof_field(IngenicA1VdeState, live_mixer));
}

/* The bits of SET1:SET0 any of which latches a register */
static uint64_t vde_group(uint32_t off)
{
    if (off >= V_V0_WIN && off < V_V0_WIN + 36 * 0x20) {
        return 1ull << (SHADOW_V0_LOW + (off - V_V0_WIN) / 0x20);
    } else if (off >= V_V1_WIN && off < V_V1_WIN + 2 * 0x20) {
        return SHADOW_V1((off - V_V1_WIN) / 0x20);
    }
    return SHADOW_OTHER;
}

/* Take over the registers of the groups */
static void vde_latch(IngenicA1VdeState *s, uint64_t groups)
{
    if (!groups) {
        return;
    }
    for (uint32_t off = V_MODULE_EN; off < sizeof(s->live_top); off += 4) {
        if (groups & vde_group(off)) {
            *vde_live(s, off) = vde_reg(s, off);
        }
    }
    if (groups & SHADOW_OTHER) {
        memcpy(s->live_mixer, &s->regs[V_MIXER / 4], sizeof(s->live_mixer));
    }
}

static void vde_update_irq(IngenicA1VdeState *s)
{
    bool on = false;

    for (int n = 0; n < INGENIC_A1_VDE_INTP; n++) {
        on |= !!(s->intp[n] & vde_reg(s, V_INTP_EN(n)));
    }
    qemu_set_irq(s->irq, on);
}

static bool vde_running(IngenicA1VdeState *s)
{
    return (vde_reg(s, V_MODULE_EN) & 1) &&
           (vde_reg(s, V_DSC_ENABLE) & 0x111) && vde_reg(s, V_DSC_SIZE);
}

static int64_t vde_frame_ns(IngenicA1VdeState *s)
{
    uint32_t total = vde_reg(s, V_DSC_TOTAL);
    uint32_t hz = s->refresh_hz ? s->refresh_hz : 60;

    if (!s->refresh_hz) {
        for (int i = 0; i < ARRAY_SIZE(vde_modes); i++) {
            if (vde_modes[i].h == (total & 0xffff) &&
                vde_modes[i].v == total >> 16) {
                hz = vde_modes[i].hz;
                break;
            }
        }
    }
    return NANOSECONDS_PER_SECOND / hz;
}

/*
 * The next frame is due one period after the one that was due, not after
 * the moment its timer ran: on a loaded host the callbacks run milliseconds
 * late, and counting from them slows the frame rate (49 Hz for a 60 Hz mode
 * with four busy host cores). A frame more than a period late is dropped.
 */
static void vde_arm_early(IngenicA1VdeState *s, int64_t now)
{
    int64_t cap = s->frame_ns / 8;

    timer_mod(s->mixer, MAX(s->frame_due - MIN(MIXER_LEAD_NS, cap), now));
    timer_mod(s->early, MAX(s->frame_due - MIN(EARLY_LEAD_NS, cap), now));
}

static void vde_arm(IngenicA1VdeState *s, int64_t now, int64_t due)
{
    s->frame_ns = vde_frame_ns(s);
    due += s->frame_ns;
    if (due <= now) {
        due = now + s->frame_ns;
    }
    s->frame_due = due;
    timer_mod(s->frame, due);
    vde_arm_early(s, now);
}

/* The late events: vde_st lines of the timing after the frame's end */
static int64_t vde_late_ns(IngenicA1VdeState *s)
{
    uint32_t vtotal = vde_reg(s, V_DSC_TOTAL) >> 16;
    uint32_t st = vde_reg(s, V_DSC_VDE) & 0xffff;

    if (!vtotal) {
        return 0;
    }
    return MIN((int64_t)st * s->frame_ns / vtotal, s->frame_ns / 4);
}

/* A status bit sets only where its enable is set when the event comes */
static void vde_raise(IngenicA1VdeState *s, int n, uint32_t bits)
{
    s->intp[n] |= bits & vde_reg(s, V_INTP_EN(n));
    vde_update_irq(s);
}

/* The zoom is on and its crop is smaller than an eighth of the screen */
static bool vde_zoom_stalls(IngenicA1VdeState *s)
{
    uint32_t screen = vde_reg(s, V_DSC_SIZE);
    uint32_t crop = *vde_live(s, V_CROP_SIZE);

    return (*vde_live(s, V_MIXER_EN) & MIXER_ZOOM) &&
           ((crop & 0xffff) * ZOOM_MAX < (screen & 0xffff) ||
            (crop >> 16) * ZOOM_MAX < screen >> 16);
}

static void vde_frame_end(void *opaque)
{
    IngenicA1VdeState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->stalled) {
        vde_latch(s, vde_reg(s, V_SHADOW0) |
                     (uint64_t)vde_reg(s, V_SHADOW1) << 32);
        s->regs[V_SHADOW0 / 4] = 0;
        s->regs[V_SHADOW1 / 4] = 0;
        s->stalled = vde_zoom_stalls(s);
        if (s->stalled) {
            qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vde: a zoom of V0 by "
                          "more than %d: the engine stands still\n", ZOOM_MAX);
        }
    } else {
        vde_raise(s, 1, INT1_UNDERFLOW);
    }
    vde_raise(s, 0, INT0_FRAME_END);
    timer_mod(s->late, MAX(s->frame_due + vde_late_ns(s), now));
    if (vde_running(s)) {
        vde_arm(s, now, s->frame_due);
    }
}

static void vde_mixer(void *opaque)
{
    IngenicA1VdeState *s = opaque;

    if (!s->stalled) {
        vde_raise(s, 0, INT0_MIXER_DONE);
    }
}

static void vde_early(void *opaque)
{
    IngenicA1VdeState *s = opaque;

    if (!s->stalled) {
        vde_raise(s, 0, INT0_EARLY);
    }
}

/* The half-frame timer of the first stream version: never armed now */
static void vde_half_unused(void *opaque)
{
}

static void vde_late(void *opaque)
{
    vde_raise(opaque, 0, INT0_LATE);
}

/* Start or stop the frames after a register changed */
static void vde_sched(IngenicA1VdeState *s)
{
    if (vde_running(s)) {
        if (!timer_pending(s->frame)) {
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

            vde_arm(s, now, now);
        }
    } else {
        vde_latch(s, ~0ull);
        timer_del(s->frame);
        timer_del(s->mixer);
        timer_del(s->early);
        timer_del(s->late);
    }
}

/*
 * A word of a zoom table: two taps, the lower first. The part takes none
 * with the module off (a driver that wrote them so saw the engine stall).
 */
static void vde_zoom_ram(IngenicA1VdeState *s, int axis, uint32_t v)
{
    if (!(vde_reg(s, V_MODULE_EN) & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vde: zoom table written "
                      "with the module off\n");
        return;
    }
    if (v & ZOOM_RAM_FIRST) {
        s->zoom_at[axis] = 0;
    } else if (s->zoom_at[axis] < INGENIC_A1_VDE_ZOOM_WORDS) {
        s->zoom_ram[axis][s->zoom_at[axis]++] = v;
    }
}

static uint64_t vde_read4(void *opaque, hwaddr off)
{
    IngenicA1VdeState *s = opaque;

    if (vde_gated(s) || off == V_RST) {
        return 0;
    }
    if (off == V_STOP_STATE) {
        return 1;
    }
    if (off >= 0x60028 && off <= 0x60068 && (off & 0xf) == 8) {
        return s->intp[(off - 0x60028) / 0x10];
    }
    if (off == V_LAYER_EN || off == V_MIXER_EN ||
        (vde_latched(off) && vde_group(off) != SHADOW_OTHER)) {
        return *vde_live(s, off);
    }
    return s->regs[off / 4];
}

static void vde_write4(void *opaque, hwaddr off, uint64_t v)
{
    IngenicA1VdeState *s = opaque;

    trace_ingenic_a1_vde_write(off, v);
    if (vde_gated(s)) {
        return;
    }
    if (off == V_RST) {
        if (v & 1) {
            s->regs[V_STOP_ON / 4] = 0;
            s->regs[V_DSC_ENABLE / 4] = 0;
            vde_sched(s);
        }
        return;
    }
    if (off >= 0x60024 && off <= 0x60064 && (off & 0xf) == 4) {
        s->intp[(off - 0x60024) / 0x10] &= ~v;
        vde_update_irq(s);
        return;
    }
    if (off == V_VERSION || off == V_STOP_STATE ||
        (off >= 0x60028 && (off & 0xf) == 8 && off <= 0x60068) ||
        (off >= V_MIRROR && off < V_MIRROR_END)) {
        return;
    }
    if (off == V_LAYER_EN && !(vde_reg(s, V_MODULE_EN) & 1)) {
        return;
    }
    if (off == V_ZOOM_RAM_V || off == V_ZOOM_RAM_H) {
        vde_zoom_ram(s, off == V_ZOOM_RAM_H, v);
        return;
    }
    v &= vde_keep(off);
    if (!vde_keep(off)) {
        return;
    }
    if (off == V_SHADOW0 || off == V_SHADOW1) {
        /* Requests only add; a frame's end or the module's start clears */
        s->regs[off / 4] |= v;
        return;
    }
    if (off == V_MODULE_EN && (v & 1) && !(vde_reg(s, V_MODULE_EN) & 1)) {
        s->regs[V_SHADOW0 / 4] = 0;
        s->regs[V_SHADOW1 / 4] = 0;
    }
    s->regs[off / 4] = v;
    if (vde_latched(off) && !vde_running(s)) {
        /* no frame's end to wait for */
        *vde_live(s, off) = v;
    }
    if (off == V_MODULE_EN || off == V_DSC_ENABLE || off == V_DSC_SIZE ||
        off == V_DSC_TOTAL) {
        vde_sched(s);
    } else if (off >= 0x60020 && off < 0x60070) {
        vde_update_irq(s);
    }
}

/* The driver stores words at odd addresses, which the CPU splits */
static uint64_t vde_read(void *opaque, hwaddr off, unsigned size)
{
    return extract32(vde_read4(opaque, off & ~3), (off & 3) * 8, size * 8);
}

static void vde_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    if (size < 4) {
        v = deposit32(vde_read4(opaque, off & ~3), (off & 3) * 8, size * 8, v);
    }
    vde_write4(opaque, off & ~3, v);
}

static const MemoryRegionOps vde_ops = {
    .read = vde_read,
    .write = vde_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- composing ---- */

typedef struct VdeCsc {
    int32_t m[9];
    int yoff, coff;
} VdeCsc;

static void vde_load_csc(IngenicA1VdeState *s, VdeCsc *c)
{
    for (int i = 0; i < 9; i++) {
        uint32_t r = *vde_live(s, V_CSC + (i / 2) * 4);

        c->m[i] = sextract32(i & 1 ? r >> 16 : r, 0, 14);
    }
    c->yoff = *vde_live(s, V_CSC_OFFSET) & 0xff;
    c->coff = *vde_live(s, V_CSC_OFFSET) >> 8 & 0xff;
}

static uint32_t vde_yuv(const VdeCsc *c, int y, int u, int v)
{
    int32_t yy = y - c->yoff, uu = u - c->coff, vv = v - c->coff;
    int32_t rgb[3];

    for (int k = 0; k < 3; k++) {
        rgb[k] = (c->m[k * 3] * yy + c->m[k * 3 + 1] * uu +
                  c->m[k * 3 + 2] * vv) >> 10;
        rgb[k] = MIN(MAX(rgb[k], 0), 255);
    }
    return rgb[0] << 16 | rgb[1] << 8 | rgb[2];
}

/* The pixels [from, to) of an NV12 row as RGB: a pair shares its chroma */
static void vde_yuv_row(const VdeCsc *c, const uint8_t *yl, const uint8_t *uvl,
                        bool swap, int from, int to, uint32_t *d)
{
    int32_t part[3] = { 0 };

    for (int i = from; i < to; i++) {
        int32_t yy = yl[i] - c->yoff;
        uint32_t rgb = 0;

        if (i == from || !(i & 1)) {
            int32_t uu = uvl[(i & ~1) + swap] - c->coff;
            int32_t vv = uvl[(i & ~1) + !swap] - c->coff;

            for (int k = 0; k < 3; k++) {
                part[k] = c->m[k * 3 + 1] * uu + c->m[k * 3 + 2] * vv;
            }
        }
        for (int k = 0; k < 3; k++) {
            int32_t v = (c->m[k * 3] * yy + part[k]) >> 10;

            rgb = rgb << 8 | MIN(MAX(v, 0), 255);
        }
        d[i] = rgb;
    }
}

/* A window of a video layer: its place, its size and where its picture is */
typedef struct VdeWindow {
    int x, y, w, h;
    uint32_t ya, ys, uva, uvs;
} VdeWindow;

/*
 * A window's rows onto dst, w x h pixels, in the columns x0 to x1 and the
 * rows y0 to y1: as RGB by the matrix c, or with none as V, U and Y in bits
 * 23:16, 15:8 and 7:0
 */
static void vde_video_window(const VdeCsc *c, uint32_t fmt,
                             const VdeWindow *win, uint32_t *dst, int stride,
                             int x0, int y0, int x1, int y1)
{
    /* NV12 0, NV16 1, NV21 4, NV61 5: bit 2 swaps U and V, bit 0 is 4:2:2 */
    bool swap = fmt & 4;
    int vshift = fmt & 1 ? 0 : 1;
    int left = MAX(x0, win->x), right = MIN(x1, win->x + win->w);
    int first = MAX(y0, win->y), last = MIN(y1, win->y + win->h);
    int len = ROUND_UP(right - win->x, 2);
    g_autofree uint8_t *yl = NULL, *uvl = NULL;

    if (!win->ya || !win->uva || left >= right || first >= last) {
        return;
    }
    yl = g_malloc(len);
    uvl = g_malloc(len);
    for (int y = first; y < last; y++) {
        uint32_t *d = dst + (size_t)y * stride;
        int j = y - win->y;

        dma_memory_read(&address_space_memory, (win->ya & 0x1fffffff) +
                        (hwaddr)j * win->ys, yl, len, MEMTXATTRS_UNSPECIFIED);
        dma_memory_read(&address_space_memory, (win->uva & 0x1fffffff) +
                        (hwaddr)(j >> vshift) * win->uvs, uvl, len,
                        MEMTXATTRS_UNSPECIFIED);
        if (c) {
            vde_yuv_row(c, yl, uvl, swap, left - win->x, right - win->x,
                        d + win->x);
            continue;
        }
        for (int x = left; x < right; x++) {
            int i = x - win->x;

            d[x] = uvl[(i & ~1) + !swap] << 16 | uvl[(i & ~1) + swap] << 8 |
                   yl[i];
        }
    }
}

/*
 * Under one driver an A1N showed nothing of V0, the zoom off, until 0x20014
 * was the screen's size and 0x2000c that in 0x50. The vendor's driver never
 * writes 0x2000c and 0x20014: they read 640x480 on an A1N with V0 on at
 * 1920x1080, and its video shows. What else decides is not known, so this
 * is only for v0-size-check.
 */
static bool vde_v0_sizes_fit(IngenicA1VdeState *s)
{
    return *vde_live(s, V_ZOOM_SIZE) == vde_reg(s, V_DSC_SIZE) &&
           *vde_live(s, V_V0_SIZE) == *vde_live(s, V_CROP_SIZE);
}

static void vde_v0_windows(IngenicA1VdeState *s, const VdeCsc *c,
                           uint32_t *dst, int stride, int w, int h)
{
    uint32_t ax = *vde_live(s, V_V0_AREA_X), ay = *vde_live(s, V_V0_AREA_Y);

    for (int k = 0; k < 36; k++) {
        const uint32_t *r = vde_live(s, V_V0_WIN + k * 0x20);
        VdeWindow win = {
            .x = r[0] & 0xffff, .y = r[0] >> 16,
            .w = r[1] & 0xffff, .h = r[1] >> 16,
            .ya = r[2], .ys = r[3], .uva = r[4], .uvs = r[5],
        };

        vde_video_window(c, *vde_live(s, V_V0_FMT), &win, dst, stride,
                         ax & 0xffff, ay & 0xffff, MIN(ax >> 16, w),
                         MIN(ay >> 16, h));
    }
}

/* A tap of the zoom's table for a position up to half a pixel */
static int vde_tap(const uint32_t *ram, unsigned pos, unsigned k)
{
    return sextract32(ram[pos * 2 + k / 2], 16 * (k & 1), 13);
}

/* For each of n outputs the four pixels it takes, of n_in, and their taps */
static void vde_zoom_taps(const uint32_t *ram, uint32_t step, int n, int n_in,
                          int32_t (*at)[4], int32_t (*tap)[4])
{
    for (int o = 0; o < n; o++) {
        uint32_t pos = step * o, i = pos >> 14;
        unsigned row = ((pos & 0x3fff) + 16) >> 5;
        bool turned = row > 256;

        for (int k = 0; k < 4; k++) {
            at[o][k] = MIN(MAX((int)i - 1 + k, 0), n_in - 1);
            tap[o][k] = turned ? vde_tap(ram, 512 - row, 3 - k) :
                                 vde_tap(ram, row, k);
        }
    }
}

static inline uint32_t vde_zoom_sum(const uint32_t p[4], const int32_t tap[4])
{
    uint32_t r = 0;

    for (int sh = 0; sh < 24; sh += 8) {
        int v = 1024;

        for (int k = 0; k < 4; k++) {
            v += tap[k] * (int)(p[k] >> sh & 0xff);
        }
        r |= MIN(MAX(v >> 11, 0), 255) << sh;
    }
    return r;
}

/* V0's canvas, its crop and the zoom of that to the w x h of the screen */
static void vde_v0_zoom(IngenicA1VdeState *s, const VdeCsc *c, uint32_t bg,
                        uint32_t *out, int stride, int w, int h)
{
    uint32_t crop = *vde_live(s, V_CROP_SIZE);
    uint32_t start = *vde_live(s, V_CROP_START);
    uint32_t ratio = *vde_live(s, V_ZOOM_RATIO);
    int cw = crop & 0xffff, ch = crop >> 16;
    int cx = start & 0xffff, cy = start >> 16;
    g_autofree uint32_t *canvas = NULL, *row = NULL;
    g_autofree int32_t (*ax)[4] = NULL, (*tx)[4] = NULL;
    g_autofree int32_t (*ay)[4] = NULL, (*ty)[4] = NULL;

    /* larger than the screen it does not go down; not the layer's: nothing */
    if (!cw || !ch || cw > w || ch > h || *vde_live(s, V_V0_SIZE) != crop ||
        *vde_live(s, V_ZOOM_SIZE) != vde_reg(s, V_DSC_SIZE) ||
        cx + cw > w || cy + ch > h) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vde: zoom of V0 from "
                      "0x%08x at 0x%08x, layer 0x%08x\n", crop, start,
                      *vde_live(s, V_V0_SIZE));
        return;
    }
    canvas = g_new(uint32_t, (size_t)w * h);
    for (int i = 0; i < w * h; i++) {
        canvas[i] = bg;
    }
    vde_v0_windows(s, NULL, canvas, w, w, h);
    row = g_new(uint32_t, cw);
    ax = g_malloc_n(w, sizeof(*ax));
    tx = g_malloc_n(w, sizeof(*tx));
    ay = g_malloc_n(h, sizeof(*ay));
    ty = g_malloc_n(h, sizeof(*ty));
    vde_zoom_taps(s->zoom_ram[0], ratio & 0xffff, h, ch, ay, ty);
    vde_zoom_taps(s->zoom_ram[1], ratio >> 16, w, cw, ax, tx);
    for (int y = 0; y < h; y++) {
        const uint32_t *l[4];
        uint32_t *d = out + (size_t)y * stride;

        for (int k = 0; k < 4; k++) {
            l[k] = canvas + (size_t)(cy + ay[y][k]) * w + cx;
        }
        for (int x = 0; x < cw; x++) {
            const uint32_t p[4] = { l[0][x], l[1][x], l[2][x], l[3][x] };

            row[x] = vde_zoom_sum(p, ty[y]);
        }
        for (int x = 0; x < w; x++) {
            const uint32_t p[4] = { row[ax[x][0]], row[ax[x][1]],
                                    row[ax[x][2]], row[ax[x][3]] };
            uint32_t v = vde_zoom_sum(p, tx[x]);

            d[x] = vde_yuv(c, v & 0xff, v >> 8 & 0xff, v >> 16);
        }
    }
}

/* How a G or M format holds a pixel: A, R, G and B */
typedef struct VdeFormat {
    unsigned bytes;
    uint8_t shift[4], bits[4];
} VdeFormat;

static void vde_format(uint32_t fmt, VdeFormat *f)
{
    static const uint8_t shifts[3][4] = {
        { 24, 16, 8, 0 }, { 15, 10, 5, 0 }, { 11, 6, 1, 0 },
    };
    const char *names = vde_argb8888[fmt % 12];
    unsigned kind = fmt < 12 ? 0 : fmt < 18 ? 1 : 2;

    f->bytes = kind ? 2 : 4;
    for (int k = 0; k < 4; k++) {
        int c = strchr("ARGB", names[k]) - "ARGB";

        f->shift[c] = shifts[kind][k];
        f->bits[c] = !kind ? 8 : c ? 5 : 1;
    }
}

/* The alpha and colour key registers of G (0) and M (1) */
typedef struct VdeKey {
    /* A, R, G and B: a pixel's value under the mask is from lo to hi */
    uint8_t lo[4], hi[4], mask[4];
    bool on;                    /* some pixel can match */
    unsigned mode;
    uint8_t galpha, a0, a1;
} VdeKey;

static void vde_load_key(IngenicA1VdeState *s, int layer, VdeKey *k)
{
    static const uint32_t para[2][5] = {
        { 0x202c0, 0x202c4, 0x202d0, 0x202d4, 0x202d8 },
        { 0x202c8, 0x202cc, 0x202dc, 0x202e0, 0x202e4 },
    };
    uint32_t alpha = *vde_live(s, 0x202bc), p[5];

    for (int i = 0; i < 5; i++) {
        p[i] = *vde_live(s, para[layer][i]);
    }
    k->lo[0] = p[4] >> 8;
    k->hi[0] = p[4] >> 16;
    k->mask[0] = p[4];
    k->lo[1] = p[0] >> 16;
    k->hi[1] = p[0] >> 24;
    k->mask[1] = p[2] >> 16;
    k->lo[2] = p[1];
    k->hi[2] = p[1] >> 8;
    k->mask[2] = p[2];
    k->lo[3] = p[1] >> 16;
    k->hi[3] = p[1] >> 24;
    k->mask[3] = p[3];
    k->on = true;
    for (int c = 0; c < 4; c++) {
        /* no value under the mask is as large as the least key */
        k->on &= k->lo[c] <= k->hi[c] && k->lo[c] <= k->mask[c];
    }
    k->mode = p[3] >> 16 & 3;
    k->galpha = layer ? p[0] : p[0] >> 8;
    k->a0 = alpha >> (layer ? 16 : 0);
    k->a1 = alpha >> (layer ? 24 : 8);
}

static bool vde_keyed(const VdeKey *k, const uint8_t px[4])
{
    for (int c = 0; c < 4; c++) {
        uint8_t v = px[c] & k->mask[c];

        if (v < k->lo[c] || v > k->hi[c]) {
            return false;
        }
    }
    return true;
}

/* Every pixel shows as it is, and nothing below it */
static bool vde_opaque(const VdeKey *k)
{
    return !k->on && (k->mode == 3 || (k->mode != 1 && !k->galpha));
}

static void vde_blend(const VdeKey *k, uint32_t fmt, uint32_t addr,
                      uint32_t stride, int x0, int y0, int ww, int wh,
                      uint32_t *dst, int w, int h, int dstride)
{
    g_autofree uint8_t *line = NULL;
    bool opaque = vde_opaque(k);
    VdeFormat f;

    if (!addr || fmt >= 24 || x0 >= w || y0 >= h) {
        return;
    }
    vde_format(fmt, &f);
    ww = MIN(ww, w - x0);
    wh = MIN(wh, h - y0);
    line = g_malloc((size_t)ww * f.bytes);
    for (int j = 0; j < wh; j++) {
        uint32_t *d = dst + (size_t)(y0 + j) * dstride + x0;

        dma_memory_read(&address_space_memory, (addr & 0x1fffffff) +
                        (hwaddr)j * stride, line, (size_t)ww * f.bytes,
                        MEMTXATTRS_UNSPECIFIED);
        if (opaque && fmt == 0) {
            for (int i = 0; i < ww; i++) {
                d[i] = ldl_le_p(line + i * 4) & 0xffffff;
            }
            continue;
        }
        for (int i = 0; i < ww; i++) {
            uint32_t v = f.bytes == 4 ? ldl_le_p(line + i * 4) :
                                        lduw_le_p(line + i * 2);
            uint8_t px[4];
            uint32_t rgb = 0;
            unsigned a;

            for (int c = 0; c < 4; c++) {
                unsigned n = v >> f.shift[c] & ((1u << f.bits[c]) - 1);

                px[c] = f.bits[c] == 8 ? n : f.bits[c] == 5 ? n << 3 | n >> 2 :
                        n ? k->a1 : k->a0;
            }
            rgb = px[1] << 16 | px[2] << 8 | px[3];
            if (opaque) {
                d[i] = rgb;
                continue;
            }
            if (k->on && vde_keyed(k, px)) {
                continue;
            }
            a = k->mode == 0 ? k->galpha : k->mode == 1 ? px[0] :
                k->mode == 2 ? (px[0] * k->galpha + 127) / 255 : 0;
            if (!a) {
                d[i] = rgb;
            } else if (a < 255) {
                uint32_t below = d[i], r = 0;

                for (int sh = 0; sh < 24; sh += 8) {
                    r |= (((rgb >> sh & 255) * (255 - a) +
                           (below >> sh & 255) * a + 127) / 255) << sh;
                }
                d[i] = r;
            }
        }
    }
}

static bool vde_gfx_update(void *opaque)
{
    IngenicA1VdeState *s = opaque;
    uint32_t size = vde_reg(s, V_DSC_SIZE);
    int w = size & 0xffff, h = size >> 16;
    uint32_t layers = *vde_live(s, V_LAYER_EN);
    uint32_t bg = *vde_live(s, V_BG0);
    DisplaySurface *ds;
    uint32_t *out;
    int stride;
    VdeCsc csc;
    VdeKey g;

    /* a stalled engine makes no new picture; an A1N goes up to 3840x2160 */
    if (!w || !h || w > VDE_MAX_DIM || h > VDE_MAX_DIM || s->stalled ||
        !(vde_reg(s, V_MODULE_EN) & 1) ||
        !(vde_reg(s, V_DSC_ENABLE) & 0x111)) {
        return true;
    }
    ds = qemu_console_surface(s->con);
    if (!ds || surface_width(ds) != w || surface_height(ds) != h) {
        qemu_console_resize(s->con, w, h);
        ds = qemu_console_surface(s->con);
    }
    if (surface_bits_per_pixel(ds) != 32) {
        return true;
    }
    out = surface_data(ds);
    stride = surface_stride(ds) / 4;
    vde_load_key(s, 0, &g);
    if ((layers & LAYER_G) && vde_opaque(&g) && *vde_live(s, V_G_ADDR)) {
        /* G covers all below it */
        layers &= ~(LAYER_V0 | LAYER_V1);
    } else {
        uint32_t rgb;

        vde_load_csc(s, &csc);
        rgb = vde_yuv(&csc, bg & 0xff, bg >> 8 & 0xff, bg >> 16 & 0xff);
        for (int i = 0; i < w * h; i++) {
            out[i] = rgb;
        }
    }
    if (layers & LAYER_V0) {
        if (*vde_live(s, V_MIXER_EN) & MIXER_ZOOM) {
            vde_v0_zoom(s, &csc, bg & 0xffffff, out, stride, w, h);
        } else if (!s->v0_size_check || vde_v0_sizes_fit(s)) {
            vde_v0_windows(s, &csc, out, stride, w, h);
        }
    }
    if (layers & LAYER_V1) {
        for (int k = 0; k < 2; k++) {
            const uint32_t *r = vde_live(s, V_V1_WIN + k * 0x20);
            VdeWindow win = {
                .x = r[1] & 0xffff, .y = r[1] >> 16,
                .w = r[0] & 0xffff, .h = r[0] >> 16,
                .ya = r[2], .ys = r[3], .uva = r[4], .uvs = r[5],
            };

            vde_video_window(&csc, *vde_live(s, V_V1_FMT), &win, out, stride,
                             0, 0, w, h);
        }
    }
    if (layers & LAYER_G) {
        vde_blend(&g, *vde_live(s, V_G_FMT), *vde_live(s, V_G_ADDR),
                  *vde_live(s, V_G_STRIDE), 0, 0, w, h, out, w, h, stride);
    }
    if (layers & LAYER_M) {
        uint32_t pos = *vde_live(s, 0x5ec), msize = *vde_live(s, 0x5f0);
        VdeKey m;

        vde_load_key(s, 1, &m);
        vde_blend(&m, *vde_live(s, V_M_FMT), *vde_live(s, 0x5e4) & ~7,
                  *vde_live(s, 0x5e8), pos & 0xffff, pos >> 16,
                  msize & 0xffff, msize >> 16, out, w, h, stride);
    }
    qemu_console_update(s->con, 0, 0, w, h);
    return true;
}

static const GraphicHwOps vde_gfx_ops = {
    .gfx_update = vde_gfx_update,
};

static void vde_reset_hold(Object *obj, ResetType type)
{
    IngenicA1VdeState *s = INGENIC_A1_VDE(obj);

    timer_del(s->frame);
    timer_del(s->mixer);
    timer_del(s->early);
    timer_del(s->late);
    timer_del(s->half);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->intp, 0, sizeof(s->intp));
    memset(s->zoom_ram, 0, sizeof(s->zoom_ram));
    memset(s->zoom_at, 0, sizeof(s->zoom_at));
    s->stalled = false;
    for (int i = 0; i < ARRAY_SIZE(vde_regs); i++) {
        s->regs[vde_regs[i].off / 4] = vde_regs[i].val;
    }
    vde_latch(s, ~0ull);
    vde_update_irq(s);
}

static void vde_realize(DeviceState *dev, Error **errp)
{
    IngenicA1VdeState *s = INGENIC_A1_VDE(dev);

    s->con = qemu_graphic_console_create(dev, 0, &vde_gfx_ops, s);
    qemu_console_resize(s->con, 1280, 720);
}

static void vde_init(Object *obj)
{
    IngenicA1VdeState *s = INGENIC_A1_VDE(obj);

    memory_region_init_io(&s->iomem, obj, &vde_ops, s, "ingenic-a1-vde",
                          INGENIC_A1_VDE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_frame_end, s);
    s->mixer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_mixer, s);
    s->early = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_early, s);
    s->late = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_late, s);
    s->half = timer_new_ns(QEMU_CLOCK_VIRTUAL, vde_half_unused, s);
}

/*
 * Version 1 had a half-frame timer where `half` is and no frame_due, mixer,
 * early or late: the frame timer's expiry is the frame's end, so the
 * phases' timers are armed from it. Before version 3 every write applied at
 * once.
 */
static int vde_post_load(void *opaque, int version_id)
{
    IngenicA1VdeState *s = opaque;

    if (version_id < 2 && timer_pending(s->frame)) {
        s->frame_due = timer_expire_time_ns(s->frame);
        vde_arm_early(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    if (version_id < 3) {
        vde_latch(s, ~0ull);
    }
    for (int i = 0; i < 2; i++) {
        s->zoom_at[i] = MIN(s->zoom_at[i], INGENIC_A1_VDE_ZOOM_WORDS);
    }
    timer_del(s->half);
    return 0;
}

static const VMStateDescription vmstate_ingenic_a1_vde = {
    .name = "ingenic-a1-vde",
    .version_id = 3,
    .minimum_version_id = 1,
    .post_load = vde_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IngenicA1VdeState,
                             INGENIC_A1_VDE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(intp, IngenicA1VdeState, INGENIC_A1_VDE_INTP),
        VMSTATE_INT64(frame_ns, IngenicA1VdeState),
        VMSTATE_TIMER_PTR(frame, IngenicA1VdeState),
        VMSTATE_TIMER_PTR(half, IngenicA1VdeState),
        VMSTATE_TIMER_PTR_V(mixer, IngenicA1VdeState, 2),
        VMSTATE_TIMER_PTR_V(early, IngenicA1VdeState, 2),
        VMSTATE_TIMER_PTR_V(late, IngenicA1VdeState, 2),
        VMSTATE_INT64_V(frame_due, IngenicA1VdeState, 2),
        VMSTATE_UINT32_ARRAY_V(live_top, IngenicA1VdeState, 0x700 / 4, 3),
        VMSTATE_UINT32_ARRAY_V(live_mixer, IngenicA1VdeState, 0x400 / 4, 3),
        VMSTATE_UINT32_2DARRAY_V(zoom_ram, IngenicA1VdeState, 2,
                                 INGENIC_A1_VDE_ZOOM_WORDS, 3),
        VMSTATE_UINT32_ARRAY_V(zoom_at, IngenicA1VdeState, 2, 3),
        VMSTATE_BOOL_V(stalled, IngenicA1VdeState, 3),
        VMSTATE_END_OF_LIST()
    }
};

static const Property vde_props[] = {
    DEFINE_PROP_UINT32("refresh-hz", IngenicA1VdeState, refresh_hz, 0),
    DEFINE_PROP_BOOL("v0-size-check", IngenicA1VdeState, v0_size_check, false),
    DEFINE_PROP_LINK("cpm", IngenicA1VdeState, cpm, TYPE_INGENIC_A1_CPM,
                     IngenicA1CpmState *),
};

static void vde_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = vde_realize;
    dc->vmsd = &vmstate_ingenic_a1_vde;
    device_class_set_props(dc, vde_props);
    rc->phases.hold = vde_reset_hold;
}

static const TypeInfo vde_info = {
    .name = TYPE_INGENIC_A1_VDE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicA1VdeState),
    .instance_init = vde_init,
    .class_init = vde_class_init,
};

static void vde_register_types(void)
{
    type_register_static(&vde_info);
}

type_init(vde_register_types)
