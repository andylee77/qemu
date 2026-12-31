/*
 * The image sensor models' line rate by mode: the registers that fix the
 * pixel clock and the line length each driver's table writes, see
 * ImageSensorLineTime.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

static const ImageSensorLineMode image_sensor_gc2053_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1100, 33750, { 0x44, 0x01, 0x63, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 1100, 16875, { 0x44, 0x03, 0x63, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 1100, 42540, { 0x44, 0x01, 0x68, 0x40 },
      .frame_rate = 35430 },
    { IMAGE_SENSOR_PART_NONE, 1100, 32700, { 0x84, 0x11, 0x3c, 0x82 } },
    { IMAGE_SENSOR_PART_NONE, 1100, 17715, { 0x44, 0x03, 0x68, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 1100, 45000, { 0x44, 0x01, 0x84, 0x40 } },
};

static const ImageSensorLineTime image_sensor_gc2053_line = {
    .hts = { 0x5, 0x6 }, .vts = { 0x41, 0x42 },
    .sig = { 0xf6, 0xf7, 0xf8, 0xf9 }, .nsig = 4,
    .modes = image_sensor_gc2053_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc2053_line_modes),
};

/*
 * GC4653: the line length 0x0342:0x0343 counts two pixels on the T23, T31,
 * T40 and T41 (one on the T32 and T33, whose table is 0x6c in 0x0326 and
 * 0x0336), the frame length 0x0340:0x0341 whole lines. A mode's rate is the
 * pixel clock over the line length: 144 MHz / 3000 = 48000 lines a second
 * for the T31 (1600 lines, 30 fps), T40 and T41 (1920, 25 fps) alike, and
 * for the T23 at 1600 (1800 lines, 25 fps). The T31's two-exposure mode
 * writes 1800 lines at 54000 a second: 30 sensor frames, 15 output frames.
 * The driver's numbers, not measured; the T31 (30) and T40 (25) rates agree
 * with what silicon streams.
 */
static const ImageSensorLineMode image_sensor_gc4653_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1500, 48000, { 0xc8, 0x60, 0x00, 0x60 } },
    { IMAGE_SENSOR_PART_NONE, 1333, 54000, { 0xc8, 0x60, 0x00, 0x70 } },
    { IMAGE_SENSOR_PART_NONE, 1501, 96000, { 0xc8, 0x60, 0x55, 0x60 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 1250, 72000, { 0xd0, 0x87, 0x51, 0x87 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 1600, 45000, { 0xc8, 0x6c, 0x00, 0x6c } },
};

static const ImageSensorLineTime image_sensor_gc4653_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .sig = { 0x324, 0x326, 0x335, 0x336 }, .nsig = 4,
    .modes = image_sensor_gc4653_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc4653_line_modes),
};

/*
 * The T41 driver's tables differ in the PLL registers 0x061d and 0x061e.
 * The rate is the sclk over the line length (2400 in the driver's doubled
 * units, 1200 here). Measured on a T41NQ, thingino's 30 fps patch's table
 * (0x22, 0x78: VTS 1500, 1800 and 3000 gave 44960 to 45020 lines/s). The
 * driver's numbers, not measured: the table it replaces (0x21, 0x50: VTS
 * 1875 at 20 fps, the rate this row held before), mode 1 (0x21, 0x6c: VTS
 * 2025 at 25 fps), and the 20, 15 and 120 fps modes' 108 MHz (0x21, 0x60,
 * the last by its own line length). Before a table is written, or for one
 * not listed, the unpatched mode 0's rate stands. The 120 fps mode runs
 * at 60: a T41 guest in it boots in 400 s instead of 130 and then falls
 * behind (99% busy, 82 frames and 10 codings a second), at 60 it holds.
 */
static const ImageSensorLineMode image_sensor_gc4023_line_modes[] = {
    { IMAGE_SENSOR_PART_T41, 1200, 45000, { 0x22, 0x78 } },
    { IMAGE_SENSOR_PART_T41, 1200, 37500, { 0x21, 0x50 } },
    { IMAGE_SENSOR_PART_T41, 1200, 50625, { 0x21, 0x6c } },
    { IMAGE_SENSOR_PART_T41, 1200, 45000, { 0x21, 0x60 }, .max_fps = 60 },
    { IMAGE_SENSOR_PART_T41, 1200, 37500, .any_sig = true },
    { IMAGE_SENSOR_PART_NONE, 1200, 45000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_gc4023_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .sig = { 0x61d, 0x61e }, .nsig = 2,
    .modes = image_sensor_gc4023_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc4023_line_modes),
};

static const ImageSensorLineMode image_sensor_gc5603_line_modes[] = {
    { IMAGE_SENSOR_PART_T41, 1192, 52500, { 0 } },
    { IMAGE_SENSOR_PART_T40, 1192, 52500, { 0 } },
    { IMAGE_SENSOR_PART_NONE, 1200, 52500, { 0 } },
};

static const ImageSensorLineTime image_sensor_gc5603_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .sig = { 0 }, .nsig = 0,
    .modes = image_sensor_gc5603_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc5603_line_modes),
};

/*
 * GC5613 (its own rows: the GC5603's are not its numbers). The pixel clock
 * over the line length 0x0342:0x0343 (1200 on every driver but one, whole
 * counts on the T32 and T33, two pixels on the T41) is 52500 lines a second
 * for the 30 fps table on every part (1750 lines), the 20 fps table of the
 * T32 SDK's newer driver (2629 lines) and the 25 fps one (2100). The T33's
 * default 25 fps table runs another clock: 1200 x 1867 x 25 = 46675, told
 * by 0x0099 (0x1a, the 30 fps table's 0x04). The T32's 3.10 and 4.4 drivers'
 * 20 fps table halves the line length to 900 at the driver's sclk of 900 x
 * 1750 x 20: 35000 lines a second. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_gc5613_line_modes[] = {
    { IMAGE_SENSOR_PART_T33, 1200, 46675, { 0x04, 0xb0, 0x1a } },
    { IMAGE_SENSOR_PART_T33, 1200, 52500, { 0x04, 0xb0, 0x04 } },
    { IMAGE_SENSOR_PART_T32, 900, 35000, { 0x03, 0x84, 0x16 } },
    { IMAGE_SENSOR_PART_NONE, 1200, 52500, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_gc5613_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .sig = { 0x342, 0x343, 0x99 }, .nsig = 3,
    .modes = image_sensor_gc5613_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc5613_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2336_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2250, 36000, { 0x53, 0x09, 0x0c, 0x1c, 0x28 } },
};

static const ImageSensorLineTime image_sensor_sc2336_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc2336_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2336_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2336p_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 36000, { 0x53, 0x0b, 0x0c, 0x1c, 0x18 } },
};

static const ImageSensorLineTime image_sensor_sc2336p_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc2336p_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2336p_line_modes),
};

/*
 * SC4336P: 126 MHz over 2800 (the T31 driver's table writes neither the line
 * length nor the frame length and runs the chip's own, 0x36e9 0x44): 45000
 * lines a second, 1500 lines at 30 fps; the T41's 2736 x 1535 (30 fps), the
 * T32 and T33's 720p tables 2837 x 740 at the driver's sclk of 60 fps, and
 * the T41's 1800-line 25 fps all scale from it. The driver's numbers, not
 * measured.
 */
static const ImageSensorLineMode image_sensor_sc4336p_line_modes[] = {
    { IMAGE_SENSOR_PART_T31, 0, 45000, { 0x44 } },
    { IMAGE_SENSOR_PART_NONE, 2800, 45000, { 0x53 }, .max_fps = 60 },
};

static const ImageSensorLineTime image_sensor_sc4336p_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9 }, .nsig = 1,
    .modes = image_sensor_sc4336p_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc4336p_line_modes),
};

/*
 * SC3336 on the T23: its driver's two 2304x1296 tables share the line
 * length 1250 and the frame length 1320 and differ in the PLL (0x36e9 to
 * 0x36ec): 1250 x 1320 x 45 (the first, which the driver starts in) and
 * x 30 clocks, as its set_fps takes them. The driver's numbers, not
 * measured.
 */
static const ImageSensorLineMode image_sensor_sc3336_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 1250, 59400, { 0x51, 0x4b, 0x0c, 0x0c },
      .max_fps = 45 },
    { IMAGE_SENSOR_PART_T23, 1250, 39600, { 0x53, 0x0b, 0x0d, 0x1c } },
};

static const ImageSensorLineTime image_sensor_sc3336_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec }, .nsig = 4,
    .modes = image_sensor_sc3336_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc3336_line_modes),
};

/*
 * SC3338: the frame length 0x320e:0x320f counts whole lines. The T31 and T40
 * tables leave the line length at the chip's, so their rows hold 102 MHz and
 * 99 MHz over 2500 (1632 lines at 25 fps, 1320 at 30, 408 at 100); the T41's
 * writes 1250 (two pixels a count) at 101.25 MHz, 1350 lines at 30 fps. The
 * driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc3338_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 40800, { 0x54, 0x11, 0x0d, 0x1c, 0x26 } },
    { IMAGE_SENSOR_PART_NONE, 0, 39600, { 0x53, 0x0b, 0x0d, 0x1c, 0x26 } },
    { IMAGE_SENSOR_PART_NONE, 0, 40800, { 0x54, 0x11, 0x0d, 0x2c, 0x26 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 1250, 40500, { 0x54, 0x00, 0x00, 0x00, 0x00 } },
};

static const ImageSensorLineTime image_sensor_sc3338_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc3338_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc3338_line_modes),
};

/*
 * SC401AI: 126 MHz over the line length 2800 the T31, T32, T40 and T41 tables
 * leave at the chip's: 45000 lines a second, 1800 lines at 25 fps (T31, T40),
 * 1500 at 30 (T32, T41); the T41's 15 and 20 fps tables run 84 MHz, 30000
 * lines a second. The T41 ZRT driver's two tables write 1500 (3000 pixels)
 * at 237.6 MHz: 79200 lines a second, 2640 lines at 30 fps. The driver's
 * numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc401ai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 45000,
      { 0x23, 0x39, 0x0d, 0x1c, 0x24, 0x23, 0x39, 0x33, 0x10 } },
    { IMAGE_SENSOR_PART_NONE, 0, 45000,
      { 0x23, 0x39, 0x0d, 0x2c, 0x24, 0x23, 0x39, 0x33, 0x10 } },
    { IMAGE_SENSOR_PART_NONE, 0, 30000,
      { 0x43, 0x39, 0x0d, 0x1c, 0x24, 0x44, 0x39, 0x33, 0x10 } },
    { IMAGE_SENSOR_PART_T41, 1500, 79200,
      { 0x53, 0x35, 0x0c, 0x0c, 0x34, 0x53, 0xf5, 0x04, 0x00 } },
    { IMAGE_SENSOR_PART_T41, 1500, 79200,
      { 0x44, 0x35, 0x0c, 0x0c, 0x34, 0x40, 0x35, 0x04, 0x00 } },
};

static const ImageSensorLineTime image_sensor_sc401ai_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed, 0x36f9, 0x36fa, 0x36fb,
      0x36fc }, .nsig = 9,
    .modes = image_sensor_sc401ai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc401ai_line_modes),
};

/*
 * SC830AI: the line length counts two pixels; rates are the drivers' sclk
 * over it (141.75 MHz / 2100 = 67500 and 182.25 MHz / 2025 = 90000 on the T41,
 * 71.946 MHz / 2100 = 34260 and 143.892 MHz / 2100 = 68520 on the T40): 2250
 * lines at 30 fps, 1500 and 1125 at 60, 2284 at 15 and 30. The 2-lane 15 and
 * 20 fps tables write no frame length: it stays at the property's rate until
 * set_fps writes one. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc830ai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2100, 67500, { 0x24, 0x0a, 0x05, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2025, 90000, { 0x00, 0x09, 0x05, 0x03, 0x22 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 2100, 67500, { 0x53, 0x07, 0x04, 0x03, 0x22 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 2025, 90000, { 0x53, 0x0a, 0x04, 0x03, 0x22 },
      .max_fps = 60 },
    { IMAGE_SENSOR_PART_NONE, 2100, 34260, { 0x53, 0x08, 0x14, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2100, 68520, { 0x53, 0x08, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2400, 33750, { 0x53, 0x09, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 4200, 45000, { 0x53, 0x0c, 0x04, 0x03, 0x22 } },
};

static const ImageSensorLineTime image_sensor_sc830ai_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc830ai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc830ai_line_modes),
};

/*
 * SC3335 (the T23, T31 and T40 drivers): the line length 0x04e2 (2 pixels a
 * count) is the chip's unless the table writes it. 102 MHz / 2500 = 40800
 * lines a second, 1632 lines at 25 fps (the T31's and T40's default; the
 * table's name says 30); the T31's second table 86.375 MHz, 1382 lines at
 * 25; the T40's 20 fps table 72 MHz, 1440 lines; the T23's 101.25 MHz, 1620
 * lines at 25. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc3335_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1250, 40800, { 0x50, 0x1e, 0x0d, 0x1c, 0x24 } },
    { IMAGE_SENSOR_PART_NONE, 1250, 34550, { 0x20, 0x2e, 0x0d, 0x1c, 0x14 } },
    { IMAGE_SENSOR_PART_T40, 0, 28800, { 0x20, 0x34, 0x0d, 0x1c, 0x24 } },
    { IMAGE_SENSOR_PART_T23, 1250, 40500, { 0x29, 0x71, 0x00, 0x00, 0x24 } },
};

static const ImageSensorLineTime image_sensor_sc3335_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc3335_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc3335_line_modes),
};

static const ImageSensorLineMode image_sensor_sc4236_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2500, 48000,
      { 0x02, 0x36, 0x06, 0x0e, 0x03, 0x01, 0x8a, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 2600, 30000,
      { 0x56, 0x33, 0x06, 0x0e, 0x03, 0x01, 0x9e, 0x00 } },
};

static const ImageSensorLineTime image_sensor_sc4236_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed, 0x36f9, 0x36fa, 0x36fb },
    .nsig = 8,
    .modes = image_sensor_sc4236_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc4236_line_modes),
};

/*
 * SC2232H: 78 MHz over 2080 (the T21 and T30 DVP table at 1488 lines, 25
 * fps, set_fps writes 1500; the T23, T31 and T40 table 3024) and, the
 * drivers' default sensor_max_fps of 15, 54 MHz over 2400 with 1500 lines.
 * The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc2232h_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2080, 37500, { 0x08, 0x20 } },
    { IMAGE_SENSOR_PART_NONE, 2400, 22500, { 0x09, 0x60 } },
};

static const ImageSensorLineTime image_sensor_sc2232h_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x320c, 0x320d }, .nsig = 2,
    .modes = image_sensor_sc2232h_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2232h_line_modes),
};

/*
 * IMX307: HMAX counts 74.25 MHz clocks, so 4400 (1080p at 30 fps, FRSEL 2)
 * is 33750 lines a second and the 60 fps crop mode's FRSEL 1 and WINMODE
 * 0x40 with HMAX 2200 twice that. The driver's numbers (VMAX 1125 in both),
 * not measured.
 */
static const ImageSensorLineMode image_sensor_imx307_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 4400, 33750, { 0x12, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 4400, 33750, { 0x02, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 4400, 33750, { 0x01, 0x40 }, .max_fps = 60 },
};

static const ImageSensorLineTime image_sensor_imx307_line = {
    .hts = { 0x301d, 0x301c }, .vts = { 0x3019, 0x3018 },
    .sig = { 0x3009, 0x3007 }, .nsig = 2,
    .modes = image_sensor_imx307_line_modes,
    .n = ARRAY_SIZE(image_sensor_imx307_line_modes),
};

static const ImageSensorLineMode image_sensor_jxf23_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1280, 33750, { 0x11, 0x14, 0x48, 0x80, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 1280, 16875, { 0x11, 0x14, 0x24, 0x80, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 1280, 33750, { 0x11, 0x14, 0x24, 0x80, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 1280, 16875, { 0x12, 0x1c, 0x36, 0x80, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 1280, 33750, { 0x11, 0x14, 0x24, 0x80, 0x08 } },
};

static const ImageSensorLineTime image_sensor_jxf23_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .sig = { 0xe, 0xf, 0x10, 0x11, 0x12 }, .nsig = 5,
    .modes = image_sensor_jxf23_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxf23_line_modes),
};

/*
 * JXF22 (the T20 and T30 drivers' one mode, 81 MHz over 2400 pixels: 33750
 * lines a second, 1350 lines at 25 fps) and JXH42 (36 MHz over 1600: 22500,
 * 900 lines at 25 fps). The signature is not read: the init table's last
 * 0x12 is the standby value (0x40) and stream-on rewrites it to 0. JXF22's
 * frame length 0x22 and 0x23 are written through 0xc0 to 0xc3 as the
 * JXH63P's; JXH42's directly. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_jxf22_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1200, 33750, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxf22_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .via = { { 0xc0, 0xc1 }, { 0xc2, 0xc3 } },
    .modes = image_sensor_jxf22_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxf22_line_modes),
};

static const ImageSensorLineMode image_sensor_jxh42_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1600, 22500, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxh42_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .modes = image_sensor_jxh42_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxh42_line_modes),
};

/*
 * JXH63P (the T23 driver): the line length at 0x20 and 0x21 (low first),
 * the frame length at 0x22 and 0x23, which the driver sets by writing the
 * register's number to 0xc0 or 0xc2 and its value to 0xc1 or 0xc3
 */
static const ImageSensorLineMode image_sensor_jxh63p_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 960, 25250, { 0x11, 0x84, 0x24, 0x80 } },
};

static const ImageSensorLineTime image_sensor_jxh63p_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .via = { { 0xc0, 0xc1 }, { 0xc2, 0xc3 } },
    .sig = { 0x0e, 0x0f, 0x10, 0x11 }, .nsig = 4,
    .modes = image_sensor_jxh63p_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxh63p_line_modes),
};

/*
 * OV2735B (the T21 driver, on page 1 but the PLL's 0x2f on page 0, so 0x10e
 * and 0x10f are the frame length): the line length is read only and no mode
 * writes it (@hts 0). The 25 fps mode (0x2f 0x10) has 1595 lines, the 15 fps
 * one (0x08) 1899
 */
static const ImageSensorLineMode image_sensor_ov2735b_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 39875, { 0x10 } },
    { IMAGE_SENSOR_PART_NONE, 0, 28485, { 0x08 } },
};

static const ImageSensorLineTime image_sensor_ov2735b_line = {
    .vts = { 0x10e, 0x10f },
    .sig = { 0x2f }, .nsig = 1,
    .modes = image_sensor_ov2735b_line_modes,
    .n = ARRAY_SIZE(image_sensor_ov2735b_line_modes),
};

/* OV9712 (the T10 driver): 42 MHz over 1688, 995 lines at 25 fps */
static const ImageSensorLineMode image_sensor_ov9712_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1688, 24875, { 0x01, 0x52 } },
};

static const ImageSensorLineTime image_sensor_ov9712_line = {
    .hts = { 0x2b, 0x2a }, .vts = { 0x3e, 0x3d },
    .sig = { 0x11, 0x5c }, .nsig = 2,
    .modes = image_sensor_ov9712_line_modes,
    .n = ARRAY_SIZE(image_sensor_ov9712_line_modes),
};

/*
 * GC8613A (PRJ010 driver): the 2-lane modes run one pixel clock (HTS x VTS x
 * FPS = 54 MHz, 1200 x 2250 x 20 and 800 x 2250 x 30 and 800 x 4500 x 15),
 * the 4-lane one another (632 x 4628 x 30); 0x0114 tells them apart, 0x01
 * and 0x03. The rate is lines a second at the line length shown.
 *
 * The SigmaStar Infinity6C's GC8613 driver runs its one mode, 3840x2160 on
 * 4 lanes, with 0x0114 = 0x03 too, but at 800 x 2250 x 30 (its line time is
 * 14.814 us): a mode of that part alone, so that the Ingenic drivers' 4-lane
 * mode keeps its rate
 */
static const ImageSensorLineMode image_sensor_gc8613a_line_modes[] = {
    { IMAGE_SENSOR_PART_I6C, 800, 67500, { 0x03 } },
    { IMAGE_SENSOR_PART_NONE, 800, 67500, { 0x01 } },
    { IMAGE_SENSOR_PART_NONE, 632, 138840, { 0x03 } },
};

static const ImageSensorLineTime image_sensor_gc8613a_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .sig = { 0x114 }, .nsig = 1,
    .modes = image_sensor_gc8613a_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc8613a_line_modes),
};

/*
 * GC13B0 (PRJ010 driver): one clock a mode, so the line length 0x0342:0x0343
 * is the signature. Its frame length counts two lines (0x0340:0x0341 is
 * half of the driver's total_height), so the rates are 2 x VTS x FPS of
 * gc13b0_set_fps's table: 0x0e00 x 0x0686 x 15, 0x05a0 x 0x063c x 30,
 * 0x0a50 x 0x06a0 x 20, 0x0430 x 0x06b8 x 30 (4 lanes), 0x09f0 x 0x049b x
 * 30 (the 1440x1920 mode's 0x0498 is 0.3% under), 0x09e0 x 0x04a0 x 30
 */
static const ImageSensorLineMode image_sensor_gc13b0_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 50100, { 0x0e, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 0, 95760, { 0x05, 0xa0 } },
    { IMAGE_SENSOR_PART_NONE, 0, 66880, { 0x0a, 0x50 } },
    { IMAGE_SENSOR_PART_NONE, 0, 103200, { 0x04, 0x30 } },
    { IMAGE_SENSOR_PART_NONE, 0, 70740, { 0x09, 0xf0 } },
    { IMAGE_SENSOR_PART_NONE, 0, 71040, { 0x09, 0xe0 } },
};

static const ImageSensorLineTime image_sensor_gc13b0_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 }, .vts_mul = 2,
    .sig = { 0x342, 0x343 }, .nsig = 2,
    .modes = image_sensor_gc13b0_line_modes,
    .n = ARRAY_SIZE(image_sensor_gc13b0_line_modes),
};

/*
 * IMX681 (PRJ010 driver): the line length 0x0342:0x0343 tells the mode;
 * the rate is VTS x FPS of imx681_set_fps's sclk (10773 x 2227 x 30, 15266
 * x 2249 x 21, 15958 x 3141 x 15, 8896 x 2697 x 30, 8700 x 2758 x 30, 9734
 * x 1216 x 60, 3528 x 1020 x 200). The frame length is 0x033e:0x033f, the
 * low 16 bits of its three registers
 */
static const ImageSensorLineMode image_sensor_imx681_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 66810, { 0x2a, 0x15 } },
    { IMAGE_SENSOR_PART_NONE, 0, 47229, { 0x3b, 0xa2 } },
    { IMAGE_SENSOR_PART_NONE, 0, 47115, { 0x3e, 0x56 } },
    { IMAGE_SENSOR_PART_NONE, 0, 80910, { 0x22, 0xc0 } },
    { IMAGE_SENSOR_PART_NONE, 0, 82740, { 0x21, 0xfc } },
    { IMAGE_SENSOR_PART_NONE, 0, 72960, { 0x26, 0x06 } },
    { IMAGE_SENSOR_PART_NONE, 0, 204000, { 0x0d, 0xc8 } },
};

static const ImageSensorLineTime image_sensor_imx681_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x33e, 0x33f },
    .sig = { 0x342, 0x343 }, .nsig = 2,
    .modes = image_sensor_imx681_line_modes,
    .n = ARRAY_SIZE(image_sensor_imx681_line_modes),
};

/*
 * SC431HAI (the PRJ007 to PRJ009 drivers): 0x36eb is 0x0d in the 2560x1440
 * mode (1400 x 1800 x 25) and 0x0c in the 1280x720 one (1500 x 4200 x 20)
 */
static const ImageSensorLineMode image_sensor_sc431hai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1400, 45000, { 0x53, 0x23, 0x0d, 0x55, 0x18 } },
    { IMAGE_SENSOR_PART_NONE, 1500, 84000, { 0x53, 0x23, 0x0c, 0x55, 0x18 } },
};

static const ImageSensorLineTime image_sensor_sc431hai_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc431hai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc431hai_line_modes),
};

/*
 * CV2005 (the T32 and T33 drivers, one mode): the PLL registers 0x3808 and
 * 0x380a (1.2 GHz) and the line length HMAX 0x3021:0x3020 (1242) are what
 * the init table writes, the frame length VMAX 0x301d:0x301c is 3624 at 15
 * fps. set_fps keeps sclk = 1242 x 3624 x 15 and rewrites VMAX. The
 * driver's numbers, not measured. The T33 demo firmware's own table (0x3808
 * 0x49, HMAX 1106, VMAX 1320, logged as 25 fps: 33000 lines a second, then
 * VMAX 2640 and 3960) is the firmware's numbers, not an SDK driver's and not
 * measured.
 */
static const ImageSensorLineMode image_sensor_cv2005_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1242, 54360, { 0x64, 0x02 } },
    { IMAGE_SENSOR_PART_NONE, 1106, 33000, { 0x49, 0x02 } },
};

static const ImageSensorLineTime image_sensor_cv2005_line = {
    .hts = { 0x3021, 0x3020 }, .vts = { 0x301d, 0x301c },
    .sig = { 0x3808, 0x380a }, .nsig = 2,
    .modes = image_sensor_cv2005_line_modes,
    .n = ARRAY_SIZE(image_sensor_cv2005_line_modes),
};

/*
 * MIS2008: the line length 0x3202:0x3203 and the frame length 0x3200:0x3201,
 * the driver's pclk over the line length: the T31's 76 MHz / 2252 (1350
 * lines at 25 fps), the T40's 72 MHz / 2133 (1125 lines: the table is 30 fps
 * although the driver's window size says 25; its DVP table, 2560, is 25).
 * The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_mis2008_line_modes[] = {
    { IMAGE_SENSOR_PART_T31, 2252, 33750, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 2133, 33755, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_mis2008_line = {
    .hts = { 0x3202, 0x3203 }, .vts = { 0x3200, 0x3201 },
    .modes = image_sensor_mis2008_line_modes,
    .n = ARRAY_SIZE(image_sensor_mis2008_line_modes),
};

/*
 * OS05A10 (the T23, T30, T31 and T40 drivers): the line length 0x380c:0x380d
 * tells the mode and the driver's sclk over it is the rate: 107.9694 MHz /
 * 3696 (2337 lines, 12.5 fps), 107.8272 MHz / 2880 (2496, 15 fps, the
 * drivers' default sensor_max_fps), 107.2896 MHz / 2032 (2112, 25 fps) and
 * 104.41728 MHz / 1648 (2112, 30 fps); the T30's 15 fps sclk is 108 MHz. The
 * T40's 40 fps and the two-exposure tables are left. The driver's numbers,
 * not measured.
 */
static const ImageSensorLineMode image_sensor_os05a10_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 3696, 29213, { 0x0e, 0x70 } },
    { IMAGE_SENSOR_PART_APICAL, 2880, 37500, { 0x0b, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 2880, 37440, { 0x0b, 0x40 } },
    { IMAGE_SENSOR_PART_NONE, 2032, 52800, { 0x07, 0xf0 } },
    { IMAGE_SENSOR_PART_NONE, 1648, 63360, { 0x06, 0x70 } },
};

static const ImageSensorLineTime image_sensor_os05a10_line = {
    .hts = { 0x380c, 0x380d }, .vts = { 0x380e, 0x380f },
    .sig = { 0x380c, 0x380d }, .nsig = 2,
    .modes = image_sensor_os05a10_line_modes,
    .n = ARRAY_SIZE(image_sensor_os05a10_line_modes),
};

/*
 * OV9732 (the T23, T31 and T40 drivers): 36 MHz over the chip's own line
 * length 1478 (no table writes it): 24357 lines a second, 974 lines at 25
 * fps. The T23 and T31 tables write the low byte of the frame length only,
 * the high byte is the chip's 0x03. The T20's pclk comes from PLL registers
 * set_fps decodes: left. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_ov9732_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 0, 24357, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 0, 24357, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 0, 24357, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_ov9732_line = {
    .hts = { 0x380c, 0x380d }, .vts = { 0x380e, 0x380f },
    .modes = image_sensor_ov9732_line_modes,
    .n = ARRAY_SIZE(image_sensor_ov9732_line_modes),
};

/*
 * The SC1A4T, SC2232, SC2235, SC223A, SC2310, SC2331, SC301IOT, SC5235 and
 * SC835HAI, one mode a part: the line length 0x320c:0x320d and the frame
 * length 0x320e:0x320f the driver's init table writes (its total height) at
 * the frame rate of its first window size, simulated; the rate is that
 * frame length x fps. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_sc1a4t_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 1600, 45000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc1a4t_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc1a4t_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc1a4t_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2232_line_modes[] = {
    { IMAGE_SENSOR_PART_T21, 2080, 37500, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc2232_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc2232_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2232_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2235_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 2250, 36000, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 2250, 36000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc2235_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc2235_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2235_line_modes),
};

static const ImageSensorLineMode image_sensor_sc223a_line_modes[] = {
    { IMAGE_SENSOR_PART_T31, 2250, 36000, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 2250, 36000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc223a_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc223a_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc223a_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2310_line_modes[] = {
    { IMAGE_SENSOR_PART_APICAL, 1125, 36000, .any_sig = true },
    { IMAGE_SENSOR_PART_T23, 1100, 33750, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 1125, 36000, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 1125, 36000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc2310_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc2310_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2310_line_modes),
};

static const ImageSensorLineMode image_sensor_sc2331_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 2124, 33900, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 2124, 33900, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc2331_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc2331_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2331_line_modes),
};

static const ImageSensorLineMode image_sensor_sc301iot_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 1125, 48000, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 1125, 48000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc301iot_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc301iot_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc301iot_line_modes),
};

static const ImageSensorLineMode image_sensor_sc5235_line_modes[] = {
    { IMAGE_SENSOR_PART_APICAL, 1500, 39990, .any_sig = true },
    { IMAGE_SENSOR_PART_T23, 1500, 39990, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 1500, 39990, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc5235_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc5235_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc5235_line_modes),
};

static const ImageSensorLineMode image_sensor_sc835hai_line_modes[] = {
    { IMAGE_SENSOR_PART_T41, 2100, 60000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_sc835hai_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .modes = image_sensor_sc835hai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc835hai_line_modes),
};

/*
 * The JXF37, JXK04, JXQ03 and JXQ03P: the line length 0x21:0x20 and the
 * frame length 0x23:0x22 the init table writes, at the first window size's
 * frame rate. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_jxf37_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 1280, 33750, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 1280, 33750, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 1280, 33750, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxf37_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .modes = image_sensor_jxf37_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxf37_line_modes),
};

static const ImageSensorLineMode image_sensor_jxk04_line_modes[] = {
    { IMAGE_SENSOR_PART_T40, 800, 22500, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxk04_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .modes = image_sensor_jxk04_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxk04_line_modes),
};

static const ImageSensorLineMode image_sensor_jxq03_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 900, 40000, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 900, 40000, .any_sig = true },
    { IMAGE_SENSOR_PART_T40, 900, 40000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxq03_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .modes = image_sensor_jxq03_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxq03_line_modes),
};

static const ImageSensorLineMode image_sensor_jxq03p_line_modes[] = {
    { IMAGE_SENSOR_PART_T23, 900, 40000, .any_sig = true },
    { IMAGE_SENSOR_PART_T31, 900, 40000, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_jxq03p_line = {
    .hts = { 0x21, 0x20 }, .vts = { 0x23, 0x22 },
    .modes = image_sensor_jxq03p_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxq03p_line_modes),
};

/*
 * The CV8001 (the T40 driver) and the OV2710 (the T10, T20 and T30 drivers):
 * the init table's line and frame length at the first window size's frame
 * rate. The driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_cv8001_line_modes[] = {
    { IMAGE_SENSOR_PART_T40, 608, 132080, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_cv8001_line = {
    .hts = { 0x302d, 0x302c }, .vts = { 0x3029, 0x3028 },
    .modes = image_sensor_cv8001_line_modes,
    .n = ARRAY_SIZE(image_sensor_cv8001_line_modes),
};

static const ImageSensorLineMode image_sensor_ov2710_line_modes[] = {
    { IMAGE_SENSOR_PART_APICAL, 2420, 33100, .any_sig = true },
};

static const ImageSensorLineTime image_sensor_ov2710_line = {
    .hts = { 0x380c, 0x380d }, .vts = { 0x380e, 0x380f },
    .modes = image_sensor_ov2710_line_modes,
    .n = ARRAY_SIZE(image_sensor_ov2710_line_modes),
};

/*
 * IMX335 (the SigmaStar Infinity6C driver): its 2-lane 25 fps table, told
 * by INCKSEL1 to INCKSEL4 (0x314c, 0x315a, 0x3168, 0x316a) for a 27 MHz
 * clock and LANEMODE 0x3a01 = 0x01, runs HMAX 600 (0x3035:0x3034) at the
 * driver's line time of 8.08 us: 4950 lines x 25 fps. Its frame length is
 * VMAX 0x3031:0x3030
 */
static const ImageSensorLineMode image_sensor_imx335_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 600, 123750, { 0xb0, 0x02, 0x8f, 0x7e, 0x01 } },
};

static const ImageSensorLineTime image_sensor_imx335_line = {
    .hts = { 0x3035, 0x3034 }, .vts = { 0x3031, 0x3030 },
    .sig = { 0x314c, 0x315a, 0x3168, 0x316a, 0x3a01 }, .nsig = 5,
    .modes = image_sensor_imx335_line_modes,
    .n = ARRAY_SIZE(image_sensor_imx335_line_modes),
};

/*
 * IMX415 (the SigmaStar Infinity6C driver): the 3840x2160 4-lane modes at
 * 891 Mbps a lane (SYS_MODE 0x3033 = 0x05, INCKSEL2 0x3118 = 0xc6 for a
 * 27 MHz clock) run HMAX 1100 (0x3029:0x3028) at the driver's line time
 * of 14.814 us: 2250 lines x 30 fps. Its frame length is VMAX
 * 0x3025:0x3024
 */
static const ImageSensorLineMode image_sensor_imx415_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1100, 67500, { 0x05, 0xc6 } },
};

static const ImageSensorLineTime image_sensor_imx415_line = {
    .hts = { 0x3029, 0x3028 }, .vts = { 0x3025, 0x3024 },
    .sig = { 0x3033, 0x3118 }, .nsig = 2,
    .modes = image_sensor_imx415_line_modes,
    .n = ARRAY_SIZE(image_sensor_imx415_line_modes),
};

/*
 * SC438HAI (the SigmaStar Infinity6C driver): its one 2688x1520 table,
 * told by the PLL's 0x36e9 to 0x36ed as it leaves them, runs a line
 * length of 1875 (0x320c:0x320d) at the driver's 20.834 us line: 1600
 * lines x 30 fps. Its frame length is 0x320e:0x320f
 */
static const ImageSensorLineMode image_sensor_sc438hai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1875, 48000, { 0x44, 0x0a, 0x0c, 0x43, 0xaa } },
};

static const ImageSensorLineTime image_sensor_sc438hai_line = {
    .hts = { 0x320c, 0x320d }, .vts = { 0x320e, 0x320f },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc438hai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc438hai_line_modes),
};
