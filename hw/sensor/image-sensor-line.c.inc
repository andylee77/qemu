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

static const ImageSensorLineMode image_sensor_gc4653_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1500, 48000, { 0xc8, 0x60, 0x00, 0x60 } },
    { IMAGE_SENSOR_PART_NONE, 1333, 54000, { 0xc8, 0x60, 0x00, 0x70 } },
    { IMAGE_SENSOR_PART_NONE, 1501, 96000, { 0xc8, 0x60, 0x55, 0x60 } },
    { IMAGE_SENSOR_PART_NONE, 1250, 72000, { 0xd0, 0x87, 0x51, 0x87 } },
    { IMAGE_SENSOR_PART_NONE, 1600, 45000, { 0xc8, 0x6c, 0x00, 0x6c } },
};

/*
 * The frame length is known from the SigmaStar Infinity6C driver's writes.
 * No Ingenic board with this sensor has had its frame rate measured, so
 * under those drivers the sensor keeps its fps
 */
static const ImageSensorLineTime image_sensor_gc4653_line = {
    .hts = { 0x342, 0x343 }, .vts = { 0x340, 0x341 },
    .vts_part = IMAGE_SENSOR_PART_I6C,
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
 * not listed, the unpatched mode 0's rate stands.
 */
static const ImageSensorLineMode image_sensor_gc4023_line_modes[] = {
    { IMAGE_SENSOR_PART_T41, 1200, 45000, { 0x22, 0x78 } },
    { IMAGE_SENSOR_PART_T41, 1200, 37500, { 0x21, 0x50 } },
    { IMAGE_SENSOR_PART_T41, 1200, 50625, { 0x21, 0x6c } },
    { IMAGE_SENSOR_PART_T41, 1200, 45000, { 0x21, 0x60 } },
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

static const ImageSensorLineMode image_sensor_sc4336p_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2800, 45000, { 0x53 } },
};

static const ImageSensorLineTime image_sensor_sc4336p_line = {
    .hts = { 0x320c, 0x320d },
    .sig = { 0x36e9 }, .nsig = 1,
    .modes = image_sensor_sc4336p_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc4336p_line_modes),
};

static const ImageSensorLineMode image_sensor_sc3338_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 40800, { 0x54, 0x11, 0x0d, 0x1c, 0x26 } },
    { IMAGE_SENSOR_PART_NONE, 0, 39600, { 0x53, 0x0b, 0x0d, 0x1c, 0x26 } },
    { IMAGE_SENSOR_PART_NONE, 0, 40800, { 0x54, 0x11, 0x0d, 0x2c, 0x26 } },
    { IMAGE_SENSOR_PART_NONE, 1250, 40500, { 0x54, 0x00, 0x00, 0x00, 0x00 } },
};

static const ImageSensorLineTime image_sensor_sc3338_line = {
    .hts = { 0x320c, 0x320d },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc3338_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc3338_line_modes),
};

static const ImageSensorLineMode image_sensor_sc401ai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 0, 45000,
      { 0x23, 0x39, 0x0d, 0x1c, 0x24, 0x23, 0x39, 0x33, 0x10 } },
    { IMAGE_SENSOR_PART_NONE, 0, 45000,
      { 0x23, 0x39, 0x0d, 0x2c, 0x24, 0x23, 0x39, 0x33, 0x10 } },
    { IMAGE_SENSOR_PART_NONE, 0, 30000,
      { 0x43, 0x39, 0x0d, 0x1c, 0x24, 0x44, 0x39, 0x33, 0x10 } },
};

static const ImageSensorLineTime image_sensor_sc401ai_line = {
    .hts = { 0x320c, 0x320d },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed, 0x36f9, 0x36fa, 0x36fb,
      0x36fc }, .nsig = 9,
    .modes = image_sensor_sc401ai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc401ai_line_modes),
};

static const ImageSensorLineMode image_sensor_sc830ai_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2100, 67500, { 0x24, 0x0a, 0x05, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2025, 90000, { 0x00, 0x09, 0x05, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2100, 67500, { 0x53, 0x07, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2025, 90000, { 0x53, 0x0a, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2100, 34260, { 0x53, 0x08, 0x14, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2100, 68520, { 0x53, 0x08, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 2400, 33750, { 0x53, 0x09, 0x04, 0x03, 0x22 } },
    { IMAGE_SENSOR_PART_NONE, 4200, 45000, { 0x53, 0x0c, 0x04, 0x03, 0x22 } },
};

static const ImageSensorLineTime image_sensor_sc830ai_line = {
    .hts = { 0x320c, 0x320d },
    .sig = { 0x36e9, 0x36ea, 0x36eb, 0x36ec, 0x36ed }, .nsig = 5,
    .modes = image_sensor_sc830ai_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc830ai_line_modes),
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

static const ImageSensorLineMode image_sensor_sc2232h_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 2080, 37500, { 0x08, 0x20 } },
    { IMAGE_SENSOR_PART_NONE, 2400, 22500, { 0x09, 0x60 } },
};

static const ImageSensorLineTime image_sensor_sc2232h_line = {
    .hts = { 0x320c, 0x320d },
    .sig = { 0x320c, 0x320d }, .nsig = 2,
    .modes = image_sensor_sc2232h_line_modes,
    .n = ARRAY_SIZE(image_sensor_sc2232h_line_modes),
};

static const ImageSensorLineMode image_sensor_imx307_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 4400, 33750, { 0x12, 0x00 } },
    { IMAGE_SENSOR_PART_NONE, 4400, 33750, { 0x02, 0x00 } },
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

static const ImageSensorLineMode image_sensor_jxf22_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1200, 33750, { 0x11, 0x00, 0x36, 0x80, 0x40 } },
};

static const ImageSensorLineTime image_sensor_jxf22_line = {
    .hts = { 0x21, 0x20 },
    .sig = { 0xe, 0xf, 0x10, 0x11, 0x12 }, .nsig = 5,
    .modes = image_sensor_jxf22_line_modes,
    .n = ARRAY_SIZE(image_sensor_jxf22_line_modes),
};

static const ImageSensorLineMode image_sensor_jxh42_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1600, 22500, { 0x1d, 0x09, 0x1e, 0x80, 0x40 } },
};

static const ImageSensorLineTime image_sensor_jxh42_line = {
    .hts = { 0x21, 0x20 },
    .sig = { 0xe, 0xf, 0x10, 0x11, 0x12 }, .nsig = 5,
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
 * driver's numbers, not measured.
 */
static const ImageSensorLineMode image_sensor_cv2005_line_modes[] = {
    { IMAGE_SENSOR_PART_NONE, 1242, 54360, { 0x64, 0x02 } },
};

static const ImageSensorLineTime image_sensor_cv2005_line = {
    .hts = { 0x3021, 0x3020 }, .vts = { 0x301d, 0x301c },
    .sig = { 0x3808, 0x380a }, .nsig = 2,
    .modes = image_sensor_cv2005_line_modes,
    .n = ARRAY_SIZE(image_sensor_cv2005_line_modes),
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
