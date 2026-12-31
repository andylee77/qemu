/*
 * SigmaStar FSP and QSPI serial flash controller, with its flash part
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Two RIU banks drive the serial flash. The FSP is a command sequencer:
 * a fire shifts out up to 15 bytes from its write buffer (WBF) and then
 * shifts in up to 10 into its read buffer (RBF), for up to three
 * commands. The QSPI holds the software chip select, which keeps the
 * part selected across fires, and the read mode of the hardware read
 * path, through which BDMA (source SPI) and the CPU window at 0x14000000
 * read the flash. Program data can also come from BDMA through the
 * FSP's outside write buffer.
 *
 * The part is a SPI NOR, or a SPI NAND when the image starts with a NAND
 * SNI. Its contents come from the block backend; writes reach it. Data
 * moves the same way whatever the lane count, and programs and erases
 * complete at once.
 *
 * SPI NOR: RDID answers the "flash-jedec" property, else the JEDEC ID of
 * the image's SNI, else a part of the image's size. RDSFDP answers a
 * JESD216B table. WIP reads 0.
 *
 * SPI NAND: the geometry and ID are the SNI's. The backend holds the
 * pages' data back to back; spare areas live in memory only. A page read
 * (0x13) fills the page cache, which read from cache, BDMA and the
 * window read by column. The part has no bit errors and no block locks.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "block/block.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/sstar-fsp.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/block-backend.h"
#include <zlib.h>

/* FSP bank */
#define FSP_WBF0            0x60        /* WBF bytes 0-9 */
#define FSP_RBF0            0x65        /* RBF bytes 0-9 */
#define FSP_WSIZE           0x6a
#define FSP_RSIZE           0x6b
#define FSP_CTRL            0x6c
#define FSP_TRIGGER         0x6d
#define FSP_DONE            0x6e
#define FSP_CLEAR_DONE      0x6f
#define FSP_WBF10           0x70        /* WBF bytes 10-14 */
#define FSP_OUTSIDE_SIZE    0x78
#define FSP_OUTSIDE_CTRL    0x79

#define CTRL_RESET          BIT(1)
#define CTRL_INT            BIT(2)
#define CTRL_THIRD_CMD      BIT(14)
#define CTRL_SECOND_CMD     BIT(15)
#define DONE_DONE           BIT(0)
#define OUTSIDE_EN          BIT(12)

#define FSP_MAX_CMDS        3
#define FSP_MAX_WSIZE       0xf         /* a command's 4-bit write size */
#define FSP_MAX_OUTSIDE     0xfff       /* FSP_OUTSIDE_SIZE's 12 bits */

/* QSPI bank */
#define QSPI_CS             0x0a
#define CS_SW_EN            BIT(0)
#define CS_SW_HIGH          BIT(1)

/* SPI NOR opcodes */
#define NOR_WRSR            0x01
#define NOR_PP              0x02
#define NOR_READ            0x03
#define NOR_WRDI            0x04
#define NOR_RDSR            0x05
#define NOR_WREN            0x06
#define NOR_FAST_READ       0x0b
#define NOR_WRSR3           0x11
#define NOR_RDSR3           0x15
#define NOR_SE              0x20
#define NOR_WRSR2           0x31
#define NOR_QPP             0x32
#define NOR_RDSR2           0x35
#define NOR_QPP_4IO         0x38
#define NOR_DOR             0x3b
#define NOR_BE32            0x52
#define NOR_RDSFDP          0x5a
#define NOR_CE              0x60
#define NOR_RSTEN           0x66
#define NOR_QOR             0x6b
#define NOR_RST             0x99
#define NOR_RDID            0x9f
#define NOR_DIOR            0xbb
#define NOR_WREAR           0xc5
#define NOR_CE2             0xc7
#define NOR_BE64            0xd8
#define NOR_QIOR            0xeb

#define SR1_WEL             BIT(1)
#define SR1_RW_MASK         0xfc        /* WIP and WEL are status */

/* SPI NAND opcodes */
#define NAND_PROGRAM_LOAD   0x02
#define NAND_READ_CACHE     0x03
#define NAND_WRDI           0x04
#define NAND_WREN           0x06
#define NAND_READ_CACHE_F   0x0b
#define NAND_GET_FEATURE    0x0f
#define NAND_PROGRAM_EXEC   0x10
#define NAND_PAGE_READ      0x13
#define NAND_SET_FEATURE    0x1f
#define NAND_PROGRAM_LOAD4  0x32
#define NAND_RPROGRAM_LOAD4 0x34
#define NAND_READ_CACHE_X2  0x3b
#define NAND_READ_CACHE_X4  0x6b
#define NAND_RPROGRAM_LOAD  0x84
#define NAND_READ_ID        0x9f
#define NAND_READ_CACHE_D2  0xbb
#define NAND_BLOCK_ERASE    0xd8
#define NAND_READ_CACHE_Q4  0xeb
#define NAND_RESET          0xff

/* Feature 0xC0, status */
#define NAND_ST_OIP         BIT(0)
#define NAND_ST_WEL         BIT(1)
#define NAND_ST_E_FAIL      BIT(2)
#define NAND_ST_P_FAIL      BIT(3)
#define NAND_FEAT_STATUS    2

/* NAND SNI fields */
#define NSNI_SPARE          0x20
#define NSNI_PAGE           0x22
#define NSNI_PAGES_PER_BLK  0x24
#define NSNI_BLOCKS         0x26
#define NSNI_CRC            0x1dc
#define NSNI_SIZE           0x200

/* This model's limit, as it holds the array in memory: 8 Gbit */
#define NAND_MAX_SIZE       (1 * GiB)

/* NOR SNI fields */
#define SNI_ID_CNT          0x10
#define SNI_ID              0x11
#define SNI_CRC             0x12c
#define SNI_SEARCH_END      0x10000
#define SNI_FALLBACK        0x20000

static void fsp_update_irq(SStarFspState *s)
{
    qemu_set_irq(s->irq, (s->fsp[FSP_DONE] & DONE_DONE) &&
                         (s->fsp[FSP_CTRL] & CTRL_INT));
}

/* The array offset of a NOR address, with the extended address */
static uint32_t nor_offset(SStarFspState *s, uint32_t addr)
{
    return ((uint32_t)s->ear << 24 | addr) & (s->size - 1);
}

/*
 * A finished erase or program: store the array bytes it changed in the
 * image, as far as the image reaches.
 */
static void flash_commit(SStarFspState *s, uint64_t start, uint64_t count)
{
    uint64_t end = MIN(start + count, (uint64_t)s->blk_len);

    if (!s->blk || !blk_is_writable(s->blk) || start >= end) {
        return;
    }
    if (blk_pwrite(s->blk, start, end - start, s->data + start, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: could not store flash bytes "
                      "0x%" PRIx64 "-0x%" PRIx64 " in the image\n",
                      TYPE_SSTAR_FSP, start, end - 1);
    }
}

static void nor_erase(SStarFspState *s, uint32_t addr, uint32_t len)
{
    uint32_t off;

    if (!s->wel) {
        return;
    }
    off = nor_offset(s, addr) & ~(len - 1);
    memset(s->data + off, 0xff, len);
    flash_commit(s, off, len);
}

/* Dummy bytes between the address and the data, by opcode */
static int nor_dummy_bytes(uint8_t cmd)
{
    switch (cmd) {
    case NOR_READ:
        return 0;
    case NOR_QIOR:
        return 3;               /* 2 mode and 4 wait clocks on 4 lines */
    default:
        return 1;               /* 8 clocks; 0xBB: 4 mode clocks, 2 lines */
    }
}

static uint8_t nor_xfer(SStarFspState *s, uint8_t out)
{
    uint8_t last = s->cmd;
    uint32_t n;

    if (s->pos++ == 0) {
        s->cmd = out;
        s->addr = 0;
        switch (out) {
        case NOR_RST:
            /* Only straight after the enable; back to 3-byte addresses */
            if (last == NOR_RSTEN) {
                s->wel = false;
                s->ear = 0;
            }
            break;
        case NOR_WREN:
            s->wel = true;
            break;
        case NOR_WRDI:
            s->wel = false;
            break;
        case NOR_CE:
        case NOR_CE2:
            nor_erase(s, 0, s->size);
            break;
        }
        return 0xff;
    }
    n = s->pos - 2;             /* bytes after the opcode */

    switch (s->cmd) {
    case NOR_RDID:
        return n < s->id_len ? s->id[n] : 0;
    case NOR_RDSR:
        return (s->sr[0] & SR1_RW_MASK) | (s->wel ? SR1_WEL : 0);
    case NOR_RDSR2:
        return s->sr[1];
    case NOR_RDSR3:
        return s->sr[2];
    case NOR_WRSR:
        if (s->wel && n < 2) {
            s->sr[n] = out;
        }
        return 0xff;
    case NOR_WRSR2:
    case NOR_WRSR3:
        if (s->wel && n == 0) {
            s->sr[s->cmd == NOR_WRSR2 ? 1 : 2] = out;
        }
        return 0xff;
    case NOR_WREAR:
        if (s->wel && n == 0) {
            s->ear = out;
        }
        return 0xff;
    case NOR_READ:
    case NOR_FAST_READ:
    case NOR_DOR:
    case NOR_QOR:
    case NOR_DIOR:
    case NOR_QIOR:
    case NOR_RDSFDP:
        if (n < 3) {
            s->addr = s->addr << 8 | out;
            return 0xff;
        }
        if (n < 3 + nor_dummy_bytes(s->cmd)) {
            return 0xff;
        }
        if (s->cmd == NOR_RDSFDP) {
            uint32_t a = s->addr++;

            return a < sizeof(s->sfdp) ? s->sfdp[a] : 0xff;
        }
        return s->data[nor_offset(s, s->addr++)];
    case NOR_PP:
    case NOR_QPP:
    case NOR_QPP_4IO:
        if (n < 3) {
            s->addr = s->addr << 8 | out;
        } else if (s->wel) {
            /* The address wraps within the 256-byte page */
            uint32_t a = (s->addr & ~0xff) | ((s->addr + n - 3) & 0xff);
            uint32_t off = nor_offset(s, a);

            s->data[off] &= out;
        }
        return 0xff;
    case NOR_SE:
    case NOR_BE32:
    case NOR_BE64:
        if (n < 3) {
            s->addr = s->addr << 8 | out;
        }
        if (n == 2) {
            nor_erase(s, s->addr, s->cmd == NOR_SE ? 4 * KiB :
                                  s->cmd == NOR_BE32 ? 32 * KiB : 64 * KiB);
        }
        return 0xff;
    case NOR_RSTEN:
    case NOR_RST:
        return 0xff;
    default:
        if (n == 0) {
            qemu_log_mask(LOG_UNIMP, "%s: SPI NOR opcode 0x%02x\n",
                          TYPE_SSTAR_FSP, s->cmd);
        }
        return 0xff;
    }
}

static uint32_t nand_column(SStarFspState *s, uint32_t col)
{
    /* Above the page and spare: a plane select, ignored */
    return col & (pow2ceil(s->page_size) * 2 - 1);
}

static uint8_t nand_cache_byte(SStarFspState *s, uint32_t col)
{
    col = nand_column(s, col);
    return col < s->cache_len ? s->cache[col] : 0xff;
}

static void nand_page_read(SStarFspState *s, uint32_t page)
{
    uint64_t off = (uint64_t)page * s->page_size;

    memset(s->cache, 0xff, s->cache_len);
    if (off + s->page_size <= s->size) {
        memcpy(s->cache, s->data + off, s->page_size);
        memcpy(s->cache + s->page_size,
               s->spare + (uint64_t)page * s->spare_size, s->spare_size);
    }
}

static void nand_program(SStarFspState *s, uint32_t page)
{
    uint64_t off = (uint64_t)page * s->page_size;
    uint8_t *spare = s->spare + (uint64_t)page * s->spare_size;

    if (!s->wel || off + s->page_size > s->size) {
        s->feature[NAND_FEAT_STATUS] |= NAND_ST_P_FAIL;
        return;
    }
    for (uint32_t i = 0; i < s->page_size; i++) {
        s->data[off + i] &= s->cache[i];
    }
    for (uint32_t i = 0; i < s->spare_size; i++) {
        spare[i] &= s->cache[s->page_size + i];
    }
    flash_commit(s, off, s->page_size);
}

static void nand_erase(SStarFspState *s, uint32_t page)
{
    uint32_t first = page - page % s->pages_per_block;
    uint64_t off = (uint64_t)first * s->page_size;
    uint32_t len = s->pages_per_block * s->page_size;

    if (!s->wel || off + len > s->size) {
        s->feature[NAND_FEAT_STATUS] |= NAND_ST_E_FAIL;
        return;
    }
    memset(s->data + off, 0xff, len);
    memset(s->spare + (uint64_t)first * s->spare_size, 0xff,
           s->pages_per_block * s->spare_size);
    flash_commit(s, off, len);
}

static int nand_feature_index(uint8_t addr)
{
    switch (addr) {
    case 0xa0:
        return 0;
    case 0xb0:
        return 1;
    case 0xc0:
        return NAND_FEAT_STATUS;
    case 0xd0:
        return 3;
    default:
        return -1;
    }
}

/*
 * Filler bytes between the column and the data: eight dummy clocks, at
 * the command's data width. Not confirmed on silicon: parts whose SNI
 * asks for other dummy counts.
 */
static int nand_dummy_bytes(uint8_t cmd)
{
    switch (cmd) {
    case NAND_READ_CACHE_D2:
        return 2;
    case NAND_READ_CACHE_Q4:
        return 4;
    default:
        return 1;
    }
}

static uint8_t nand_xfer(SStarFspState *s, uint8_t out)
{
    uint32_t n;
    int f;

    if (s->pos++ == 0) {
        s->cmd = out;
        s->addr = 0;
        switch (out) {
        case NAND_RESET:
            s->feature[NAND_FEAT_STATUS] = 0;
            s->wel = false;
            break;
        case NAND_WREN:
            s->wel = true;
            break;
        case NAND_WRDI:
            s->wel = false;
            break;
        case NAND_PROGRAM_LOAD:
        case NAND_PROGRAM_LOAD4:
            memset(s->cache, 0xff, s->cache_len);
            break;
        }
        return 0xff;
    }
    n = s->pos - 2;             /* bytes after the opcode */

    switch (s->cmd) {
    case NAND_READ_ID:
        /* one address byte, then the ID */
        return n == 0 ? 0xff : n - 1 < s->id_len ? s->id[n - 1] : 0;
    case NAND_GET_FEATURE:
        if (n == 0) {
            s->addr = out;
            return 0xff;
        }
        f = nand_feature_index(s->addr);
        if (f == NAND_FEAT_STATUS) {
            return (s->feature[f] & ~NAND_ST_WEL) | (s->wel ? NAND_ST_WEL : 0);
        }
        return f < 0 ? 0 : s->feature[f];
    case NAND_SET_FEATURE:
        if (n == 0) {
            s->addr = out;
        } else if (n == 1) {
            f = nand_feature_index(s->addr);
            if (f >= 0 && f != NAND_FEAT_STATUS) {
                s->feature[f] = out;
            }
        }
        return 0xff;
    case NAND_PAGE_READ:
    case NAND_PROGRAM_EXEC:
    case NAND_BLOCK_ERASE:
        if (n < 3) {
            s->addr = s->addr << 8 | out;
        }
        if (n == 2) {
            s->feature[NAND_FEAT_STATUS] &= ~(NAND_ST_E_FAIL |
                                              NAND_ST_P_FAIL);
            if (s->cmd == NAND_PAGE_READ) {
                nand_page_read(s, s->addr);
            } else if (s->cmd == NAND_PROGRAM_EXEC) {
                nand_program(s, s->addr);
                s->wel = false;
            } else {
                nand_erase(s, s->addr);
                s->wel = false;
            }
        }
        return 0xff;
    case NAND_READ_CACHE:
    case NAND_READ_CACHE_F:
    case NAND_READ_CACHE_X2:
    case NAND_READ_CACHE_X4:
    case NAND_READ_CACHE_D2:
    case NAND_READ_CACHE_Q4:
        if (n < 2) {
            s->addr = s->addr << 8 | out;
            return 0xff;
        }
        if (n < 2 + nand_dummy_bytes(s->cmd)) {
            return 0xff;
        }
        return nand_cache_byte(s, s->addr++);
    case NAND_PROGRAM_LOAD:
    case NAND_PROGRAM_LOAD4:
    case NAND_RPROGRAM_LOAD:
    case NAND_RPROGRAM_LOAD4:
        if (n < 2) {
            s->addr = s->addr << 8 | out;
        } else {
            uint32_t col = nand_column(s, s->addr++);

            if (col < s->cache_len) {
                s->cache[col] = out;
            }
        }
        return 0xff;
    default:
        if (n == 0) {
            qemu_log_mask(LOG_UNIMP, "%s: SPI NAND opcode 0x%02x\n",
                          TYPE_SSTAR_FSP, s->cmd);
        }
        return 0xff;
    }
}

/* Chip select: the end of a command lets a program or erase finish */
static void flash_select(SStarFspState *s, bool sel)
{
    if (sel == s->selected) {
        return;
    }
    s->selected = sel;
    if (sel) {
        s->pos = 0;
        return;
    }
    if (s->pos && !s->nand) {
        switch (s->cmd) {
        case NOR_PP:
        case NOR_QPP:
        case NOR_QPP_4IO:
            /* The page program runs now; data bytes only if any came */
            if (s->wel && s->pos > 4) {
                flash_commit(s, nor_offset(s, s->addr & ~0xff), 256);
            }
            s->wel = false;
            break;
        case NOR_WRSR:
        case NOR_WRSR2:
        case NOR_WRSR3:
        case NOR_WREAR:
        case NOR_SE:
        case NOR_BE32:
        case NOR_BE64:
        case NOR_CE:
        case NOR_CE2:
            s->wel = false;
            break;
        }
    }
}

static uint8_t flash_xfer(SStarFspState *s, uint8_t out)
{
    if (!s->selected) {
        return 0xff;
    }
    return s->nand ? nand_xfer(s, out) : nor_xfer(s, out);
}

static bool sw_cs(SStarFspState *s)
{
    return s->qspi[QSPI_CS] & CS_SW_EN;
}

static void qspi_cs_update(SStarFspState *s)
{
    if (sw_cs(s)) {
        flash_select(s, !(s->qspi[QSPI_CS] & CS_SW_HIGH));
    } else {
        flash_select(s, false);
    }
}

static uint8_t fsp_buf_byte(SStarFspState *s, int base, int k)
{
    return extract32(s->fsp[base + k / 2], (k & 1) * 8, 8);
}

static uint8_t fsp_wbf(SStarFspState *s, int k)
{
    return k < 10 ? fsp_buf_byte(s, FSP_WBF0, k)
                  : fsp_buf_byte(s, FSP_WBF10, k - 10);
}

static void fsp_rbf_set(SStarFspState *s, int k, uint8_t v)
{
    if (k < SSTAR_FSP_RBF_SIZE) {
        uint16_t *r = &s->fsp[FSP_RBF0 + k / 2];

        *r = deposit32(*r, (k & 1) * 8, 8, v);
    }
}

static int fsp_num_cmds(SStarFspState *s)
{
    uint16_t ctrl = s->fsp[FSP_CTRL];

    return ctrl & CTRL_THIRD_CMD ? FSP_MAX_CMDS :
           ctrl & CTRL_SECOND_CMD ? 2 : 1;
}

/*
 * Run a fire from command @c0, write byte @b0. Command c sends its WBF
 * bytes, then receives its RBF bytes; the buffers' positions run on from
 * one command to the next (not confirmed on silicon). Without the
 * software chip select each command is one selection of the part. With
 * the outside write buffer on, its data stands in for WBF byte n of
 * command m, and the fire waits for it. The guest may write the registers
 * while it waits: the command it waits in always goes on to its end, and
 * lets go of the part.
 */
static void fsp_run(SStarFspState *s, int c0, int b0)
{
    uint16_t octrl = s->fsp[FSP_OUTSIDE_CTRL];
    bool outside = octrl & OUTSIDE_EN;
    int ocmd = extract32(octrl, 8, 4);
    int obyte = extract32(octrl, 0, 8);
    int cmds = MAX(fsp_num_cmds(s), c0 + 1);
    int wpos = 0, rpos = 0;

    for (int c = 0; c < cmds; c++) {
        int wsize = extract32(s->fsp[FSP_WSIZE], 4 * c, 4);
        int rsize = extract32(s->fsp[FSP_RSIZE], 4 * c, 4);

        if (c < c0) {
            wpos += wsize;
            rpos += rsize;
            continue;
        }
        if (!sw_cs(s) && (c > c0 || b0 == 0)) {
            flash_select(s, true);
        }
        for (int b = c == c0 ? b0 : 0; b <= wsize; b++) {
            if (outside && c == ocmd && b == obyte) {
                if (s->outside_left) {
                    s->outside_wait = true;
                    s->resume_cmd = c;
                    s->resume_byte = b + 1;
                    return;
                }
                continue;
            }
            if (b < wsize && wpos + b < SSTAR_FSP_WBF_SIZE) {
                flash_xfer(s, fsp_wbf(s, wpos + b));
            }
        }
        wpos += wsize;
        for (int b = 0; b < rsize; b++) {
            fsp_rbf_set(s, rpos++, flash_xfer(s, 0xff));
        }
        if (!sw_cs(s)) {
            flash_select(s, false);
        }
    }
    s->outside_wait = false;
    s->fsp[FSP_DONE] |= DONE_DONE;
    fsp_update_irq(s);
}

/*
 * End a fire that still waits for its outside bytes, with no done bit
 * (not confirmed on silicon). The part is let go of, as at the end of a
 * fire, unless software holds its chip select.
 */
static void fsp_abandon(SStarFspState *s)
{
    if (!s->outside_wait) {
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: fire given up, %u outside bytes "
                  "short\n", TYPE_SSTAR_FSP, s->outside_left);
    s->outside_wait = false;
    s->outside_left = 0;
    if (!sw_cs(s)) {
        flash_select(s, false);
    }
}

static void fsp_trigger(SStarFspState *s)
{
    uint32_t osize = s->fsp[FSP_OUTSIDE_SIZE] & FSP_MAX_OUTSIDE;

    fsp_abandon(s);
    /* The register holds the byte count plus one */
    s->outside_left = (s->fsp[FSP_OUTSIDE_CTRL] & OUTSIDE_EN) && osize ?
                      osize - 1 : 0;
    s->fsp[FSP_DONE] &= ~DONE_DONE;
    fsp_update_irq(s);
    /* not confirmed on silicon: a fire runs whatever CTRL bit 0 holds */
    fsp_run(s, 0, 0);
    /* A BDMA channel started before the fire has been held for this */
    for (int i = 0; i < SSTAR_FSP_NUM_DRQ && s->outside_wait; i++) {
        qemu_irq_pulse(s->drq[i]);
    }
}

uint32_t sstar_fsp_outside_write(SStarFspState *s, const uint8_t *buf,
                                 uint32_t len)
{
    uint32_t i;

    if (!s->outside_wait) {
        return 0;
    }
    for (i = 0; i < len && s->outside_left; i++, s->outside_left--) {
        flash_xfer(s, buf[i]);
    }
    if (!s->outside_left) {
        fsp_run(s, s->resume_cmd, s->resume_byte);
    }
    return i;
}

void sstar_fsp_outside_claim(SStarFspState *s)
{
    for (int i = 0; i < SSTAR_FSP_NUM_DRQ; i++) {
        qemu_irq_pulse(s->drop[i]);
    }
}

void sstar_fsp_read(SStarFspState *s, uint32_t addr, uint8_t *buf,
                    uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = s->nand ? nand_cache_byte(s, addr + i)
                         : s->data[nor_offset(s, addr + i)];
    }
}

bool sstar_fsp_rom_read(SStarFspState *s, uint32_t offset, uint8_t *buf,
                        uint32_t len)
{
    if (offset > s->size || len > s->size - offset) {
        return false;
    }
    memcpy(buf, s->data + offset, len);
    return true;
}

static uint64_t sstar_fsp_read_reg(void *opaque, hwaddr addr, unsigned size)
{
    SStarFspState *s = SSTAR_FSP(opaque);

    return sstar_riu_slot_read(s->fsp[SSTAR_RIU_REG(addr)], addr, size);
}

static void sstar_fsp_write_reg(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    SStarFspState *s = SSTAR_FSP(opaque);
    uint32_t r = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->fsp[r], addr, size, value);

    switch (r) {
    case FSP_RBF0 ... FSP_RBF0 + 4:
    case FSP_DONE:
        return;
    case FSP_TRIGGER:
        if (v & 1) {
            fsp_trigger(s);
        }
        return;
    case FSP_CLEAR_DONE:
        if (v & 1) {
            s->fsp[FSP_DONE] = 0;
            fsp_update_irq(s);
        }
        return;
    case FSP_CTRL:
        s->fsp[r] = v;
        /* The bit reads back: a write of the other byte is no reset */
        if (sstar_riu_slot_write(0, addr, size, value) & CTRL_RESET) {
            /*
             * Every known driver writes this bit before each program, and
             * before it starts the BDMA channel that feeds it. So a fire
             * still waiting by now, or a channel still held, is left from
             * a program given up. Not confirmed on silicon: that the
             * write ends the fire and voids the channel's bytes.
             */
            fsp_abandon(s);
            sstar_fsp_outside_claim(s);
        }
        fsp_update_irq(s);
        return;
    case FSP_OUTSIDE_CTRL:
        s->fsp[r] = v;
        if (!(v & OUTSIDE_EN)) {
            /* The SDK's drivers do this last, after a failed program too */
            fsp_abandon(s);
        }
        return;
    default:
        s->fsp[r] = v;
    }
}

static const MemoryRegionOps sstar_fsp_ops = {
    .read = sstar_fsp_read_reg,
    .write = sstar_fsp_write_reg,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t sstar_qspi_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarFspState *s = SSTAR_FSP(opaque);

    return sstar_riu_slot_read(s->qspi[SSTAR_RIU_REG(addr)], addr, size);
}

static void sstar_qspi_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    SStarFspState *s = SSTAR_FSP(opaque);
    uint32_t r = SSTAR_RIU_REG(addr);

    s->qspi[r] = sstar_riu_slot_write(s->qspi[r], addr, size, value);
    if (r == QSPI_CS) {
        qspi_cs_update(s);
    }
}

static const MemoryRegionOps sstar_qspi_ops = {
    .read = sstar_qspi_read,
    .write = sstar_qspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* The CPU window: window offset A reads flash byte A */
static uint64_t sstar_fsp_window_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    SStarFspState *s = SSTAR_FSP(opaque);
    uint8_t buf[8];

    sstar_fsp_read(s, addr, buf, size);
    return ldn_le_p(buf, size);
}

static void sstar_fsp_window_write(void *opaque, hwaddr addr, uint64_t value,
                                   unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: the window at 0x%" HWADDR_PRIx
                  " only reads the flash; a %u-byte store of 0x%" PRIx64
                  " is dropped\n", TYPE_SSTAR_FSP, addr, size, value);
}

static const MemoryRegionOps sstar_fsp_window_ops = {
    .read = sstar_fsp_window_read,
    .write = sstar_fsp_window_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

/*
 * The SNI the vendor boot chain finds: from the IPL's size rounded up to
 * 4 KiB, every 4 KiB below 64 KiB, else at 128 KiB; magic, then a zlib
 * CRC32 over 0x000-0x12B.
 */
static bool nor_find_sni(SStarFspState *s)
{
    uint32_t start = ROUND_UP(lduw_le_p(s->data + 8), 4 * KiB);
    uint32_t off;

    for (off = start; off <= SNI_SEARCH_END; off += 4 * KiB) {
        const uint8_t *sni;
        uint8_t cnt;

        if (off == SNI_SEARCH_END) {
            off = SNI_FALLBACK;
        }
        if (off + SNI_CRC + 4 > s->size) {
            break;
        }
        sni = s->data + off;
        cnt = sni[SNI_ID_CNT];
        if (!memcmp(sni, SSTAR_SNI_MAGIC, 16) &&
            crc32(0, sni, SNI_CRC) == (uint32_t)ldl_le_p(sni + SNI_CRC) &&
            cnt && cnt <= SSTAR_SNI_ID_MAX) {
            memcpy(s->id, sni + SNI_ID, cnt);
            s->id_len = cnt;
            return true;
        }
        if (off == SNI_FALLBACK) {
            break;
        }
    }
    return false;
}

/*
 * A SPI NAND image starts with its SNI: magic, then a zlib CRC32 over
 * 0x000-0x1DB. The geometry must be one a part can have.
 */
static bool nand_probe_sni(SStarFspState *s, Error **errp)
{
    uint8_t sni[NSNI_SIZE];
    uint64_t size;
    uint8_t cnt;

    if (s->blk_len < NSNI_SIZE ||
        blk_pread(s->blk, 0, NSNI_SIZE, sni, 0) < 0 ||
        memcmp(sni, SSTAR_SNI_MAGIC, 16) ||
        crc32(0, sni, NSNI_CRC) != (uint32_t)ldl_le_p(sni + NSNI_CRC)) {
        return false;
    }
    s->spare_size = lduw_le_p(sni + NSNI_SPARE);
    s->page_size = lduw_le_p(sni + NSNI_PAGE);
    s->pages_per_block = lduw_le_p(sni + NSNI_PAGES_PER_BLK);
    cnt = sni[SNI_ID_CNT];
    if (!is_power_of_2(s->page_size) || s->page_size < 512 ||
        !s->pages_per_block || !lduw_le_p(sni + NSNI_BLOCKS) ||
        s->spare_size > s->page_size || !cnt || cnt > SSTAR_SNI_ID_MAX) {
        error_setg(errp, "the SPI NAND image's SNI has a bad geometry");
        return false;
    }
    size = (uint64_t)s->page_size * s->pages_per_block *
           lduw_le_p(sni + NSNI_BLOCKS);
    if (size > NAND_MAX_SIZE) {
        error_setg(errp, "the SPI NAND image's SNI gives a part of %" PRIu64
                   " MiB; the most is %" PRIu64 " MiB", size / MiB,
                   NAND_MAX_SIZE / MiB);
        return false;
    }
    s->size = size;
    memcpy(s->id, sni + SNI_ID, cnt);
    s->id_len = cnt;
    s->nand = true;
    return true;
}

static void nor_set_id(SStarFspState *s)
{
    uint32_t wire;

    if (s->jedec) {
        s->id[0] = s->jedec >> 16;
        s->id[1] = s->jedec >> 8;
        s->id[2] = s->jedec;
        s->id_len = 3;
        return;
    }
    if (nor_find_sni(s)) {
        return;
    }
    wire = ingenic_sfc_nor_rdid(s->size, 0);
    s->id[0] = wire;
    s->id[1] = wire >> 8;
    s->id[2] = wire >> 16;
    s->id_len = 3;
}

static void sstar_fsp_realize(DeviceState *dev, Error **errp)
{
    SStarFspState *s = SSTAR_FSP(dev);

    s->blk_len = 0;
    s->size = 16 * MiB;
    if (s->blk) {
        uint64_t perm = BLK_PERM_CONSISTENT_READ |
                        (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0);

        if (blk_set_perm(s->blk, perm, BLK_PERM_ALL, errp) < 0) {
            return;
        }
        s->blk_len = blk_getlength(s->blk);
        if (s->blk_len < 0) {
            error_setg(errp, "cannot get the flash image's size");
            return;
        }
        if (!nand_probe_sni(s, errp)) {
            if (*errp) {
                return;
            }
            s->size = ingenic_sfc_nor_size(s->blk_len);
        }
        if (s->blk_len > s->size) {
            error_setg(errp, "the flash image has %" PRId64 " bytes; %s "
                       "%" PRIu32 " MiB", s->blk_len,
                       s->nand ? "its SNI gives a SPI NAND of" :
                                 "the most a SPI NOR has here is",
                       (uint32_t)(s->size / MiB));
            return;
        }
    }
    s->data = g_malloc(s->size);
    memset(s->data, 0xff, s->size);
    if (s->blk && s->blk_len &&
        blk_pread(s->blk, 0, s->blk_len, s->data, 0) < 0) {
        error_setg(errp, "failed to read the flash image");
        g_clear_pointer(&s->data, g_free);
        return;
    }

    if (s->nand) {
        uint32_t pages = s->size / s->page_size;

        s->spare_len = pages * s->spare_size;
        s->spare = g_malloc(s->spare_len);
        memset(s->spare, 0xff, s->spare_len);
        s->cache_len = s->page_size + s->spare_size;
        s->cache = g_malloc(s->cache_len);
        memset(s->cache, 0xff, s->cache_len);
    } else {
        nor_set_id(s);
        ingenic_sfc_nor_sfdp(s->size, s->sfdp);
    }

    memory_region_init_io(&s->fsp_io, OBJECT(dev), &sstar_fsp_ops, s,
                          "sstar-fsp.fsp", SSTAR_FSP_BANK_SIZE);
    memory_region_init_io(&s->qspi_io, OBJECT(dev), &sstar_qspi_ops, s,
                          "sstar-fsp.qspi", SSTAR_FSP_BANK_SIZE);
    memory_region_init_io(&s->window, OBJECT(dev), &sstar_fsp_window_ops, s,
                          "sstar-fsp.window", SSTAR_FSP_WINDOW_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->fsp_io);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->qspi_io);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->window);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qdev_init_gpio_out_named(dev, s->drq, "drq", SSTAR_FSP_NUM_DRQ);
    qdev_init_gpio_out_named(dev, s->drop, "drop", SSTAR_FSP_NUM_DRQ);
}

static void sstar_fsp_unrealize(DeviceState *dev)
{
    SStarFspState *s = SSTAR_FSP(dev);

    g_free(s->data);
    g_free(s->spare);
    g_free(s->cache);
}

/* The image is this machine's to write: not once a migration has left it */
static bool flash_image_active(SStarFspState *s)
{
    GRAPH_RDLOCK_GUARD_MAINLOOP();

    return s->blk && blk_bs(s->blk) && !bdrv_is_inactive(blk_bs(s->blk));
}

/* Reset values are not known; the drivers write what they use first */
static void sstar_fsp_reset_hold(Object *obj, ResetType type)
{
    SStarFspState *s = SSTAR_FSP(obj);

    /*
     * The chip select goes: a page program under way runs with the bytes
     * it has, which are in the array already (not confirmed on silicon)
     */
    if (flash_image_active(s)) {
        flash_select(s, false);
    }
    memset(s->fsp, 0, sizeof(s->fsp));
    memset(s->qspi, 0, sizeof(s->qspi));
    s->outside_left = 0;
    s->outside_wait = false;
    s->selected = false;
    s->cmd = 0;
    s->pos = 0;
    s->wel = false;
    s->ear = 0;
    memset(s->feature, 0, sizeof(s->feature));
}

/*
 * Where a waiting fire goes on is an index into its commands and the WBF,
 * and what it waits for came from a 12-bit register. The rest of the state
 * is masked or checked where it is used.
 */
static int sstar_fsp_post_load(void *opaque, int version_id)
{
    SStarFspState *s = opaque;

    if (s->resume_cmd < 0 || s->resume_cmd >= FSP_MAX_CMDS ||
        s->resume_byte < 0 || s->resume_byte > FSP_MAX_WSIZE + 1 ||
        s->outside_left >= FSP_MAX_OUTSIDE) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_sstar_fsp = {
    .name = TYPE_SSTAR_FSP,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = sstar_fsp_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(fsp, SStarFspState, SSTAR_FSP_BANK_REGS),
        VMSTATE_UINT16_ARRAY(qspi, SStarFspState, SSTAR_FSP_BANK_REGS),
        VMSTATE_UINT32(outside_left, SStarFspState),
        VMSTATE_BOOL(outside_wait, SStarFspState),
        VMSTATE_INT32(resume_cmd, SStarFspState),
        VMSTATE_INT32(resume_byte, SStarFspState),
        VMSTATE_BOOL(selected, SStarFspState),
        VMSTATE_UINT8(cmd, SStarFspState),
        VMSTATE_UINT32(pos, SStarFspState),
        VMSTATE_UINT32(addr, SStarFspState),
        VMSTATE_BOOL(wel, SStarFspState),
        VMSTATE_UINT8_ARRAY(sr, SStarFspState, 3),
        VMSTATE_UINT8(ear, SStarFspState),
        VMSTATE_VBUFFER_UINT32(data, SStarFspState, 1, NULL, size),
        VMSTATE_UINT8_ARRAY(feature, SStarFspState, 4),
        VMSTATE_VBUFFER_UINT32(spare, SStarFspState, 1, NULL, spare_len),
        VMSTATE_VBUFFER_UINT32(cache, SStarFspState, 1, NULL, cache_len),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_fsp_props[] = {
    DEFINE_PROP_DRIVE("drive", SStarFspState, blk),
    DEFINE_PROP_UINT32("flash-jedec", SStarFspState, jedec, 0),
};

static void sstar_fsp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_fsp_realize;
    dc->unrealize = sstar_fsp_unrealize;
    dc->vmsd = &vmstate_sstar_fsp;
    device_class_set_props(dc, sstar_fsp_props);
    rc->phases.hold = sstar_fsp_reset_hold;
}

static const TypeInfo sstar_fsp_type_info = {
    .name = TYPE_SSTAR_FSP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarFspState),
    .class_init = sstar_fsp_class_init,
};

static void sstar_fsp_register_types(void)
{
    type_register_static(&sstar_fsp_type_info);
}

type_init(sstar_fsp_register_types)
