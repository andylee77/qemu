/*
 * Ingenic A1 SPI Flash Controller V2 (SFC) emulation
 *
 * SFC V2 flash model for the A1/T40/T41 XBurst2 SoCs. Supports PIO
 * reads, DMA descriptor chain reads, NOR erase and page-program with
 * writeback to the backing image, or a SPI NAND (nand-id).
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/ingenic-a1-sfc.h"
#include "hw/misc/ingenic-sfc-nor.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/runstate.h"
#include "system/address-spaces.h"
#include "trace.h"

/* A transfer between the controller and memory, as its DMA sees it */
static void sfc_dma(IngenicA1SfcState *s, hwaddr addr, void *buf, hwaddr len,
                    bool is_write)
{
    address_space_rw(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED, buf, len,
                     is_write);
}

static void ingenic_a1_sfc_writeback(IngenicA1SfcState *s,
                                     uint32_t offset, uint32_t len)
{
    BlockBackend *blk = s->blk;
    int ret;

    if (!blk) {
        return;
    }
    /* Past the end of a short image the flash lives in RAM only */
    if (offset >= MIN(s->flash_size, s->blk_len)) {
        return;
    }
    if (offset + len > MIN(s->flash_size, s->blk_len)) {
        len = MIN(s->flash_size, s->blk_len) - offset;
    }
    ret = blk_pwrite(blk, offset, len, &s->flash_data[offset], 0);
    if (ret < 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "ingenic-a1-sfc: write-back failed at "
                      "offset 0x%" PRIx32 " len %" PRIu32 ": %s\n",
                      offset, len, strerror(-ret));
    }
}

/* Register offsets */
#define SFC_GLB             0x0000
#define SFC_DEV_CONF        0x0004
#define SFC_DEV_STA_EXP     0x0008
#define SFC_DEV_STA_RT      0x000C
#define SFC_DEV_STA_MSK     0x0010
#define SFC_TRAN_CONF0      0x0014
#define SFC_TRAN_LEN        0x002C
#define SFC_DEV_ADDR0       0x0030
#define SFC_DEV_ADDR_PLUS0  0x0048
#define SFC_MEM_ADDR        0x0060
#define SFC_TRIG            0x0064
#define SFC_SR              0x0068
#define SFC_SCR             0x006C
#define SFC_INTC            0x0070
#define SFC_FSM             0x0074
#define SFC_CGE             0x0078
#define SFC_CMD_IDX         0x007C
#define SFC_COL_ADDR        0x0080
#define SFC_ROW_ADDR        0x0084
#define SFC_STA_ADDR0       0x0088
#define SFC_STA_ADDR1       0x008C
#define SFC_DES_ADDR        0x0090
#define SFC_GLB1            0x0094
#define SFC_DEV1_STA_RT     0x0098
#define SFC_TRAN_CONF1_BASE 0x009C
#define SFC_TRAN_CONF1_END  0x00B4
#define SFC_CDT_BASE        0x0800
#define SFC_CDT_END         0x0C00
#define SFC_DR              0x1000

/* SFC_TRIG bits */
#define TRIG_START      (1 << 0)
#define TRIG_STOP       (1 << 1)
#define TRIG_FLUSH      (1 << 2)

/* SFC_SR bits */
#define SR_RECE_REQ     (1 << 2)
#define SR_TRAN_REQ     (1 << 3)
#define SR_END          (1 << 4)

/* SFC_TRAN_CONF bits, also word 1 of a CDT entry */
#define TRAN_CMD_MSK    0xFFFF
#define TRAN_DATEEN     (1 << 16)
#define TRAN_POLL_EN    (1 << 25)

/* SFC_GLB bits */
#define GLB_OP_MODE     (1 << 6)
#define GLB_TRAN_DIR    (1 << 13)
#define GLB_CDT_EN      (1 << 14)
#define GLB_DES_EN      (1 << 15)

/* SFC_CMD_IDX bits, and the LINK bit in word 0 of a CDT entry */
#define CMD_IDX_WRITE   (1u << 30)
#define CMD_IDX_DATAEN  (1u << 31)
#define CDT_LINK        (1u << 31)

/* SPI NOR commands */
#define SPI_CMD_READ            0x03
#define SPI_CMD_FAST_READ       0x0B
#define SPI_CMD_READ_ID         0x9F
#define SPI_CMD_READ_STATUS     0x05
#define SPI_CMD_WRITE_ENABLE    0x06
#define SPI_CMD_WRITE_DISABLE   0x04
#define SPI_CMD_PAGE_PROGRAM    0x02
#define SPI_CMD_ERASE_4K        0x20
#define SPI_CMD_ERASE_32K       0x52
#define SPI_CMD_ERASE_64K       0xD8
#define SPI_CMD_ERASE_CHIP      0x60
#define SPI_CMD_READ_SR2        0x35
#define SPI_CMD_READ_SR3        0x15
#define SPI_CMD_WRITE_SR        0x01
#define SPI_CMD_WRITE_SR2       0x31
#define SPI_CMD_WRITE_SR3       0x11
#define SPI_CMD_READ_SFDP       0x5A
/*
 * What the Ingenic sfc-nor drivers issue on parts above 16 MiB and in
 * dual/quad mode, as on the T31 SFC. The address registers carry all 32
 * bits, so the address width never matters here.
 */
#define SPI_CMD_READ_4B         0x13
#define SPI_CMD_FAST_READ_4B    0x0C
#define SPI_CMD_DOR             0x3B
#define SPI_CMD_DOR_4B          0x3C
#define SPI_CMD_QOR             0x6B
#define SPI_CMD_QOR_4B          0x6C
#define SPI_CMD_DIOR            0xBB
#define SPI_CMD_DIOR_4B         0xBC
#define SPI_CMD_QIOR            0xEB
#define SPI_CMD_QIOR_4B         0xEC
#define SPI_CMD_PAGE_PROGRAM_4B 0x12
#define SPI_CMD_QPP             0x32
#define SPI_CMD_QPP_4B          0x34
#define SPI_CMD_QPP_ALT         0x38
#define SPI_CMD_ERASE_4K_4B     0x21
#define SPI_CMD_ERASE_32K_4B    0x5C
#define SPI_CMD_ERASE_64K_4B    0xDC
#define SPI_CMD_ERASE_CHIP_ALT  0xC7
#define SPI_CMD_EN4B            0xB7
#define SPI_CMD_EX4B            0xE9
#define SPI_CMD_RESET_EN        0x66
#define SPI_CMD_RESET           0x99
/*
 * GD25Q256 individual block protection and the extended address register,
 * as the 4.4 sfc-nor driver uses them on the T40 (GigaDevice datasheet)
 */
#define SPI_CMD_LOCK_BLOCK      0x36
#define SPI_CMD_UNLOCK_BLOCK    0x39
#define SPI_CMD_READ_LOCK       0x3D
#define SPI_CMD_LOCK_ALL        0x7E
#define SPI_CMD_UNLOCK_ALL      0x98
#define SPI_CMD_WRITE_EAR       0xC5
#define SPI_CMD_READ_EAR        0xC8

/* SR3 bit 0: ADS, the part is in 4-byte address mode */
#define SR3_ADS                 (1 << 0)
/* SR3 bit 2: WPS, individual block locks in force */
#define SR3_WPS                 (1 << 2)

static uint32_t ingenic_a1_sfc_sr(IngenicA1SfcState *s)
{
    uint32_t available = s->fifo_len - s->fifo_pos;
    if (available > 0x7f) {
        available = 0x7f;
    }
    return (s->sr & 0xffff) | (available << 16);
}

static void ingenic_a1_sfc_update_irq(IngenicA1SfcState *s)
{
    /*
     * SFC_INTC is a mask register: bit set = source MASKED. The
     * kernel writes 0x1f to mask all and 0 to unmask all.
     */
    qemu_set_irq(s->irq, (s->sr & ~s->intc) != 0);
}

static uint32_t sfc_get_threshold(IngenicA1SfcState *s)
{
    uint32_t t = (s->glb >> 7) & 0x3F;
    return t ? t : 31;
}

/*
 * RREQ and TREQ are levels (data in the FIFO at or above the threshold,
 * room for a threshold of words), so clearing one while its condition
 * still holds leaves it set. The refill done by the last DR read of a
 * chunk is such a case: a driver that drains and then clears RREQ must
 * see the next chunk's request. A short last chunk counts as at the
 * threshold. The conditions are the T21 programming manual's SFC_SR
 * RECE_REQ/TRAN_REQ definitions; the clear-versus-level behaviour is
 * inferred from drivers that clear after draining working on silicon.
 */
static void ingenic_a1_sfc_relevel(IngenicA1SfcState *s, uint32_t cleared)
{
    uint32_t threshold = sfc_get_threshold(s);
    uint32_t avail = s->fifo_len - s->fifo_pos;

    if ((cleared & SR_RECE_REQ) && avail &&
        (avail >= threshold || s->flash_pos + avail >= s->words_total)) {
        s->sr |= SR_RECE_REQ;
    }
    if ((cleared & SR_TRAN_REQ) && (s->writing || s->nand_pio_out) &&
        s->flash_pos < s->words_total && s->flash_pos % threshold == 0) {
        s->sr |= SR_TRAN_REQ;
    }
}

static void ingenic_a1_sfc_fill_fifo(IngenicA1SfcState *s)
{
    uint32_t threshold = sfc_get_threshold(s);
    uint32_t addr = s->xfer_addr + s->flash_pos * 4;
    uint32_t remaining = s->words_total - s->flash_pos;
    uint32_t chunk = remaining > threshold ? threshold : remaining;
    uint32_t i;

    for (i = 0; i < chunk; i++) {
        uint32_t faddr = addr + i * 4;
        if (s->fill_const) {
            s->fifo[i] = s->fill_word;
        } else if (s->sfdp) {
            s->fifo[i] = ingenic_sfc_nor_sfdp_word(s->flash_size, faddr);
        } else if (s->nand.id) {
            uint32_t off = (s->flash_pos + i) * 4;

            s->fifo[i] = off + 4 <= sizeof(s->nand_buf) ?
                         ldl_le_p(&s->nand_buf[off]) : 0xFFFFFFFF;
        } else {
            s->fifo[i] = ingenic_sfc_nor_word(s->flash_data, s->flash_size,
                                              faddr);
        }
    }
    s->fifo_pos = 0;
    s->fifo_len = chunk;
}

/* A register read: the flash answers one byte */
static void ingenic_a1_sfc_reply(IngenicA1SfcState *s, uint32_t v)
{
    s->fifo[0] = v;
    s->fifo_len = 1;
    s->fifo_pos = 0;
    s->words_total = 1;
    s->sr = SR_RECE_REQ;
}

/*
 * Individual block protection. With SR3.WPS set the part comes up with
 * every block locked and refuses to program or erase one until it is
 * unlocked; a lock covers a 64 KiB block, except in the first and last
 * 64 KiB where it covers one 4 KiB sector.
 */
static void nor_lock_span(IngenicA1SfcState *s, uint32_t addr,
                          uint32_t *first, uint32_t *n)
{
    if (addr < 64 * KiB || addr >= s->flash_size - 64 * KiB) {
        *first = addr / (4 * KiB);
        *n = 1;
    } else {
        *first = addr / (64 * KiB) * 16;
        *n = 16;
    }
}

static void nor_lock_set(IngenicA1SfcState *s, uint32_t addr, bool lock)
{
    uint32_t first, n;

    if (addr >= s->flash_size) {
        return;
    }
    nor_lock_span(s, addr, &first, &n);
    for (uint32_t i = first; i < first + n; i++) {
        if (lock) {
            s->lock[i / 8] |= 1 << (i % 8);
        } else {
            s->lock[i / 8] &= ~(1 << (i % 8));
        }
    }
}

static void nor_lock_all(IngenicA1SfcState *s, bool lock)
{
    if (s->lock_len) {
        memset(s->lock, lock ? 0xFF : 0, s->lock_len);
    }
}

static bool nor_locked(IngenicA1SfcState *s, uint32_t addr, uint32_t len)
{
    if (!(s->sr3 & SR3_WPS) || !len || addr >= s->flash_size) {
        return false;
    }
    len = MIN(len, s->flash_size - addr);
    for (uint32_t i = addr / (4 * KiB); i <= (addr + len - 1) / (4 * KiB);
         i++) {
        if (s->lock[i / 8] & (1 << (i % 8))) {
            return true;
        }
    }
    return false;
}

/* The data of a WRSR/WRSR2/WRSR3 burst arrived */
static void ingenic_a1_sfc_status_data(IngenicA1SfcState *s, uint32_t v)
{
    switch (s->status_cmd) {
    case SPI_CMD_WRITE_SR:
        /* WRSR with two data bytes also carries SR2 (QE) */
        if (s->tran_len >= 2) {
            s->sr2 = (v >> 8) & 0xFF;
        }
        break;
    case SPI_CMD_WRITE_SR2:
        s->sr2 = v & 0xFF;
        break;
    case SPI_CMD_WRITE_SR3:
        /* ADS is the part's own state: EN4B and EX4B set it */
        s->sr3 = (v & 0xFF & ~SR3_ADS) | (s->sr3 & SR3_ADS);
        break;
    case SPI_CMD_WRITE_EAR:
        s->ear = v & 0xFF;
        break;
    }
    s->status_cmd = 0;
    s->write_enabled = false;
    s->sr &= ~SR_TRAN_REQ;
    s->sr |= SR_END;
}

/*
 * SPI NAND, chosen by nand-id or nand-part (hw/misc/ingenic-spinand.c).
 * U-Boot issues one command per TRAN_CONF0 and moves the data by PIO.
 * Linux sets CDT_EN and starts a chain of CDT entries (CMD_IDX names the
 * first, each LINK bit the next): a command, a status poll, the data
 * phase, by PIO or by DMA through the descriptor chain at DES_ADDR. A
 * PIO data phase holds the chain until the guest has moved the data.
 */
/* One command on the bus; what it answers lands in nand_buf */
static void nand_command(IngenicA1SfcState *s, uint32_t xfer, uint32_t addr)
{
    bool dummy = ((xfer >> 26) & 7) || ((xfer >> 17) & 0x3f);

    ingenic_spinand_command(&s->nand, xfer & 0xff, addr, dummy, s->nand_buf,
                            sizeof(s->nand_buf));
}

/* Move len bytes between nand_buf and RAM: descriptor chain or MEM_ADDR */
static void nand_dma(IngenicA1SfcState *s, uint32_t len, bool to_ram)
{
    uint32_t des = s->v2_regs[0] & 0x1FFFFFFF;
    uint32_t done = 0;

    for (int n = 0; done < len && n < 256; n++) {
        uint32_t mem = s->mem_addr & 0x1FFFFFFF;
        uint32_t chunk = len - done;
        bool more = false;

        if (s->glb & GLB_DES_EN) {
            uint8_t d[16];      /* next, mem_addr, tran_len, link */

            if (!des) {
                break;
            }
            sfc_dma(s, des, d, sizeof(d), false);
            mem = ldl_le_p(&d[4]) & 0x1FFFFFFF;
            chunk = MIN(ldl_le_p(&d[8]), chunk);
            more = ldl_le_p(&d[12]);
            des = ldl_le_p(&d[0]) & 0x1FFFFFFF;
        }
        if (to_ram) {
            sfc_dma(s, mem, &s->nand_buf[done], chunk, true);
        } else {
            sfc_dma(s, mem, &s->nand_buf[done], chunk, false);
        }
        done += chunk;
        if (!more) {
            break;
        }
    }
}

/* The address register a CDT entry names: COL, ROW, STA0 or STA1 */
static uint32_t nand_cdt_addr(IngenicA1SfcState *s, uint32_t link)
{
    switch (link & 3) {
    case 0:
        return s->col_addr;
    case 1:
        return s->row_addr;
    default:
        return s->sta_addr[(link & 3) - 2];
    }
}

/*
 * A POLL_EN entry repeats its status read until the status matches
 * DEV_STA_EXP under DEV_STA_MSK (the entry's own in a CDT chain). While
 * the flash is busy, wait for it and run the entry again; a mismatch on
 * an idle flash ends the poll.
 */
static bool nand_poll_wait(IngenicA1SfcState *s, bool cdt, unsigned idx)
{
    uint32_t exp = cdt ? s->cdt[idx * 4 + 2] : s->dev_sta_exp;
    uint32_t msk = cdt ? s->cdt[idx * 4 + 3] : s->dev_sta_msk;
    int64_t until = ingenic_spinand_busy_until(&s->nand);

    if (!until || !((s->nand_buf[0] ^ exp) & msk & 0xff)) {
        return false;
    }
    s->dev_sta_rt = s->nand_buf[0];
    s->nand_poll = idx;
    timer_mod(&s->nand_poll_timer, until);
    return true;
}

static void nand_run(IngenicA1SfcState *s, unsigned idx);

static void nand_poll_again(void *opaque)
{
    IngenicA1SfcState *s = opaque;

    if (s->nand_poll >= 0) {
        unsigned idx = s->nand_poll;

        s->nand_poll = -1;
        nand_run(s, idx);
        ingenic_a1_sfc_update_irq(s);
    }
}

/*
 * Run the transfer from CDT entry idx, or the one in TRAN_CONF0 when
 * CDT_EN is clear, to the end of the chain or to a PIO data phase.
 */
static void nand_run(IngenicA1SfcState *s, unsigned idx)
{
    bool cdt = s->glb & GLB_CDT_EN;
    bool out = cdt ? s->cmd_idx & CMD_IDX_WRITE : s->glb & GLB_TRAN_DIR;
    uint32_t len = MIN(s->tran_len, (uint32_t)sizeof(s->nand_buf));

    for (unsigned n = 0; n < INGENIC_A1_SFC_CDT_ENTRIES; n++) {
        uint32_t link = cdt ? s->cdt[idx * 4] : 0;
        uint32_t xfer = cdt ? s->cdt[idx * 4 + 1] : s->tran_conf[0];
        uint32_t addr = cdt ? nand_cdt_addr(s, link) : s->dev_addr[0];
        uint32_t width = (xfer >> 26) & 7;
        bool data = (xfer & TRAN_DATEEN) && len &&
                    (!cdt || (s->cmd_idx & CMD_IDX_DATAEN));

        if (width < 4) {
            addr &= (1ULL << (8 * width)) - 1;
        }
        nand_command(s, xfer, addr);
        if ((xfer & TRAN_POLL_EN) && nand_poll_wait(s, cdt, idx)) {
            return;
        }
        idx = (idx + 1) % INGENIC_A1_SFC_CDT_ENTRIES;
        if (xfer & TRAN_POLL_EN) {
            s->dev_sta_rt = s->nand_buf[0];
        } else if (data && !(s->glb & GLB_OP_MODE)) {
            s->nand_resume = cdt && (link & CDT_LINK) ? idx : -1;
            s->flash_pos = 0;
            s->words_total = (s->tran_len + 3) / 4;
            if (out) {
                s->nand_pio_out = true;
                s->sr |= SR_TRAN_REQ;
            } else {
                ingenic_a1_sfc_fill_fifo(s);
                s->sr |= SR_RECE_REQ;
            }
            return;
        } else if (data) {
            nand_dma(s, len, !out);
            if (out) {
                ingenic_spinand_data(&s->nand, s->nand_buf, len);
            }
        }
        if (!(link & CDT_LINK)) {
            break;
        }
    }
    s->sr |= SR_END;
}

/* The guest moved a PIO data phase: apply it, run the rest of the chain */
static void nand_pio_done(IngenicA1SfcState *s)
{
    int next = s->nand_resume;

    if (s->nand_pio_out) {
        s->nand_pio_out = false;
        s->sr &= ~SR_TRAN_REQ;
        ingenic_spinand_data(&s->nand, s->nand_buf,
                             MIN(s->tran_len, (uint32_t)sizeof(s->nand_buf)));
    }
    s->nand_resume = -1;
    if (next >= 0) {
        nand_run(s, next);
    } else {
        s->sr |= SR_END;
    }
}

static void nand_dr_write(IngenicA1SfcState *s, uint32_t v)
{
    uint32_t off = s->flash_pos * 4;

    if (!s->nand_pio_out) {
        return;
    }
    if (off + 4 <= sizeof(s->nand_buf)) {
        stl_le_p(&s->nand_buf[off], v);
    }
    if (++s->flash_pos >= s->words_total) {
        nand_pio_done(s);
    } else if ((s->flash_pos % sfc_get_threshold(s)) == 0) {
        s->sr |= SR_TRAN_REQ;
    }
}

/* GLB.OP_MODE without descriptors: the data phase is DMA at MEM_ADDR */
static bool nor_dma_mode(IngenicA1SfcState *s)
{
    return (s->glb & (GLB_OP_MODE | GLB_DES_EN)) == GLB_OP_MODE;
}

static void nor_dma(IngenicA1SfcState *s, bool to_flash)
{
    uint32_t addr = s->xfer_addr;
    uint32_t mem = s->mem_addr & 0x1FFFFFFF;
    uint32_t len = addr < s->flash_size ?
                   MIN(s->tran_len, s->flash_size - addr) : 0;

    if (!to_flash) {
        sfc_dma(s, mem, &s->flash_data[addr], len, true);
    } else if (s->write_enabled && len && !nor_locked(s, addr, len)) {
        g_autofree uint8_t *buf = g_malloc(len);

        sfc_dma(s, mem, buf, len, false);
        for (uint32_t i = 0; i < len; i++) {
            s->flash_data[addr + i] &= buf[i];
        }
        ingenic_a1_sfc_writeback(s, addr, len);
    }
    if (to_flash) {
        s->write_enabled = false;
    }
    s->sr = SR_END;
}

static void sfdp_dma(IngenicA1SfcState *s)
{
    g_autofree uint8_t *buf = g_malloc(s->tran_len ? s->tran_len : 1);

    for (uint32_t i = 0; i < s->tran_len; i += 4) {
        uint8_t w[4];

        stl_le_p(w, ingenic_sfc_nor_sfdp_word(s->flash_size,
                                              s->xfer_addr + i));
        memcpy(buf + i, w, MIN(4u, s->tran_len - i));
    }
    sfc_dma(s, s->mem_addr & 0x1FFFFFFF, buf, s->tran_len, true);
    s->sr = SR_END;
}

/*
 * What a CDT run leaves in the registers, as a T41NQ reads them after its
 * reads and page programs: each entry's command in TRAN_CONF0's third
 * phase, its status match in DEV_STA_EXP and DEV_STA_MSK, and the address
 * it names in the DEV_ADDR of its kind, whether it sends one or not
 */
static void sfc_cdt_show(IngenicA1SfcState *s, unsigned idx)
{
    for (unsigned n = 0; n < INGENIC_A1_SFC_CDT_ENTRIES; n++) {
        uint32_t link = s->cdt[idx * 4];

        s->tran_conf[2] = s->cdt[idx * 4 + 1];
        s->dev_sta_exp = s->cdt[idx * 4 + 2];
        s->dev_sta_msk = s->cdt[idx * 4 + 3];
        s->dev_addr[link & 3] = nand_cdt_addr(s, link);
        if (!(link & CDT_LINK)) {
            break;
        }
        idx = (idx + 1) % INGENIC_A1_SFC_CDT_ENTRIES;
    }
}

static void ingenic_a1_sfc_do_transfer(IngenicA1SfcState *s)
{
    bool to_flash = (s->glb & GLB_TRAN_DIR) || (s->cmd_idx & (1u << 30));
    bool from_cdt = true;
    uint32_t cmd;
    uint32_t cdt_index = s->cmd_idx & 0x3F;
    uint32_t cdt_xfer = s->cdt[cdt_index * 4 + 1];

    if ((s->glb & GLB_CDT_EN) && cdt_xfer) {
        sfc_cdt_show(s, cdt_index);
    }
    if (s->nand.id) {
        s->fifo_pos = 0;
        s->fifo_len = 0;
        s->flash_pos = 0;
        s->words_total = 0;
        s->fill_const = false;
        s->sfdp = false;
        s->nand_pio_out = false;
        s->nand_resume = -1;
        s->nand_poll = -1;
        timer_del(&s->nand_poll_timer);
        s->sr = 0;
        nand_run(s, cdt_index);
        return;
    }

    /*
     * DMA descriptor chain mode: the kernel SFC driver sets GLB.DES_EN
     * and writes a descriptor chain address to SFC_DES_ADDR (0x90).
     * Each descriptor has: next_des_addr, mem_addr, tran_len, link.
     * Walk the chain, transfer data between flash and guest RAM.
     */
    if ((s->glb & GLB_DES_EN) && s->tran_len > 0) {
        uint32_t des_phys = s->v2_regs[0] & 0x1FFFFFFF;
        uint32_t flash_addr = s->row_addr ? s->row_addr : s->dev_addr[0];
        bool is_write = !!(s->cmd_idx & (1u << 30));

        if (des_phys) {
            uint32_t desc[4];
            sfc_dma(s, des_phys, desc, 16, false);
            if (desc[1] || desc[2]) {
                uint32_t max_iter = 256;
                while (des_phys && max_iter--) {
                    sfc_dma(s, des_phys, desc, 16, false);
                    uint32_t mem_phys = desc[1] & 0x1FFFFFFF;
                    uint32_t tran_len = desc[2];
                    if (mem_phys && tran_len > 0 &&
                        tran_len <= 16 * 1024 * 1024 &&
                        flash_addr < s->flash_size) {
                        uint32_t avail = s->flash_size - flash_addr;
                        uint32_t len = tran_len < avail ? tran_len : avail;
                        if (is_write && nor_locked(s, flash_addr, len)) {
                            /* the part refuses a locked block */
                        } else if (is_write) {
                            g_autofree uint8_t *buf = g_malloc(len);
                            sfc_dma(s, mem_phys, buf, len, false);
                            for (uint32_t j = 0; j < len; j++) {
                                s->flash_data[flash_addr + j] &= buf[j];
                            }
                            ingenic_a1_sfc_writeback(s, flash_addr, len);
                        } else {
                            sfc_dma(s, mem_phys, &s->flash_data[flash_addr],
                                    len, true);
                        }
                        flash_addr += len;
                    }
                    if (desc[3] == 0 || desc[0] == 0) {
                        break;
                    }
                    des_phys = desc[0] & 0x1FFFFFFF;
                }
                if (is_write) {
                    s->write_enabled = false;
                }
                s->sr = SR_END;
                ingenic_a1_sfc_update_irq(s);
                return;
            }
        }
        /* No valid descriptor: fall through to PIO path */
    }

    if (cdt_xfer != 0) {
        cmd = cdt_xfer & 0xFF;
        s->xfer_addr = ingenic_sfc_nor_wrap(s->flash_size, s->row_addr);
    } else {
        uint32_t cdt_word0 = s->cdt[cdt_index * 4];
        if (cdt_word0 != 0) {
            cmd = cdt_word0 & 0xFF;
            s->xfer_addr = ingenic_sfc_nor_wrap(s->flash_size, s->row_addr);
        } else {
            from_cdt = false;
            cmd = s->tran_conf[0] & TRAN_CMD_MSK;
            s->xfer_addr = ingenic_sfc_nor_wrap(s->flash_size,
                                                s->row_addr ? s->row_addr :
                                                s->dev_addr[0]);
        }
    }

    s->fifo_pos = 0;
    s->fifo_len = 0;
    s->flash_pos = 0;
    s->words_total = 0;
    s->sr = 0;
    s->fill_const = false;
    s->sfdp = false;
    s->discard = false;

    if (s->absent) {
        /* Nothing answers: reads see the data lines high */
        if (!to_flash && s->tran_len) {
            s->words_total = (s->tran_len + 3) / 4;
            s->fill_const = true;
            s->fill_word = 0xFFFFFFFF;
            ingenic_a1_sfc_fill_fifo(s);
            s->sr = SR_RECE_REQ;
        } else {
            s->sr = SR_END;
        }
        return;
    }

    /*
     * CDT multi-phase: if the command is WRITE_ENABLE and the CDT LINK
     * bit (bit 31 of word0) is set, the real operation is in the next
     * CDT entry. Follow the link to find the actual erase/program cmd.
     */
    if (cmd == SPI_CMD_WRITE_ENABLE) {
        uint32_t w0 = s->cdt[cdt_index * 4];
        if (w0 & (1u << 31)) {
            uint32_t next_idx = (cdt_index + 1) & 0x3F;
            uint32_t nw0 = s->cdt[next_idx * 4];
            uint32_t nw1 = s->cdt[next_idx * 4 + 1];
            uint32_t next_cmd = nw1 ? (nw1 & 0xFF) : (nw0 & 0xFF);
            if (next_cmd) {
                s->write_enabled = true;
                cmd = next_cmd;
            }
        }
    }

    trace_ingenic_a1_sfc_nor(cmd, s->xfer_addr, s->tran_len, s->glb);

    switch (cmd) {
    case SPI_CMD_READ:
    case SPI_CMD_FAST_READ:
    case SPI_CMD_READ_4B:
    case SPI_CMD_FAST_READ_4B:
    case SPI_CMD_DOR:
    case SPI_CMD_DOR_4B:
    case SPI_CMD_QOR:
    case SPI_CMD_QOR_4B:
    case SPI_CMD_DIOR:
    case SPI_CMD_DIOR_4B:
    case SPI_CMD_QIOR:
    case SPI_CMD_QIOR_4B:
        if (s->row_addr) {
            s->xfer_addr = ingenic_sfc_nor_wrap(s->flash_size, s->row_addr);
        }
        if (nor_dma_mode(s)) {
            nor_dma(s, false);
            break;
        }
        s->words_total = (s->tran_len + 3) / 4;
        ingenic_a1_sfc_fill_fifo(s);
        s->sr = SR_RECE_REQ;
        break;

    case SPI_CMD_READ_ID:
        ingenic_a1_sfc_reply(s, ingenic_sfc_nor_rdid(s->flash_size,
                                                     s->jedec_id));
        break;

    case SPI_CMD_READ_STATUS:
        ingenic_a1_sfc_reply(s, s->write_enabled ? 0x02 : 0x00);
        break;

    case SPI_CMD_READ_SR2:
        ingenic_a1_sfc_reply(s, s->sr2);
        break;

    case SPI_CMD_READ_SR3:
        ingenic_a1_sfc_reply(s, s->sr3);
        break;

    case SPI_CMD_READ_SFDP:
        if (nor_dma_mode(s)) {
            sfdp_dma(s);
            break;
        }
        s->sfdp = true;
        s->words_total = (s->tran_len + 3) / 4;
        ingenic_a1_sfc_fill_fifo(s);
        s->sr = SR_RECE_REQ;
        break;

    case SPI_CMD_WRITE_SR:
    case SPI_CMD_WRITE_SR2:
    case SPI_CMD_WRITE_SR3:
        /* The data arrives through SFC_DR like a page program */
        if (to_flash && s->tran_len) {
            s->words_total = (s->tran_len + 3) / 4;
            s->status_cmd = cmd;
            s->sr = SR_TRAN_REQ;
        } else {
            s->write_enabled = false;
            s->sr = SR_END;
        }
        break;

    case SPI_CMD_WRITE_ENABLE:
        s->write_enabled = true;
        s->sr = SR_END;
        break;

    case SPI_CMD_WRITE_DISABLE:
        s->write_enabled = false;
        s->sr = SR_END;
        break;

    case SPI_CMD_LOCK_BLOCK:
    case SPI_CMD_UNLOCK_BLOCK:
        if (s->write_enabled) {
            nor_lock_set(s, s->xfer_addr, cmd == SPI_CMD_LOCK_BLOCK);
        }
        s->write_enabled = false;
        s->sr = SR_END;
        break;

    case SPI_CMD_LOCK_ALL:
    case SPI_CMD_UNLOCK_ALL:
        if (s->write_enabled) {
            nor_lock_all(s, cmd == SPI_CMD_LOCK_ALL);
        }
        s->write_enabled = false;
        s->sr = SR_END;
        break;

    case SPI_CMD_READ_LOCK: {
        uint32_t first, n;

        nor_lock_span(s, MIN(s->xfer_addr, s->flash_size - 1), &first, &n);
        ingenic_a1_sfc_reply(s, s->lock[first / 8] & (1 << (first % 8)) ?
                                0xFF : 0x00);
        break;
    }

    case SPI_CMD_READ_EAR:
        ingenic_a1_sfc_reply(s, s->ear);
        break;

    case SPI_CMD_WRITE_EAR:
        /* The data arrives through SFC_DR like a status register write */
        if (to_flash && s->tran_len) {
            s->words_total = (s->tran_len + 3) / 4;
            s->status_cmd = cmd;
            s->sr = SR_TRAN_REQ;
        } else {
            s->write_enabled = false;
            s->sr = SR_END;
        }
        break;

    case SPI_CMD_EN4B:
        s->sr3 |= SR3_ADS;
        s->sr = SR_END;
        break;

    case SPI_CMD_EX4B:
        s->sr3 &= ~SR3_ADS;
        s->sr = SR_END;
        break;

    case SPI_CMD_RESET_EN:
    case SPI_CMD_RESET:
        s->sr = SR_END;
        break;

    case SPI_CMD_PAGE_PROGRAM:
    case SPI_CMD_PAGE_PROGRAM_4B:
    case SPI_CMD_QPP:
    case SPI_CMD_QPP_4B:
    case SPI_CMD_QPP_ALT:
        if (((s->glb & GLB_TRAN_DIR) || (s->cmd_idx & (1u << 30))) &&
            nor_dma_mode(s)) {
            nor_dma(s, true);
        } else if ((s->glb & GLB_TRAN_DIR) || (s->cmd_idx & (1u << 30))) {
            s->words_total = (s->tran_len + 3) / 4;
            s->writing = true;
            s->sr = SR_TRAN_REQ;
        } else {
            s->sr = SR_END;
        }
        break;

    case SPI_CMD_ERASE_4K:
    case SPI_CMD_ERASE_32K:
    case SPI_CMD_ERASE_64K:
    case SPI_CMD_ERASE_4K_4B:
    case SPI_CMD_ERASE_32K_4B:
    case SPI_CMD_ERASE_64K_4B:
    {
        uint32_t erase_sz =
            (cmd == SPI_CMD_ERASE_4K || cmd == SPI_CMD_ERASE_4K_4B) ? 4096 :
            (cmd == SPI_CMD_ERASE_32K || cmd == SPI_CMD_ERASE_32K_4B) ? 32768 :
            65536;
        uint32_t addr = s->xfer_addr;

        if (s->write_enabled && addr < s->flash_size &&
            (s->flash_size - addr) >= erase_sz &&
            !nor_locked(s, addr, erase_sz)) {
            memset(&s->flash_data[addr], 0xFF, erase_sz);
            ingenic_a1_sfc_writeback(s, addr, erase_sz);
        }
        s->write_enabled = false;
        s->sr = SR_END;
        break;
    }

    case SPI_CMD_ERASE_CHIP:
    case SPI_CMD_ERASE_CHIP_ALT:
        if (s->write_enabled && !nor_locked(s, 0, s->flash_size)) {
            memset(s->flash_data, 0xFF, s->flash_size);
            ingenic_a1_sfc_writeback(s, 0, s->flash_size);
        }
        s->write_enabled = false;
        s->sr = SR_END;
        break;

    default:
        qemu_log_mask(LOG_UNIMP, "%s: SPI NOR opcode 0x%02x\n", __func__, cmd);
        /*
         * The controller runs the data phase it is given whatever the
         * opcode: reads see zeros, written data goes nowhere.
         */
        if (!from_cdt && (s->tran_conf[0] & TRAN_DATEEN) && s->tran_len) {
            s->words_total = (s->tran_len + 3) / 4;
            if (to_flash) {
                s->discard = true;
                s->sr = SR_TRAN_REQ;
            } else {
                s->fill_const = true;
                s->fill_word = 0;
                ingenic_a1_sfc_fill_fifo(s);
                s->sr = SR_RECE_REQ;
            }
            break;
        }
        s->sr = SR_END;
        break;
    }
}

static uint64_t ingenic_a1_sfc_read(void *opaque, hwaddr offset,
                                    unsigned size)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(opaque);

    switch (offset) {
    case SFC_GLB:
        return s->glb;
    case SFC_DEV_CONF:
        return s->dev_conf;
    case SFC_DEV_STA_RT:
        return s->dev_sta_rt;
    case SFC_DEV_STA_EXP:
        return s->dev_sta_exp;
    case SFC_DEV_STA_MSK:
        return s->dev_sta_msk;
    case SFC_MEM_ADDR:
        return s->mem_addr;
    case SFC_TRAN_CONF0:
        return s->tran_conf[0];
    case SFC_TRAN_LEN:
        return s->tran_len;
    /* one device address (+ plus) register per transfer phase, 6 each */
    case SFC_DEV_ADDR0 ... SFC_DEV_ADDR0 + 0x14:
        return s->dev_addr[(offset - SFC_DEV_ADDR0) / 4];
    case SFC_DEV_ADDR_PLUS0 ... SFC_DEV_ADDR_PLUS0 + 0x14:
        return s->dev_addr_plus[(offset - SFC_DEV_ADDR_PLUS0) / 4];
    case SFC_TRIG:
        return 0;
    case SFC_SR:
        return ingenic_a1_sfc_sr(s);
    case SFC_INTC:
        return s->intc;
    case SFC_FSM:
        return 0x00010111;      /* idle, as a T40, T41 and A1 read it */
    case SFC_CGE:
        return s->cge;
    case SFC_CMD_IDX:
        return s->cmd_idx;
    case SFC_COL_ADDR:
        return s->col_addr;
    case SFC_ROW_ADDR:
        return s->row_addr;
    case SFC_STA_ADDR0:
    case SFC_STA_ADDR1:
        return s->sta_addr[(offset - SFC_STA_ADDR0) / 4];

    case SFC_DR:
        if (s->fifo_pos < s->fifo_len) {
            uint32_t val = s->fifo[s->fifo_pos++];
            s->flash_pos++;
            if (s->fifo_pos >= s->fifo_len) {
                s->sr &= ~SR_RECE_REQ;
                if (s->flash_pos >= s->words_total && s->nand.id) {
                    nand_pio_done(s);
                } else if (s->flash_pos >= s->words_total) {
                    s->sr |= SR_END;
                } else {
                    ingenic_a1_sfc_fill_fifo(s);
                    s->sr |= SR_RECE_REQ;
                }
                ingenic_a1_sfc_update_irq(s);
            }
            return val;
        }
        return 0xFFFFFFFF;

    default:
        /* V2 extended registers: DES_ADDR through TRAN_CONF1[5] */
        if (offset >= SFC_DES_ADDR && offset < SFC_TRAN_CONF1_END) {
            return s->v2_regs[(offset - SFC_DES_ADDR) / 4];
        }
        /* TRAN_CONF[1..5] at offsets 0x18..0x28 */
        if (offset >= 0x18 && offset <= 0x28) {
            return s->tran_conf[(offset - SFC_TRAN_CONF0) / 4];
        }
        /* CDT read-back */
        if (offset >= SFC_CDT_BASE && offset < SFC_CDT_END) {
            uint32_t idx = (offset - SFC_CDT_BASE) / 4;
            if (idx < INGENIC_A1_SFC_CDT_ENTRIES * 4) {
                return s->cdt[idx];
            }
        }
        qemu_log_mask(LOG_UNIMP,
                      "%s: unimplemented read (offset 0x%04" HWADDR_PRIx ")\n",
                      __func__, offset);
        return 0;
    }
}

static void ingenic_a1_sfc_write(void *opaque, hwaddr offset,
                                 uint64_t value, unsigned size)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(opaque);

    switch (offset) {
    case SFC_DEV_STA_EXP:
        s->dev_sta_exp = (uint32_t)value;
        break;
    case SFC_DEV_STA_MSK:
        s->dev_sta_msk = (uint32_t)value;
        break;
    case SFC_GLB:
        s->glb = (uint32_t)value;
        break;
    case SFC_DEV_CONF:
        s->dev_conf = (uint32_t)value;
        break;
    case SFC_TRAN_CONF0:
        s->tran_conf[0] = (uint32_t)value;
        break;
    case SFC_TRAN_LEN:
        s->tran_len = (uint32_t)value;
        break;
    case SFC_DEV_ADDR0 ... SFC_DEV_ADDR0 + 0x14:
        s->dev_addr[(offset - SFC_DEV_ADDR0) / 4] = (uint32_t)value;
        break;
    case SFC_DEV_ADDR_PLUS0 ... SFC_DEV_ADDR_PLUS0 + 0x14:
        s->dev_addr_plus[(offset - SFC_DEV_ADDR_PLUS0) / 4] = (uint32_t)value;
        break;
    case SFC_MEM_ADDR:
    case SFC_DES_ADDR:
        /* One register: GLB.DES_EN says whether it names a descriptor */
        s->mem_addr = s->v2_regs[0] = (uint32_t)value;
        break;
    case SFC_INTC:
        s->intc = (uint32_t)value;
        ingenic_a1_sfc_update_irq(s);
        break;
    case SFC_CGE:
        s->cge = (uint32_t)value;
        break;
    case SFC_CMD_IDX:
        s->cmd_idx = (uint32_t)value;
        break;
    case SFC_COL_ADDR:
        s->col_addr = (uint32_t)value;
        break;
    case SFC_ROW_ADDR:
        s->row_addr = (uint32_t)value;
        break;
    case SFC_STA_ADDR0:
    case SFC_STA_ADDR1:
        s->sta_addr[(offset - SFC_STA_ADDR0) / 4] = (uint32_t)value;
        break;

    case SFC_TRIG:
        if (value & TRIG_FLUSH) {
            s->fifo_pos = 0;
            s->fifo_len = 0;
        }
        if (value & TRIG_STOP) {
            s->sr = 0;
            s->nand_pio_out = false;
            s->nand_resume = -1;
            s->nand_poll = -1;
            timer_del(&s->nand_poll_timer);
        }
        if (value & TRIG_START) {
            ingenic_a1_sfc_do_transfer(s);
        }
        ingenic_a1_sfc_update_irq(s);
        break;

    case SFC_DR:
        if (s->nand.id) {
            nand_dr_write(s, (uint32_t)value);
            ingenic_a1_sfc_update_irq(s);
            break;
        }
        if (s->status_cmd) {
            ingenic_a1_sfc_status_data(s, (uint32_t)value);
            ingenic_a1_sfc_update_irq(s);
            break;
        }
        if (s->discard) {
            if (++s->flash_pos >= s->words_total) {
                s->discard = false;
                s->sr &= ~SR_TRAN_REQ;
                s->sr |= SR_END;
            }
            ingenic_a1_sfc_update_irq(s);
            break;
        }
        if (s->writing) {
            uint32_t faddr = s->xfer_addr + s->flash_pos * 4;
            faddr = ingenic_sfc_nor_wrap(s->flash_size, faddr);
            if (s->write_enabled && s->flash_size &&
                !nor_locked(s, faddr, 4)) {
                ingenic_sfc_nor_program_word(s->flash_data, s->flash_size,
                                             faddr, (uint32_t)value);
            }
            s->flash_pos++;
            if (s->flash_pos >= s->words_total) {
                if (s->write_enabled || s->writing) {
                    uint32_t bytes = s->flash_pos * 4;
                    ingenic_a1_sfc_writeback(s, s->xfer_addr, bytes);
                }
                s->writing = false;
                s->write_enabled = false;
                s->sr &= ~SR_TRAN_REQ;
                s->sr |= SR_END;
            } else if ((s->flash_pos % sfc_get_threshold(s)) == 0) {
                s->sr |= SR_TRAN_REQ;
            }
            ingenic_a1_sfc_update_irq(s);
        }
        break;

    case SFC_SCR:
        s->sr &= ~(uint32_t)value;
        ingenic_a1_sfc_relevel(s, value);
        ingenic_a1_sfc_update_irq(s);
        break;

    default:
        /* V2 extended registers */
        if (offset >= SFC_DES_ADDR && offset < SFC_TRAN_CONF1_END) {
            s->v2_regs[(offset - SFC_DES_ADDR) / 4] = (uint32_t)value;
            break;
        }
        /* TRAN_CONF[1..5] at offsets 0x18..0x28 */
        if (offset >= 0x18 && offset <= 0x28) {
            s->tran_conf[(offset - SFC_TRAN_CONF0) / 4] = (uint32_t)value;
            break;
        }
        /* CDT writes */
        if (offset >= SFC_CDT_BASE && offset < SFC_CDT_END) {
            uint32_t idx = (offset - SFC_CDT_BASE) / 4;
            if (idx < INGENIC_A1_SFC_CDT_ENTRIES * 4) {
                s->cdt[idx] = (uint32_t)value;
            }
            break;
        }
        qemu_log_mask(LOG_UNIMP,
                      "%s: unimplemented write (offset 0x%04" HWADDR_PRIx
                      ", value 0x%08" PRIx64 ")\n",
                      __func__, offset, value);
        break;
    }
}

static const MemoryRegionOps ingenic_a1_sfc_ops = {
    .read = ingenic_a1_sfc_read,
    .write = ingenic_a1_sfc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

static void ingenic_a1_sfc_reset_hold(Object *obj, ResetType type)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(obj);

    /* As an SFC U-Boot leaves alone reads, a T41LQ's and an A1N's SFC1 */
    s->glb = 0x8f;
    s->dev_conf = 0x27;
    memset(s->tran_conf, 0, sizeof(s->tran_conf));
    s->tran_len = 0;
    memset(s->dev_addr, 0, sizeof(s->dev_addr));
    memset(s->dev_addr_plus, 0, sizeof(s->dev_addr_plus));
    s->mem_addr = 0;
    s->sr = 0;
    s->intc = 0x1f;
    s->cge = 0x2f;
    s->cmd_idx = 0;
    s->col_addr = 0;
    s->row_addr = 0;
    memset(s->sta_addr, 0, sizeof(s->sta_addr));
    s->dev_sta_rt = 0;
    s->dev_sta_exp = 0;
    s->dev_sta_msk = 0;
    s->xfer_addr = 0;
    s->des_addr = 0;
    s->glb1 = 0;
    s->dev1_sta_rt = 0;
    memset(s->tran_conf1, 0, sizeof(s->tran_conf1));
    memset(s->v2_regs, 0, sizeof(s->v2_regs));
    memset(s->cdt, 0, sizeof(s->cdt));
    s->fifo_pos = 0;
    s->fifo_len = 0;
    s->flash_pos = 0;
    s->words_total = 0;
    s->write_enabled = false;
    s->writing = false;
    s->discard = false;
    s->fill_const = false;
    s->sfdp = false;
    s->fill_word = 0;
    s->sr2 = 0;
    s->sr3 = 0;
    s->status_cmd = 0;
    /* A SoC reset leaves the flash chip powered: its state stays */
    s->nand_pio_out = false;
    s->nand_resume = -1;
    s->nand_poll = -1;
    timer_del(&s->nand_poll_timer);
}

static void ingenic_a1_sfc_realize(DeviceState *dev, Error **errp)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(dev);
    DriveInfo *di;

    address_space_init(&s->dma_as, s->dma_mr ?: get_system_memory(),
                       "ingenic-sfc-dma");
    if (s->unit) {
        /* A second controller only has the flash given to it */
        di = drive_get(IF_MTD, 0, s->unit);
        s->absent = !di;
        if (di && blk_attach_dev(blk_by_legacy_dinfo(di), dev) < 0) {
            error_setg(errp, "SPI flash drive unit %u is already in use",
                       s->unit);
            return;
        }
    } else {
        di = drive_get(IF_MTD, 0, 0);
        if (!di) {
            di = drive_get(IF_PFLASH, 0, 0);
        }
        if (!di) {
            di = drive_get(IF_NONE, 0, 0);
        }
    }
    if (s->absent) {
        s->nand.id = 0;
        s->nand.part_name = NULL;
    }
    if (!ingenic_spinand_realize(&s->nand,
                                 di ? blk_by_legacy_dinfo(di) : NULL, errp)) {
        return;
    }
    if (s->nand.id) {
        /* The chip holds its own array */
        return;
    }
    if (di) {
        s->flash_size = ingenic_sfc_nor_size(
            blk_getlength(blk_by_legacy_dinfo(di)));
    } else {
        s->flash_size = s->absent ? 0 : INGENIC_A1_SFC_FLASH_SIZE;
    }
    s->flash_data = g_malloc0(s->flash_size);
    if (s->flash_size) {
        memset(s->flash_data, 0xFF, s->flash_size);
    }
    s->lock_len = DIV_ROUND_UP(s->flash_size, 4 * KiB * 8);
    s->lock = g_malloc(s->lock_len);
    nor_lock_all(s, true);
    if (di) {
        BlockBackend *blk = blk_by_legacy_dinfo(di);
        int64_t size = blk_getlength(blk);

        s->blk_len = MAX(size, 0);
        if (size > s->flash_size) {
            size = s->flash_size;
        }
        if (blk_pread(blk, 0, size, s->flash_data, 0) < 0) {
            error_setg(errp, "failed to read SPI flash image");
            return;
        }
        if (blk_supports_write_perm(blk)) {
            uint64_t perm = BLK_PERM_CONSISTENT_READ | BLK_PERM_WRITE;
            if (blk_set_perm(blk, perm, BLK_PERM_ALL, NULL) == 0) {
                s->blk = blk;
            }
        }
    }
}

static void ingenic_a1_sfc_init(Object *obj)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ingenic_a1_sfc_ops, s,
                          TYPE_INGENIC_A1_SFC, INGENIC_A1_SFC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    ingenic_spinand_add_properties(obj, &s->nand);
    timer_init_ns(&s->nand_poll_timer, QEMU_CLOCK_VIRTUAL, nand_poll_again, s);
    s->nand_poll = -1;
}

static void ingenic_a1_sfc_finalize(Object *obj)
{
    IngenicA1SfcState *s = INGENIC_A1_SFC(obj);

    g_free(s->flash_data);
    timer_del(&s->nand_poll_timer);
    ingenic_spinand_finalize(&s->nand);
}

/*
 * The flash array is its drive's, written through as the guest changes it.
 * A load leaves it as the drive was when this QEMU started: read it again
 * as the machine next runs, its drive the saved one then (a snapshot's
 * reverted, a migration's handed over and active).
 */
static void ingenic_a1_sfc_reread(void *opaque, bool running,
                                     RunState state)
{
    IngenicA1SfcState *s = opaque;

    if (!running) {
        return;
    }
    qemu_del_vm_change_state_handler(s->reread);
    s->reread = NULL;
    if (s->nand.id) {
        ingenic_spinand_reread(&s->nand);
    } else if (s->blk &&
               blk_pread(s->blk, 0, MIN(s->blk_len, s->flash_size),
                         s->flash_data, 0) < 0) {
        error_report("a1-sfc: failed to read the SPI flash image again");
    }
}

static int ingenic_a1_sfc_post_load(void *opaque, int version_id)
{
    IngenicA1SfcState *s = opaque;

    /* Indices a state file could set past the FIFO */
    if (s->fifo_len > INGENIC_A1_SFC_FIFO_DEPTH || s->fifo_pos > s->fifo_len) {
        return -EINVAL;
    }
    if (!s->reread) {
        s->reread = qemu_add_vm_change_state_handler(ingenic_a1_sfc_reread,
                                                     s);
    }
    return 0;
}

static const VMStateDescription vmstate_ingenic_a1_sfc = {
    .name = TYPE_INGENIC_A1_SFC,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = ingenic_a1_sfc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(glb, IngenicA1SfcState),
        VMSTATE_UINT32(dev_conf, IngenicA1SfcState),
        VMSTATE_UINT32_ARRAY(tran_conf, IngenicA1SfcState, 6),
        VMSTATE_UINT32(tran_len, IngenicA1SfcState),
        VMSTATE_UINT32_ARRAY(dev_addr, IngenicA1SfcState, 6),
        VMSTATE_UINT32_ARRAY(dev_addr_plus, IngenicA1SfcState, 6),
        VMSTATE_UINT32(mem_addr, IngenicA1SfcState),
        VMSTATE_UINT32(sr, IngenicA1SfcState),
        VMSTATE_UINT32(intc, IngenicA1SfcState),
        VMSTATE_UINT32(cge, IngenicA1SfcState),
        VMSTATE_UINT32(cmd_idx, IngenicA1SfcState),
        VMSTATE_UINT32(col_addr, IngenicA1SfcState),
        VMSTATE_UINT32(row_addr, IngenicA1SfcState),
        VMSTATE_UINT32_ARRAY(sta_addr, IngenicA1SfcState, 2),
        VMSTATE_UINT32(dev_sta_rt, IngenicA1SfcState),
        VMSTATE_UINT32(dev_sta_exp, IngenicA1SfcState),
        VMSTATE_UINT32(dev_sta_msk, IngenicA1SfcState),
        VMSTATE_UINT32(xfer_addr, IngenicA1SfcState),
        VMSTATE_UINT32(des_addr, IngenicA1SfcState),
        VMSTATE_UINT32(glb1, IngenicA1SfcState),
        VMSTATE_UINT32(dev1_sta_rt, IngenicA1SfcState),
        VMSTATE_UINT32_ARRAY(tran_conf1, IngenicA1SfcState, 6),
        VMSTATE_UINT32_ARRAY(v2_regs, IngenicA1SfcState, 16),
        VMSTATE_UINT32_ARRAY(cdt, IngenicA1SfcState,
                             INGENIC_A1_SFC_CDT_ENTRIES * 4),
        VMSTATE_UINT32_ARRAY(fifo, IngenicA1SfcState,
                             INGENIC_A1_SFC_FIFO_DEPTH),
        VMSTATE_UINT32(fifo_pos, IngenicA1SfcState),
        VMSTATE_UINT32(fifo_len, IngenicA1SfcState),
        VMSTATE_UINT32(flash_pos, IngenicA1SfcState),
        VMSTATE_UINT32(words_total, IngenicA1SfcState),
        VMSTATE_BOOL(write_enabled, IngenicA1SfcState),
        VMSTATE_BOOL(writing, IngenicA1SfcState),
        VMSTATE_BOOL(discard, IngenicA1SfcState),
        VMSTATE_BOOL(fill_const, IngenicA1SfcState),
        VMSTATE_BOOL_V(sfdp, IngenicA1SfcState, 2),
        VMSTATE_UINT32(fill_word, IngenicA1SfcState),
        VMSTATE_UINT8(sr2, IngenicA1SfcState),
        VMSTATE_UINT8(sr3, IngenicA1SfcState),
        VMSTATE_UINT8(status_cmd, IngenicA1SfcState),
        VMSTATE_UINT8(ear, IngenicA1SfcState),
        VMSTATE_STRUCT(nand, IngenicA1SfcState, 1, vmstate_ingenic_spinand,
                       IngenicSpiNand),
        VMSTATE_UINT8_ARRAY(nand_buf, IngenicA1SfcState, INGENIC_SPINAND_RAW),
        VMSTATE_BOOL(nand_pio_out, IngenicA1SfcState),
        VMSTATE_INT32(nand_resume, IngenicA1SfcState),
        VMSTATE_INT32(nand_poll, IngenicA1SfcState),
        VMSTATE_TIMER(nand_poll_timer, IngenicA1SfcState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ingenic_a1_sfc_props[] = {
    DEFINE_PROP_UINT8("unit", IngenicA1SfcState, unit, 0),
    DEFINE_PROP_UINT32("nand-id", IngenicA1SfcState, nand.id, 0),
    DEFINE_PROP_UINT32("nand-blocks", IngenicA1SfcState, nand.blocks, 0),
    DEFINE_PROP_STRING("nand-part", IngenicA1SfcState, nand.part_name),
    DEFINE_PROP_STRING("nand-layout", IngenicA1SfcState, nand.layout),
    DEFINE_PROP_BOOL("nand-busy", IngenicA1SfcState, nand.timing, true),
    DEFINE_PROP_UINT32("jedec-id", IngenicA1SfcState, jedec_id, 0),
    DEFINE_PROP_LINK("dma-memory", IngenicA1SfcState, dma_mr,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void ingenic_a1_sfc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    device_class_set_props(dc, ingenic_a1_sfc_props);
    dc->realize = ingenic_a1_sfc_realize;
    dc->vmsd = &vmstate_ingenic_a1_sfc;
    rc->phases.hold = ingenic_a1_sfc_reset_hold;
}

static const TypeInfo ingenic_a1_sfc_type_info = {
    .name = TYPE_INGENIC_A1_SFC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicA1SfcState),
    .instance_init = ingenic_a1_sfc_init,
    .instance_finalize = ingenic_a1_sfc_finalize,
    .class_init = ingenic_a1_sfc_class_init,
};

static void ingenic_a1_sfc_register_types(void)
{
    type_register_static(&ingenic_a1_sfc_type_info);
}

type_init(ingenic_a1_sfc_register_types)
