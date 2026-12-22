/*
 * SigmaStar FSP and QSPI serial flash controller, with its flash part
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_FSP_H
#define HW_MISC_SSTAR_FSP_H

#include "hw/core/sysbus.h"
#include "hw/misc/ingenic-sfc-nor.h"
#include "qom/object.h"

#define TYPE_SSTAR_FSP "sstar-fsp"
OBJECT_DECLARE_SIMPLE_TYPE(SStarFspState, SSTAR_FSP)

#define SSTAR_FSP_BANK_SIZE     0x200
#define SSTAR_FSP_BANK_REGS     0x80
#define SSTAR_FSP_WINDOW_SIZE   0x02000000
#define SSTAR_FSP_WBF_SIZE      15
#define SSTAR_FSP_RBF_SIZE      10
#define SSTAR_FSP_NUM_DRQ       2       /* one to each BDMA group */

/* The SNI's magic */
#define SSTAR_SNI_MAGIC         "MSTARSEMIUSFDCIS"
#define SSTAR_SNI_ID_MAX        15

struct SStarFspState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion fsp_io;        /* MMIO 0: the FSP bank */
    MemoryRegion qspi_io;       /* MMIO 1: the QSPI bank */
    MemoryRegion window;        /* MMIO 2: the CPU read window */
    qemu_irq irq;
    qemu_irq drq[SSTAR_FSP_NUM_DRQ];    /* a fire wants outside bytes */
    qemu_irq drop[SSTAR_FSP_NUM_DRQ];   /* held outside bytes are void */

    BlockBackend *blk;
    uint32_t jedec;             /* "flash-jedec": 0 takes the image's ID */

    uint16_t fsp[SSTAR_FSP_BANK_REGS];
    uint16_t qspi[SSTAR_FSP_BANK_REGS];
    uint32_t outside_left;      /* outside write buffer bytes still due */
    bool outside_wait;          /* a fire waits for them */
    int32_t resume_cmd;         /* where that fire resumes */
    int32_t resume_byte;

    /* The part */
    bool nand;                  /* SPI NAND, from the image's SNI */
    uint8_t *data;              /* the array, as the backend holds it */
    uint32_t size;
    int64_t blk_len;
    uint8_t id[SSTAR_SNI_ID_MAX];
    uint8_t id_len;
    bool selected;
    uint8_t cmd;
    uint32_t pos;               /* bytes of the command so far */
    uint32_t addr;
    bool wel;

    /* SPI NOR */
    uint8_t sr[3];
    uint8_t ear;                /* extended address register (0xC5) */
    uint8_t sfdp[INGENIC_SFC_NOR_SFDP_SIZE];  /* RDSFDP (0x5A) */

    /* SPI NAND: the backend holds the pages' data back to back */
    uint32_t page_size;
    uint32_t spare_size;
    uint32_t pages_per_block;
    uint32_t spare_len;
    uint8_t *spare;             /* every page's spare area, not backed */
    uint32_t cache_len;         /* page_size + spare_size */
    uint8_t *cache;
    uint8_t feature[4];         /* 0xA0, 0xB0, 0xC0, 0xD0 */
};

/*
 * The hardware read path: BDMA (source SPI) and the CPU window read the
 * flash at @addr: a flash offset on SPI NOR, a column of the page cache
 * on SPI NAND.
 */
void sstar_fsp_read(SStarFspState *s, uint32_t addr, uint8_t *buf,
                    uint32_t len);

/*
 * BDMA (destination FSP) feeds the outside write buffer. Returns the
 * number of bytes taken: 0 if no fire waits for them, and no more than
 * the fire still wants. A fire that comes to wait pulses the "drq"
 * outputs.
 */
uint32_t sstar_fsp_outside_write(SStarFspState *s, const uint8_t *buf,
                                 uint32_t len);

/*
 * A new BDMA channel is to feed the outside write buffer: pulses the
 * "drop" outputs, on which a channel still held from an earlier transfer
 * gives it up.
 */
void sstar_fsp_outside_claim(SStarFspState *s);

/*
 * The array as the boot ROM reads it, from @offset: on SPI NAND, the
 * pages' data back to back. Returns false if the range is beyond the
 * part.
 */
bool sstar_fsp_rom_read(SStarFspState *s, uint32_t offset, uint8_t *buf,
                        uint32_t len);

#endif /* HW_MISC_SSTAR_FSP_H */
