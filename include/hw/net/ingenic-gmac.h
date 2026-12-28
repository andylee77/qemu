/*
 * Ingenic T31 GMAC (Synopsys DesignWare MAC) emulation
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_INGENIC_GMAC_H
#define HW_NET_INGENIC_GMAC_H

#include "hw/core/sysbus.h"
#include "net/net.h"
#include "qom/object.h"

#define TYPE_INGENIC_GMAC "ingenic-gmac"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicGmacState, INGENIC_GMAC)

#define INGENIC_GMAC_IOSIZE     0x2000
#define INGENIC_GMAC_MAC_REGS   (0x1000 / 4)
#define INGENIC_GMAC_DMA_REGS   (0x1000 / 4)
#define INGENIC_GMAC_PHY_REGS   32
#define INGENIC_GMAC_SYNC_REGS  2       /* MAC_CONFIG, MAC_FRAME_FILTER */
#define INGENIC_GMAC_NO_PAD     0xffffffffu
#define INGENIC_GMAC_PHY_PAGES  256
#define INGENIC_GMAC_PHY_PAGED  16      /* registers 16 to 31 are paged */

struct IngenicGmacState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    NICState *nic;
    NICConf conf;
    qemu_irq irq;
    qemu_irq speed_100;         /* MAC_CONFIG.FES */
    bool has_phy;               /* a PHY at MDIO address 0 */
    uint32_t phy_id;            /* its ID registers 2 and 3 */
    bool mdio_hold;             /* no pull-up: the bus keeps its last bit */
    uint32_t hw_feature;        /* DMA_HW_FEATURE, as the SoC's MAC reads it */
    bool intf_cpm;              /* ACTPHYIF follows the CPM's MACPHYC INTF */
    uint8_t phy_intf;           /* the CPM's "phy-intf" line */
    bool rx_suspended;          /* RU: the DMA waits for a poll demand */
    bool tx_stopped;            /* jabber timeout: ST must be cycled */
    QEMUTimer *rx_wd;           /* RIWT: RI for frames received with DIC */
    QEMUTimer *rx_wire;         /* the end of a received frame on the wire */
    int64_t rx_wire_end;        /* when it is due */
    int64_t rx_landed_at;       /* when the last one was stored */
    bool rx_landed;             /* the frame on the wire has arrived */
    bool ephy;                  /* the PHY is the SoC's, gated by its CPM */
    bool ephy_up;               /* the CPM's "ephy-up" line */
    bool phy_keep;              /* the PHY keeps its state over a SoC reset */
    bool phy_clock;             /* the PHY gives the MAC's clock */
    uint32_t phy_rst_pad;       /* the pad that drives the PHY's reset */
    uint32_t phy_rst_level;     /* the level on it that holds the PHY reset */
    bool phy_held;              /* the pad holds it so now */
    bool phy_inited;            /* the PHY has had its power-on reset */
    bool swr_stuck;             /* SWR waits for the PHY's clock */

    uint32_t mac_regs[INGENIC_GMAC_MAC_REGS];
    uint32_t dma_regs[INGENIC_GMAC_DMA_REGS];
    uint16_t phy_regs[INGENIC_GMAC_PHY_REGS];
    /* an RTL8201F's registers 16 to 31 of pages 1 to 255; page 0 is phy_regs */
    uint16_t phy_pages[INGENIC_GMAC_PHY_PAGES][INGENIC_GMAC_PHY_PAGED];

    uint32_t mac_config;        /* what the MAC took of these two registers */
    uint32_t mac_filter;
    uint32_t sync_ns;           /* how close two writes make a run; 0 = never */
    uint32_t sync_loss;         /* chance in 1000 a run's write is missed */
    uint32_t sync_seed;
    uint32_t sync_rand;
    int64_t sync_last[INGENIC_GMAC_SYNC_REGS];
    bool sync_missed[INGENIC_GMAC_SYNC_REGS];

    uint32_t tx_held;           /* a frame fetched while TE is off */
    uint32_t tx_len;            /* a frame in flight across descriptors */
    uint32_t tx_flags;
    uint8_t tx_buf[16400];

    void *ram_ptr;
    uint64_t ram_size;
};

/* Wire "phy-reset-pad" of @gmac to that pad of the SoC's GPIO block, if set */
bool ingenic_gmac_wire_phy_reset(IngenicGmacState *gmac, DeviceState *gpio,
                                 uint32_t pads, Error **errp);

#endif /* HW_NET_INGENIC_GMAC_H */
