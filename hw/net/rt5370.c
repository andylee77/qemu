/*
 * Ralink RT5370 Wi-Fi on USB
 *
 * The chip as the Linux rt2800usb driver (rt2x00, in the kernel since
 * 2.6.3x; thingino's package wifi-rt5370 builds it from the 3.10 and 4.4
 * trees) sees it. What the model answers comes from that driver, and the
 * names below are its own (rt2800.h, rt2800usb.h, rt2x00usb.h):
 *
 * - Vendor requests on endpoint 0 read and write the MAC registers (USB
 *   MULTI_WRITE and MULTI_READ, the register in wIndex), switch the device
 *   mode (DEVICE_MODE: autorun detection, firmware, reset) and read the
 *   EEPROM. The EEPROM itself is read through the eFuse registers.
 * - The 8051 firmware goes in 64-byte requests at 0x3000, and a DEVICE_MODE
 *   request starts it; the MCU's mailbox then takes commands and frees its
 *   slot. The firmware is taken and dropped, as in the other models.
 * - BBP and RF registers sit behind BBP_CSR_CFG and RF_CSR_CFG; the RF
 *   channel registers 8 and 9 tune the synthesizer.
 * - Frames go out on bulk OUT 1 to 6 as TXINFO, TXWI and the 802.11 frame
 *   (hardware crypto: the frame leaves in the clear, the WCID's key table
 *   entry does the rest), the sent frame's fate comes back through
 *   TX_STA_FIFO; frames come in on bulk IN 1 as RXINFO, RXWI, the frame and
 *   RXD. The WCID table, key tables and key modes are the chip's own.
 *
 * What is the driver's, and what is assumed, is said where each is used.
 * Assumed throughout: nothing was read from a real unit. The chip's own
 * access point mode, monitor mode, 40 MHz, A-MPDU and power save are not
 * modelled; the MCU commands are all taken without effect.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/usb/usb.h"
#include "hw/usb/desc.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "wifi-ccmp.h"
#include "wifi-frame.h"
#include "wifi-usb.h"
#include "trace.h"

#define TYPE_RT5370 "rt5370"
OBJECT_DECLARE_SIMPLE_TYPE(Rt5370State, RT5370)

/* rt2x00usb_vendor_request: the request numbers */
#define USB_DEVICE_MODE         1
#define USB_MULTI_WRITE         6
#define USB_MULTI_READ          7
#define USB_EEPROM_READ         9
#define USB_RX_CONTROL          12
/* the device modes: wValue of DEVICE_MODE */
#define USB_MODE_RESET          1
#define USB_MODE_FIRMWARE       8
#define USB_MODE_AUTORUN        17

/* RT2800USB's bulk pipes: one IN, six OUT, one number each */
#define EP_IN                   1
#define EP_OUTS                 6

#define RT_REG_SIZE             0x8000
#define EEPROM_SIZE             0x0200      /* rt2800.h EEPROM_SIZE */
#define RFCSR_COUNT             64
#define BBP_COUNT               256

/* rt2800.h */
#define WPDMA_GLO_CFG           0x0208
#define WPDMA_GLO_CFG_BUSY      (BIT(1) | BIT(3))
#define USB_DMA_CFG             0x02a0
#define USB_DMA_CFG_BUSY        (BIT(30) | BIT(31))
#define PBF_SYS_CTRL            0x0400
#define PBF_SYS_CTRL_READY      BIT(7)
#define HOST_CMD_CSR            0x0404
#define RF_CSR_CFG              0x0500
#define RF_CSR_CFG_DATA(v)      extract32(v, 0, 8)
#define RF_CSR_CFG_REGNUM(v)    extract32(v, 8, 6)
#define RF_CSR_CFG_WRITE        BIT(16)
#define RF_CSR_CFG_BUSY         BIT(17)
#define EFUSE_CTRL              0x0580
#define EFUSE_CTRL_ADDRESS_IN(v) extract32(v, 17, 9)
#define EFUSE_CTRL_KICK         BIT(30)
#define EFUSE_CTRL_PRESENT      BIT(31)
#define EFUSE_DATA3             0x059c
#define MAC_CSR0                0x1000
#define MAC_SYS_CTRL            0x1004
#define MAC_SYS_CTRL_ENABLE_TX  BIT(2)
#define MAC_SYS_CTRL_ENABLE_RX  BIT(3)
#define MAC_ADDR_DW0            0x1008
#define MAC_BSSID_DW0           0x1010
#define BBP_CSR_CFG             0x101c
#define BBP_CSR_CFG_READ        BIT(16)
#define BBP_CSR_CFG_BUSY        BIT(17)
#define TSF_TIMER_DW0           0x111c
#define TSF_TIMER_DW1           0x1120
#define MAC_STATUS_CFG          0x1200
#define TX_STA_FIFO             0x1718
#define TX_STA_FIFO_VALID       BIT(0)
#define TX_STA_FIFO_PID_SHIFT   1
#define TX_STA_FIFO_SUCCESS     BIT(5)
#define TX_STA_FIFO_ACK_REQ     BIT(7)
#define TX_STA_FIFO_WCID_SHIFT  8
#define TX_STA_FIFO_MCS_SHIFT   16
#define TX_STA_FIFO_PHYMODE_SHIFT 30
#define H2M_MAILBOX_CSR         0x7010
#define H2M_MAILBOX_CSR_OWNER   0xff000000

/* the chip's identity: MAC_CSR0_CHIPSET (RT5390) and MAC_CSR0_REVISION */
#define RT5390_CHIPSET          0x5390
#define RT5390_REVISION         0x0502      /* REV_RT5390F */
#define RF5370                  0x5370

/* tables in the register file, rt2800.h */
#define MAC_WCID_BASE           0x1800
#define WCID_ENTRY              8
#define WCIDS                   256
#define PAIRWISE_KEY_TABLE_BASE 0x4000
#define HW_KEY_ENTRY            32
#define MAC_WCID_ATTRIBUTE_BASE 0x6800
#define WCID_ATTR_CIPHER(v)     (extract32(v, 1, 3) | extract32(v, 10, 1) << 3)
#define WCID_ATTR_WIUDF(v)      extract32(v, 7, 3)
#define SHARED_KEY_TABLE_BASE   0x6c00
#define SHARED_KEY_MODE_BASE    0x7000
/* rt2x00.h enum cipher */
#define CIPHER_AES              4

/*
 * What the driver's eFuse read reports for a block that holds nothing
 * (rt2800_efuse_read): all ones
 */
#define EEPROM_BLOCK            16

/* TXINFO and TXWI, rt2800usb.h and rt2800.h */
#define TXINFO_LEN(w)           extract32(w, 0, 16)
#define TXINFO_SIZE             4
#define TXWI_SIZE               16
#define TXWI_W0_MCS(w)          extract32(w, 16, 7)
#define TXWI_W0_PHYMODE(w)      extract32(w, 30, 2)
#define TXWI_W1_ACK             BIT(0)
#define TXWI_W1_WCID(w)         extract32(w, 8, 8)
#define TXWI_W1_MPDU_LEN(w)     extract32(w, 16, 12)
#define TXWI_W1_PACKETID(w)     extract32(w, 28, 4)

/* RXINFO, RXWI and RXD */
#define RXINFO_SIZE             4
#define RXWI_SIZE               16
#define RXD_SIZE                4
/* the pad that ends a unit on the bus, in rt2800usb_fill_rxdone's diagram */
#define RX_USB_PAD              4
#define RXD_DATA                BIT(1)
#define RXD_NULLDATA            BIT(2)
#define RXD_UNICAST_TO_ME       BIT(4)
#define RXD_MULTICAST           BIT(5)
#define RXD_BROADCAST           BIT(6)
#define RXD_MY_BSS              BIT(7)
#define RXD_CIPHER_ERROR_SHIFT  9
#define RXD_L2PAD               BIT(14)
#define RXD_DECRYPTED           BIT(16)
#define RX_CRYPTO_FAIL_ICV      1
#define RATE_MODE_CCK           0
#define RATE_MODE_OFDM          1
/* the 2.4 GHz OFDM rate index of 54 Mbps */
#define RXWI_MCS_54M            7
/*
 * The driver's rt2800_agc_to_rssi: -12 - offset - lna_gain - RSSI0, with
 * the offset and the LNA gain 0 in the EEPROM below: this reads -45 dBm
 */
#define RXWI_RSSI0              33

/*
 * A frame's result exists once it has been on the air, which is after its
 * bulk OUT completed on the host: a result the driver reads before it has
 * seen the URB complete is dropped by rt2800_txdone ("Data pending for
 * entry") and its frame later times out. Air time is not modelled, so a
 * result shows after a fixed delay (assumed, 1 ms)
 */
#define TXSTA_DELAY_US          1000

/*
 * TX_STA_FIFO "is implemented as FIFO with 16 entries in the HW" and drops
 * further results when full (rt2800.h), which the driver reports as a TX
 * status timeout. The chip's air time keeps the host from getting that far
 * ahead; nothing paces this model, so a full FIFO holds the host's bulk OUT
 * back (a NAK) until the driver has read a result.
 *
 * The 3.10 driver also prints "TX status timeout" with nothing lost: it
 * looks at the oldest frame on every empty read and gives it 100 ms, even
 * when that frame's result is already in its own queue behind a work item
 * the busy CPU has not got to. Mainline waits 2 s (adf26a356f13).
 */
#define TXSTA_MAX               16

#define BBP0_ID                 0x5a        /* assumed: not 0x00, not 0xff */

struct Rt5370State {
    USBDevice parent_obj;

    WifiUsb wu;

    uint8_t regs[RT_REG_SIZE];
    uint8_t bbp[BBP_COUNT];
    uint8_t rfcsr[RFCSR_COUNT];
    uint8_t eeprom[EEPROM_SIZE];
    bool fw_started;
    uint32_t txsta[TXSTA_MAX];
    uint64_t txsta_ready[TXSTA_MAX];     /* virtual us each shows */
    uint32_t txsta_head, txsta_len;
};

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_SERIALNUMBER,
};

/* assumed from published lsusb listings of 148f:5370 modules */
static const USBDescStrings rt_strings = {
    [STR_MANUFACTURER]  = "Ralink",
    [STR_PRODUCT]       = "802.11 n WLAN",
    [STR_SERIALNUMBER]  = "1.0",
};

#define RT_EP(_addr, _max)                                                  \
    {                                                                       \
        .bEndpointAddress      = (_addr),                                   \
        .bmAttributes          = USB_ENDPOINT_XFER_BULK,                    \
        .wMaxPacketSize        = (_max),                                    \
    }

#define RT_EPS(_max)                                                        \
    (USBDescEndpoint[]) {                                                   \
        RT_EP(USB_DIR_IN | EP_IN, _max),                                    \
        RT_EP(USB_DIR_OUT | 1, _max),                                       \
        RT_EP(USB_DIR_OUT | 2, _max),                                       \
        RT_EP(USB_DIR_OUT | 3, _max),                                       \
        RT_EP(USB_DIR_OUT | 4, _max),                                       \
        RT_EP(USB_DIR_OUT | 5, _max),                                       \
        RT_EP(USB_DIR_OUT | 6, _max),                                       \
    }

static const USBDescIface rt_iface_full = {
    .bInterfaceNumber              = 0,
    .bNumEndpoints                 = 1 + EP_OUTS,
    .bInterfaceClass               = USB_CLASS_VENDOR_SPEC,
    .bInterfaceSubClass            = 0xff,
    .bInterfaceProtocol            = 0xff,
    .eps = RT_EPS(64),
};

static const USBDescIface rt_iface_high = {
    .bInterfaceNumber              = 0,
    .bNumEndpoints                 = 1 + EP_OUTS,
    .bInterfaceClass               = USB_CLASS_VENDOR_SPEC,
    .bInterfaceSubClass            = 0xff,
    .bInterfaceProtocol            = 0xff,
    .eps = RT_EPS(512),
};

static const USBDescDevice rt_device_full = {
    .bcdUSB                        = 0x0200,
    .bMaxPacketSize0               = 64,
    .bNumConfigurations            = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces        = 1,
            .bConfigurationValue   = 1,
            .bmAttributes          = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
            .bMaxPower             = 225,
            .nif = 1,
            .ifs = &rt_iface_full,
        },
    },
};

static const USBDescDevice rt_device_high = {
    .bcdUSB                        = 0x0200,
    .bMaxPacketSize0               = 64,
    .bNumConfigurations            = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces        = 1,
            .bConfigurationValue   = 1,
            .bmAttributes          = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
            .bMaxPower             = 225,
            .nif = 1,
            .ifs = &rt_iface_high,
        },
    },
};

static const USBDesc rt_desc = {
    .id = {
        .idVendor          = 0x148f,
        .idProduct         = 0x5370,
        .bcdDevice         = 0x0101,
        .iManufacturer     = STR_MANUFACTURER,
        .iProduct          = STR_PRODUCT,
        .iSerialNumber     = STR_SERIALNUMBER,
    },
    .full = &rt_device_full,
    .high = &rt_device_high,
    .str  = rt_strings,
};

static uint32_t rt_reg(Rt5370State *s, uint32_t off)
{
    return ldl_le_p(s->regs + off);
}

static void rt_set_reg(Rt5370State *s, uint32_t off, uint32_t v)
{
    stl_le_p(s->regs + off, v);
}

/*
 * The EEPROM a plain module has, in the driver's words (rt2800_eeprom_map):
 * the chip id that names the RF (rt2800_init_eeprom reads EEPROM_CHIP_ID
 * for an RT5390), the MAC, one transmit and one receive path, the LED
 * defaults rt2800_validate_eeprom would fill, no RSSI offset and no LNA
 * gain, a flat transmit power. Words not set read 0xffff. 40 MHz is left
 * switched off (EEPROM_NIC_CONF1_BW40M_2G: 1 disables), which is the part
 * of the chip the model does not have.
 */
static void rt_eeprom_program(Rt5370State *s)
{
    uint8_t *e = s->eeprom;

    memset(e, 0xff, EEPROM_SIZE);
    stw_le_p(e + 2 * 0x0000, RF5370);                   /* EEPROM_CHIP_ID */
    stw_le_p(e + 2 * 0x0001, 0x0001);                   /* EEPROM_VERSION */
    memcpy(e + 2 * 0x0002, s->wu.conf.macaddr.a, 6);    /* EEPROM_MAC_ADDR_0 */
    stw_le_p(e + 2 * 0x001a, 0x0011);                   /* EEPROM_NIC_CONF0 */
    stw_le_p(e + 2 * 0x001b, 0x0100);                   /* EEPROM_NIC_CONF1 */
    stw_le_p(e + 2 * 0x001d, 0x0000);                   /* EEPROM_FREQ */
    stw_le_p(e + 2 * 0x001e, 0x5555);                   /* EEPROM_LED_AG_CONF */
    stw_le_p(e + 2 * 0x001f, 0x2221);                   /* ..LED_ACT_CONF */
    stw_le_p(e + 2 * 0x0020, 0xa9f8);                   /* ..LED_POLARITY */
    stw_le_p(e + 2 * 0x0021, 0x0011);                   /* EEPROM_NIC_CONF2 */
    stw_le_p(e + 2 * 0x0022, 0x0000);                   /* EEPROM_LNA */
    stw_le_p(e + 2 * 0x0023, 0x0000);                   /* EEPROM_RSSI_BG */
    stw_le_p(e + 2 * 0x0024, 0x0000);                   /* EEPROM_RSSI_BG2 */
    stw_le_p(e + 2 * 0x0025, 0x0000);                   /* EEPROM_RSSI_A */
    stw_le_p(e + 2 * 0x0026, 0x0000);                   /* EEPROM_RSSI_A2 */
    stw_le_p(e + 2 * 0x0027, 0xffff);                   /* EEPROM_EIRP_MAX */
    for (int i = 0; i < 7; i++) {
        /* EEPROM_TXPOWER_BG1: channels 1 to 14, two to a word */
        stw_le_p(e + 2 * (0x0029 + i), 0x0909);
    }
    memset(e + 2 * 0x006f, 0, 2 * 9);                   /* ..TXPOWER_BYRATE */
}

/* An eFuse read the driver kicks: 16 bytes, the first in DATA3 */
static void rt_efuse_kick(Rt5370State *s, uint32_t ctrl)
{
    /* the driver's address is a word index, EEPROM_SIZE / 2 words in all */
    uint32_t off = (EFUSE_CTRL_ADDRESS_IN(ctrl) * 2) & ~(EEPROM_BLOCK - 1);

    for (int i = 0; i < 4; i++) {
        uint32_t v = 0xffffffff;

        if (off + 4 * i + 4 <= EEPROM_SIZE) {
            v = ldl_le_p(s->eeprom + off + 4 * i);
        }
        rt_set_reg(s, EFUSE_DATA3 - 4 * i, v);
    }
    rt_set_reg(s, EFUSE_CTRL, ctrl & ~EFUSE_CTRL_KICK);
}

/* The WCID the table gives a transmitter, or 0xff */
static unsigned rt_wcid(Rt5370State *s, const uint8_t *ta)
{
    for (unsigned i = 0; i < WCIDS; i++) {
        if (!memcmp(s->regs + MAC_WCID_BASE + i * WCID_ENTRY, ta, 6)) {
            return i;
        }
    }
    return 0xff;
}

static uint32_t rt_wcid_attr(Rt5370State *s, unsigned wcid)
{
    return rt_reg(s, MAC_WCID_ATTRIBUTE_BASE + wcid * 4);
}

/* The cipher of shared key @idx (BSS * 4 + key id), SHARED_KEY_MODE_BASE */
static unsigned rt_shared_cipher(Rt5370State *s, unsigned idx)
{
    return extract32(rt_reg(s, SHARED_KEY_MODE_BASE + idx / 8 * 4),
                     4 * (idx % 8), 3);
}

static void rt_txsta_push(Rt5370State *s, uint32_t v)
{
    if (s->txsta_len == TXSTA_MAX) {
        s->txsta_head = (s->txsta_head + 1) % TXSTA_MAX;
        s->txsta_len--;
    }
    s->txsta_ready[(s->txsta_head + s->txsta_len) % TXSTA_MAX] =
        qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + TXSTA_DELAY_US;
    s->txsta[(s->txsta_head + s->txsta_len++) % TXSTA_MAX] = v;
}

static uint32_t rt_txsta_pop(Rt5370State *s)
{
    uint32_t v;

    if (!s->txsta_len ||
        s->txsta_ready[s->txsta_head] > qemu_clock_get_us(QEMU_CLOCK_VIRTUAL)) {
        return 0;
    }
    v = s->txsta[s->txsta_head];
    s->txsta_head = (s->txsta_head + 1) % TXSTA_MAX;
    s->txsta_len--;
    return v;
}

/*
 * A frame off the air, as the hardware hands it over: RXINFO, RXWI, the
 * header, the L2 pad the driver asked for (REQUIRE_L2PAD), the body and
 * RXD. A protected frame from a transmitter whose WCID has the AES cipher
 * (a group frame: whose shared key has it) is decrypted with the key the
 * driver programmed into the chip: it loses its CCMP header and MIC and
 * RXD says so (the driver's fill_rxdone: RX_FLAG_IV_STRIPPED), but a
 * programmed key that is not the access point's reads as an ICV error.
 * Without a key it comes as the air carried it, for mac80211 to decrypt.
 */
static void rt_rx_frame(void *opaque, const uint8_t *f, size_t len,
                        bool protected)
{
    Rt5370State *s = opaque;
    const uint8_t *me = s->regs + MAC_ADDR_DW0;
    uint16_t fc;
    size_t hdr, body, pad = 0, mpdu, rx_len;
    uint32_t rxd = 0, rxwi0, rxwi1;
    unsigned wcid = 0xff, keyidx = 0, udf = 0;
    bool group, decrypt = false, cipher_err = false;
    uint8_t clear[2400];
    g_autofree uint8_t *enc = NULL;
    const uint8_t *tk = NULL, *src = f;
    GByteArray *u;
    uint8_t *d;

    if (!(rt_reg(s, MAC_SYS_CTRL) & MAC_SYS_CTRL_ENABLE_RX) ||
        len < WIFI_HDR_LEN - 6 || len > sizeof(clear) - 32 ||
        !wifi_usb_rx_room(&s->wu)) {
        return;
    }
    fc = lduw_le_p(f);
    hdr = MIN(wifi_hdr_len(fc), len);
    group = len >= 10 && is_multicast_ether_addr(f + 4);

    if (WIFI_FC_TYPE(fc) == WIFI_TYPE_DATA) {
        rxd |= RXD_DATA;
        if (WIFI_FC_STYPE(fc) & WIFI_STYPE_NODATA) {
            rxd |= RXD_NULLDATA;
        }
    }
    if (!memcmp(f + 4, me, 6)) {
        rxd |= RXD_UNICAST_TO_ME;
    } else if (group) {
        rxd |= is_broadcast_ether_addr(f + 4) ? RXD_BROADCAST : RXD_MULTICAST;
    }
    if (len >= WIFI_HDR_LEN) {
        const uint8_t *bssid = fc & WIFI_FC_FROMDS ? f + 10 :
                               fc & WIFI_FC_TODS ? f + 4 : f + 16;

        wcid = rt_wcid(s, f + 10);
        if (!memcmp(bssid, s->regs + MAC_BSSID_DW0, 6)) {
            rxd |= RXD_MY_BSS;
        }
    }

    if (protected && len >= WIFI_HDR_LEN) {
        uint32_t attr = wcid == 0xff ? 0 : rt_wcid_attr(s, wcid);
        const uint8_t *key = NULL;

        if (group) {
            keyidx = WIFI_AP_GTK_ID;
            if (rt_shared_cipher(s, keyidx) == CIPHER_AES) {
                key = s->regs + SHARED_KEY_TABLE_BASE + keyidx * HW_KEY_ENTRY;
                tk = s->wu.ap.gtk;
            }
        } else if (WCID_ATTR_CIPHER(attr) == CIPHER_AES) {
            key = s->regs + PAIRWISE_KEY_TABLE_BASE + wcid * HW_KEY_ENTRY;
            tk = s->wu.ap.ptk + 32;
        }
        if (key) {
            decrypt = true;
            udf = WCID_ATTR_WIUDF(attr);
            cipher_err = memcmp(key, tk, 16) != 0;
        }
        if (!decrypt) {
            /* the AP's own encryption, with the key the air used */
            uint64_t pn = group ? ++s->wu.gtk_pn : ++s->wu.ptk_pn;

            enc = g_malloc(len + WIFI_CCMP_HDR_LEN + WIFI_CCMP_MIC_LEN);
            len = wifi_ccmp_encrypt(group ? s->wu.ap.gtk : s->wu.ap.ptk + 32,
                                    pn, group ? WIFI_AP_GTK_ID : 0, f, len,
                                    enc);
            src = enc;
        }
    }

    mpdu = len;
    hdr = MIN(wifi_hdr_len(fc), len);
    memcpy(clear, src, len);
    if (decrypt) {
        /* the CCMP header and MIC were never there: the frame stays as sent */
        stw_le_p(clear, fc | WIFI_FC_PROTECTED);
        rxd |= RXD_DECRYPTED;
        if (cipher_err) {
            rxd |= RX_CRYPTO_FAIL_ICV << RXD_CIPHER_ERROR_SHIFT;
        }
    }
    if (hdr & 3) {
        pad = 4 - (hdr & 3);
        rxd |= RXD_L2PAD;
    }
    body = RXWI_SIZE + hdr + pad + (mpdu - hdr);
    rx_len = ROUND_UP(body, 4);

    u = g_byte_array_sized_new(RXINFO_SIZE + rx_len + RXD_SIZE + RX_USB_PAD);
    g_byte_array_set_size(u, RXINFO_SIZE + rx_len + RXD_SIZE + RX_USB_PAD);
    d = u->data;
    memset(d, 0, u->len);
    stl_le_p(d, rx_len);
    rxwi0 = (wcid & 0xff) | keyidx << 8 | udf << 13 | mpdu << 16;
    rxwi1 = (len >= WIFI_HDR_LEN ? lduw_le_p(f + 22) : 0);
    if (WIFI_FC_TYPE(fc) == WIFI_TYPE_MGMT) {
        rxwi1 |= RATE_MODE_CCK << 30;
    } else {
        rxwi1 |= RXWI_MCS_54M << 16 | RATE_MODE_OFDM << 30;
    }
    stl_le_p(d + RXINFO_SIZE, rxwi0);
    stl_le_p(d + RXINFO_SIZE + 4, rxwi1);
    stl_le_p(d + RXINFO_SIZE + 8, RXWI_RSSI0);
    memcpy(d + RXINFO_SIZE + RXWI_SIZE, clear, hdr);
    memcpy(d + RXINFO_SIZE + RXWI_SIZE + hdr + pad, clear + hdr, mpdu - hdr);
    stl_le_p(d + RXINFO_SIZE + rx_len, rxd);
    trace_rt5370_rx(fc, mpdu, wcid);
    wifi_usb_rx_push(&s->wu, u);
}

/*
 * The synthesizer's channel, from RF registers 8 and 9 (the driver's
 * rt2800_config_channel_rf53xx writes rf1 (N) and rf3 (K) of its rf_vals_3x
 * table there, N 241 to 247 with K 2 and 7 for channels 1 to 13, 248 and 4
 * for channel 14)
 */
static void rt_retune(Rt5370State *s)
{
    unsigned n = s->rfcsr[8], k = s->rfcsr[9] & 0xf, ch = 0;

    if (n == 248 && k == 4) {
        ch = 14;
    } else if (n >= 241 && n <= 247 && (k == 2 || k == 7)) {
        ch = 2 * (n - 241) + 1 + (k == 7);
    }
    if (ch && ch != s->wu.channel) {
        trace_rt5370_channel(s->wu.channel, ch);
        wifi_usb_set_channel(&s->wu, ch);
    }
}

/* The RF port: a write or read at once, busy for no time */
static void rt_rf_csr(Rt5370State *s, uint32_t v)
{
    unsigned reg = RF_CSR_CFG_REGNUM(v);

    if (!(v & RF_CSR_CFG_BUSY)) {
        return;
    }
    if (v & RF_CSR_CFG_WRITE) {
        s->rfcsr[reg] = RF_CSR_CFG_DATA(v);
        if (reg == 9) {
            rt_retune(s);
        }
    } else {
        v = deposit32(v, 0, 8, s->rfcsr[reg]);
    }
    rt_set_reg(s, RF_CSR_CFG, v & ~RF_CSR_CFG_BUSY);
}

static void rt_bbp_csr(Rt5370State *s, uint32_t v)
{
    unsigned reg = extract32(v, 8, 8);

    if (!(v & BBP_CSR_CFG_BUSY)) {
        return;
    }
    if (v & BBP_CSR_CFG_READ) {
        v = deposit32(v, 0, 8, s->bbp[reg]);
    } else {
        s->bbp[reg] = v;
    }
    rt_set_reg(s, BBP_CSR_CFG, v & ~BBP_CSR_CFG_BUSY);
}

static void rt_write32(Rt5370State *s, uint32_t off, uint32_t v)
{
    if (off + 4 > RT_REG_SIZE) {
        return;
    }
    switch (off) {
    case MAC_CSR0:
    case TX_STA_FIFO:
        return;
    case HOST_CMD_CSR:
        /*
         * rt2800_mcu_request waits for the owner byte to clear: the MCU
         * takes any command (token 0xff asks for no status) and frees it
         */
        rt_set_reg(s, off, v);
        rt_set_reg(s, H2M_MAILBOX_CSR,
                   rt_reg(s, H2M_MAILBOX_CSR) & ~H2M_MAILBOX_CSR_OWNER);
        return;
    case EFUSE_CTRL:
        if (v & EFUSE_CTRL_KICK) {
            rt_efuse_kick(s, v);
        } else {
            rt_set_reg(s, off, v);
        }
        return;
    case RF_CSR_CFG:
        rt_set_reg(s, off, v);
        rt_rf_csr(s, v);
        return;
    case BBP_CSR_CFG:
        rt_set_reg(s, off, v);
        rt_bbp_csr(s, v);
        return;
    }
    rt_set_reg(s, off, v);
}

static uint32_t rt_read32(Rt5370State *s, uint32_t off)
{
    uint64_t tsf;

    if (off + 4 > RT_REG_SIZE) {
        return 0;
    }
    switch (off) {
    case MAC_CSR0:
        return RT5390_CHIPSET << 16 | RT5390_REVISION;
    case PBF_SYS_CTRL:
        return rt_reg(s, off) | (s->fw_started ? PBF_SYS_CTRL_READY : 0);
    case EFUSE_CTRL:
        return rt_reg(s, off) | EFUSE_CTRL_PRESENT;
    case MAC_STATUS_CFG:
        return 0;
    case WPDMA_GLO_CFG:
        return rt_reg(s, off) & ~WPDMA_GLO_CFG_BUSY;
    case USB_DMA_CFG:
        return rt_reg(s, off) & ~USB_DMA_CFG_BUSY;
    case TX_STA_FIFO:
        return rt_txsta_pop(s);
    case TSF_TIMER_DW0:
    case TSF_TIMER_DW1:
        tsf = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
        return off == TSF_TIMER_DW0 ? tsf : tsf >> 32;
    }
    return rt_reg(s, off);
}

/*
 * The sent frame's fate, as TX_STA_FIFO reports it: the packet id and
 * WCID of its TXWI (rt2800_txdone_entry_check matches on both and on the
 * ack bit), the rate it asked for, and a success when no acknowledgement
 * was due or the access point was there to give it
 */
static void rt_tx_status(Rt5370State *s, uint32_t w0, uint32_t w1,
                         bool heard)
{
    bool ack = w1 & TXWI_W1_ACK;
    uint32_t v;

    if (!TXWI_W1_PACKETID(w1)) {
        return;
    }
    trace_rt5370_tx_status(TXWI_W1_PACKETID(w1), TXWI_W1_WCID(w1), ack,
                           heard);
    v = TX_STA_FIFO_VALID | TXWI_W1_PACKETID(w1) << TX_STA_FIFO_PID_SHIFT |
        (ack ? TX_STA_FIFO_ACK_REQ : 0) |
        TXWI_W1_WCID(w1) << TX_STA_FIFO_WCID_SHIFT |
        TXWI_W0_MCS(w0) << TX_STA_FIFO_MCS_SHIFT |
        TXWI_W0_PHYMODE(w0) << TX_STA_FIFO_PHYMODE_SHIFT;
    if (!ack || heard) {
        v |= TX_STA_FIFO_SUCCESS;
    }
    rt_txsta_push(s, v);
}

/*
 * One transfer on a bulk OUT: TXINFO, TXWI, the header, the L2 pad that
 * follows a header that is not a multiple of 4 bytes (REQUIRE_L2PAD), the
 * body, the pad to 4 and the 4 bytes that end the transfer
 * (rt2800usb_get_tx_data_len). A protected frame is encrypted by the chip
 * with its WCID's key: it is sent in the clear if that key has the AES
 * cipher, and else is lost, as a frame the chip could not encrypt would be.
 */
static void rt_data_out(void *opaque, unsigned ep, uint8_t *buf, size_t len)
{
    Rt5370State *s = opaque;
    uint32_t info, w0, w1;
    size_t n, mpdu, hdr, pad;
    uint16_t fc;
    bool heard;

    if (len < TXINFO_SIZE + TXWI_SIZE ||
        !(rt_reg(s, MAC_SYS_CTRL) & MAC_SYS_CTRL_ENABLE_TX)) {
        trace_rt5370_tx_drop(len, 0, 0);
        return;
    }
    info = ldl_le_p(buf);
    n = TXINFO_LEN(info);
    w0 = ldl_le_p(buf + TXINFO_SIZE);
    w1 = ldl_le_p(buf + TXINFO_SIZE + 4);
    mpdu = TXWI_W1_MPDU_LEN(w1);
    if (n < TXWI_SIZE || TXINFO_SIZE + n > len || mpdu < WIFI_HDR_LEN - 6) {
        trace_rt5370_tx_drop(len, n, mpdu);
        return;
    }
    buf += TXINFO_SIZE + TXWI_SIZE;
    fc = lduw_le_p(buf);
    hdr = MIN(wifi_hdr_len(fc), mpdu);
    pad = (-hdr) & 3;
    if (TXWI_SIZE + hdr + pad + (mpdu - hdr) > n) {
        trace_rt5370_tx_drop(len, n, mpdu);
        return;
    }
    {
        g_autofree uint8_t *f = g_malloc(mpdu);

        memcpy(f, buf, hdr);
        memcpy(f + hdr, buf + hdr + pad, mpdu - hdr);
        if (fc & WIFI_FC_PROTECTED) {
            unsigned wcid = TXWI_W1_WCID(w1);
            bool group = is_multicast_ether_addr(f + 4);
            unsigned cipher = group ? rt_shared_cipher(s, wcid)
                                    : WCID_ATTR_CIPHER(rt_wcid_attr(s, wcid));

            if (cipher != CIPHER_AES) {
                trace_rt5370_tx_nokey(fc, wcid);
                rt_tx_status(s, w0, w1, false);
                return;
            }
            stw_le_p(f, fc & ~WIFI_FC_PROTECTED);
        }
        trace_rt5370_tx(fc, mpdu);
        heard = s->wu.channel == s->wu.ap.channel &&
                !memcmp(f + 4, s->wu.ap.bssid.a, 6);
        wifi_usb_tx(&s->wu, f, mpdu);
        rt_tx_status(s, w0, w1, heard);
    }
}

static size_t rt_out_len(void *opaque, const uint8_t *buf, size_t len)
{
    /* TXINFO, what it counts, and the 4 bytes that end the transfer */
    return len >= TXINFO_SIZE ? TXINFO_SIZE + TXINFO_LEN(ldl_le_p(buf)) + 4
                              : 0;
}

static void rt_nop_tick(void *opaque)
{
}

static const WifiUsbOps rt_ops = {
    .rx = rt_rx_frame,
    .out = rt_data_out,
    .out_len = rt_out_len,
    .tick = rt_nop_tick,
};

static void rt_handle_control(USBDevice *dev, USBPacket *p, int request,
                              int value, int index, int length,
                              uint8_t *data)
{
    Rt5370State *s = RT5370(dev);

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case VendorDeviceOutRequest | USB_DEVICE_MODE:
        trace_rt5370_dev_mode(value);
        if (value == USB_MODE_FIRMWARE) {
            s->fw_started = true;
        }
        return;
    case VendorDeviceRequest | USB_DEVICE_MODE:
        /*
         * rt2800usb_autorun_detect: the mode in wValue is
         * USB_MODE_AUTORUN, the answer's low two bits 2 for a chip that
         * runs from its own flash. This one needs its firmware.
         */
        if (value == USB_MODE_AUTORUN && length >= 4) {
            stl_le_p(data, 0);
            p->actual_length = 4;
            return;
        }
        break;
    case VendorDeviceOutRequest | USB_RX_CONTROL:
        /* rt2x00usb_disable_radio: the receiver's switch, taken as is */
        return;
    case VendorDeviceOutRequest | USB_MULTI_WRITE:
        trace_rt5370_write(index, length >= 4 ? ldl_le_p(data) : 0);
        for (int i = 0; i + 4 <= length; i += 4) {
            rt_write32(s, index + i, ldl_le_p(data + i));
        }
        return;
    case VendorDeviceRequest | USB_MULTI_READ:
        for (int i = 0; i < length; i += 4) {
            uint8_t w[4];

            stl_le_p(w, rt_read32(s, (index + i) & ~3));
            memcpy(data + i, w, MIN(4, length - i));
        }
        trace_rt5370_read(index, length >= 4 ? ldl_le_p(data) : 0);
        p->actual_length = length;
        return;
    case VendorDeviceRequest | USB_EEPROM_READ:
        for (int i = 0; i < length; i++) {
            data[i] = s->eeprom[(index + i) % EEPROM_SIZE];
        }
        p->actual_length = length;
        return;
    }
    p->status = USB_RET_STALL;
}

static void rt_handle_data(USBDevice *dev, USBPacket *p)
{
    Rt5370State *s = RT5370(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_IN) {
        wifi_usb_in(&s->wu, p, 0);
        return;
    }
    if (p->pid == USB_TOKEN_OUT && p->ep->nr >= 1 && p->ep->nr <= EP_OUTS) {
        if (s->txsta_len >= TXSTA_MAX) {
            p->status = USB_RET_NAK;
            return;
        }
        wifi_usb_out(&s->wu, p, p->ep->nr - 1, 4096);
        return;
    }
    p->status = USB_RET_STALL;
}

/* Power on: registers cleared, the MCU waiting for its firmware */
static void rt_handle_reset(USBDevice *dev)
{
    Rt5370State *s = RT5370(dev);

    wifi_usb_reset(&s->wu);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->bbp, 0, sizeof(s->bbp));
    memset(s->rfcsr, 0, sizeof(s->rfcsr));
    s->bbp[0] = BBP0_ID;
    s->fw_started = false;
    s->txsta_head = s->txsta_len = 0;
}

static void rt_realize(USBDevice *dev, Error **errp)
{
    Rt5370State *s = RT5370(dev);

    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    if (!wifi_usb_realize(&s->wu, DEVICE(dev), errp)) {
        return;
    }
    rt_eeprom_program(s);
    rt_handle_reset(dev);
}

static void rt_unrealize(USBDevice *dev)
{
    wifi_usb_unrealize(&RT5370(dev)->wu);
}

static void rt_init(Object *obj)
{
    Rt5370State *s = RT5370(obj);

    wifi_usb_init(&s->wu, &rt_ops, s);
}

static void rt_finalize(Object *obj)
{
    wifi_usb_finalize(&RT5370(obj)->wu);
}

static const Property rt_props[] = {
    DEFINE_NIC_PROPERTIES(Rt5370State, wu.conf),
    DEFINE_PROP_STRING("ssid", Rt5370State, wu.ap.ssid),
    DEFINE_PROP_STRING("psk", Rt5370State, wu.ap.psk),
    DEFINE_PROP_UINT8("channel", Rt5370State, wu.ap.channel, 6),
    DEFINE_PROP_MACADDR("bssid", Rt5370State, wu.ap.bssid),
    DEFINE_PROP_NETDEV("client-netdev", Rt5370State, wu.client_conf.peers),
    DEFINE_PROP_MACADDR("client-mac", Rt5370State, wu.client_conf.macaddr),
    DEFINE_PROP_STRING("client-psk", Rt5370State, wu.client.psk),
};

static int rt_post_load(void *opaque, int version_id)
{
    Rt5370State *s = opaque;

    if (s->txsta_head >= TXSTA_MAX || s->txsta_len > TXSTA_MAX) {
        return -EINVAL;
    }
    return 0;
}

/*
 * The register, BBP, RF and EEPROM files, whether the firmware runs, the
 * TX status FIFO, and the shared USB Wi-Fi state
 */
static const VMStateDescription rt_vmstate = {
    .name = TYPE_RT5370,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rt_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(parent_obj, Rt5370State),
        VMSTATE_WIFI_USB(wu, Rt5370State),
        VMSTATE_UINT8_ARRAY(regs, Rt5370State, RT_REG_SIZE),
        VMSTATE_UINT8_ARRAY(bbp, Rt5370State, BBP_COUNT),
        VMSTATE_UINT8_ARRAY(rfcsr, Rt5370State, RFCSR_COUNT),
        VMSTATE_UINT8_ARRAY(eeprom, Rt5370State, EEPROM_SIZE),
        VMSTATE_BOOL(fw_started, Rt5370State),
        VMSTATE_UINT32_ARRAY(txsta, Rt5370State, TXSTA_MAX),
        VMSTATE_UINT64_ARRAY(txsta_ready, Rt5370State, TXSTA_MAX),
        VMSTATE_UINT32(txsta_head, Rt5370State),
        VMSTATE_UINT32(txsta_len, Rt5370State),
        VMSTATE_END_OF_LIST()
    },
};

static void rt_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    USBDeviceClass *uc = USB_DEVICE_CLASS(oc);

    uc->product_desc = "Ralink RT5370 USB Wi-Fi";
    uc->usb_desc = &rt_desc;
    uc->realize = rt_realize;
    uc->unrealize = rt_unrealize;
    uc->handle_attach = usb_desc_attach;
    uc->handle_reset = rt_handle_reset;
    uc->handle_control = rt_handle_control;
    uc->handle_data = rt_handle_data;
    dc->desc = "Ralink RT5370 USB Wi-Fi";
    dc->vmsd = &rt_vmstate;
    device_class_set_props(dc, rt_props);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo rt_info = {
    .name          = TYPE_RT5370,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(Rt5370State),
    .instance_init = rt_init,
    .instance_finalize = rt_finalize,
    .class_init    = rt_class_init,
};

static void rt_register_types(void)
{
    type_register_static(&rt_info);
}

type_init(rt_register_types)
