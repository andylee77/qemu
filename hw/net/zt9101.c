/*
 * ZTop ZT9101 Wi-Fi on USB (ZT9101UV20 and ZT9101UV30)
 *
 * The chip as its vendor driver sees it (zt9101_ztopmac_usb V1.2.18,
 * thingino's package wifi-zt9101). What the model answers comes from that
 * driver, and the names below are its own:
 *
 * - Vendor requests on endpoint 0 read and write the registers, one to
 *   four bytes at the address in wValue. The driver uses few: power
 *   (0xac), the MCU's clock and reset (0x94), an eFuse error flag (0xf4)
 *   and the two words of the firmware's ready handshake (0x3e8, 0x3f0).
 * - Everything else goes over the bulk pipes, behind a 20 byte descriptor
 *   whose first two bits say what follows: a piece of firmware, a command
 *   for the MCU, or an 802.11 frame. Bulk IN carries the answers and the
 *   frames heard, behind a descriptor of the same kind.
 * - Two firmware images are downloaded in 488 byte blocks with an XOR
 *   checksum, each acknowledged; the MCU is then let run and says so. The
 *   images are checked and dropped, and the model answers in their place.
 * - The MCU's commands are words: a code, the counts of argument and
 *   answer words, the arguments. They cover the radio (channel, MAC,
 *   BSSID, keys, rate control, calibration) and the eFuse. There is none to
 *   scan or to join: the driver has the MLME, tunes from channel to
 *   channel sending probe requests, and authenticates and associates with
 *   frames it builds. A command every caller waits up to 5 s for is always
 *   answered.
 * - CCMP is the hardware's: a frame goes out in the clear with its CCMP
 *   header in place, one comes in decrypted with the header kept and the
 *   MIC gone (rx.c: iv_len 8, icv_len 0), under the keys the driver wrote
 *   in the security CAM. WEP and TKIP are the driver's own work.
 *
 * What the driver does not settle is assumed, and said so where it is
 * used: no unit was read. The USB descriptors of the V20 are a real
 * dongle's, as published by linux-hardware.org. Not modelled: 40 MHz and
 * A-MPDU (the access point is an 802.11g one), RX aggregation (the driver
 * is built without), WEP and TKIP on the air, ad hoc and monitor mode, P2P,
 * power save, suspend, the factory test commands, and the second
 * interface of a driver built for station and access point at once.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/usb/usb.h"
#include "hw/usb/desc.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "wifi-ccmp.h"
#include "wifi-frame.h"
#include "wifi-usb.h"
#include "trace.h"

#define TYPE_ZT9101 "zt9101"
OBJECT_DECLARE_SIMPLE_TYPE(Zt9101State, ZT9101)

/* usb_ctrl_read and usb_ctrl_write: one request for both directions */
#define ZT_REQ_REG              5

/* bulk pipes: IN 1; OUT 2 has management and beacons, OUT 3 the rest */
#define EP_IN                   1
#define EP_OUT_MGMT             2
#define EP_OUT_DATA             3

#define ZT_REG_SIZE             0x1000
#define REG_MCU                 0x0094
#define REG_MCU_RUN             BIT(0)
#define REG_MCU_CLK             (BIT(1) | BIT(2))
#define REG_PWR                 0x00ac
#define REG_PWR_ON              BIT(0)
#define REG_PWR_READY           BIT(4)      /* read only */
#define REG_PWR_OFF_KICK        BIT(10)
#define REG_PWR_OFF_DONE        BIT(11)
#define REG_MAILBOX_INT_FINISH  0x03e8
#define REG_MAILBOX_REG_INT     0x03f0
#define MCU_READY_USB           0x55

/* tx_rx_desc_type_e */
#define TYPE_CMD                0
#define TYPE_FW                 1
#define TYPE_DATA               3

/* the descriptor before everything sent: TXDESC_OFFSET_NEW */
#define TXD_SIZE                20
#define TXD0_TYPE(v)            extract32(v, 0, 2)
#define TXD0_FW_LAST            BIT(10)
#define TXD0_FW_FIRST           BIT(11)
#define TXD0_FW_WHICH(v)        extract32(v, 12, 1)
#define TXD1_RPT_SEQ(v)         extract32(v, 16, 12)
#define TXD2_LEN(v)             extract32(v, 0, 16)
#define TXD3_SEC(v)             extract32(v, 3, 3)
#define TXD3_SEC_AES            3
#define TXD3_QUEUE(v)           extract32(v, 11, 3)
#define TXD3_QUEUE_BEACON       1
#define TXD3_ACK_RPT            BIT(21)
#define TXD_CHKSUM_WORDS        9

/* a command: its three words before the arguments */
#define CMD_HDR                 12
/* the most words a mailbox takes: MAILBOX_MAX_TXLEN */
#define CMD_WORDS               53

/* an answer's descriptor, and the two words before a command's answer */
#define RXD_CMD_SIZE            16
#define RX_CMD_HDR              8
/* a firmware image's acknowledgement */
#define FW_ACK_SIZE             4
#define FW_ACK_TXD_CHKSUM       BIT(0)
#define FW_ACK_FW_CHKSUM        BIT(1)

/* rxd_detail_new: the descriptor before a frame, then the PHY status */
#define RXD_SIZE                24
#define RX_PHY_SIZE             32
#define RXD0_DRVINFO_SHIFT      14
#define RXD0_PHY_STATUS         BIT(18)
#define RXD1_SWDEC              BIT(23)
#define RXD1_ENC_SHIFT          24
#define RXD1_QOS                BIT(27)
#define RXD1_TID_SHIFT          28
#define RXD2_AGG_SHIFT          24
#define RXD_CHKSUM_WORDS        11
#define RATE_1M                 0x00
#define RATE_54M                0x0b

/* sec.h: the ciphers the CAM and the RX descriptor name */
#define SEC_AES                 4

/* UMSG_OPS_CODE */
enum {
    CMD_READ_VERSION            = 0x01,
    CMD_SET_HWREG               = 0x1c,
    CMD_GET_HWREG               = 0x1d,
    CMD_WRITEVAR_MSG            = 0x21,
    CMD_READVAR_MSG             = 0x22,
    CMD_SET_RATE_BITMAP         = 0x29,
    CMD_SYNC_MSG_STA_INFO       = 0x2e,
    CMD_ARS_INIT                = 0x2f,
    CMD_GET_CHNLBW_MODE         = 0x43,
    CMD_CALI_LLC                = 0x45,
    CMD_PHY_IQ_CALIBRATE        = 0x46,
    CMD_CHNLBW_MODE             = 0x48,
    CMD_RF_PWR                  = 0x4a,
    CMD_FW_INIT                 = 0x4b,
    CMD_UPDATE_THERMAL          = 0x4c,
    CMD_SET_MAC                 = 0x54,
    CMD_SET_BSSID               = 0x55,
    CMD_SET_BCN                 = 0x56,
    CMD_SET_BASIC_RATE          = 0x57,
    CMD_SET_OP_MODE             = 0x58,
    CMD_SET_MLME_SITE           = 0x5b,
    CMD_SET_MLME_JOIN           = 0x5c,
    CMD_SET_DK_CFG              = 0x5f,
    CMD_SEC_WRITE_CAM           = 0x68,
    CMD_CONTROL_ARS_CMD         = 0x69,
    CMD_CHECK_TXBUFF_EMPTY      = 0x6c,
    CMD_POWER_OFF               = 0x7a,
    CMD_GATE_BB                 = 0x8a,
    CMD_CONFIG_XMIT             = 0x8c,
    CMD_SET_USB_AGG_CUSTOMER    = 0x8e,
    CMD_MP_INIT                 = 0x9d,
    CMD_EFUSE_GET               = 0xaf,
    CMD_GET_ACK_RPT_CNT         = 0xd0,
    CMD_MP_USER_INFO            = 0xf0,
    CMD_RESET_CHIP              = 0xf2,
    CMD_PERIODIC_LCK_SWITCH     = 0xf5,
    CMD_DBGLOG_CONFIG           = 0xf6,
    CMD_ARS_SWITCH              = 0xf8,
};

/* WLAN_HAL_VALUE_*: what CMD_SET_HWREG and CMD_GET_HWREG name */
#define HWREG_BCN_VALID         9
#define HWREG_CAM_INVALID_ALL   10

/* EUSE_CODE */
#define EFUSE_MAC               1
#define EFUSE_VID               2
#define EFUSE_PID               3

/* the operating mode of CMD_SET_OP_MODE: FW_STATE_AP */
#define FW_STATE_AP             3

/* the security CAM: 0 to 3 hold group keys by key id, the rest stations */
#define ZT_CAMS                 32

#define ZT_BEACON_MAX           1024

typedef struct Zt9101Cam {
    bool valid;
    bool group;
    uint8_t alg;
    uint8_t keyid;
    uint8_t mac[6];
    uint8_t key[16];
} Zt9101Cam;

struct Zt9101State {
    USBDevice parent_obj;

    WifiUsb wu;
    /* the property: 20 or 30, a ZT9101UV20 or a ZT9101UV30 */
    uint8_t version;

    uint8_t regs[ZT_REG_SIZE];

    /* the firmware download: the running XOR and what has arrived whole */
    uint16_t fw_sum;
    uint8_t fw_err;
    uint8_t fw_loaded;          /* a bit an image */
    bool mcu_running;

    bool radio;
    bool gated;
    bool scanning;              /* the BSSID filter is off */
    uint8_t op_mode;
    uint8_t mac[6];
    uint8_t bssid[6];
    uint32_t bw, offset;
    uint32_t var[CMD_WORDS];    /* mcu_msg_body_st, kept as written */
    Zt9101Cam cam[ZT_CAMS];
    uint16_t ack_seq, ack_cnt;

    uint8_t beacon[ZT_BEACON_MAX];
    uint16_t beacon_len;
    bool beacon_valid;
    bool beacon_on;
};

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_SERIALNUMBER,
};

/* the serial number is assumed, the listings leave it out */
static const USBDescStrings zt_strings = {
    [STR_MANUFACTURER]  = "ZTopInc",
    [STR_PRODUCT]       = "802.11n NIC",
    [STR_SERIALNUMBER]  = "000000000001",
};

#define ZT_EP(_addr, _max)                                                  \
    {                                                                       \
        .bEndpointAddress      = (_addr),                                   \
        .bmAttributes          = USB_ENDPOINT_XFER_BULK,                    \
        .wMaxPacketSize        = (_max),                                    \
    }

#define ZT_IFACE(_max)                                                      \
    {                                                                       \
        .bInterfaceNumber      = 0,                                         \
        .bNumEndpoints         = 3,                                         \
        .bInterfaceClass       = USB_CLASS_VENDOR_SPEC,                     \
        .bInterfaceSubClass    = 0xff,                                      \
        .bInterfaceProtocol    = 0xff,                                      \
        .eps = (USBDescEndpoint[]) {                                        \
            ZT_EP(USB_DIR_IN | EP_IN, _max),                                \
            ZT_EP(USB_DIR_OUT | EP_OUT_MGMT, _max),                         \
            ZT_EP(USB_DIR_OUT | EP_OUT_DATA, _max),                         \
        },                                                                  \
    }

static const USBDescIface zt_iface_full = ZT_IFACE(64);
static const USBDescIface zt_iface_high = ZT_IFACE(512);

#define ZT_DEVICE(_iface)                                                   \
    {                                                                       \
        .bcdUSB                = 0x0200,                                    \
        .bMaxPacketSize0       = 64,                                        \
        .bNumConfigurations    = 1,                                         \
        .confs = (USBDescConfig[]) {                                        \
            {                                                               \
                .bNumInterfaces      = 1,                                   \
                .bConfigurationValue = 1,                                   \
                .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP, \
                .bMaxPower           = 250,                                 \
                .nif = 1,                                                   \
                .ifs = (_iface),                                            \
            },                                                              \
        },                                                                  \
    }

static const USBDescDevice zt_device_full = ZT_DEVICE(&zt_iface_full);
static const USBDescDevice zt_device_high = ZT_DEVICE(&zt_iface_high);

#define ZT_USB_VID              0x350b
#define ZT_USB_PID_V20          0x9101
#define ZT_USB_PID_V30          0x9106

#define ZT_DESC(_pid)                                                       \
    {                                                                       \
        .id = {                                                             \
            .idVendor          = ZT_USB_VID,                                \
            .idProduct         = (_pid),                                    \
            .bcdDevice         = 0x0000,                                    \
            .iManufacturer     = STR_MANUFACTURER,                          \
            .iProduct          = STR_PRODUCT,                               \
            .iSerialNumber     = STR_SERIALNUMBER,                          \
        },                                                                  \
        .full = &zt_device_full,                                            \
        .high = &zt_device_high,                                            \
        .str  = zt_strings,                                                 \
    }

/* the V30's differ in the product id alone: assumed */
static const USBDesc zt_desc_v20 = ZT_DESC(ZT_USB_PID_V20);
static const USBDesc zt_desc_v30 = ZT_DESC(ZT_USB_PID_V30);

/* The descriptors' and the firmware's checksum: 16-bit words, XORed */
static uint16_t zt_xor16(const uint8_t *p, size_t words)
{
    uint16_t sum = 0;

    for (size_t i = 0; i < words; i++) {
        sum ^= lduw_le_p(p + 2 * i);
    }
    return sum;
}

/*
 * What the MCU's firmware keeps, as it starts. The beacon downloaded to the
 * chip is not in it: after its watchdog restarted a silent access point the
 * driver turns the beacon queue on again without a new download
 * (zt_ap_work_start), so the packet memory is taken to outlast the restart.
 */
static void zt_mcu_reset(Zt9101State *s)
{
    s->mcu_running = false;
    s->radio = false;
    s->gated = false;
    s->scanning = false;
    s->op_mode = 0;
    memset(s->mac, 0, sizeof(s->mac));
    memset(s->bssid, 0, sizeof(s->bssid));
    s->bw = s->offset = 0;
    memset(s->var, 0, sizeof(s->var));
    memset(s->cam, 0, sizeof(s->cam));
    s->ack_seq = s->ack_cnt = 0;
    s->beacon_on = false;
    wifi_usb_bss_update(&s->wu, s->beacon, 0, false);
}

/* The power gone, or the MCU's clock: no firmware any more */
static void zt_mcu_off(Zt9101State *s)
{
    zt_mcu_reset(s);
    s->fw_sum = 0;
    s->fw_err = 0;
    s->fw_loaded = 0;
}

/*
 * power_on: bit 0 low, then high, and bit 4 answers. power_off: bit 10
 * low, then high, and bit 11 answers.
 */
static void zt_power(Zt9101State *s, uint32_t old, uint32_t v)
{
    v = (v & ~REG_PWR_READY) | (old & REG_PWR_READY);
    if (!(v & REG_PWR_ON)) {
        v &= ~REG_PWR_READY;
    } else if (!(old & REG_PWR_ON)) {
        v |= REG_PWR_READY;
    }
    if (!(old & REG_PWR_OFF_KICK) && v & REG_PWR_OFF_KICK) {
        v |= REG_PWR_OFF_DONE;
        zt_mcu_off(s);
    }
    if (!(v & REG_PWR_READY)) {
        zt_mcu_off(s);
    }
    stl_le_p(s->regs + REG_PWR, v);
}

static void zt_reg_write(Zt9101State *s, uint32_t addr, const uint8_t *data,
                         unsigned len)
{
    uint32_t old_pwr = ldl_le_p(s->regs + REG_PWR);

    if (addr + len > ZT_REG_SIZE) {
        qemu_log_mask(LOG_UNIMP, "zt9101: write to register 0x%x\n", addr);
        return;
    }
    memcpy(s->regs + addr, data, len);
    if (addr < REG_PWR + 4 && addr + len > REG_PWR) {
        zt_power(s, old_pwr, ldl_le_p(s->regs + REG_PWR));
    }
    if (addr <= REG_MCU && addr + len > REG_MCU) {
        uint8_t mcu = s->regs[REG_MCU];

        if ((mcu & REG_MCU_CLK) != REG_MCU_CLK) {
            zt_mcu_off(s);
        } else if (!(mcu & REG_MCU_RUN)) {
            s->mcu_running = false;
        } else if (s->fw_loaded == 3) {
            /* both images are there: the MCU starts on them */
            s->mcu_running = true;
        }
    }
    /* fwdl_cmd_get_status: the interrupt a running firmware answers */
    if (addr == REG_MAILBOX_REG_INT && data[0] & 1 && s->mcu_running) {
        stl_le_p(s->regs + REG_MAILBOX_INT_FINISH, MCU_READY_USB);
    }
}

static void zt_reg_read(Zt9101State *s, uint32_t addr, uint8_t *data,
                        unsigned len)
{
    if (addr + len > ZT_REG_SIZE) {
        qemu_log_mask(LOG_UNIMP, "zt9101: read of register 0x%x\n", addr);
        memset(data, 0, len);
        return;
    }
    memcpy(data, s->regs + addr, len);
}

/* An answer on bulk IN: @type of @len bytes, for the caller to fill in */
static uint8_t *zt_answer(Zt9101State *s, unsigned type, size_t len)
{
    GByteArray *u = g_byte_array_sized_new(RXD_CMD_SIZE + len);

    g_byte_array_set_size(u, RXD_CMD_SIZE + len);
    memset(u->data, 0, u->len);
    stl_le_p(u->data, type);
    stl_le_p(u->data + 4, len);
    wifi_usb_rx_push(&s->wu, u);
    return u->data + RXD_CMD_SIZE;
}

/*
 * A block of firmware (hif_write_firmware): the first and the last are
 * marked, and the last ends in the image's checksum as a 32-bit word. The
 * answer to the last says whether the image and every descriptor were good.
 */
static void zt_fw_block(Zt9101State *s, const uint8_t *txd, size_t len)
{
    uint32_t d0 = ldl_le_p(txd);
    const uint8_t *p = txd + TXD_SIZE;
    unsigned which = TXD0_FW_WHICH(d0);
    uint8_t *a;

    if (!(s->regs[REG_PWR] & REG_PWR_READY) ||
        (s->regs[REG_MCU] & REG_MCU_CLK) != REG_MCU_CLK) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "zt9101: firmware for a chip that is off\n");
        return;
    }
    if (d0 & TXD0_FW_FIRST) {
        s->fw_sum = 0;
        s->fw_err = 0;
        s->fw_loaded &= ~BIT(which);
    }
    if (zt_xor16(txd, TXD_CHKSUM_WORDS) != lduw_le_p(txd + 18)) {
        s->fw_err |= FW_ACK_TXD_CHKSUM;
    }
    if (!(d0 & TXD0_FW_LAST)) {
        s->fw_sum ^= zt_xor16(p, len / 2);
        return;
    }
    if (len < 4) {
        s->fw_err |= FW_ACK_FW_CHKSUM;
    } else {
        s->fw_sum ^= zt_xor16(p, (len - 4) / 2);
        if (s->fw_sum != ldl_le_p(p + len - 4)) {
            s->fw_err |= FW_ACK_FW_CHKSUM;
        }
    }
    if (!s->fw_err) {
        s->fw_loaded |= BIT(which);
    }
    trace_zt9101_fw(which, s->fw_sum, s->fw_err);
    a = zt_answer(s, TYPE_FW, FW_ACK_SIZE);
    a[0] = s->fw_err;
    stw_le_p(a + 2, s->fw_sum);
}

/* The key for a frame to or from @addr, or for a group frame */
static const Zt9101Cam *zt_key(Zt9101State *s, const uint8_t *addr,
                               bool group, unsigned keyid)
{
    for (unsigned i = 0; i < ZT_CAMS; i++) {
        const Zt9101Cam *c = &s->cam[i];

        if (c->valid && c->alg == SEC_AES && c->group == group &&
            (group ? c->keyid == keyid : !memcmp(c->mac, addr, 6))) {
            return c;
        }
    }
    return NULL;
}

/* The temporal key the other end of the air has for the same frame */
static const uint8_t *zt_air_key(Zt9101State *s, bool from_client,
                                 bool group)
{
    if (from_client) {
        return s->wu.client.sup.ptk + 32;
    }
    return group ? s->wu.ap.gtk : s->wu.ap.ptk + 32;
}

static void zt_cam_write(Zt9101State *s, const uint32_t *a)
{
    Zt9101Cam *c;

    if (a[0] >= ZT_CAMS) {
        return;
    }
    c = &s->cam[a[0]];
    memset(c, 0, sizeof(*c));
    trace_zt9101_key(a[0], a[1], a[2], a[4], a[5]);
    if (a[5]) {
        return;
    }
    c->valid = true;
    c->alg = a[1];
    c->keyid = a[2];
    c->group = a[4];
    for (int i = 0; i < 6; i++) {
        c->mac[i] = a[6 + i];
    }
    for (int i = 0; i < 16; i++) {
        c->key[i] = a[12 + i];
    }
}

/*
 * The eFuse by logical name, a length byte and then the data (the driver
 * skips the first byte; that it is a length is assumed). What the driver
 * does not read, and the channel plan, which wifi.cfg replaces, is blank.
 */
static void zt_efuse_get(Zt9101State *s, unsigned code, uint8_t *out,
                         size_t max)
{
    uint8_t v[7];
    size_t n;

    memset(v, 0xff, sizeof(v));
    switch (code) {
    case EFUSE_MAC:
        n = 6;
        memcpy(v + 1, s->wu.conf.macaddr.a, 6);
        break;
    case EFUSE_VID:
        n = 2;
        stw_le_p(v + 1, ZT_USB_VID);
        break;
    case EFUSE_PID:
        n = 2;
        stw_le_p(v + 1, s->version == 30 ? ZT_USB_PID_V30 : ZT_USB_PID_V20);
        break;
    default:
        n = 1;
        break;
    }
    v[0] = n;
    memcpy(out, v, MIN(max, n + 1));
}

static void zt_beacon_update(Zt9101State *s)
{
    wifi_usb_bss_update(&s->wu, s->beacon, s->beacon_len,
                        s->beacon_on && s->beacon_valid && s->radio);
}

/*
 * A command (hif_write_cmd). The answer repeats the code and the count of
 * its words (assumed: the driver looks at neither) and then has the words.
 */
static void zt_command(Zt9101State *s, const uint8_t *p, size_t len)
{
    uint32_t a[CMD_WORDS] = { }, r[CMD_WORDS] = { };
    uint32_t cmd, n, rn;
    uint8_t *out;

    if (len < CMD_HDR || !s->mcu_running) {
        qemu_log_mask(LOG_GUEST_ERROR, "zt9101: command of %zu bytes, MCU %s\n",
                      len, s->mcu_running ? "running" : "stopped");
        return;
    }
    cmd = ldl_le_p(p);
    n = MIN(ldl_le_p(p + 4), (len - CMD_HDR) / 4);
    n = MIN(n, CMD_WORDS);
    rn = MIN(ldl_le_p(p + 8), CMD_WORDS);
    for (unsigned i = 0; i < n; i++) {
        a[i] = ldl_le_p(p + CMD_HDR + 4 * i);
    }
    trace_zt9101_cmd(cmd, n, rn, a[0], a[1]);

    switch (cmd) {
    case CMD_READ_VERSION:
        /* the driver prints it and no more: assumed */
        r[0] = s->version;
        break;
    case CMD_SET_HWREG:
        if (a[0] == HWREG_CAM_INVALID_ALL) {
            memset(s->cam, 0, sizeof(s->cam));
        } else if (a[0] == HWREG_BCN_VALID) {
            /* before a new beacon is downloaded: zt_ap_resume_bcn */
            s->beacon_valid = false;
        }
        break;
    case CMD_GET_HWREG:
        if (a[0] == HWREG_BCN_VALID) {
            r[0] = s->beacon_valid;
        }
        break;
    case CMD_WRITEVAR_MSG:
        memcpy(s->var, a, sizeof(s->var));
        break;
    case CMD_READVAR_MSG:
        memcpy(r, s->var, sizeof(r));
        break;
    case CMD_SET_RATE_BITMAP:
        /* the rates that remain of those asked for: all */
        r[0] = a[4];
        break;
    case CMD_CHNLBW_MODE:
        s->bw = a[2];
        s->offset = a[3];
        trace_zt9101_channel(s->wu.channel, a[1], a[2]);
        if (s->radio) {
            wifi_usb_set_channel(&s->wu, a[1]);
        }
        break;
    case CMD_GET_CHNLBW_MODE:
        r[0] = s->wu.channel;
        r[1] = s->bw;
        r[2] = s->offset;
        break;
    case CMD_CALI_LLC:
        /* "LOCK success" */
        r[0] = 1;
        break;
    case CMD_FW_INIT:
        for (int i = 0; i < 6; i++) {
            s->mac[i] = a[1 + i];
        }
        s->radio = true;
        break;
    case CMD_SET_MAC:
        for (int i = 0; i < 6 && !a[0]; i++) {
            s->mac[i] = a[1 + i];
        }
        break;
    case CMD_SET_BSSID:
        for (int i = 0; i < 6 && !a[0]; i++) {
            s->bssid[i] = a[1 + i];
        }
        break;
    case CMD_SET_BCN:
        s->beacon_on = a[0];
        zt_beacon_update(s);
        break;
    case CMD_SET_OP_MODE:
        s->op_mode = a[0];
        break;
    case CMD_SET_MLME_SITE:
        s->scanning = a[0];
        break;
    case CMD_SEC_WRITE_CAM:
        zt_cam_write(s, a);
        break;
    case CMD_CHECK_TXBUFF_EMPTY:
        r[0] = 1;
        break;
    case CMD_GATE_BB:
        s->gated = a[0];
        break;
    case CMD_EFUSE_GET:
        zt_efuse_get(s, a[0], (uint8_t *)r, sizeof(r));
        break;
    case CMD_GET_ACK_RPT_CNT:
        r[0] = s->ack_seq | s->ack_cnt << 16;
        break;
    case CMD_POWER_OFF:
    case CMD_RESET_CHIP:
        /* the driver on its way out: silent until the next CMD_FW_INIT */
        s->radio = false;
        memset(s->cam, 0, sizeof(s->cam));
        zt_beacon_update(s);
        break;
    case CMD_SYNC_MSG_STA_INFO:
    case CMD_ARS_INIT:
    case CMD_PHY_IQ_CALIBRATE:
    case CMD_RF_PWR:
    case CMD_UPDATE_THERMAL:
    case CMD_SET_BASIC_RATE:
    case CMD_SET_MLME_JOIN:
    case CMD_SET_DK_CFG:
    case CMD_CONTROL_ARS_CMD:
    case CMD_CONFIG_XMIT:
    case CMD_SET_USB_AGG_CUSTOMER:
    case CMD_MP_INIT:
    case CMD_MP_USER_INFO:
    case CMD_PERIODIC_LCK_SWITCH:
    case CMD_DBGLOG_CONFIG:
    case CMD_ARS_SWITCH:
        /* rates, timing, power and calibration: nothing here to set */
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "zt9101: command 0x%x\n", cmd);
        break;
    }

    out = zt_answer(s, TYPE_CMD, RX_CMD_HDR + 4 * rn);
    stl_le_p(out, cmd);
    stl_le_p(out + 4, rn);
    if (cmd == CMD_EFUSE_GET) {
        memcpy(out + RX_CMD_HDR, r, 4 * rn);
        return;
    }
    for (unsigned i = 0; i < rn; i++) {
        stl_le_p(out + RX_CMD_HDR + 4 * i, r[i]);
    }
}

/*
 * A frame to send. One marked for the AES engine is in the clear behind a
 * CCMP header, and leaves under the CAM's key for its receiver: without a
 * key, or with another than the receiver has, nobody can read it. One
 * protected and not so marked was encrypted by the driver, with WEP or
 * TKIP, which nobody here speaks.
 */
static void zt_frame_out(Zt9101State *s, const uint8_t *txd, size_t len)
{
    uint32_t d3 = ldl_le_p(txd + 12);
    g_autofree uint8_t *f = NULL;
    uint16_t fc;
    size_t hdr;

    if (len < WIFI_HDR_LEN || !s->mcu_running || !s->radio ||
        zt_xor16(txd, TXD_CHKSUM_WORDS) != lduw_le_p(txd + 18)) {
        trace_zt9101_tx_drop(len, d3);
        return;
    }
    f = g_memdup2(txd + TXD_SIZE, len);
    fc = lduw_le_p(f);
    if (TXD3_QUEUE(d3) == TXD3_QUEUE_BEACON) {
        s->beacon_len = MIN(len, ZT_BEACON_MAX);
        memcpy(s->beacon, f, s->beacon_len);
        s->beacon_valid = true;
        zt_beacon_update(s);
        return;
    }
    hdr = wifi_hdr_len(fc);
    if (fc & WIFI_FC_PROTECTED) {
        bool group = is_multicast_ether_addr(f + 4);
        const Zt9101Cam *c = NULL;
        bool client = s->wu.bcn && !memcmp(f + 10, s->wu.bcn_bssid.a, 6);

        if (len >= hdr + WIFI_CCMP_HDR_LEN && TXD3_SEC(d3) == TXD3_SEC_AES) {
            c = zt_key(s, f + 4, group, f[hdr + 3] >> 6);
        }
        /* the client keeps no copy of the group key to compare */
        if (!c || (!(client && group) &&
                   memcmp(c->key, zt_air_key(s, client, false), 16))) {
            trace_zt9101_nokey("tx", fc, c != NULL);
            return;
        }
        stw_le_p(f, fc & ~WIFI_FC_PROTECTED);
        len -= WIFI_CCMP_HDR_LEN;
        memmove(f + hdr, f + hdr + WIFI_CCMP_HDR_LEN, len - hdr);
    }
    trace_zt9101_tx(fc, len);
    if (d3 & TXD3_ACK_RPT) {
        /* zt_nic_mgmt_frame_xmit_with_ack waits for the count to move */
        s->ack_seq = TXD1_RPT_SEQ(ldl_le_p(txd + 4));
        s->ack_cnt++;
    }
    wifi_usb_tx(&s->wu, f, len);
}

/* One bulk OUT transfer: the descriptor's first bits say what it is */
static void zt_out(void *opaque, unsigned ep, uint8_t *buf, size_t len)
{
    Zt9101State *s = opaque;
    size_t n;

    if (len < TXD_SIZE) {
        /* the empty packet that ends a transfer of whole packets */
        return;
    }
    n = TXD2_LEN(ldl_le_p(buf + 8));
    if (TXD_SIZE + n > len) {
        qemu_log_mask(LOG_GUEST_ERROR, "zt9101: %zu bytes for a descriptor of "
                      "%zu\n", len, n);
        return;
    }
    switch (TXD0_TYPE(ldl_le_p(buf))) {
    case TYPE_FW:
        zt_fw_block(s, buf, n);
        break;
    case TYPE_CMD:
        zt_command(s, buf + TXD_SIZE, n);
        break;
    case TYPE_DATA:
        zt_frame_out(s, buf, n);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "zt9101: register access by bulk\n");
        break;
    }
}

static size_t zt_out_len(void *opaque, const uint8_t *buf, size_t len)
{
    return len >= TXD_SIZE ? TXD_SIZE + TXD2_LEN(ldl_le_p(buf + 8)) : 0;
}

/*
 * What the receiver keeps: frames to this address, and group frames of the
 * BSS it was given, or of any while a scan has the filter off or it is an
 * access point itself ("Disbale BSSID Filter" in the driver's scan.c)
 */
static bool zt_rx_wanted(Zt9101State *s, const uint8_t *f, uint16_t fc)
{
    static const uint8_t none[6];
    const uint8_t *bssid = fc & WIFI_FC_FROMDS ? f + 10 :
                           fc & WIFI_FC_TODS ? f + 4 : f + 16;

    if (!is_multicast_ether_addr(f + 4)) {
        return !memcmp(f + 4, s->mac, 6);
    }
    return s->scanning || s->op_mode == FW_STATE_AP ||
           !memcmp(s->bssid, none, 6) || !memcmp(s->bssid, bssid, 6);
}

/*
 * A frame off the air: the descriptor, 32 bytes of PHY status and the
 * frame. An encrypted one comes decrypted, its CCMP header in place, if
 * the CAM has the key; without one it comes as the air carried it, marked
 * for software (swdec), and one that does not decrypt is dropped. Both of
 * these are assumed: the driver has no use for either.
 */
static void zt_rx_frame(void *opaque, const uint8_t *f, size_t len,
                        bool protected)
{
    Zt9101State *s = opaque;
    uint32_t d0, d1, d2;
    uint16_t fc;
    size_t hdr, mpdu;
    GByteArray *u;
    uint8_t *d, *m;
    bool group, ofdm;

    if (!s->mcu_running || !s->radio || s->gated || len < WIFI_HDR_LEN ||
        !wifi_usb_rx_room(&s->wu)) {
        return;
    }
    fc = lduw_le_p(f);
    if (!zt_rx_wanted(s, f, fc)) {
        return;
    }
    hdr = MIN(wifi_hdr_len(fc), len);
    group = is_multicast_ether_addr(f + 4);
    ofdm = WIFI_FC_TYPE(fc) == WIFI_TYPE_DATA;

    u = g_byte_array_sized_new(RXD_SIZE + RX_PHY_SIZE + len +
                               WIFI_CCMP_HDR_LEN + WIFI_CCMP_MIC_LEN);
    g_byte_array_set_size(u, RXD_SIZE + RX_PHY_SIZE + len +
                          WIFI_CCMP_HDR_LEN + WIFI_CCMP_MIC_LEN);
    d = u->data;
    memset(d, 0, RXD_SIZE + RX_PHY_SIZE);
    m = d + RXD_SIZE + RX_PHY_SIZE;

    d0 = TYPE_DATA | (RX_PHY_SIZE / 8) << RXD0_DRVINFO_SHIFT |
         RXD0_PHY_STATUS;
    d1 = 0;
    if (protected) {
        bool client = !(fc & WIFI_FC_FROMDS);
        const uint8_t *tk = zt_air_key(s, client, group);
        const Zt9101Cam *c = zt_key(s, f + 10, group, WIFI_AP_GTK_ID);

        if (c && memcmp(c->key, tk, 16)) {
            trace_zt9101_nokey("rx", fc, true);
            g_byte_array_unref(u);
            return;
        }
        mpdu = wifi_ccmp_encrypt(tk, group ? ++s->wu.gtk_pn : ++s->wu.ptk_pn,
                                 group ? WIFI_AP_GTK_ID : 0, f, len, m);
        if (c) {
            memcpy(m + hdr + WIFI_CCMP_HDR_LEN, f + hdr, len - hdr);
            mpdu -= WIFI_CCMP_MIC_LEN;
        } else {
            d1 |= RXD1_SWDEC;
        }
        d1 |= SEC_AES << RXD1_ENC_SHIFT;
    } else {
        memcpy(m, f, len);
        mpdu = len;
    }
    d1 |= mpdu;
    if (ofdm && WIFI_FC_STYPE(fc) & WIFI_STYPE_QOS) {
        d1 |= RXD1_QOS | (uint32_t)(f[hdr - 2] & 0xf) << RXD1_TID_SHIFT;
    }
    d2 = (ofdm ? RATE_54M : RATE_1M) | 1 << RXD2_AGG_SHIFT;
    stl_le_p(d, d0);
    stl_le_p(d + 4, d1);
    stl_le_p(d + 8, d2);
    stl_le_p(d + 16, lduw_le_p(f + 22) >> 4);
    if (s->version == 30) {
        /* checked on the V30 alone; the V20's place for it stays 0 */
        stw_le_p(d + 22, zt_xor16(d, RXD_CHKSUM_WORDS));
    }
    /* -40 dBm and a clean signal, as zt_rx_calc_str_and_qual reads them */
    d[RXD_SIZE] = (110 - 40) / 2;
    if (ofdm) {
        d[RXD_SIZE + 2] = (110 - 40) << 1;
        d[RXD_SIZE + 5] = -66;
    } else {
        /* LNA index 1, VGA index 17: -44 + 2 * (19 - 17) */
        d[RXD_SIZE + 3] = 1 << 5 | 17;
    }
    g_byte_array_set_size(u, RXD_SIZE + RX_PHY_SIZE + mpdu);
    trace_zt9101_rx(fc, mpdu, protected);
    wifi_usb_rx_push(&s->wu, u);
}

static void zt_tick(void *opaque)
{
}

static const WifiUsbOps zt_ops = {
    .rx = zt_rx_frame,
    .out = zt_out,
    .out_len = zt_out_len,
    .tick = zt_tick,
};

static void zt_handle_control(USBDevice *dev, USBPacket *p, int request,
                              int value, int index, int length,
                              uint8_t *data)
{
    Zt9101State *s = ZT9101(dev);
    uint8_t v[4] = { };

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case VendorDeviceRequest | ZT_REQ_REG:
        zt_reg_read(s, value, data, length);
        p->actual_length = length;
        memcpy(v, data, MIN(length, 4));
        trace_zt9101_read(value, length, ldl_le_p(v));
        return;
    case VendorDeviceOutRequest | ZT_REQ_REG:
        memcpy(v, data, MIN(length, 4));
        trace_zt9101_write(value, length, ldl_le_p(v));
        if (length) {
            zt_reg_write(s, value, data, length);
        }
        return;
    }
    p->status = USB_RET_STALL;
}

static void zt_handle_data(USBDevice *dev, USBPacket *p)
{
    Zt9101State *s = ZT9101(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_IN) {
        wifi_usb_in(&s->wu, p, 0);
    } else if (p->pid == USB_TOKEN_OUT &&
               (p->ep->nr == EP_OUT_MGMT || p->ep->nr == EP_OUT_DATA)) {
        wifi_usb_out(&s->wu, p, p->ep->nr - EP_OUT_MGMT, 4096);
    } else {
        p->status = USB_RET_STALL;
    }
}

/* A bus reset leaves the chip as power on does: off until power_on */
static void zt_handle_reset(USBDevice *dev)
{
    Zt9101State *s = ZT9101(dev);

    wifi_usb_reset(&s->wu);
    memset(s->regs, 0, sizeof(s->regs));
    s->beacon_len = 0;
    s->beacon_valid = false;
    zt_mcu_off(s);
}

static void zt_realize(USBDevice *dev, Error **errp)
{
    Zt9101State *s = ZT9101(dev);

    if (s->version != 20 && s->version != 30) {
        error_setg(errp, "zt9101: version is 20 or 30");
        return;
    }
    dev->usb_desc = s->version == 30 ? &zt_desc_v30 : &zt_desc_v20;
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    if (!wifi_usb_realize(&s->wu, DEVICE(dev), errp)) {
        return;
    }
    zt_handle_reset(dev);
}

static void zt_unrealize(USBDevice *dev)
{
    wifi_usb_unrealize(&ZT9101(dev)->wu);
}

static void zt_init(Object *obj)
{
    Zt9101State *s = ZT9101(obj);

    wifi_usb_init(&s->wu, &zt_ops, s);
}

static void zt_finalize(Object *obj)
{
    wifi_usb_finalize(&ZT9101(obj)->wu);
}

static const Property zt_props[] = {
    DEFINE_NIC_PROPERTIES(Zt9101State, wu.conf),
    DEFINE_PROP_UINT8("version", Zt9101State, version, 20),
    DEFINE_PROP_STRING("ssid", Zt9101State, wu.ap.ssid),
    DEFINE_PROP_STRING("psk", Zt9101State, wu.ap.psk),
    DEFINE_PROP_UINT8("channel", Zt9101State, wu.ap.channel, 6),
    DEFINE_PROP_MACADDR("bssid", Zt9101State, wu.ap.bssid),
    DEFINE_PROP_NETDEV("client-netdev", Zt9101State, wu.client_conf.peers),
    DEFINE_PROP_MACADDR("client-mac", Zt9101State, wu.client_conf.macaddr),
    DEFINE_PROP_STRING("client-psk", Zt9101State, wu.client.psk),
};

static int zt_post_load(void *opaque, int version_id)
{
    Zt9101State *s = opaque;

    return s->beacon_len > ZT_BEACON_MAX ? -EINVAL : 0;
}

static const VMStateDescription vmstate_zt_cam = {
    .name = "zt9101/cam",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(valid, Zt9101Cam),
        VMSTATE_BOOL(group, Zt9101Cam),
        VMSTATE_UINT8(alg, Zt9101Cam),
        VMSTATE_UINT8(keyid, Zt9101Cam),
        VMSTATE_UINT8_ARRAY(mac, Zt9101Cam, 6),
        VMSTATE_UINT8_ARRAY(key, Zt9101Cam, 16),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_zt9101 = {
    .name = TYPE_ZT9101,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = zt_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(parent_obj, Zt9101State),
        VMSTATE_WIFI_USB(wu, Zt9101State),
        VMSTATE_UINT8_ARRAY(regs, Zt9101State, ZT_REG_SIZE),
        VMSTATE_UINT16(fw_sum, Zt9101State),
        VMSTATE_UINT8(fw_err, Zt9101State),
        VMSTATE_UINT8(fw_loaded, Zt9101State),
        VMSTATE_BOOL(mcu_running, Zt9101State),
        VMSTATE_BOOL(radio, Zt9101State),
        VMSTATE_BOOL(gated, Zt9101State),
        VMSTATE_BOOL(scanning, Zt9101State),
        VMSTATE_UINT8(op_mode, Zt9101State),
        VMSTATE_UINT8_ARRAY(mac, Zt9101State, 6),
        VMSTATE_UINT8_ARRAY(bssid, Zt9101State, 6),
        VMSTATE_UINT32(bw, Zt9101State),
        VMSTATE_UINT32(offset, Zt9101State),
        VMSTATE_UINT32_ARRAY(var, Zt9101State, CMD_WORDS),
        VMSTATE_STRUCT_ARRAY(cam, Zt9101State, ZT_CAMS, 1, vmstate_zt_cam,
                             Zt9101Cam),
        VMSTATE_UINT16(ack_seq, Zt9101State),
        VMSTATE_UINT16(ack_cnt, Zt9101State),
        VMSTATE_UINT8_ARRAY(beacon, Zt9101State, ZT_BEACON_MAX),
        VMSTATE_UINT16(beacon_len, Zt9101State),
        VMSTATE_BOOL(beacon_valid, Zt9101State),
        VMSTATE_BOOL(beacon_on, Zt9101State),
        VMSTATE_END_OF_LIST()
    },
};

static void zt_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    USBDeviceClass *uc = USB_DEVICE_CLASS(oc);

    uc->product_desc = "ZTop ZT9101 USB Wi-Fi";
    uc->usb_desc = &zt_desc_v20;
    uc->realize = zt_realize;
    uc->unrealize = zt_unrealize;
    uc->handle_attach = usb_desc_attach;
    uc->handle_reset = zt_handle_reset;
    uc->handle_control = zt_handle_control;
    uc->handle_data = zt_handle_data;
    dc->desc = "ZTop ZT9101 USB Wi-Fi";
    dc->vmsd = &vmstate_zt9101;
    device_class_set_props(dc, zt_props);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo zt_info = {
    .name          = TYPE_ZT9101,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(Zt9101State),
    .instance_init = zt_init,
    .instance_finalize = zt_finalize,
    .class_init    = zt_class_init,
};

static void zt_register_types(void)
{
    type_register_static(&zt_info);
}

type_init(zt_register_types)
