/*
 * AltoBeam ATBM60xx Bluetooth LE: the controller beside the Wi-Fi firmware
 *
 * The driver's BLE host (NimBLE in userspace, through the driver's
 * /dev/atbm_ioctl) hands HCI packets to the firmware in WSM request 0x900
 * and reads the answers back in 0x904 (command complete and status events)
 * and 0x903 (every other event, and ACL data). The first byte of each
 * message body is the HCI packet type, as the host's transport reads it
 * (ble_hci_trans_hs_rx). This file is the controller those messages reach:
 * its start-up commands, legacy advertising, one connection, ACL, and a
 * phone that connects and sets up Wi-Fi through the Improv service.
 *
 * What is assumed, not measured: every value the controller reports about
 * itself (version, features, buffer sizes), the connection parameters, the
 * phone's timing, and that an event is 0x903 and a command's answer 0x904.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "atbm-wifi.h"
#include "trace.h"

#define WSM_CNF                 0x0400
#define WSM_BLE_EVENT           0x0903
#define WSM_BLE_ACK             0x0904

#define HCI_CMD_PACKET          0x01
#define HCI_ACL_PACKET          0x02
#define HCI_EVENT_PACKET        0x04

#define HCI_EV_DISCONN          0x05
#define HCI_EV_CMD_COMPLETE     0x0e
#define HCI_EV_CMD_STATUS       0x0f
#define HCI_EV_NUM_COMPLETED    0x13
#define HCI_EV_LE_META          0x3e
#define HCI_LE_CONN_COMPLETE    0x01
#define HCI_LE_ENH_CONN_COMPLETE 0x0a
#define HCI_LE_READ_FEAT_COMPLETE 0x04

#define HCI_OP_DISCONNECT       0x0406
#define HCI_OP_SET_EVENT_MASK   0x0c01
#define HCI_OP_RESET            0x0c03
#define HCI_OP_SET_EVENT_MASK2  0x0c63
#define HCI_OP_READ_LOCAL_VER   0x1001
#define HCI_OP_READ_LOCAL_FEAT  0x1003
#define HCI_OP_READ_BD_ADDR     0x1009
#define HCI_OP_LE_SET_EVMASK    0x2001
#define HCI_OP_LE_READ_BUF_SIZE 0x2002
#define HCI_OP_LE_READ_FEAT     0x2003
#define HCI_OP_LE_SET_RAND_ADDR 0x2005
#define HCI_OP_LE_SET_ADV_PARAM 0x2006
#define HCI_OP_LE_SET_ADV_DATA  0x2008
#define HCI_OP_LE_SET_RSP_DATA  0x2009
#define HCI_OP_LE_SET_ADV_EN    0x200a
#define HCI_OP_LE_SET_SCAN_PARAM 0x200b
#define HCI_OP_LE_SET_SCAN_EN   0x200c
#define HCI_OP_LE_READ_REMOTE_FEAT 0x2016
#define HCI_OP_LE_ADD_RESOLVING 0x2027
#define HCI_OP_LE_REMOVE_RESOLVING 0x2028
#define HCI_OP_LE_CLEAR_RESOLVING 0x2029
#define HCI_OP_LE_READ_RESOLVING_SIZE 0x202a
#define HCI_OP_LE_SET_RESOLVE_EN 0x202d
#define HCI_OP_LE_SET_PRIVACY_MODE 0x204e
#define HCI_OGF_VENDOR          0x3f

#define HCI_STATUS_UNKNOWN_CMD  0x01
#define HCI_STATUS_UNKNOWN_CONN 0x02
#define HCI_STATUS_NO_MEMORY    0x07
#define HCI_STATUS_DISALLOWED   0x0c
#define HCI_STATUS_INVALID_PARAM 0x12
#define HCI_REASON_REMOTE_USER  0x13
#define HCI_REASON_LOCAL_HOST   0x16

#define ADV_IND                 0x00
#define ADV_DIRECT_IND_HI       0x01

/* What the controller says of itself: assumed */
#define LE_BUF_LEN              251
#define LE_BUF_COUNT            8
#define RESOLVING_SIZE          8
#define CONN_HANDLE             0x0001
#define CONN_INTERVAL           24      /* 30 ms */
#define CONN_TIMEOUT            200     /* 2 s */
#define PHONE_CONNECT_MS        500

/* L2CAP's ATT channel and the ATT PDUs the phone uses */
#define L2CAP_CID_ATT           4
#define ATT_ERROR               0x01
#define ATT_MTU_REQ             0x02
#define ATT_MTU_RSP             0x03
#define ATT_READ_TYPE_REQ       0x08
#define ATT_READ_TYPE_RSP       0x09
#define ATT_READ_GROUP_REQ      0x10
#define ATT_READ_GROUP_RSP      0x11
#define ATT_WRITE_REQ           0x12
#define ATT_WRITE_RSP           0x13
#define ATT_NOTIFY              0x1b
#define PHONE_MTU               247

#define UUID_PRIMARY            0x2800
#define UUID_CHARACTERISTIC     0x2803
#define UUID_CCCD               0x2902

/*
 * The Improv Wi-Fi service (improv-wifi.com): the 128-bit UUID's bytes,
 * little endian, with the last octet to tell its characteristics apart
 */
static const uint8_t improv_uuid[16] = {
    0x00, 0x80, 0x26, 0x78, 0x74, 0x27, 0x63, 0x46,
    0x72, 0x22, 0x28, 0x62, 0x68, 0x77, 0x46, 0x00,
};
enum { CHR_STATE, CHR_ERROR, CHR_RPC, CHR_RESULT, CHR_CAPS, CHR_N };
#define IMPROV_STATE_PROVISIONED 0x04
#define IMPROV_CMD_WIFI         0x01

enum {
    PH_IDLE,
    PH_ADV,
    PH_MTU,
    PH_SERVICE,
    PH_CHARS,
    PH_CCCD,
    PH_SUBSCRIBE,
    PH_RPC,
    PH_WAIT,
    PH_DONE,
};

static void ble_send(AtbmCore *c, uint16_t id, const uint8_t *p, unsigned n)
{
    atbm_core_send(c, id, p, n);
}

static void ble_event(AtbmCore *c, uint8_t code, const uint8_t *p, unsigned n)
{
    uint8_t ev[3 + 40];

    g_assert(n <= 40);
    ev[0] = HCI_EVENT_PACKET;
    ev[1] = code;
    ev[2] = n;
    memcpy(ev + 3, p, n);
    ble_send(c, WSM_BLE_EVENT, ev, 3 + n);
}

static void ble_complete(AtbmCore *c, uint16_t op, uint8_t status,
                         const uint8_t *ret, unsigned n)
{
    uint8_t ev[3 + 4 + 16] = { HCI_EVENT_PACKET, HCI_EV_CMD_COMPLETE };

    g_assert(n <= 16);
    ev[2] = 4 + n;
    ev[3] = 1;
    stw_le_p(ev + 4, op);
    ev[6] = status;
    memcpy(ev + 7, ret, n);
    ble_send(c, WSM_BLE_ACK, ev, 7 + n);
}

static void ble_status(AtbmCore *c, uint16_t op, uint8_t status)
{
    uint8_t ev[7] = { HCI_EVENT_PACKET, HCI_EV_CMD_STATUS, 4, status, 1 };

    stw_le_p(ev + 5, op);
    ble_send(c, WSM_BLE_ACK, ev, sizeof(ev));
}

/* The controller's own address: the chip's MAC, as a BD_ADDR reads it */
static void ble_bd_addr(AtbmCore *c, uint8_t *out)
{
    for (int i = 0; i < 6; i++) {
        out[i] = c->conf.macaddr.a[5 - i];
    }
}

/* The phone's as an event gives it: its property, else the chip's MAC + 1 */
static void ble_phone_addr(AtbmCore *c, uint8_t *out)
{
    static const uint8_t none[6];
    uint8_t a[6];

    memcpy(a, c->phone_mac.a, 6);
    if (!memcmp(a, none, 6)) {
        memcpy(a, c->conf.macaddr.a, 6);
        a[5]++;
    }
    for (int i = 0; i < 6; i++) {
        out[i] = a[5 - i];
    }
}

static bool ble_phone_on(AtbmCore *c)
{
    return c->phone_ssid && c->phone_ssid[0];
}

/* Host to controller ACL's reverse: an ACL packet for the host */
static void ble_acl_to_host(AtbmCore *c, const uint8_t *att, unsigned n)
{
    uint8_t p[1 + 4 + 4 + 260];

    g_assert(n <= 255);
    p[0] = HCI_ACL_PACKET;
    /* the first fragment of an L2CAP PDU, flushable */
    stw_le_p(p + 1, c->ble_state.conn | 2 << 12);
    stw_le_p(p + 3, 4 + n);
    stw_le_p(p + 5, n);
    stw_le_p(p + 7, L2CAP_CID_ATT);
    memcpy(p + 9, att, n);
    trace_atbm_ble_acl(true, c->ble_state.conn, 4 + n);
    ble_send(c, WSM_BLE_EVENT, p, 9 + n);
}

static void ble_connect(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;
    uint8_t ev[31] = {};
    unsigned n;

    b->conn = CONN_HANDLE;
    b->adv = false;
    b->sent = 0;
    b->mtu = 23;
    /*
     * As the specification has it: the enhanced event if the host asked
     * for it, the plain one if it asked for that, none otherwise
     */
    if (b->le_evmask & BIT(HCI_LE_ENH_CONN_COMPLETE - 1)) {
        ev[0] = HCI_LE_ENH_CONN_COMPLETE;
        stw_le_p(ev + 2, b->conn);
        ev[4] = 1;                      /* peripheral */
        ble_phone_addr(c, ev + 6);
        /* the RPAs stay zero, so do the latency and the accuracy */
        stw_le_p(ev + 24, CONN_INTERVAL);
        stw_le_p(ev + 28, CONN_TIMEOUT);
        n = 31;
    } else if (b->le_evmask & BIT(HCI_LE_CONN_COMPLETE - 1)) {
        ev[0] = HCI_LE_CONN_COMPLETE;
        stw_le_p(ev + 2, b->conn);
        ev[4] = 1;
        ble_phone_addr(c, ev + 6);
        stw_le_p(ev + 12, CONN_INTERVAL);
        stw_le_p(ev + 16, CONN_TIMEOUT);
        n = 19;
    } else {
        return;
    }
    ble_event(c, HCI_EV_LE_META, ev, n);
}

static void ble_disconnect(AtbmCore *c, uint8_t reason)
{
    AtbmBle *b = &c->ble_state;
    uint8_t ev[4] = { 0, 0, 0, reason };

    stw_le_p(ev + 1, b->conn);
    b->conn = 0;
    b->step = b->phone_done ? PH_DONE : PH_IDLE;
    /* Disconnection Complete is bit 4 of the event mask */
    if (b->evmask & BIT(4)) {
        ble_event(c, HCI_EV_DISCONN, ev, sizeof(ev));
    }
}

/* ---- the phone: an Improv Wi-Fi provisioning central ---- */

static void ble_att(AtbmCore *c, const uint8_t *pdu, unsigned n)
{
    ble_acl_to_host(c, pdu, n);
}

static void phone_read_group(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;
    uint8_t pdu[7] = { ATT_READ_GROUP_REQ };

    stw_le_p(pdu + 1, b->next);
    stw_le_p(pdu + 3, 0xffff);
    stw_le_p(pdu + 5, UUID_PRIMARY);
    b->step = PH_SERVICE;
    ble_att(c, pdu, sizeof(pdu));
}

static void phone_read_type(AtbmCore *c, uint16_t uuid, uint8_t step)
{
    AtbmBle *b = &c->ble_state;
    uint8_t pdu[7] = { ATT_READ_TYPE_REQ };

    stw_le_p(pdu + 1, b->next);
    stw_le_p(pdu + 3, b->svc_end);
    stw_le_p(pdu + 5, uuid);
    b->step = step;
    ble_att(c, pdu, sizeof(pdu));
}

static void phone_write(AtbmCore *c, uint16_t handle, const uint8_t *v,
                        unsigned n)
{
    uint8_t pdu[3 + 100] = { ATT_WRITE_REQ };

    stw_le_p(pdu + 1, handle);
    memcpy(pdu + 3, v, n);
    ble_att(c, pdu, 3 + n);
}

static void phone_subscribe(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;
    /* state, error and the RPC result notify */
    static const uint8_t which[3] = { CHR_STATE, CHR_ERROR, CHR_RESULT };
    static const uint8_t on[2] = { 1, 0 };

    b->step = PH_SUBSCRIBE;
    phone_write(c, b->cccd[which[b->subs]], on, sizeof(on));
}

static void phone_rpc(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;
    uint8_t frame[100];
    size_t sl = strlen(c->phone_ssid);
    size_t pl = c->phone_psk ? strlen(c->phone_psk) : 0;
    unsigned n = 0;
    uint8_t sum = 0;

    frame[n++] = IMPROV_CMD_WIFI;
    frame[n++] = 2 + sl + pl;
    frame[n++] = sl;
    memcpy(frame + n, c->phone_ssid, sl);
    n += sl;
    frame[n++] = pl;
    if (pl) {
        memcpy(frame + n, c->phone_psk, pl);
        n += pl;
    }
    for (unsigned i = 0; i < n; i++) {
        sum += frame[i];
    }
    frame[n++] = sum;
    b->step = PH_RPC;
    phone_write(c, b->chr[CHR_RPC], frame, n);
}

static void phone_chars_done(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;

    if (!b->chr[CHR_STATE] || !b->chr[CHR_ERROR] || !b->chr[CHR_RPC] ||
        !b->chr[CHR_RESULT]) {
        b->step = PH_DONE;
        return;
    }
    b->next = b->svc_start;
    phone_read_type(c, UUID_CCCD, PH_CCCD);
}

static void phone_cccd_done(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;

    if (!b->cccd[CHR_STATE] || !b->cccd[CHR_ERROR] || !b->cccd[CHR_RESULT]) {
        b->step = PH_DONE;
        return;
    }
    b->subs = 0;
    phone_subscribe(c);
}

static bool chr_uuid(const uint8_t *u, unsigned i)
{
    return !memcmp(u + 1, improv_uuid + 1, 15) && u[0] == i;
}

/* No Improv service on this device: the phone has nothing to do here */
static void phone_give_up(AtbmCore *c)
{
    c->ble_state.phone_done = true;
    ble_disconnect(c, HCI_REASON_REMOTE_USER);
}

/* A phone's ATT request got its answer */
static void phone_att(AtbmCore *c, const uint8_t *p, unsigned n)
{
    AtbmBle *b = &c->ble_state;
    unsigned i, esz;

    if (!n) {
        return;
    }
    if (p[0] == ATT_NOTIFY && n >= 3) {
        /* the state turning to provisioned is what the phone waits for */
        if (b->step == PH_WAIT && lduw_le_p(p + 1) == b->chr[CHR_STATE] &&
            n >= 4 && p[3] == IMPROV_STATE_PROVISIONED) {
            b->phone_done = true;
            ble_disconnect(c, HCI_REASON_REMOTE_USER);
        }
        return;
    }
    if (p[0] == ATT_ERROR) {
        /* attribute not found ends a discovery; any other error, the phone */
        if (n >= 5 && p[4] == 0x0a && b->step == PH_CHARS) {
            phone_chars_done(c);
        } else if (n >= 5 && p[4] == 0x0a && b->step == PH_CCCD) {
            phone_cccd_done(c);
        } else if (n >= 5 && p[4] == 0x0a && b->step == PH_SERVICE &&
                   !b->svc_start) {
            phone_give_up(c);
        } else {
            b->step = PH_DONE;
        }
        return;
    }

    switch (b->step) {
    case PH_MTU:
        if (p[0] == ATT_MTU_RSP && n >= 3) {
            b->mtu = MIN(lduw_le_p(p + 1), PHONE_MTU);
            b->next = 1;
            phone_read_group(c);
        }
        break;
    case PH_SERVICE:
        if (p[0] != ATT_READ_GROUP_RSP || n < 2) {
            break;
        }
        esz = p[1];
        for (i = 2; esz && i + esz <= n; i += esz) {
            if (esz == 20 && !memcmp(p + i + 4, improv_uuid, 16)) {
                b->svc_start = lduw_le_p(p + i);
                b->svc_end = lduw_le_p(p + i + 2);
            }
            b->next = lduw_le_p(p + i + 2) + 1;
        }
        if (b->svc_start) {
            b->next = b->svc_start;
            phone_read_type(c, UUID_CHARACTERISTIC, PH_CHARS);
        } else if (b->next && b->next != 1) {
            phone_read_group(c);
        } else {
            phone_give_up(c);
        }
        break;
    case PH_CHARS:
        if (p[0] != ATT_READ_TYPE_RSP || n < 2) {
            break;
        }
        esz = p[1];
        /* declaration handle, properties, value handle, 128-bit UUID */
        for (i = 2; esz == 21 && i + esz <= n; i += esz) {
            for (unsigned k = 0; k < CHR_N; k++) {
                if (chr_uuid(p + i + 5, k + 1)) {
                    b->chr[k] = lduw_le_p(p + i + 3);
                }
            }
            b->next = lduw_le_p(p + i) + 1;
        }
        if (b->next > b->svc_end) {
            phone_chars_done(c);
        } else {
            phone_read_type(c, UUID_CHARACTERISTIC, PH_CHARS);
        }
        break;
    case PH_CCCD:
        if (p[0] != ATT_READ_TYPE_RSP || n < 2) {
            break;
        }
        esz = p[1];
        /* a descriptor belongs to the characteristic whose value precedes it */
        for (i = 2; esz == 4 && i + esz <= n; i += esz) {
            uint16_t h = lduw_le_p(p + i);

            for (unsigned k = 0; k < CHR_N; k++) {
                if (b->chr[k] && h > b->chr[k] &&
                    (!b->cccd[k] || h < b->cccd[k]) &&
                    !(k + 1 < CHR_N && b->chr[k + 1] && h > b->chr[k + 1] &&
                      b->chr[k + 1] > b->chr[k])) {
                    b->cccd[k] = h;
                }
            }
            b->next = h + 1;
        }
        if (b->next > b->svc_end) {
            phone_cccd_done(c);
        } else {
            phone_read_type(c, UUID_CCCD, PH_CCCD);
        }
        break;
    case PH_SUBSCRIBE:
        if (p[0] != ATT_WRITE_RSP) {
            break;
        }
        if (++b->subs < 3) {
            phone_subscribe(c);
        } else {
            phone_rpc(c);
        }
        break;
    case PH_RPC:
        if (p[0] == ATT_WRITE_RSP) {
            b->step = PH_WAIT;
        }
        break;
    default:
        break;
    }
}

static void phone_connect(void *opaque)
{
    AtbmCore *c = opaque;
    AtbmBle *b = &c->ble_state;
    uint8_t pdu[3] = { ATT_MTU_REQ };

    if (!b->adv || b->conn || b->step != PH_ADV) {
        return;
    }
    ble_connect(c);
    if (!b->conn) {
        return;
    }
    memset(b->chr, 0, sizeof(b->chr));
    memset(b->cccd, 0, sizeof(b->cccd));
    b->svc_start = b->svc_end = 0;
    stw_le_p(pdu + 1, PHONE_MTU);
    b->step = PH_MTU;
    ble_att(c, pdu, sizeof(pdu));
}

/* The host enabled advertising: a phone that sees the service connects */
static void phone_scan(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;

    if (!ble_phone_on(c) || b->phone_done || b->conn || !b->adv ||
        (b->adv_type != ADV_IND && b->adv_type != ADV_DIRECT_IND_HI)) {
        return;
    }
    /*
     * It connects to a connectable device whatever it advertises, and
     * looks for the Improv service's UUID there; the data only says
     * whether that is worth doing
     */
    b->step = PH_ADV;
    timer_mod(b->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                        PHONE_CONNECT_MS);
}

/* ---- the controller ---- */

/* An ACL packet from the host: the phone's ATT answers, and the credit back */
static void ble_acl_from_host(AtbmCore *c, const uint8_t *p, size_t len)
{
    AtbmBle *b = &c->ble_state;
    uint16_t handle, dlen;
    uint8_t ev[5];

    if (len < 5) {
        return;
    }
    handle = lduw_le_p(p + 1) & 0x0fff;
    dlen = lduw_le_p(p + 3);
    trace_atbm_ble_acl(false, handle, dlen);
    if (!b->conn || handle != b->conn || len < 5u + dlen) {
        return;
    }
    /* the packet is gone from the controller's buffer at once */
    ev[0] = 1;
    stw_le_p(ev + 1, handle);
    stw_le_p(ev + 3, 1);
    ble_event(c, HCI_EV_NUM_COMPLETED, ev, sizeof(ev));
    /* L2CAP length, channel, then the ATT PDU */
    if (dlen >= 4 && lduw_le_p(p + 7) == L2CAP_CID_ATT &&
        lduw_le_p(p + 5) + 4u <= dlen) {
        phone_att(c, p + 9, lduw_le_p(p + 5));
    }
}

static void ble_cmd(AtbmCore *c, const uint8_t *p, size_t len)
{
    AtbmBle *b = &c->ble_state;
    uint16_t op = lduw_le_p(p + 1);
    unsigned plen = p[3];
    const uint8_t *a = p + 4;
    uint8_t ret[16] = {};
    unsigned n = 0;
    uint8_t status = 0;

    if (len < 4u + plen) {
        return;
    }
    trace_atbm_ble_cmd(op, plen);
    switch (op) {
    case HCI_OP_RESET:
        atbm_ble_reset(c);
        break;
    case HCI_OP_SET_EVENT_MASK:
        if (plen != 8) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        b->evmask = ldq_le_p(a);
        break;
    case HCI_OP_SET_EVENT_MASK2:
        /* the second page's events are none the model sends */
        break;
    case HCI_OP_READ_LOCAL_VER:
        /* HCI and LMP version 5.0, revisions 0, manufacturer unassigned */
        ret[0] = 9;
        ret[3] = 9;
        stw_le_p(ret + 4, 0xffff);
        n = 8;
        break;
    case HCI_OP_READ_LOCAL_FEAT:
        /* byte 4: BR/EDR not supported, LE supported */
        ret[4] = 0x60;
        n = 8;
        break;
    case HCI_OP_READ_BD_ADDR:
        ble_bd_addr(c, ret);
        n = 6;
        break;
    case HCI_OP_LE_SET_EVMASK:
        if (plen != 8) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        b->le_evmask = ldq_le_p(a);
        break;
    case HCI_OP_LE_READ_BUF_SIZE:
        stw_le_p(ret, LE_BUF_LEN);
        ret[2] = LE_BUF_COUNT;
        n = 3;
        break;
    case HCI_OP_LE_READ_FEAT:
        /* encryption only: no feature that needs a command of its own */
        ret[0] = 1;
        n = 8;
        break;
    case HCI_OP_LE_SET_RAND_ADDR:
        if (plen != 6) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        memcpy(b->rand_addr, a, 6);
        break;
    case HCI_OP_LE_SET_ADV_PARAM:
        if (plen != 15) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        b->adv_type = a[4];
        break;
    case HCI_OP_LE_SET_ADV_DATA:
    case HCI_OP_LE_SET_RSP_DATA:
        if (plen != 32 || a[0] > 31) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        if (op == HCI_OP_LE_SET_ADV_DATA) {
            b->adv_len = a[0];
            memcpy(b->adv_data, a + 1, 31);
        } else {
            b->rsp_len = a[0];
            memcpy(b->rsp_data, a + 1, 31);
        }
        break;
    case HCI_OP_LE_SET_ADV_EN:
        if (plen != 1 || a[0] > 1) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        b->adv = a[0];
        trace_atbm_ble_adv(b->adv, b->adv_type);
        ble_complete(c, op, 0, NULL, 0);
        phone_scan(c);
        return;
    case HCI_OP_LE_SET_SCAN_PARAM: {
        /*
         * type, interval, window (0.625 ms units, 4 to 0x4000), own address
         * type and filter policy
         */
        unsigned iv = plen == 7 ? lduw_le_p(a + 1) : 0;
        unsigned win = plen == 7 ? lduw_le_p(a + 3) : 0;

        if (plen != 7 || a[0] > 1 || iv < 4 || iv > 0x4000 || win < 4 ||
            win > iv || a[5] > 3 || a[6] > 3) {
            status = HCI_STATUS_INVALID_PARAM;
        } else if (b->scan) {
            status = HCI_STATUS_DISALLOWED;
        } else {
            memcpy(b->scan_param, a, 7);
        }
        break;
    }
    case HCI_OP_LE_SET_SCAN_EN:
        /* no other device is on the air: scanning reports nothing */
        if (plen != 2 || a[0] > 1 || a[1] > 1) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        b->scan = a[0];
        break;
    case HCI_OP_LE_ADD_RESOLVING:
    case HCI_OP_LE_REMOVE_RESOLVING:
    case HCI_OP_LE_CLEAR_RESOLVING: {
        /* identity address type and address, and (to add) the two keys */
        unsigned want = op == HCI_OP_LE_ADD_RESOLVING ? 39 :
                        op == HCI_OP_LE_REMOVE_RESOLVING ? 7 : 0;
        int i;

        if (plen != want || (want && a[0] > 1)) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        if (b->resolve && (b->adv || b->scan)) {
            status = HCI_STATUS_DISALLOWED;
            break;
        }
        for (i = 0; i < b->resolve_n; i++) {
            if (want && !memcmp(b->resolve_list + i * 7, a, 7)) {
                break;
            }
        }
        if (op == HCI_OP_LE_CLEAR_RESOLVING) {
            b->resolve_n = 0;
        } else if (op == HCI_OP_LE_ADD_RESOLVING) {
            if (i < b->resolve_n) {
                status = HCI_STATUS_INVALID_PARAM;
            } else if (b->resolve_n == RESOLVING_SIZE) {
                status = HCI_STATUS_NO_MEMORY;
            } else {
                memcpy(b->resolve_list + b->resolve_n++ * 7, a, 7);
            }
        } else if (i == b->resolve_n) {
            status = HCI_STATUS_UNKNOWN_CONN;
        } else {
            memmove(b->resolve_list + i * 7, b->resolve_list + (i + 1) * 7,
                    (--b->resolve_n - i) * 7);
        }
        break;
    }
    case HCI_OP_LE_READ_RESOLVING_SIZE:
        ret[0] = RESOLVING_SIZE;
        n = 1;
        break;
    case HCI_OP_LE_SET_PRIVACY_MODE: {
        /* identity address type and address, then network or device mode */
        int i;

        if (plen != 8 || a[0] > 1 || a[7] > 1) {
            status = HCI_STATUS_INVALID_PARAM;
            break;
        }
        if (b->resolve && (b->adv || b->scan)) {
            status = HCI_STATUS_DISALLOWED;
            break;
        }
        for (i = 0; i < b->resolve_n; i++) {
            if (!memcmp(b->resolve_list + i * 7, a, 7)) {
                break;
            }
        }
        if (i == b->resolve_n) {
            status = HCI_STATUS_UNKNOWN_CONN;
        }
        break;
    }
    case HCI_OP_LE_SET_RESOLVE_EN:
        if (plen != 1 || a[0] > 1) {
            status = HCI_STATUS_INVALID_PARAM;
        } else if (b->adv || b->scan) {
            status = HCI_STATUS_DISALLOWED;
        } else {
            b->resolve = a[0];
        }
        break;
    case HCI_OP_LE_READ_REMOTE_FEAT:
        if (plen != 2 || lduw_le_p(a) != b->conn || !b->conn) {
            ble_status(c, op, plen != 2 ? HCI_STATUS_INVALID_PARAM
                                        : HCI_STATUS_UNKNOWN_CONN);
            return;
        }
        ble_status(c, op, 0);
        if (b->le_evmask & BIT(HCI_LE_READ_FEAT_COMPLETE - 1)) {
            /* the phone has what the controller has: encryption */
            uint8_t ev[12] = { HCI_LE_READ_FEAT_COMPLETE, 0 };

            stw_le_p(ev + 2, b->conn);
            ev[4] = 1;
            ble_event(c, HCI_EV_LE_META, ev, sizeof(ev));
        }
        return;
    case HCI_OP_DISCONNECT:
        if (plen != 3 || lduw_le_p(a) != b->conn || !b->conn) {
            ble_status(c, op, plen != 3 ? HCI_STATUS_INVALID_PARAM
                                        : HCI_STATUS_UNKNOWN_CONN);
            return;
        }
        ble_status(c, op, 0);
        ble_disconnect(c, HCI_REASON_LOCAL_HOST);
        return;
    default:
        /*
         * The stock Wyze Bulb Cam host sends vendor commands 0xff01 (1
         * byte) and 0xff05 (15 bytes: a length and the device name) and
         * sets its scan parameters again after each one, forever, while
         * they are answered "unknown command". A vendor command has no
         * meaning here: it is accepted.
         */
        status = op >> 10 == HCI_OGF_VENDOR ? 0 : HCI_STATUS_UNKNOWN_CMD;
        break;
    }
    ble_complete(c, op, status, ret, n);
}

void atbm_ble_host(AtbmCore *c, uint16_t id, const uint8_t *pkt, size_t len)
{
    /*
     * The 6031's driver sends the packet as a command that waits for its
     * confirm (wsm_cmd_send, which only a confirm of id | 0x400 ends:
     * wsm_handle_rx's generic case for HI_MSG_ID_BLE_BASE_CNF), and halts
     * its bottom half, restarting the chip, after 10 s without one. The
     * Wi-Fi 6 drivers do not wait.
     */
    if (c->ble_cnf) {
        atbm_core_confirm(c, id | WSM_CNF, 0, NULL, 0);
    }
    if (len < 1) {
        return;
    }
    switch (pkt[0]) {
    case HCI_CMD_PACKET:
        if (len >= 4) {
            ble_cmd(c, pkt, len);
        }
        break;
    case HCI_ACL_PACKET:
        ble_acl_from_host(c, pkt, len);
        break;
    }
}

void atbm_ble_reset(AtbmCore *c)
{
    AtbmBle *b = &c->ble_state;
    bool done = b->phone_done;
    QEMUTimer *t = b->timer;

    /* a reset ends the connection without an event, as a controller's does */
    timer_del(t);
    memset(b, 0, sizeof(*b));
    b->timer = t;
    b->phone_done = done;
}

void atbm_ble_init(AtbmCore *c)
{
    c->ble_state.timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, phone_connect, c);
}

void atbm_ble_finalize(AtbmCore *c)
{
    timer_free(c->ble_state.timer);
}

static bool atbm_ble_needed(void *opaque)
{
    return ((AtbmCore *)opaque)->ble;
}

const VMStateDescription vmstate_atbm_ble = {
    .name = "atbm-core/ble",
    .version_id = 2,
    .minimum_version_id = 1,
    .needed = atbm_ble_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(ble_state.evmask, AtbmCore),
        VMSTATE_UINT64(ble_state.le_evmask, AtbmCore),
        VMSTATE_UINT8_ARRAY(ble_state.rand_addr, AtbmCore, 6),
        VMSTATE_BOOL(ble_state.adv, AtbmCore),
        VMSTATE_UINT8(ble_state.adv_type, AtbmCore),
        VMSTATE_UINT8(ble_state.adv_len, AtbmCore),
        VMSTATE_UINT8_ARRAY(ble_state.adv_data, AtbmCore, 31),
        VMSTATE_UINT8(ble_state.rsp_len, AtbmCore),
        VMSTATE_UINT8_ARRAY(ble_state.rsp_data, AtbmCore, 31),
        VMSTATE_UINT16(ble_state.conn, AtbmCore),
        VMSTATE_UINT16(ble_state.sent, AtbmCore),
        VMSTATE_TIMER_PTR(ble_state.timer, AtbmCore),
        VMSTATE_UINT8(ble_state.step, AtbmCore),
        VMSTATE_BOOL(ble_state.phone_done, AtbmCore),
        VMSTATE_UINT16(ble_state.mtu, AtbmCore),
        VMSTATE_UINT16(ble_state.next, AtbmCore),
        VMSTATE_UINT16(ble_state.svc_start, AtbmCore),
        VMSTATE_UINT16(ble_state.svc_end, AtbmCore),
        VMSTATE_UINT16_ARRAY(ble_state.chr, AtbmCore, 5),
        VMSTATE_UINT16_ARRAY(ble_state.cccd, AtbmCore, 5),
        VMSTATE_UINT8(ble_state.subs, AtbmCore),
        VMSTATE_UINT8(ble_state.state, AtbmCore),
        VMSTATE_UINT8_ARRAY_V(ble_state.scan_param, AtbmCore, 7, 2),
        VMSTATE_BOOL_V(ble_state.scan, AtbmCore, 2),
        VMSTATE_BOOL_V(ble_state.resolve, AtbmCore, 2),
        VMSTATE_UINT8_V(ble_state.resolve_n, AtbmCore, 2),
        VMSTATE_UINT8_ARRAY_V(ble_state.resolve_list, AtbmCore, 56, 2),
        VMSTATE_END_OF_LIST()
    },
};
