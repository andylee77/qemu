/*
 * What the USB Wi-Fi chip models of the Ralink lineage have in common
 *
 * Bulk OUT transfers gather until a short packet (or the length the chip
 * says), bulk IN endpoints hand out one queued unit a transfer, and an
 * access point (wifi-ap.c) is on the air on the chip's channel. A chip
 * that runs a BSS of its own writes a beacon into its buffer; a client
 * (wifi-client.c) joins it.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "net/net.h"
#include "net/eth.h"
#include "wifi-frame.h"
#include "wifi-usb.h"

/* a transfer no chip sends more than */
#define OUT_MAX                 (16 * 1024)

static void wifi_usb_beacon(WifiUsb *wu)
{
    uint8_t b[WIFI_AP_BEACON_MAX];

    if (wu->channel == wu->ap.channel) {
        wu->ops->rx(wu->opaque, b, wifi_ap_beacon(&wu->ap, b), false);
    }
}

static void wifi_usb_tick(void *opaque)
{
    WifiUsb *wu = opaque;

    wifi_usb_beacon(wu);
    wu->ops->tick(wu->opaque);
    timer_mod(wu->beacon,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + WIFI_USB_BEACON_MS);
}

void wifi_usb_set_channel(WifiUsb *wu, unsigned ch)
{
    if (ch < 1 || ch > 14 || ch == wu->channel) {
        return;
    }
    wu->channel = ch;
    /* a dwell on the channel catches a beacon */
    wifi_usb_beacon(wu);
}

void wifi_usb_tx(WifiUsb *wu, const uint8_t *f, size_t len)
{
    if (wu->bcn && !memcmp(f + 10, wu->bcn_bssid.a, 6)) {
        wifi_client_receive(&wu->client, f, len);
    } else if (wu->channel == wu->ap.channel) {
        wifi_ap_receive(&wu->ap, f, len);
    }
}

void wifi_usb_bss_update(WifiUsb *wu, const uint8_t *f, size_t len, bool gen)
{
    /* the SSID leads the elements, after timestamp, interval, capability */
    const size_t ie = WIFI_HDR_LEN + 12;
    bool up = gen && len >= ie + 2 &&
              lduw_le_p(f) == WIFI_FC_MGMT(WIFI_STYPE_BEACON) &&
              !memcmp(f + 10, f + 16, 6) && f[ie] == WIFI_EID_SSID &&
              ie + 2 + f[ie + 1] <= len;

    if (!wu->client_nic) {
        return;
    }
    if (up && (!wu->bcn || memcmp(wu->bcn_bssid.a, f + 16, 6) ||
               wu->bcn_ssid_len != MIN(f[ie + 1], sizeof(wu->bcn_ssid)) ||
               memcmp(wu->bcn_ssid, f + ie + 2, wu->bcn_ssid_len))) {
        const uint8_t *rsn = NULL;

        memcpy(wu->bcn_bssid.a, f + 16, 6);
        wu->bcn_ssid_len = MIN(f[ie + 1], sizeof(wu->bcn_ssid));
        memcpy(wu->bcn_ssid, f + ie + 2, wu->bcn_ssid_len);
        for (size_t i = ie; i + 2 <= len && i + 2 + f[i + 1] <= len;
             i += 2 + f[i + 1]) {
            if (f[i] == WIFI_EID_RSN) {
                rsn = f + i;
                break;
            }
        }
        wifi_client_bss(&wu->client, wu->bcn_bssid.a, wu->bcn_ssid,
                        wu->bcn_ssid_len, rsn);
    } else if (!up && wu->bcn) {
        wifi_client_bss(&wu->client, NULL, NULL, 0, NULL);
    }
    wu->bcn = up;
}

bool wifi_usb_rx_room(WifiUsb *wu)
{
    return g_queue_get_length(&wu->rx) < WIFI_USB_RX_QUEUE_MAX;
}

void wifi_usb_rx_push(WifiUsb *wu, GByteArray *unit)
{
    g_queue_push_tail(&wu->rx, unit);
}

void wifi_usb_rsp_push(WifiUsb *wu, GByteArray *unit)
{
    g_queue_push_tail(&wu->rsp, unit);
}

/* What the host sends, until a short packet ends the transfer */
void wifi_usb_out(WifiUsb *wu, USBPacket *p, unsigned i, size_t max)
{
    GByteArray *out = wu->out[i];
    size_t len = out->len, want;

    if (len + p->iov.size > MIN(max, OUT_MAX)) {
        g_byte_array_set_size(out, 0);
        return;
    }
    g_byte_array_set_size(out, len + p->iov.size);
    usb_packet_copy(p, out->data + len, p->iov.size);
    want = wu->ops->out_len ? wu->ops->out_len(wu->opaque, out->data,
                                               out->len) : 0;
    if (p->iov.size && p->iov.size % p->ep->max_packet_size == 0 &&
        !(want && out->len >= want)) {
        return;
    }
    wu->ops->out(wu->opaque, i, out->data, out->len);
    g_byte_array_set_size(out, 0);
}

/* One queued unit a transfer, the zero-length end left to QEMU */
void wifi_usb_in(WifiUsb *wu, USBPacket *p, unsigned i)
{
    GQueue *q = i ? &wu->rsp : &wu->rx;
    size_t n;

    if (!wu->in[i]) {
        wu->in[i] = g_queue_pop_head(q);
        wu->in_off[i] = 0;
        if (!wu->in[i]) {
            p->status = USB_RET_NAK;
            return;
        }
        /* room again: what the netdevs held back may come */
        if (q == &wu->rx &&
            g_queue_get_length(q) == WIFI_USB_RX_QUEUE_MAX - 1) {
            qemu_flush_queued_packets(qemu_get_queue(wu->nic));
            if (wu->client_nic) {
                qemu_flush_queued_packets(qemu_get_queue(wu->client_nic));
            }
        }
    }
    n = MIN(p->iov.size, wu->in[i]->len - wu->in_off[i]);
    usb_packet_copy(p, wu->in[i]->data + wu->in_off[i], n);
    wu->in_off[i] += n;
    if (wu->in_off[i] == wu->in[i]->len) {
        g_clear_pointer(&wu->in[i], g_byte_array_unref);
    }
}

static void wifi_usb_flush(WifiUsb *wu)
{
    GByteArray *u;

    for (unsigned i = 0; i < WIFI_USB_OUTS; i++) {
        g_byte_array_set_size(wu->out[i], 0);
    }
    for (unsigned i = 0; i < 2; i++) {
        g_clear_pointer(&wu->in[i], g_byte_array_unref);
    }
    while ((u = g_queue_pop_head(&wu->rx))) {
        g_byte_array_unref(u);
    }
    while ((u = g_queue_pop_head(&wu->rsp))) {
        g_byte_array_unref(u);
    }
}

void wifi_usb_reset(WifiUsb *wu)
{
    wifi_usb_flush(wu);
    wu->channel = 1;
    wu->ptk_pn = wu->gtk_pn = 0;
    if (wu->bcn) {
        wu->bcn = false;
        wifi_client_bss(&wu->client, NULL, NULL, 0, NULL);
    }
}

static bool wifi_usb_can_receive(NetClientState *nc)
{
    WifiUsb *wu = qemu_get_nic_opaque(nc);

    return wifi_usb_rx_room(wu);
}

static ssize_t wifi_usb_receive(NetClientState *nc, const uint8_t *buf,
                                size_t size)
{
    WifiUsb *wu = qemu_get_nic_opaque(nc);

    wifi_ap_net_receive(&wu->ap, buf, size);
    return size;
}

static NetClientInfo wifi_usb_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = wifi_usb_can_receive,
    .receive = wifi_usb_receive,
};

static bool wifi_usb_client_can_receive(NetClientState *nc)
{
    WifiUsb *wu = qemu_get_nic_opaque(nc);

    return wifi_client_can_receive(&wu->client) && wifi_usb_rx_room(wu);
}

static ssize_t wifi_usb_client_receive(NetClientState *nc, const uint8_t *buf,
                                       size_t size)
{
    WifiUsb *wu = qemu_get_nic_opaque(nc);

    wifi_client_net_receive(&wu->client, buf, size);
    return size;
}

static NetClientInfo wifi_usb_client_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = wifi_usb_client_can_receive,
    .receive = wifi_usb_client_receive,
};

/* From the access point, heard on its channel */
static void wifi_usb_deliver(void *opaque, const uint8_t *frame, size_t len,
                             bool protected)
{
    WifiUsb *wu = opaque;

    if (wu->channel == wu->ap.channel) {
        wu->ops->rx(wu->opaque, frame, len, protected);
    }
}

/* From the client, on the channel of the chip's own BSS */
static void wifi_usb_client_deliver(void *opaque, const uint8_t *frame,
                                    size_t len, bool protected)
{
    WifiUsb *wu = opaque;

    if (wu->bcn) {
        wu->ops->rx(wu->opaque, frame, len, protected);
    }
}

bool wifi_usb_realize(WifiUsb *wu, DeviceState *d, Error **errp)
{
    qemu_macaddr_default_if_unset(&wu->conf.macaddr);
    wu->nic = qemu_new_nic(&wifi_usb_net_info, &wu->conf,
                           object_get_typename(OBJECT(d)), d->id,
                           &d->mem_reentrancy_guard, wu);
    if (!wifi_ap_realize(&wu->ap, wu->nic, wifi_usb_deliver, wu, errp)) {
        qemu_del_nic(wu->nic);
        wu->nic = NULL;
        return false;
    }
    if (wu->client_conf.peers.ncs[0]) {
        qemu_macaddr_default_if_unset(&wu->client_conf.macaddr);
        wu->client_nic = qemu_new_nic(&wifi_usb_client_net_info,
                                      &wu->client_conf,
                                      object_get_typename(OBJECT(d)), NULL,
                                      &d->mem_reentrancy_guard, wu);
        wifi_client_init(&wu->client, wu->client_nic,
                         &wu->client_conf.macaddr, wifi_usb_client_deliver,
                         wu);
    }
    wifi_usb_reset(wu);
    timer_mod(wu->beacon,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + WIFI_USB_BEACON_MS);
    return true;
}

void wifi_usb_unrealize(WifiUsb *wu)
{
    timer_del(wu->beacon);
    if (wu->client_nic) {
        wifi_client_cleanup(&wu->client);
        qemu_del_nic(wu->client_nic);
        wu->client_nic = NULL;
    }
    wifi_ap_unrealize(&wu->ap);
    qemu_del_nic(wu->nic);
}

void wifi_usb_init(WifiUsb *wu, const WifiUsbOps *ops, void *opaque)
{
    wu->ops = ops;
    wu->opaque = opaque;
    for (unsigned i = 0; i < WIFI_USB_OUTS; i++) {
        wu->out[i] = g_byte_array_new();
    }
    g_queue_init(&wu->rx);
    g_queue_init(&wu->rsp);
    wu->beacon = timer_new_ms(QEMU_CLOCK_VIRTUAL, wifi_usb_tick, wu);
}

void wifi_usb_finalize(WifiUsb *wu)
{
    wifi_usb_flush(wu);
    for (unsigned i = 0; i < WIFI_USB_OUTS; i++) {
        g_byte_array_unref(wu->out[i]);
    }
    timer_free(wu->beacon);
}

static bool wifi_usb_client_needed(void *opaque)
{
    return ((WifiUsb *)opaque)->client_nic != NULL;
}

static const VMStateDescription vmstate_wifi_usb_client = {
    .name = "wifi-usb/client",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = wifi_usb_client_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_WIFI_CLIENT(client, WifiUsb),
        VMSTATE_END_OF_LIST()
    },
};

int wifi_usb_post_load(WifiUsb *wu)
{

    if (wu->bcn_ssid_len > sizeof(wu->bcn_ssid)) {
        return -EINVAL;
    }
    for (int i = 0; i < 2; i++) {
        if (wu->in[i] && wu->in_off[i] > wu->in[i]->len) {
            return -EINVAL;
        }
    }
    /* frames the backend held for the old process are gone: let it flow */
    qemu_flush_queued_packets(qemu_get_queue(wu->nic));
    if (wu->client_nic) {
        qemu_flush_queued_packets(qemu_get_queue(wu->client_nic));
    }
    return 0;
}

static int wifi_usb_nested_post_load(void *opaque, int version_id)
{
    return wifi_usb_post_load(opaque);
}

/*
 * The beacon timer, the channel, the BSS the driver named, packet numbers,
 * the units queued for both IN endpoints and the transfers part way
 * through, and the access point and client state. Frames queued in the
 * network backends are dropped, as a radio drops what it cannot take.
 */
const VMStateDescription vmstate_wifi_usb = {
    .name = "wifi-usb",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = wifi_usb_nested_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(beacon, WifiUsb),
        VMSTATE_UINT8(channel, WifiUsb),
        VMSTATE_UINT64(ptk_pn, WifiUsb),
        VMSTATE_UINT64(gtk_pn, WifiUsb),
        VMSTATE_BOOL(bcn, WifiUsb),
        VMSTATE_UINT8_ARRAY(bcn_bssid.a, WifiUsb, 6),
        VMSTATE_UINT8_ARRAY(bcn_ssid, WifiUsb, 32),
        VMSTATE_UINT8(bcn_ssid_len, WifiUsb),
        VMSTATE_ARRAY(out, WifiUsb, WIFI_USB_OUTS, 0, vmstate_info_wifi_bytes,
                      GByteArray *),
        VMSTATE_WIFI_MSGQ(rx, WifiUsb),
        VMSTATE_WIFI_MSGQ(rsp, WifiUsb),
        VMSTATE_ARRAY(in, WifiUsb, 2, 0, vmstate_info_wifi_bytes,
                      GByteArray *),
        VMSTATE_UINT32_ARRAY(in_off, WifiUsb, 2),
        VMSTATE_WIFI_AP(ap, WifiUsb),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_wifi_usb_client,
        NULL
    },
};
