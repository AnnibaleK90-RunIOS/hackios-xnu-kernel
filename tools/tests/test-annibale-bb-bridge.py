#!/usr/bin/env python3
"""Host test of the baseband bridge cores: QMUX <-> QRTR (annibale_bb_qmux.h) and the board side (annibale_bb_board.h).

Also checks where the device tree's /baseband node is made: launchd picks CommCenter's job by that node when it loads the job,
so the node has to exist before process 1, which holds while annibale_bb_start() runs on bsd_init's own thread.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "annibale_bb_qmux.h"
#include "annibale_bb_board.h"
#include "annibale_bb_sahara.h"

/* The modem's services in this test: WDS, NAS, UIM and DSD at node 0. */
static int servers_gone;
static uint64_t uim_generation = 1;
static uint64_t find_server(void *ctx, uint32_t service, uint32_t *node, uint32_t *port) {
    assert(ctx == (void *)0x1234);
    if (servers_gone) return 0;
    switch (service) {
    case 0x01: *node = 0; *port = 40; return 1;
    case 0x03: *node = 0; *port = 41; return 1;
    case 0x0b: *node = 0; *port = 42; return uim_generation;
    case 0x2a: *node = 0; *port = 43; return 1;
    case 0x1a: *node = 0; *port = 44; return 1;
    case 0x09: *node = 0; *port = 45; return 1;
    default: return 0;
    }
}

static uint8_t out[4096];

static uint32_t ctl_request(uint8_t *f, uint32_t txn, uint32_t id, const uint8_t *tlvs, uint32_t tlen) {
    uint32_t n = BBQ_HDR + BBQ_CTL_HDR + tlen;
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = 0; f[5] = 0;
    f[6] = 0; f[7] = (uint8_t)txn; bbq_wr16(f + 8, id); bbq_wr16(f + 10, tlen);
    memcpy(f + 12, tlvs, tlen);
    return n;
}
static uint32_t get_client(uint8_t *f, uint32_t txn, uint8_t service) {
    uint8_t t[4] = { 0x01, 1, 0, service };
    return ctl_request(f, txn, BBQ_CTL_GET_CLIENT_ID, t, 4);
}
static uint32_t qmi_request(uint8_t *f, uint8_t service, uint8_t cid, uint32_t txn, uint32_t msg, const uint8_t *tlvs, uint32_t tlen) {
    uint32_t n = BBQ_HDR + BBQ_SDU_HDR + tlen;
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = service; f[5] = cid;
    f[6] = 0; bbq_wr16(f + 7, txn); bbq_wr16(f + 9, msg); bbq_wr16(f + 11, tlen);
    memcpy(f + 13, tlvs, tlen);
    return n;
}
/* the result TLV of a CTL response in out[] */
static uint32_t ctl_error(void) { assert(out[12] == 0x02 && bbq_rd16(out + 13) == 4); return bbq_rd16(out + 17); }

static void test_qmux_client_id_wrap(void) {
    struct bbq_bridge b;
    uint8_t f[32];
    uint32_t n;

    bbq_init(&b, find_server, (void *)0x1234);
    n = get_client(f, 1, 0x03);
    struct bbq_result r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot >= 0 && r.cid == 1);
    struct bbq_client original = b.client[r.slot];
    n = qmi_request(f, 0x03, original.cid, 0x1234, 0x0024, 0, 0);
    struct bbq_result queued = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(queued.action == BBQ_FORWARD && queued.slot == r.slot);
    assert(bbq_queued_client_current(&b, (unsigned)queued.slot, original.generation));

    for (unsigned i = 0; i < 254; i++) {
        uint8_t t[5] = {0x01, 2, 0, 0x03, r.cid};
        n = ctl_request(f, 2, BBQ_CTL_RELEASE_CLIENT_ID, t, sizeof(t));
        r = bbq_host(&b, 0, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && r.slot == queued.slot && ctl_error() == 0);
        assert(bbq_next_closing(&b) == queued.slot);
        bbq_slot_free(&b, (unsigned)r.slot);
        n = get_client(f, 3, 0x03);
        r = bbq_host(&b, 0, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && r.slot == queued.slot && ctl_error() == 0);
    }

    assert(r.cid == original.cid);
    assert(b.client[r.slot].node == original.node && b.client[r.slot].port == original.port);
    assert(!bbq_queued_client_current(&b, (unsigned)queued.slot, original.generation));
    assert(bbq_queued_client_current(&b, (unsigned)r.slot, b.client[r.slot].generation));
}

static void test_qmux(void) {
    struct bbq_bridge b;
    uint8_t f[512];
    struct bbq_result r;
    uint32_t n, vlen;

    bbq_init(&b, find_server, (void *)0x1234);

    /* GetClientId for NAS on qmux1: cid 1, TLV 0x01 {3, 1}, the client tied to 0:41 */
    n = get_client(f, 7, 0x03);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.channel == 0 && r.slot >= 0 && r.cid == 1 && r.message == BBQ_CTL_GET_CLIENT_ID);
    assert(out[0] == 1 && bbq_rd16(out + 1) + 1 == r.len && out[3] == 0x80 && out[4] == 0 && out[5] == 0);
    assert(out[6] == BBQ_CTL_RESPONSE && out[7] == 7 && bbq_rd16(out + 8) == BBQ_CTL_GET_CLIENT_ID);
    assert(ctl_error() == 0);
    { const uint8_t *v = bbq_tlv(out + 12, bbq_rd16(out + 10), 0x01, &vlen); assert(v && vlen == 2 && v[0] == 3 && v[1] == 1); }
    int nas = r.slot;

    /* a second NAS client on the other channel gets its own id space: cid 1 again; on the same channel cid 2 */
    n = get_client(f, 8, 0x03);
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.cid == 1 && r.slot != nas);
    int nas_q2 = r.slot;
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.cid == 2);
    int nas2 = r.slot;

    /* a service the modem does not have: INVALID_SERVICE_TYPE; a private one (BSP 0xe2) gets a client without a server */
    n = get_client(f, 9, 0x2f);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot < 0 && ctl_error() == BBQ_ERR_INVALID_SERVICE_TYPE);
    n = get_client(f, 10, 0xe2);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot >= 0 && ctl_error() == 0);
    int bsp = r.slot;
    uint8_t bsp_cid = r.cid;
    /* GetClientId without its TLV */
    n = ctl_request(f, 11, BBQ_CTL_GET_CLIENT_ID, 0, 0);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == BBQ_ERR_MISSING_ARGUMENT);

    /* a NAS request goes to 0:41 as the frame minus six bytes */
    { uint8_t t[4] = { 0x10, 1, 0, 0x55 };
      n = qmi_request(f, 0x03, 1, 0x1234, 0x0024, t, 4); }
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_FORWARD && r.slot == nas && r.node == 0 && r.port == 41 && r.len == n - 6 && r.message == 0x24);
    /* the same request with a bad length, from the modem's direction, or for an unknown cid: dropped */
    uint32_t dropped = b.dropped;
    f[1]++; r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_DROP); f[1]--;
    f[3] = 0x80; r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_DROP); f[3] = 0;
    f[5] = 9; r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_DROP); f[5] = 1;
    f[6] = 2; r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_DROP); f[6] = 0;
    r = bbq_host(&b, 2, f, n, out, sizeof out); assert(r.action == BBQ_DROP);
    assert(b.dropped == dropped + 5);

    /* the answer from 0:41 comes back to qmux1 with the header in front; from anywhere else it is dropped */
    { uint8_t sdu[14] = { 2, 0x34, 0x12, 0x24, 0x00, 7, 0, 0x02, 4, 0, 0, 0, 0, 0 };
      r = bbq_modem(&b, (unsigned)nas, 0, 41, sdu, 14, out, sizeof out);
      assert(r.action == BBQ_REPLY && r.channel == 0 && r.len == 20 && out[0] == 1 && bbq_rd16(out + 1) == 19);
      assert(out[3] == 0x80 && out[4] == 3 && out[5] == 1 && memcmp(out + 6, sdu, 14) == 0);
      r = bbq_modem(&b, (unsigned)nas, 0, 40, sdu, 14, out, sizeof out); assert(r.action == BBQ_DROP);
      r = bbq_modem(&b, (unsigned)nas, 1, 41, sdu, 14, out, sizeof out); assert(r.action == BBQ_DROP);
      r = bbq_modem(&b, (unsigned)bsp, 0, 41, sdu, 14, out, sizeof out); assert(r.action == BBQ_DROP);
      sdu[5] = 8; r = bbq_modem(&b, (unsigned)nas, 0, 41, sdu, 14, out, sizeof out); assert(r.action == BBQ_DROP); sdu[5] = 7;
      sdu[0] = 0; r = bbq_modem(&b, (unsigned)nas, 0, 41, sdu, 14, out, sizeof out); assert(r.action == BBQ_DROP); sdu[0] = 4;
      r = bbq_modem(&b, (unsigned)nas_q2, 0, 41, sdu, 14, out, sizeof out);   /* an indication to the qmux2 client */
      assert(r.action == BBQ_REPLY && r.channel == 1 && out[5] == 1); }

    /* a private request comes back as BBQ_PRIVATE; its "not supported" answer keeps message id and transaction */
    { n = qmi_request(f, 0xe2, bsp_cid, 0x0102, 0xb001, 0, 0);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_PRIVATE && r.slot == bsp && r.message == 0xb001 && r.len == 7);
      uint32_t m = bbq_service_message(BBQ_RESPONSE, bbq_rd16(f + 7), r.message, r.service, r.cid, BBQ_ERR_NOT_SUPPORTED, 0, 0, out, sizeof out);
      assert(m == 20 && out[4] == 0xe2 && out[5] == bsp_cid && out[6] == BBQ_RESPONSE && bbq_rd16(out + 7) == 0x0102);
      assert(bbq_rd16(out + 9) == 0xb001 && bbq_rd16(out + 11) == 7 && out[13] == 2 && bbq_rd16(out + 16) == 1 && bbq_rd16(out + 18) == BBQ_ERR_NOT_SUPPORTED); }

    /* ReleaseClientId: the NAS client waits for its port to close, takes no more traffic, and its id is not reused until freed */
    { uint8_t t[5] = { 0x01, 2, 0, 0x03, 1 };
      n = ctl_request(f, 12, BBQ_CTL_RELEASE_CLIENT_ID, t, 5); }
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot == nas && ctl_error() == 0 && b.client[nas].state == BBQ_CLOSING);
    r = bbq_host(&b, 0, f, n, out, sizeof out);                     /* released twice */
    assert(r.action == BBQ_REPLY && ctl_error() == BBQ_ERR_INVALID_CLIENT_ID);
    assert(bbq_next_closing(&b) == nas);
    { uint8_t t[4] = { 0x10, 1, 0, 0x55 }; uint32_t m = qmi_request(f, 0x03, 1, 1, 0x24, t, 4);
      r = bbq_host(&b, 0, f, m, out, sizeof out); assert(r.action == BBQ_DROP); }
    n = get_client(f, 13, 0x03);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.cid == 3);                    /* round robin after 2 */
    int nas3 = r.slot;
    bbq_slot_free(&b, (unsigned)nas);
    assert(bbq_next_closing(&b) < 0);

    /* Sync on qmux1 releases qmux1's clients only; the private one is gone at once */
    n = ctl_request(f, 14, BBQ_CTL_SYNC, 0, 0);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == 0);
    assert(b.client[nas2].state == BBQ_CLOSING && b.client[nas3].state == BBQ_CLOSING && b.client[bsp].state == BBQ_FREE);
    assert(b.client[nas_q2].state == BBQ_OPEN);
    for (int s; (s = bbq_next_closing(&b)) >= 0;) bbq_slot_free(&b, (unsigned)s);

    /* A native caller still gets WDS read and stop access in no-data mode. */
    n = get_client(f, 18, 0x01);
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot >= 0 && ctl_error() == 0);
    uint8_t wds_cid = r.cid;
    /* Start Network, Set Autoconnect Settings, and Set LTE Attach PDN List. */
    const uint16_t write_msgs[] = {0x0020, 0x0051, 0x0093};
    for (unsigned i = 0; i < sizeof write_msgs / sizeof *write_msgs; i++) {
        n = qmi_request(f, 0x01, wds_cid, 0x1234, write_msgs[i], 0, 0);
        b.no_wds = 0;
        r = bbq_host(&b, 1, f, n, out, sizeof out);
        assert(r.action == BBQ_FORWARD && r.node == 0 && r.port == 40);
        b.no_wds = 1;
        r = bbq_host(&b, 1, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && r.channel == 1 && r.len == 20);
        assert(out[4] == 0x01 && out[5] == wds_cid && out[6] == BBQ_RESPONSE);
        assert(bbq_rd16(out + 7) == 0x1234 && bbq_rd16(out + 9) == write_msgs[i]);
        assert(bbq_rd16(out + 16) == 1 && bbq_rd16(out + 18) == BBQ_ERR_NOT_SUPPORTED);
        r = bbq_host(&b, 1, f, n, out, 19);
        assert(r.action == BBQ_DROP);
    }
    /* CommCenter's attach APN is taken here: success, nothing sent */
    n = qmi_request(f, 0x01, wds_cid, 0x1236, 0x00c8, 0, 0);
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.len == 20 && bbq_rd16(out + 7) == 0x1236 && bbq_rd16(out + 9) == 0x00c8);
    assert(bbq_rd16(out + 16) == 0 && bbq_rd16(out + 18) == 0);
    b.no_wds = 0;
    assert(bbq_host(&b, 1, f, n, out, sizeof out).action == BBQ_FORWARD);
    b.no_wds = 1;
    const uint16_t allowed_msgs[] = {0x0021, 0x0022, 0x002d, 0x0034};
    for (unsigned i = 0; i < sizeof allowed_msgs / sizeof *allowed_msgs; i++) {
        n = qmi_request(f, 0x01, wds_cid, 0x1235, allowed_msgs[i], 0, 0);
        r = bbq_host(&b, 1, f, n, out, sizeof out);
        assert(r.action == BBQ_FORWARD && r.port == 40);
    }

    /* No-data sessions may inspect subscriptions, but must not activate or switch them. */
    const struct { uint8_t service; uint16_t query, write; } subscriptions[] = {
        {0x0b, 0x002f, 0x0038},
        {0x0b, 0x002f, 0x0046},
        {0x2a, 0x004f, 0x004e},
    };
    for (unsigned i = 0; i < sizeof subscriptions / sizeof *subscriptions; i++) {
        uint8_t service = subscriptions[i].service;
        n = get_client(f, 19, service);
        r = bbq_host(&b, 0, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && r.slot >= 0 && ctl_error() == 0);
        uint8_t cid = r.cid;
        n = qmi_request(f, service, cid, 0x5678, subscriptions[i].write, 0, 0);
        b.no_wds = 0;
        assert(bbq_host(&b, 0, f, n, out, sizeof out).action == BBQ_FORWARD);
        b.no_wds = 1;
        r = bbq_host(&b, 0, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && r.len == 20 && out[4] == service && out[5] == cid);
        assert(bbq_rd16(out + 7) == 0x5678 && bbq_rd16(out + 9) == subscriptions[i].write);
        assert(bbq_rd16(out + 16) == 1 && bbq_rd16(out + 18) == BBQ_ERR_NOT_SUPPORTED);
        n = qmi_request(f, service, cid, 0x5679, subscriptions[i].query, 0, 0);
        assert(bbq_host(&b, 0, f, n, out, sizeof out).action == BBQ_FORWARD);
    }

    /* SetDataFormat echoes the link-layer TLV; the power-save requests are accepted and counted */
    { uint8_t t[9] = { 0x01, 1, 0, 0, 0x10, 2, 0, 0x01, 0x00 };
      n = ctl_request(f, 15, BBQ_CTL_SET_DATA_FORMAT, t, 9); }
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == 0);
    { const uint8_t *v = bbq_tlv(out + 12, bbq_rd16(out + 10), 0x10, &vlen); assert(v && vlen == 2 && v[0] == 1 && v[1] == 0); }
    { uint8_t t[7] = { 0x01, 4, 0, 1, 0, 0, 0 };
      n = ctl_request(f, 16, 0x0029, t, 7); }
    uint32_t accepted = b.ctl_accepted;
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == 0 && b.ctl_accepted == accepted + 1 && b.last_ctl == 0x29);

    /* UIM is withdrawn and returns on the same port before the next poll. */
    n = get_client(f, 17, 0x0b);
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    int uim = r.slot;
    uint8_t uim_cid = r.cid;
    assert(bbq_client_current(&b, &b.client[uim]));
    uint64_t queued_generation = b.client[uim].generation;
    uim_generation++;
    assert(!bbq_client_current(&b, &b.client[uim]));
    assert(!bbq_queued_client_current(&b, (unsigned)uim, queued_generation));
    const uint8_t late[] = { BBQ_INDICATION, 0, 0, 0x32, 0, 0, 0 };
    assert(bbq_modem(&b, (unsigned)uim, 0, 42, late, sizeof(late), out, sizeof(out)).action == BBQ_DROP);
    r = bbq_host(&b, 1, f, n, out, sizeof out);
    int current_uim = r.slot;
    assert(r.action == BBQ_REPLY && current_uim >= 0 && current_uim != uim && r.cid != uim_cid);
    r = bbq_revoke_stale(&b, (unsigned)uim, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot == uim && r.channel == 1 && out[6] == BBQ_CTL_INDICATION);
    assert(bbq_rd16(out + 8) == BBQ_CTL_REVOKE_CLIENT_ID);
    { const uint8_t *v = bbq_tlv(out + 12, bbq_rd16(out + 10), 0x01, &vlen); assert(v && vlen == 2 && v[0] == 0x0b && v[1] == uim_cid); }
    r = bbq_revoke_stale(&b, (unsigned)uim, out, sizeof out);
    assert(r.action == BBQ_DROP && b.client[uim].state == BBQ_CLOSING && b.client[nas_q2].state == BBQ_OPEN);
    assert(bbq_revoke_stale(&b, (unsigned)current_uim, out, sizeof out).action == BBQ_DROP);
    assert(bbq_modem(&b, (unsigned)current_uim, 0, 42, late, sizeof(late), out, sizeof(out)).action == BBQ_REPLY);

    /* the MPSS restarts: every client is released and the host gets CTL Sync */
    n = bbq_restart(&b, out, sizeof out);
    assert(n == 12 && out[6] == BBQ_CTL_INDICATION && bbq_rd16(out + 8) == BBQ_CTL_SYNC && bbq_rd16(out + 10) == 0);
    assert(b.client[nas_q2].state == BBQ_CLOSING);
    for (int s; (s = bbq_next_closing(&b)) >= 0;) bbq_slot_free(&b, (unsigned)s);

    /* 64 clients at most; the 65th is told CLIENT_IDS_EXHAUSTED; with no modem every modem service is absent */
    for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
        n = get_client(f, i, 0x01);
        r = bbq_host(&b, i & 1, f, n, out, sizeof out);
        assert(r.action == BBQ_REPLY && ctl_error() == 0);
    }
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == BBQ_ERR_CLIENT_IDS_EXHAUSTED);
    bbq_init(&b, find_server, (void *)0x1234);
    servers_gone = 1;
    n = get_client(f, 1, 0x01);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && ctl_error() == BBQ_ERR_INVALID_SERVICE_TYPE);
    servers_gone = 0;

    /* an answer that does not fit the caller's buffer is dropped, not truncated */
    n = get_client(f, 2, 0x01);
    r = bbq_host(&b, 0, f, n, out, 20);
    assert(r.action == BBQ_DROP && r.slot < 0 && b.client[0].state == BBQ_FREE);
}

/* Apple's private message ids and the private services the bridge answers on its own (NX Q3/Q4.1). */
static void test_apple_messages(void) {
    struct bbq_bridge b;
    uint8_t f[96], t[12], sdu[64], txns[BBQ_MAX_CLIENTS];
    uint32_t n, vlen;
    struct bbq_result r;
    int got[BBQ_MAX_CLIENTS];

    bbq_init(&b, find_server, (void *)0x1234);
    /* private services: AUDIO 0xe1..0xed and MS 0x52 */
    for (uint32_t svc = 0xe1; svc <= 0xed; svc++) assert(bbq_private_service(svc));
    assert(bbq_private_service(0x52) && bbq_private_service(0xe1) && bbq_private_service(0xed));
    assert(!bbq_private_service(0xe0) && !bbq_private_service(0xee) && !bbq_private_service(0x51) && !bbq_private_service(0x03));
    assert(bbq_local_private_service(0xe1) && bbq_local_private_service(0xe2) && bbq_local_private_service(0xe6));
    assert(!bbq_local_private_service(0xe3) && !bbq_local_private_service(0x52));

    /* NAS 0x1007: success plus TLV 0x11 u32(1); 0x00eb/0x5562-class: OK; 0x5556/0x1002-class: NOT_SUPPORTED; 0x0024: passthrough */
    { int c; n = get_client(f, 1, 0x03); r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && ctl_error() == 0); c = r.cid;
      n = qmi_request(f, 0x03, (uint8_t)c, 0x2001, 0x1007, 0, 0);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_REPLY && bbq_rd16(out + 9) == 0x1007 && out[13] == 2);
      assert(bbq_rd16(out + 16) == 0 && bbq_rd16(out + 18) == 0);
      assert(out[20] == 0x11 && bbq_rd16(out + 21) == 4 && bbq_rd32(out + 23) == 1);
      n = qmi_request(f, 0x03, (uint8_t)c, 0x2002, 0x00e2, 0, 0);
      r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && bbq_rd16(out + 9) == 0x00e2 && bbq_rd16(out + 18) == 0);
      n = qmi_request(f, 0x03, (uint8_t)c, 0x2003, 0x5556, 0, 0);
      r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && bbq_rd16(out + 9) == 0x5556 && bbq_rd16(out + 18) == BBQ_ERR_NOT_SUPPORTED);
      n = qmi_request(f, 0x03, (uint8_t)c, 0x2004, 0x0024, 0, 0);
      r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_FORWARD); }

    /* VOICE 0x0020: TLVs 0x60/0x61 are stripped, standard TLVs stay; a request with only 0x60 is dropped */
    { int c; n = get_client(f, 2, 0x09); r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && ctl_error() == 0); c = r.cid;
      uint8_t only60[4] = { 0x60, 1, 0, 0xaa };
      uint8_t both[9] = { 0x60, 1, 0, 0xaa, 0x10, 2, 0, 0x12, 0x34 };
      n = qmi_request(f, 0x09, (uint8_t)c, 0x3001, 0x0020, only60, 4);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.rewritten == 1 && r.len == BBQ_SDU_HDR && bbq_rd16(out + BBQ_HDR + 5) == 0);
      n = qmi_request(f, 0x09, (uint8_t)c, 0x3002, 0x0020, both, 9);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.rewritten == 1 && r.len == BBQ_SDU_HDR + 5);   /* only TLV 0x10 stays: 3 header + 2 value */
      assert(out[BBQ_HDR] == 0 && bbq_rd16(out + BBQ_HDR + 5) == 5 && out[BBQ_HDR + 7] == 0x10 && bbq_rd16(out + BBQ_HDR + 8) == 2);
      n = qmi_request(f, 0x09, (uint8_t)c, 0x3003, 0x0009, both, 9);   /* other messages: untouched */
      r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_FORWARD && r.rewritten == 0 && r.len == n - 6); }

    /* WDS: Apple TLVs >= 0x80 from the NX table are stripped, standard TLVs stay */
    { int c; n = get_client(f, 3, 0x01); r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && ctl_error() == 0); c = r.cid;
      uint8_t tlvs[9] = { 0x90, 1, 0, 0, 0x10, 2, 0, 0x12, 0x34 };
      n = qmi_request(f, 0x01, (uint8_t)c, 0x3004, 0x004d, tlvs, 9);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.rewritten == 1 && r.len == BBQ_SDU_HDR + 5);
      assert(out[BBQ_HDR + 7] == 0x10 && bbq_rd16(out + BBQ_HDR + 5) == 5); }

    /* UIM 0x006e: recorded for diagnostics, but forwarded to the MPSS, which handles it natively on K90 */
    { int c; n = get_client(f, 4, 0x0b); r = bbq_host(&b, 0, f, n, out, sizeof out); assert(r.action == BBQ_REPLY && ctl_error() == 0); c = r.cid;
      uint8_t map[5] = { 0x01, 2, 0, 0x00, 0x01 };
      n = qmi_request(f, 0x0b, (uint8_t)c, 0x4001, 0x006e, map, 5);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.message == 0x006e && r.rewritten == 0 && r.len == n - BBQ_HDR);
      assert(b.uim_maps == 1 && b.uim_map_session == 0 && b.uim_map_slot == 1);
      uint8_t bad[1] = { 0x10 };
      n = qmi_request(f, 0x0b, (uint8_t)c, 0x4002, 0x006e, bad, 1);
      r = bbq_host(&b, 0, f, n, out, sizeof out);
      assert(r.action == BBQ_FORWARD && b.uim_maps == 1 && b.uim_map_rejects == 1); }

    /* MS 0x52 is private: its client gets an id, requests come back as BBQ_PRIVATE, never a modem port */
    n = get_client(f, 5, 0x52);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot >= 0 && ctl_error() == 0 && b.client[r.slot].private_service == 1);
    n = qmi_request(f, 0x52, (uint8_t)r.cid, 0x5001, 0x0001, 0, 0);
    r = bbq_host(&b, 0, f, n, out, sizeof out);
    assert(r.action == BBQ_PRIVATE && r.service == 0x52);
    (void)sdu; (void)txns; (void)got; (void)t; (void)vlen;
}

static void test_board(void) {
    uint8_t reg[0x60];
    struct bbb_control c;
    uint64_t in[2], o[4];
    uint32_t no;

    assert(BBB_CHANNEL_COUNT == 18);
    assert(bbb_channel_index("qmux1") == BBB_QMUX1 && bbb_channel_index("qmux2") == BBB_QMUX2);
    assert(bbb_channel_index("sahara") == BBB_SAHARA && bbb_channel_index("pbl") == BBB_PBL);
    assert(bbb_channels[bbb_channel_index("boot_logger")].id == 20 && bbb_channel_index("qmux") < 0);

    /* BBUEUR25Loader: 0x60 bytes of PK hash, the first 0x30 compared with zeros -> unfused */
    memset(reg, 0xaa, sizeof reg);
    bbb_read_register(BBB_BHI_OEM_PK_HASH, reg, 0x60);
    for (unsigned i = 0; i < 0x60; i++) assert(reg[i] == 0);
    bbb_read_register(BBB_BHI_MSM_HW_ID, reg, 0x18);
    assert(reg[4] == 0xe1 && reg[5] == 0x30 && reg[6] == 0x1f && reg[7] == 0 && reg[0] == 0 && reg[8] == 0);
    bbb_read_register(BBB_BHI_SERIAL, reg, 4);
    assert(reg[0] == 0x30 && reg[3] == 0x4b);
    bbb_read_register(BBB_BHI_NUM_SEG, reg, 4);
    assert(reg[0] == 0 && reg[3] == 0);

    bbb_control_init(&c);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_PMU_EXTON, 0, 0, o, &no) == BBB_OK && no == 1 && o[0] == 1);
    in[0] = 0; no = 0; assert(bbb_control_call(&c, BBB_SEL_POWER, in, 1, o, &no) == BBB_OK);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_PMU_EXTON, 0, 0, o, &no) == BBB_OK && o[0] == 0);
    no = 0; assert(bbb_control_call(&c, BBB_SEL_POWERCYCLE, 0, 0, o, &no) == BBB_OK && c.powered == 1 && c.resets == 1);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_RESET, 0, 0, o, &no) == BBB_OK && no == 1 && o[0] == 0);
    in[0] = 7; no = 0; assert(bbb_control_call(&c, BBB_SEL_SET_MANAGER_STATE, in, 1, o, &no) == BBB_OK);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_MANAGER_STATE, 0, 0, o, &no) == BBB_OK && o[0] == 7);
    in[0] = 3; no = 0; assert(bbb_control_call(&c, BBB_SEL_SET_BASEBAND_STATE, in, 1, o, &no) == BBB_OK);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_BASEBAND_STATE, 0, 0, o, &no) == BBB_OK && o[0] == 3);
    in[0] = 5; in[1] = 9; no = 0; assert(bbb_control_call(&c, BBB_SEL_SET_PROPERTY, in, 2, o, &no) == BBB_OK);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_PROPERTY, in, 1, o, &no) == BBB_OK && o[0] == 9);
    in[0] = 6; no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_PROPERTY, in, 1, o, &no) == BBB_OK && o[0] == 0);
    in[0] = 2; no = 0; assert(bbb_control_call(&c, BBB_SEL_SET_BUDGET_POLICY, in, 1, o, &no) == BBB_OK);
    no = 1; assert(bbb_control_call(&c, BBB_SEL_GET_BUDGET_POLICY, 0, 0, o, &no) == BBB_OK && o[0] == 2);
    no = 0; assert(bbb_control_call(&c, BBB_SEL_GET_MANAGER_STATE, 0, 0, o, &no) == BBB_BAD_ARGUMENT);
    no = 0; assert(bbb_control_call(&c, BBB_SEL_RESET, 0, 0, o, &no) == BBB_BAD_ARGUMENT);
    no = 0; assert(bbb_control_call(&c, BBB_SEL_RESET_SPMI, in, 1, o, &no) == BBB_UNSUPPORTED && c.last_unsupported == BBB_SEL_RESET_SPMI);
    no = 0; assert(bbb_control_call(&c, BBB_SEL_DEBUG_COMMAND, 0, 0, o, &no) == BBB_UNSUPPORTED && c.unsupported == 2);
    /* self-identify (15): no scalars either way, accepted */
    no = 0; assert(bbb_control_call(&c, BBB_SEL_SELF_IDENTIFY, 0, 0, o, &no) == BBB_OK && no == 0 && c.unsupported == 2);
    /* the report names each unsupported selector below 64 once */
    no = 0; assert(bbb_control_call(&c, BBB_SEL_DEBUG_COMMAND, 0, 0, o, &no) == BBB_UNSUPPORTED && c.unsupported == 3);
    no = 0; assert(bbb_control_call(&c, 70, 0, 0, o, &no) == BBB_UNSUPPORTED && c.last_unsupported == 70);
    assert(c.unsupported_seen == ((1ull << BBB_SEL_RESET_SPMI) | (1ull << BBB_SEL_DEBUG_COMMAND)));
}

/* /baseband as in DeviceTree.v57ap of 23G90: the strings with their zero, class 3 and imeisv 10 as little-endian words */
static void test_device_tree_node(void) {
    static const struct { const char *name; const char *bytes; uint32_t length; } want[] = {
        { "name", "baseband", 9 }, { "device_type", "baseband", 9 }, { "compatible", "baseband,n41", 13 },
        { "class", "\x03\x00\x00\x00", 4 }, { "imeisv", "\x0a\x00\x00\x00", 4 },
    };
    assert(strcmp(BBB_DT_NODE, "baseband") == 0);
    assert(BBB_DT_PROPERTY_COUNT == sizeof want / sizeof want[0]);
    for (unsigned i = 0; i < BBB_DT_PROPERTY_COUNT; i++) {
        const struct bbb_dt_property *p = &bbb_dt_baseband[i];
        assert(strcmp(p->name, want[i].name) == 0 && p->length == want[i].length);
        assert(memcmp(p->value, want[i].bytes, p->length) == 0);
    }
}

/* the host (BBUpdater) side of the Sahara exchange, scripted per docs/analysis/2026-11-30-ro-baseband-sahara.md */
static uint32_t sah_hello_resp(uint8_t *f) {
    bbs_wr32(f + 0, BBS_CMD_HELLO_RESP); bbs_wr32(f + 4, 48u);
    bbs_wr32(f + 8, 2u); bbs_wr32(f + 12, 1u); bbs_wr32(f + 16, 0u); bbs_wr32(f + 20, BBS_MODE_PENDING);
    memset(f + 24, 0, 24); return 48u;
}
static uint32_t sah_done(uint8_t *f) { bbs_wr32(f + 0, BBS_CMD_DONE); bbs_wr32(f + 4, 8u); return 8u; }

static void test_sahara(void) {
    struct bbs_dev d;
    struct bbs_result r;
    uint8_t host[8192];
    uint32_t n, sent, part;

    /* the minimal path: Hello -> HelloResponse -> ReadData(id21) -> segmented payload -> End -> Done -> DoneResponse(Complete) */
    bbs_init(&d);
    assert(d.state == BBS_IDLE && d.image_id == BBS_IMAGE_ID);
    n = bbs_hello(out, sizeof out);
    assert(n == 48 && bbs_rd32(out) == BBS_CMD_HELLO && bbs_rd32(out + 4) == 48);
    assert(bbs_rd32(out + 8) == 2 && bbs_rd32(out + 12) == 1 && bbs_rd32(out + 16) == 0 && bbs_rd32(out + 20) == BBS_MODE_PENDING);
    for (unsigned i = 24; i < 48; i++) assert(out[i] == 0);
    d.state = BBS_WAIT_HELLO_RESP;   /* the bridge marks Hello queued */

    n = sah_hello_resp(host);
    r = bbs_host_write(&d, host, n, out, sizeof out);
    assert(r.action == BBS_SEND && r.len == 20);
    assert(bbs_rd32(out) == BBS_CMD_READ_DATA && bbs_rd32(out + 4) == 20);
    assert(bbs_rd32(out + 8) == BBS_IMAGE_ID && bbs_rd32(out + 12) == 0 && bbs_rd32(out + 16) == BBS_CHUNK);
    assert(d.state == BBS_WAIT_PAYLOAD);

    /* payload arrives in several writes; nothing goes back until the chunk is whole */
    sent = 0;
    while (sent < BBS_CHUNK) {
        part = BBS_CHUNK - sent; if (part > 1000) part = 1000;
        memset(host, 0xA5, part);
        r = bbs_host_write(&d, host, part, out, sizeof out);
        sent += part;
        if (sent < BBS_CHUNK) assert(r.action == BBS_DROP);
    }
    assert(r.action == BBS_SEND && r.len == 16);
    assert(bbs_rd32(out) == BBS_CMD_END_IMAGE && bbs_rd32(out + 4) == 16 && bbs_rd32(out + 8) == BBS_IMAGE_ID && bbs_rd32(out + 12) == 0);
    assert(d.state == BBS_WAIT_DONE && d.bytes_taken == BBS_CHUNK);

    n = sah_done(host);
    r = bbs_host_write(&d, host, n, out, sizeof out);
    assert(r.action == BBS_SEND && r.len == 12);
    assert(bbs_rd32(out) == BBS_CMD_DONE_RESP && bbs_rd32(out + 4) == 12 && bbs_rd32(out + 8) == BBS_MODE_COMPLETE);
    assert(d.state == BBS_COMPLETE);

    /* a single-write payload also ends the image */
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    n = sah_hello_resp(host); r = bbs_host_write(&d, host, n, out, sizeof out); assert(r.action == BBS_SEND);
    memset(host, 0x5A, BBS_CHUNK);
    r = bbs_host_write(&d, host, BBS_CHUNK, out, sizeof out);
    assert(r.action == BBS_SEND && bbs_rd32(out) == BBS_CMD_END_IMAGE && d.bytes_taken == BBS_CHUNK);

    /* Maverick (type 165) and Command Mode (Command Ready, type 11) fail closed */
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    bbs_wr32(host, 165u); bbs_wr32(host + 4, 240u); memset(host + 8, 0, 232);
    r = bbs_host_write(&d, host, 240u, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    bbs_wr32(host, 11u); bbs_wr32(host + 4, 8u);
    r = bbs_host_write(&d, host, 8u, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);

    /* short frames and bad declared lengths fail closed */
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    r = bbs_host_write(&d, host, 4u, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    bbs_wr32(host, BBS_CMD_HELLO_RESP); bbs_wr32(host + 4, 4u);
    r = bbs_host_write(&d, host, 8u, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    bbs_wr32(host, BBS_CMD_HELLO_RESP); bbs_wr32(host + 4, 64u);
    r = bbs_host_write(&d, host, 48u, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);

    /* state misordering: Done before End, HelloResponse while waiting for Done */
    bbs_init(&d); d.state = BBS_WAIT_HELLO_RESP;
    n = sah_done(host); r = bbs_host_write(&d, host, n, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);
    bbs_init(&d); d.state = BBS_WAIT_DONE;
    n = sah_hello_resp(host); r = bbs_host_write(&d, host, n, out, sizeof out);
    assert(r.action == BBS_DROP && d.state == BBS_FAILED);

    /* the builders drop rather than truncate when the output room is too small */
    assert(bbs_hello(out, 8) == 0);
    assert(bbs_read_data(out, 8, BBS_IMAGE_ID, 0, BBS_CHUNK) == 0);
    assert(bbs_end_image(out, 8, BBS_IMAGE_ID, 0) == 0);
    assert(bbs_done_resp(out, 8, BBS_MODE_COMPLETE) == 0);
}


/*
 * Exec-stage publish gate + open->read->Hello consumption order. Confirmed contract: the device publishes sahara only at SBL
 * (bbs_sahara_published), the host opens a matchable interface during its scan but runs the programmer connect (open then read
 * Hello, sub_20E108444) only once the device has migrated to SBL. The fixed device holds sahara until the first BHI sendImage
 * advances PBL->SBL; the de-fix variant publishes sahara at boot and never advances the stage, reproducing round 1 exactly
 * (sahara opens 16, Hello queued 16 unconsumed, reads 0). The host SBL gating models the inferred bootstage window; the device
 * round confirms the real BBUpdater trigger. The device gate and the exchange use the shipped bbs_* inlines.
 */
struct stage_dev {
    uint32_t stage;            /* bbs_exec_stage */
    int sahara_published;      /* registry matchable */
    int hello_queued;          /* device frames waiting for a host read */
    struct bbs_dev sah;
    uint32_t opens, reads, hello_consumed;
    int fixed;                 /* 1: hold until SBL + advance stage; 0: publish at boot, no advance */
};

static void stage_dev_init(struct stage_dev *d, int fixed) {
    d->stage = BBS_EXEC_PBL;
    d->fixed = fixed;
    d->sahara_published = fixed ? 0 : 1;   /* de-fix publishes sahara at boot */
    d->hello_queued = 0;
    d->opens = d->reads = d->hello_consumed = 0;
    bbs_init(&d->sah);
}

/* bb_sahara_open: reset the device side and queue one Hello per open. */
static void stage_dev_open(struct stage_dev *d) {
    uint8_t tmp[64];
    d->opens++;
    bbs_init(&d->sah);
    if (bbs_hello(tmp, sizeof tmp) != 0) {
        d->hello_queued++;
        d->sah.state = BBS_WAIT_HELLO_RESP;
    }
}

/* A host read drains one queued frame; with nothing queued the read stays pending (no data). */
static uint32_t stage_dev_read(struct stage_dev *d, uint8_t *o, uint32_t room) {
    if (d->hello_queued == 0) return 0;
    d->reads++;
    d->hello_queued--;
    d->hello_consumed++;
    return bbs_hello(o, room);
}

/* First-stage BHI image push on pbl: the fixed device advances PBL->SBL and publishes sahara. */
static void stage_dev_send_image(struct stage_dev *d) {
    if (d->fixed) {
        d->stage = bbs_stage_on_image(d->stage);
        if (bbs_sahara_published(d->stage)) d->sahara_published = 1;
    }
}

/* Host: sendImage, then scan-open matchable sahara; programmer connect (read Hello + exchange) only at SBL. 16 attempts. */
static int run_host(struct stage_dev *d) {
    uint8_t host[8192], dev[8192];
    uint32_t n, want;
    struct bbs_result r;
    stage_dev_send_image(d);
    for (int attempt = 0; attempt < 16; attempt++) {
        if (d->sahara_published) stage_dev_open(d);          /* scan opens matchable sahara, no read */
        if (d->stage < BBS_EXEC_SBL || !d->sahara_published) continue;   /* programmer not reached: never reads */
        n = stage_dev_read(d, dev, sizeof dev);              /* connect: read the queued Hello */
        if (n != 48 || bbs_rd32(dev) != BBS_CMD_HELLO) continue;
        n = sah_hello_resp(host);
        r = bbs_host_write(&d->sah, host, n, dev, sizeof dev);
        if (r.action != BBS_SEND || bbs_rd32(dev) != BBS_CMD_READ_DATA) continue;
        want = bbs_rd32(dev + 16);
        memset(host, 0xA5, want);
        r = bbs_host_write(&d->sah, host, want, dev, sizeof dev);        /* payload -> End */
        if (r.action != BBS_SEND || bbs_rd32(dev) != BBS_CMD_END_IMAGE) continue;
        n = sah_done(host);
        r = bbs_host_write(&d->sah, host, n, dev, sizeof dev);           /* Done -> DoneResponse */
        if (r.action == BBS_SEND && bbs_rd32(dev) == BBS_CMD_DONE_RESP && bbs_rd32(dev + 8) == BBS_MODE_COMPLETE) {
            d->stage = bbs_stage_on_complete(d->stage);                  /* SBL->AMSS */
            return 1;
        }
    }
    return 0;   /* stall: Hello never consumed */
}

static void test_sahara_staging(void) {
    /* the shipped inline gate */
    assert(bbs_sahara_published(BBS_EXEC_PBL) == 0);
    assert(bbs_sahara_published(BBS_EXEC_SBL) == 1);
    assert(bbs_sahara_published(BBS_EXEC_AMSS) == 1);
    assert(bbs_stage_on_image(BBS_EXEC_PBL) == BBS_EXEC_SBL);
    assert(bbs_stage_on_image(BBS_EXEC_SBL) == BBS_EXEC_SBL);
    assert(bbs_stage_on_image(BBS_EXEC_AMSS) == BBS_EXEC_AMSS);
    assert(bbs_stage_on_complete(BBS_EXEC_PBL) == BBS_EXEC_AMSS);
    assert(bbs_stage_on_complete(BBS_EXEC_SBL) == BBS_EXEC_AMSS);
    assert(bbs_stage_on_complete(BBS_EXEC_AMSS) == BBS_EXEC_AMSS);

    /* fixed: sahara held at boot, published at SBL, host reads Hello, exchange completes, stage reaches AMSS */
    struct stage_dev fix;
    stage_dev_init(&fix, 1);
    assert(fix.sahara_published == 0);
    assert(run_host(&fix) == 1);
    assert(fix.opens == 1 && fix.reads == 1 && fix.hello_consumed == 1 && fix.hello_queued == 0);
    assert(fix.stage == BBS_EXEC_AMSS && fix.sah.state == BBS_COMPLETE);

    /* de-fix sensitivity counter-proof: publish at boot + no stage advance reproduces round 1 (opens 16, queued 16, reads 0) */
    struct stage_dev bug;
    stage_dev_init(&bug, 0);
    assert(bug.sahara_published == 1);
    assert(run_host(&bug) == 0);
    assert(bug.opens == 16 && bug.reads == 0 && bug.hello_consumed == 0 && bug.hello_queued == 16);
    assert(bug.stage == BBS_EXEC_PBL);
}

/*__BBWDS_SLICE__*/
#include "annibale-bb-wds.fixture.c"

int main(void) {
    test_qmux();
    test_qmux_client_id_wrap();
    test_wda_format_diag();
    test_dpm_diag();
    test_wds_takeover();
    test_wda_set_rewrite();
    test_apple_messages();
    test_wds_seq();
    test_wds_bind_rebuild();
    test_board();
    test_device_tree_node();
    test_sahara();
    test_sahara_staging();
    puts("bb bridge host test: PASS");
    return 0;
}
'''


def body(path, name):
    """The body of C function `name` in `path`: from its definition line to the first closing brace in column 0."""
    text = path.read_text()
    match = re.search(r"^" + re.escape(name) + r"\(void\)\n\{\n(.*?)^\}", text, re.S | re.M)
    assert match, f"{path.name}: no definition of {name}()"
    return match.group(1)


def check_node_order():
    modem = DEV / "annibale_modem.c"
    init = body(modem, "annibale_modem_init")
    start = init.find("annibale_bb_start();")
    assert 0 <= start < init.find("if (modem_boot_arg == 0)"), "the Settings entry must work with modem=0"
    assert "if (modem_bb_arg != 0)" in init[:start], "annibale_bb_start() only with bb=1"
    assert modem.read_text().count("annibale_bb_start();") == 1, "annibale_bb_start() has one call site"
    # bsd_init -> annibale_audio_init -> annibale_battery_init -> annibale_modem_init, all on bsd_init's thread
    assert "annibale_battery_init();" in body(DEV / "annibale_audio.c", "annibale_audio_init")
    assert "annibale_modem_init();" in body(DEV / "annibale_battery.c", "annibale_battery_init")
    patch = (ROOT / "xnu26/patches/08-bsd%kern%bsd_init.c.patch").read_text()
    assert re.search(r"devfs_kernel_mount\(mounthere\);\n(\+.*\n)*\+\s*annibale_audio_init\(\);", patch)
    stock = next(ROOT.glob("xnu-src/xnu-*/bsd/kern/bsd_init.c"), None)
    if stock is not None:
        text = stock.read_text()
        assert 0 <= text.find("annibale_audio_init();") < text.find("bsd_utaskbootstrap();"), \
            "annibale_audio_init() must run before bsd_init starts process 1"
    # the node comes after the services and only when all of them are there
    bb = body(IOKIT / "AnnibaleBasebandClients.inc", "annibale_bb_start")
    node = bb.find("bb_device_tree_node();")
    assert node > bb.rfind("bb_publish(") > 0 and "if (made == wanted)" in bb[:node]


def check_start_channel(tmp):
    bridge = (IOKIT / "AnnibaleBaseband.cpp").read_text()
    helpers = bridge[bridge.index("static void\nbb_copy_reference"):bridge.index("static bool\nbb_finish_read")]
    clients = (IOKIT / "AnnibaleBasebandClients.inc").read_text()
    dispatch = clients[clients.index("IOReturn\nAppleBasebandPCIUserClient::externalMethod"):].split("\n}\n", 1)[0] + "\n}\n"
    source = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include "annibale_bb_board.h"
using IOReturn = int;
using io_user_reference_t = uint64_t;
constexpr unsigned kOSAsyncRef64Count = 8;
using OSAsyncReference64 = io_user_reference_t[kOSAsyncRef64Count];
constexpr uint64_t MACH_PORT_NULL = 0;
constexpr IOReturn kIOReturnSuccess = 0, kIOReturnBadArgument = 1,
    kIOReturnExclusiveAccess = 2, kIOReturnUnsupported = 3, kIOReturnIPCError = 4;
struct IOExternalMethodArguments {
    uint64_t asyncWakePort;
    io_user_reference_t *asyncReference;
    uint32_t asyncReferenceCount;
    uint32_t scalarInputCount, scalarOutputCount;
    uint64_t *scalarInput, *scalarOutput;
};
struct IOExternalMethodDispatch {};
struct OSObject {};
struct bb_channel { unsigned openers, peak_openers, opens, start_calls, start_errors; };
static bb_channel bb_ch[1];
static uint64_t bb_images;
static int bb_lock;
static void IOLockLock(int) {}
static void IOLockUnlock(int) {}
static void IOLog(const char *, ...) {}
static void bb_sahara_open(uint32_t) {}
static void bb_enter_sbl(void) {}
static uint64_t expected[3];
static unsigned sends, releases;
static bool owned, fail_send;
struct AnnibaleBBAsync {
    static IOReturn send(OSAsyncReference64 copy, IOReturn result, io_user_reference_t *, uint32_t count) {
        assert(owned && result == kIOReturnSuccess && count == 0);
        assert(memcmp(copy, expected, sizeof(expected)) == 0);
        for (unsigned i = 3; i < kOSAsyncRef64Count; i++) assert(copy[i] == 0);
        ++sends;
        return fail_send ? kIOReturnIPCError : kIOReturnSuccess;
    }
};
class AppleBasebandPCIUserClient {
    uint32_t fChannel = 0;
    bool fOpen = false;
    void cancelReads(bool) {}
    IOReturn write(IOExternalMethodArguments *) { return 0; }
    IOReturn read(IOExternalMethodArguments *) { return 0; }
    IOReturn readRegister(IOExternalMethodArguments *) { return 0; }
    static IOReturn releaseAsyncReference64(OSAsyncReference64 ref) {
        assert(owned && memcmp(ref, expected, sizeof(expected)) == 0);
        owned = false;
        ++releases;
        return kIOReturnSuccess;
    }
public:
    IOReturn externalMethod(uint32_t, IOExternalMethodArguments *, IOExternalMethodDispatch *, OSObject *, void *);
};
''' + helpers + dispatch + r'''
int main() {
    AppleBasebandPCIUserClient client;
    IOExternalMethodArguments args{};
    unsigned mig_releases = 0;
    const auto call = [&] {
        IOReturn result = client.externalMethod(BBB_IF_START_CHANNEL, &args, nullptr, nullptr, nullptr);
        if (result != kIOReturnSuccess && args.asyncWakePort != MACH_PORT_NULL) {
            // The MIG error reply destroys the request's wake-port right.
            assert(owned);
            owned = false;
            ++mig_releases;
        }
        return result;
    };
    assert(client.externalMethod(BBB_IF_START_CHANNEL, nullptr, nullptr, nullptr, nullptr)
           == kIOReturnBadArgument);
    assert(call() == kIOReturnSuccess && sends == 0 && releases == 0);
    uint64_t direction = 0;
    args.scalarInputCount = 1;
    args.scalarInput = &direction;
    for (; direction < 2; direction++) {
        uint64_t ref[] = {0x201, 42, 100 + direction};
        memcpy(expected, ref, sizeof(ref));
        args.asyncWakePort = 0x200;
        args.asyncReference = ref;
        args.asyncReferenceCount = 3;
        owned = true;
        assert(call() == kIOReturnSuccess);
        assert(!owned && sends == direction + 1 && releases == sends);
    }

    direction = 1;
    uint64_t ref[] = {0x201, 42, 100 + direction};
    memcpy(expected, ref, sizeof(ref));
    args.asyncReference = ref;
    owned = true;
    fail_send = true;
    assert(call() == kIOReturnIPCError);
    assert(!owned && sends == 3 && releases == 2 && mig_releases == 1);
    assert(bb_ch[0].start_calls == 4 && bb_ch[0].start_errors == 1);
}
'''
    src = Path(tmp) / "start-channel.cpp"
    exe = Path(tmp) / "start-channel"
    src.write_text(source)
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-const-variable",
                    "-fsanitize=address,undefined", "-I", str(DEV), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    print("bb selector 7 wake-port ownership: PASS")



def check_sahara_staging():
    """The publish/open-read wiring: sahara held until SBL, published on the first BHI sendImage, bootstage window set."""
    sah = (DEV / "annibale_bb_sahara.h").read_text()
    for sym in ("enum bbs_exec_stage", "BBS_EXEC_PBL = 0", "BBS_EXEC_SBL = 1", "BBS_EXEC_AMSS = 2",
                "bbs_sahara_published", "bbs_stage_on_image", "bbs_stage_on_complete"):
        assert sym in sah, f"annibale_bb_sahara.h missing {sym}"
    clients = (IOKIT / "AnnibaleBasebandClients.inc").read_text()
    cpp = (IOKIT / "AnnibaleBaseband.cpp").read_text()
    # sahara held unregistered at boot, still counted so the node is made
    start = body(IOKIT / "AnnibaleBasebandClients.inc", "annibale_bb_start")
    assert "bb_exec_stage = BBS_EXEC_PBL;" in start
    assert "if (c == BBB_SAHARA)" in start and "bb_sahara_if = interface;" in start and "interface = NULL;" in start
    assert "&bb_control_svc" in start and "bb_bootstage_prop(bb_exec_stage);" in start
    # the held interface is registered only in bb_enter_sbl, outside bb_lock
    enter = clients[clients.index("bb_enter_sbl(void)\n{"):].split("\n}\n", 1)[0]
    assert "bbs_stage_on_image" in enter and "registerService();" in enter and "bb_bootstage_prop" in enter
    assert enter.index("IOLockUnlock(bb_lock);") < enter.index("registerService();")
    # first-stage BHI sendImage on pbl triggers PBL->SBL
    dispatch = clients[clients.index("IOReturn\nAppleBasebandPCIUserClient::externalMethod"):].split("\n}\n", 1)[0]
    assert "if (fChannel == BBB_PBL)" in dispatch and "bb_enter_sbl();" in dispatch
    # bootstage property window on the control service
    assert 'setProperty("bootstage"' in clients and "OSNumber::withNumber" in clients
    # SBL->AMSS when the image transfer completes
    write = grab(clients, "AppleBasebandPCIUserClient::write")
    assert write.index("bb_host_write(") < write.index("IOLockUnlock(bb_lock);") < write.index("bb_sahara_stage_complete();")
    complete = clients[clients.index("bb_sahara_stage_complete(void)\n{"):].split("\n}\n", 1)[0]
    assert "bbs_stage_on_complete" in complete
    # forward declarations precede the #include of Clients.inc
    assert cpp.index("static void bb_enter_sbl(void);") < cpp.index('#include "AnnibaleBasebandClients.inc"')
    assert cpp.index("static void bb_sahara_stage_complete(void);") < cpp.index('#include "AnnibaleBasebandClients.inc"')
    print("bb sahara exec-stage publish wiring: PASS")


def grab(text, name):
    """A C/C++ function definition: its return-type line, signature and brace-matched body."""
    idx = text.index("\n" + name + "(")
    ret_start = text.rfind("\n", 0, idx) + 1
    brace = text.index("\n{\n", idx)
    depth, i = 1, brace + 3
    while depth:
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
        i += 1
    return text[ret_start:i]


def check_shared_open_read(tmp):
    """Two clients sharing one Sahara channel should receive one Hello per exchange.

    Exercise the bridge's open, read, completion and close paths, including
    the Hello response and the final close.
    """
    cpp = (IOKIT / "AnnibaleBaseband.cpp").read_text()
    clients = (IOKIT / "AnnibaleBasebandClients.inc").read_text()
    structs = cpp[cpp.index("struct bb_frame {"):cpp.index("struct bb_tx {")]
    funcs = "\n".join(grab(cpp, n) for n in (
        "bb_push", "bb_pop", "bb_frame_current", "bb_frame_matches", "bb_frame_ready", "bb_take_frame", "bb_sahara_open",
        "bb_host_write", "bb_owner_closed", "bb_copy_reference", "bb_is_async", "bb_reply", "bb_finish_read", "bb_complete",
        "bb_detach_reads"))
    read_m = grab(clients, "AppleBasebandPCIUserClient::read")
    write_m = grab(clients, "AppleBasebandPCIUserClient::write")
    close_m = grab(clients, "AppleBasebandPCIUserClient::cancelReads")
    dispatch = clients[clients.index("IOReturn\nAppleBasebandPCIUserClient::externalMethod"):].split("\n}\n", 1)[0] + "\n}\n"

    prelude = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include "annibale_bb_board.h"
#include "annibale_bb_qmux.h"
#include "annibale_bb_sahara.h"
constexpr uint32_t BB_FRAME_MAX = 65536u, BB_QUEUE = 1024u, BB_READS = 8u, BB_SYNC_READ_SECONDS = 30u;
using IOReturn = int;
using io_user_reference_t = uint64_t;
constexpr unsigned kOSAsyncRef64Count = 8;
using OSAsyncReference64 = io_user_reference_t[kOSAsyncRef64Count];
constexpr uint64_t MACH_PORT_NULL = 0;
constexpr IOReturn kIOReturnSuccess = 0, kIOReturnBadArgument = 1, kIOReturnExclusiveAccess = 2,
    kIOReturnUnsupported = 3, kIOReturnNotOpen = 4, kIOReturnNoResources = 5, kIOReturnVMError = 6,
    kIOReturnAborted = 7, kIOReturnTimeout = 8, kIOReturnOverrun = 9;
constexpr int kIODirectionIn = 1, kIODirectionOut = 0;
constexpr int THREAD_AWAKENED = 0, THREAD_TIMED_OUT = 1, THREAD_INTERRUPTIBLE = 0;
constexpr int kSecondScale = 1000000000;
using task_t = void *;
struct IOExternalMethodArguments {
    uint64_t asyncWakePort; io_user_reference_t *asyncReference; uint32_t asyncReferenceCount;
    uint32_t scalarInputCount, scalarOutputCount; uint64_t *scalarInput, *scalarOutput;
    void *structureInput; uint32_t structureInputSize; void *structureOutput; uint32_t structureOutputSize;
    void *structureOutputDescriptor;
};
struct IOExternalMethodDispatch {};
struct OSObject {};
static int bb_lock;
static bool locked, scheduled;
static void bb_complete(unsigned, unsigned);
static void IOLockLock(int) { assert(!locked); locked = true; }
static void IOLockUnlock(int) {
    assert(locked); locked = false;
    if (scheduled) { scheduled = false; bb_complete(0, 0); }
}
static void IOLockWakeup(int, void *, bool) {}
static int IOLockSleepDeadline(int, void *, uint64_t, int) { return THREAD_TIMED_OUT; }
static void clock_interval_to_deadline(uint32_t, int, uint64_t *d) { *d = 0; }
static void IOLog(const char *, ...) {}
static void *IOMallocData(size_t n) { return malloc(n); }
static void IOFreeData(void *p, size_t) { free(p); }
static uint8_t captured[4096]; static uint32_t captured_len; static IOReturn last_result; static unsigned completions;
struct IOMemoryDescriptor {
    uint64_t addr; uint32_t len;
    static IOMemoryDescriptor *withAddressRange(uint64_t a, uint32_t l, int, task_t) {
        auto *m = new IOMemoryDescriptor(); m->addr = a; m->len = l; return m;
    }
    IOReturn prepare() { return kIOReturnSuccess; }
    uint32_t writeBytes(uint32_t, const void *data, uint32_t n) {
        if (n <= sizeof(captured)) { memcpy(captured, data, n); captured_len = n; } return n;
    }
    void complete() {}
    void release() { delete this; }
};
using thread_call_param_t = unsigned;
using thread_call_t = void *;
static thread_call_t bb_complete_call = (thread_call_t)1;
static void thread_call_enter(thread_call_t) { assert(locked); scheduled = true; }
static uint8_t bb_out[BB_FRAME_MAX];
static struct bbs_dev bb_sahara;
static uint64_t bb_images;
static void bb_host_qmux(uint32_t, const uint8_t *, uint32_t, void *) {}
static unsigned stage_completions;
static void bb_sahara_stage_complete(void) {
    IOLockLock(bb_lock);
    ++stage_completions;
    IOLockUnlock(bb_lock);
}
static void bb_enter_sbl(void) {}
static uint8_t *bb_copy_in(task_t, uint64_t, uint32_t) { return nullptr; }
static uint8_t *bb_copy_struct(IOExternalMethodArguments *args, uint32_t *len) {
    *len = args->structureInputSize;
    auto *copy = static_cast<uint8_t *>(malloc(*len));
    return static_cast<uint8_t *>(memcpy(copy, args->structureInput, *len));
}
static IOReturn bb_copy_out(IOExternalMethodArguments *, const uint8_t *, uint32_t) { return kIOReturnSuccess; }
struct AnnibaleBBAsync {
    static IOReturn send(OSAsyncReference64, IOReturn result, io_user_reference_t *args, uint32_t) {
        last_result = result; ++completions; if (args) captured_len = (uint32_t)args[0]; return kIOReturnSuccess;
    }
};
struct IOUserClient { static IOReturn releaseAsyncReference64(OSAsyncReference64) { return kIOReturnSuccess; } };
template<class T> static void OSSafeReleaseNULL(T *&p) { if (p) { p->release(); p = nullptr; } }
'''
    glue = structs + "\nstatic bb_channel bb_ch[BBB_CHANNEL_COUNT];\nstatic bbq_bridge bb_qmux;\n" + funcs + "\n"
    ucclass = r'''
class AppleBasebandPCIUserClient {
public:
    task_t fTask = (task_t)0x9000;
    uint32_t fChannel = BBB_SAHARA;
    bool fOpen = false;
    uint64_t fReadEpoch = 0;
    void cancelReads(bool);
    IOReturn read(IOExternalMethodArguments *);
    IOReturn write(IOExternalMethodArguments *);
    IOReturn readRegister(IOExternalMethodArguments *) { return kIOReturnSuccess; }
    static IOReturn releaseAsyncReference64(OSAsyncReference64) { return kIOReturnSuccess; }
    IOReturn externalMethod(uint32_t, IOExternalMethodArguments *, IOExternalMethodDispatch *, OSObject *, void *);
};
'''
    body = read_m + "\n" + write_m + "\n" + close_m + "\n" + dispatch + "\n"
    helpers = r'''
static uint64_t ref_store[8];
static IOExternalMethodArguments mkread(uint64_t addr, uint64_t len) {
    IOExternalMethodArguments a{};
    a.asyncWakePort = 0x200; a.asyncReference = ref_store; a.asyncReferenceCount = 3;
    ref_store[0] = 0x201; ref_store[1] = 42; ref_store[2] = 100;
    static uint64_t sc[2]; sc[0] = addr; sc[1] = len;
    a.scalarInputCount = 2; a.scalarInput = sc; return a;
}
static IOReturn open_uc(AppleBasebandPCIUserClient &c) {
    IOExternalMethodArguments a{}; uint64_t opt = 0; a.scalarInputCount = 1; a.scalarInput = &opt;
    return c.externalMethod(BBB_IF_OPEN, &a, nullptr, nullptr, nullptr);
}
static IOReturn write_uc(AppleBasebandPCIUserClient &c, void *data, uint32_t len) {
    IOExternalMethodArguments args{};
    args.structureInput = data; args.structureInputSize = len;
    return c.externalMethod(BBB_IF_WRITE, &args, nullptr, nullptr, nullptr);
}
'''
    scenario_fixed = helpers + r'''
int main() {
    AppleBasebandPCIUserClient top, bh;
    bb_channel *ch = &bb_ch[BBB_SAHARA];
    { auto a = mkread(0x1000, 48); assert(bh.read(&a) == kIOReturnNotOpen); }   /* read before any open */
    assert(ch->rd_notopen == 1 && ch->reads_posted == 0);
    assert(open_uc(top) == kIOReturnSuccess);
    assert(open_uc(bh) == kIOReturnSuccess);          /* shared open: second opener succeeds */
    assert(ch->openers == 2 && ch->opens == 2 && ch->count == 1);   /* one Hello for the exchange */
    { auto a = mkread(0x1000, 48); assert(bh.read(&a) == kIOReturnSuccess); }   /* bh posts the Hello read */
    assert(ch->reads_posted == 1 && ch->count == 0 && completions == 1);
    assert(captured_len == 48 && bbs_rd32(captured) == BBS_CMD_HELLO);
    { uint8_t hr[48] = {0}; bbs_wr32(hr, BBS_CMD_HELLO_RESP); bbs_wr32(hr + 4, 48);
      assert(write_uc(top, hr, sizeof(hr)) == kIOReturnSuccess); }
    assert(ch->count == 1);
    { auto a = mkread(0x2000, 20); assert(bh.read(&a) == kIOReturnSuccess); }
    assert(ch->reads_posted == 2 && captured_len == 20 && bbs_rd32(captured) == BBS_CMD_READ_DATA
           && bbs_rd32(captured + 8) == BBS_IMAGE_ID);
    uint8_t image[BBS_CHUNK] = {};
    assert(write_uc(top, image, sizeof(image)) == kIOReturnSuccess && stage_completions == 0);
    { auto a = mkread(0x2000, 16); assert(bh.read(&a) == kIOReturnSuccess); }
    assert(captured_len == 16 && bbs_rd32(captured) == BBS_CMD_END_IMAGE);
    uint8_t done[8] = {}; bbs_wr32(done, BBS_CMD_DONE); bbs_wr32(done + 4, sizeof(done));
    assert(write_uc(top, done, sizeof(done)) == kIOReturnSuccess && stage_completions == 1);
    { auto a = mkread(0x2000, 12); assert(bh.read(&a) == kIOReturnSuccess); }
    assert(captured_len == 12 && bbs_rd32(captured) == BBS_CMD_DONE_RESP);
    { auto a = mkread(0x3000, 64); assert(bh.read(&a) == kIOReturnSuccess); }   /* a pending bh read */
    assert(ch->reads_waiting == 1);
    top.cancelReads(true);
    assert(ch->openers == 1 && ch->reads_waiting == 1);   /* top close leaves the bh read pending */
    bh.cancelReads(true);
    assert(ch->openers == 0 && ch->peak_openers == 2 && ch->reads_waiting == 0);
    assert(ch->reads_posted == 5 && ch->reads_completed == 4);   /* aborted reads are not deliveries */
    assert(open_uc(top) == kIOReturnSuccess);
    assert(open_uc(top) == kIOReturnSuccess && ch->openers == 1 && ch->count == 1);
    top.cancelReads(true);
    assert(open_uc(top) == kIOReturnSuccess && ch->count == 1);
    auto hello = mkread(0x1000, 48);
    assert(bh.read(&hello) == kIOReturnSuccess && bbs_rd32(captured) == BBS_CMD_HELLO);
    assert(ch->count == 0);
    top.cancelReads(true);
    printf("bb shared-open read-trigger (fixed): PASS\n");
    return 0;
}
'''
    fixed = prelude + glue + ucclass + body + scenario_fixed
    src = Path(tmp) / "shared-open.cpp"; exe = Path(tmp) / "shared-open"
    src.write_text(fixed)
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    "-Wno-unused-const-variable", "-fsanitize=address,undefined", "-I", str(DEV), str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def main():
    check_node_order()
    check_sahara_staging()
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "t.c"
        exe = Path(tmp) / "t"
        wds = (IOKIT / "AnnibaleBasebandWds.inc").read_text()
        sliced = []
        for marker in ("enum bb_wds_seq_phase", "enum bb_wds_seq_event"):
            i = wds.index(marker)
            sliced.append(wds[i:wds.index("};", i) + 2])
        i = wds.index("struct bbq_wda_format {")
        sliced.append(wds[i:wds.index("};", i) + 2])
        for fname in ("bb_wds_seq_decide", "bb_wds_format_verified", "bb_wds_encode_set_format",
                      "bbq_dpm_encode_open_port", "bbq_dpm_parse_open_rsp", "bbq_wda_parse_format"):
            i = wds.rindex("static", 0, wds.index(fname))
            sliced.append(wds[i:wds.index("\n}\n", i) + 3])
        src.write_text(HARNESS.replace("/*__BBWDS_SLICE__*/", "\n".join(sliced)))
        for std, extra in (("c11", []), ("c++17", ["-x", "c++"])):
            cmd = ["cc", *extra, f"-std={std}", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                   "-fsanitize=address,undefined", "-I", str(DEV), "-I", str(Path(__file__).parent), str(src), "-o", str(exe)]
            subprocess.run(cmd, check=True)
            subprocess.run([str(exe)], check=True)
        check_start_channel(tmp)
        check_shared_open_read(tmp)
    return 0


if __name__ == "__main__":
    sys.exit(main())
