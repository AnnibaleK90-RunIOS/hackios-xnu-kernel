#!/usr/bin/env python3
"""Host test of the bridge's shared QRTR ports (annibale_bb_qmux.h, "Shared ports").

Part one drives the portable core in C11 and C++17: transaction rewrite, response routing, indication fan-out, release,
eviction and MPSS restart. Part two compiles the worker-thread side of iokit/Kernel/AnnibaleBaseband.cpp (bb_host_qmux,
annibale_bb_poll, the two QRTR receive callbacks, annibale_bb_modem_reset, the report and status, and AnnibaleBasebandPolicy.inc)
against a fake QRTR router and checks which ports open, close and carry each request, the answers given for requests the modem
leaves unanswered, the NAS usage preference after registration and the messages printed when the MPSS stops. Both run with ASan
and UBSan.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
SYS = ROOT / "xnu/files/bsd/sys"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

COMMON = r'''
static uint32_t ctl_request(uint8_t *f, uint32_t txn, uint32_t id, const uint8_t *tlvs, uint32_t tlen) {
    uint32_t n = BBQ_HDR + BBQ_CTL_HDR + tlen;
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = 0; f[5] = 0;
    f[6] = 0; f[7] = (uint8_t)txn; bbq_wr16(f + 8, id); bbq_wr16(f + 10, tlen);
    memcpy(f + 12, tlvs, tlen);
    return n;
}
static uint32_t get_client(uint8_t *f, uint8_t service) {
    uint8_t t[4] = { 0x01, 1, 0, service };
    return ctl_request(f, 1, BBQ_CTL_GET_CLIENT_ID, t, 4);
}
static uint32_t release_client(uint8_t *f, uint8_t service, uint8_t cid) {
    uint8_t t[5] = { 0x01, 2, 0, service, cid };
    return ctl_request(f, 2, BBQ_CTL_RELEASE_CLIENT_ID, t, 5);
}
static uint32_t qmi_request(uint8_t *f, uint8_t service, uint8_t cid, uint32_t txn, uint32_t msg) {
    const uint8_t tlv[4] = { 0x10, 1, 0, 0x55 };
    uint32_t n = BBQ_HDR + BBQ_SDU_HDR + sizeof(tlv);
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = service; f[5] = cid;
    f[6] = BBQ_REQUEST; bbq_wr16(f + 7, txn); bbq_wr16(f + 9, msg); bbq_wr16(f + 11, sizeof(tlv));
    memcpy(f + 13, tlv, sizeof(tlv));
    return n;
}
/* A modem message: a response carries the success result TLV, an indication one TLV of its own. */
static uint32_t modem_sdu(uint8_t *s, uint8_t type, uint32_t txn, uint32_t msg) {
    s[0] = type; bbq_wr16(s + 1, txn); bbq_wr16(s + 3, msg); bbq_wr16(s + 5, 7);
    const uint8_t result[7] = { 0x02, 4, 0, 0, 0, 0, 0 }, ind[7] = { 0x11, 4, 0, 1, 2, 3, 4 };
    memcpy(s + 7, type == BBQ_RESPONSE ? result : ind, 7);
    return 14;
}
'''

CORE = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "annibale_bb_qmux.h"
''' + COMMON + r'''
/* WDS, NAS and UIM at node 0 */
static uint64_t nas_generation = 1;
static uint64_t find_server(void *ctx, uint32_t service, uint32_t *node, uint32_t *port) {
    (void)ctx;
    switch (service) {
    case 0x01: *node = 0; *port = 40; return 1;
    case 0x03: *node = 0; *port = 41; return nas_generation;
    case 0x04: *node = 0; *port = 43; return 1;
    case 0x0b: *node = 0; *port = 42; return 1;
    default: return 0;
    }
}

static uint8_t out[4096];
#define NAS_CLIENTS 19u

struct client { int slot; unsigned channel; uint8_t cid; uint64_t generation; };

static struct client open_client(struct bbq_bridge *b, unsigned channel, uint8_t service) {
    uint8_t f[32];
    struct bbq_result r = bbq_host(b, channel, f, get_client(f, service), out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot >= 0 && bbq_rd16(out + 17) == 0);
    struct client c = { r.slot, channel, r.cid, b->client[r.slot].generation };
    return c;
}
static void close_client(struct bbq_bridge *b, const struct client *c, uint8_t service) {
    uint8_t f[32];
    struct bbq_result r = bbq_host(b, c->channel, f, release_client(f, service, c->cid), out, sizeof out);
    assert(r.action == BBQ_REPLY && r.slot == c->slot && bbq_rd16(out + 17) == 0);
}
/* The request the client queues, then what the worker thread does before sending it on the shared port. */
static uint32_t send_request(struct bbq_bridge *b, const struct client *c, uint32_t txn) {
    uint8_t f[64];
    struct bbq_result r = bbq_host(b, c->channel, f, qmi_request(f, 0x03, c->cid, txn, 0x4d), out, sizeof out);
    assert(r.action == BBQ_FORWARD && r.slot == c->slot && r.node == 0 && r.port == 41);
    return bbq_mux_track(b, (unsigned)c->slot, c->generation, txn);
}
/* Frames for one modem message on the shared port; *got receives the slots in order. */
static unsigned receive(struct bbq_bridge *b, uint32_t port, const uint8_t *sdu, uint32_t n, int *got, uint8_t *txns) {
    unsigned count = 0, next = 0;
    for (;;) {
        struct bbq_result r = bbq_mux_modem(b, 0, 0, port, sdu, n, &next, out, sizeof out);
        if (r.action != BBQ_REPLY) break;
        assert(r.len == BBQ_HDR + n && out[0] == 1 && bbq_rd16(out + 1) + 1u == r.len && out[3] == 0x80);
        assert(out[4] == 0x03 && out[5] == r.cid && b->client[r.slot].cid == r.cid && b->client[r.slot].channel == r.channel);
        assert(memcmp(out + BBQ_HDR + 3, sdu + 3, n - 3) == 0 && out[BBQ_HDR] == sdu[0]);
        got[count] = r.slot;
        txns[count++] = (uint8_t)bbq_rd16(out + BBQ_HDR + 1);
    }
    return count;
}

static void test_table(void) {
    assert(bbq_mux_index(0x03) == 0 && bbq_mux_service(0) == 0x03 && bbq_mux_service(1) == 0x03);
    assert(bbq_mux_sub(0) == 0 && bbq_mux_sub(1) == 1 && BBQ_MUX_SERVICES == 2);
    /* WDS and QOS own a PDP or QoS context per client; UIM stays per client too */
    assert(bbq_mux_index(0x01) < 0 && bbq_mux_index(0x04) < 0 && bbq_mux_index(0x0b) < 0 && bbq_mux_index(0) < 0);
    assert(bbq_mux_index(0xe2) < 0 && bbq_mux_service(BBQ_MUX_SERVICES) == 0);
}

static void test_dual_sub_isolation(void) {
    struct bbq_bridge b;
    uint8_t s[64], txns[BBQ_MAX_CLIENTS];
    int got[BBQ_MAX_CLIENTS];

    bbq_init(&b, find_server, (void *)0);
    struct client sub0a = open_client(&b, 0, 0x03), sub0b = open_client(&b, 1, 0x03);
    struct client sub1a = open_client(&b, 0, 0x03), sub1b = open_client(&b, 1, 0x03);
    b.client[sub1a.slot].nas_sub = 1;
    b.client[sub1b.slot].nas_sub = 1;
    assert(bbq_mux_idle(&b, 0) == 0 && bbq_mux_idle(&b, 1) == 0);
    uint32_t t0 = send_request(&b, &sub0a, 10), t1 = send_request(&b, &sub1a, 10);
    assert(t0 != 0 && t1 != 0 && b.mux[0].waiting == 1 && b.mux[1].waiting == 1);

    /* sub 0 indication reaches only sub 0 clients; sub 1 indication reaches only sub 1 clients */
    uint32_t n = modem_sdu(s, BBQ_INDICATION, 0, 0x24);
    assert(receive(&b, 41, s, n, got, txns) == 2);
    assert((got[0] == sub0a.slot && got[1] == sub0b.slot) || (got[0] == sub0b.slot && got[1] == sub0a.slot));
    unsigned count1 = 0, next = 0;
    for (;;) {
        struct bbq_result r = bbq_mux_modem(&b, 1, 0, 41, s, n, &next, out, sizeof out);
        if (r.action != BBQ_REPLY) break;
        got[count1++] = r.slot;
    }
    assert(count1 == 2 && ((got[0] == sub1a.slot && got[1] == sub1b.slot) || (got[0] == sub1b.slot && got[1] == sub1a.slot)));

    /* responses match per-subscription port independently */
    n = modem_sdu(s, BBQ_RESPONSE, t1, 0x4d);
    next = 0;
    struct bbq_result r1 = bbq_mux_modem(&b, 1, 0, 41, s, n, &next, out, sizeof out);
    assert(r1.action == BBQ_REPLY && r1.slot == sub1a.slot && bbq_rd16(out + BBQ_HDR + 1) == 10);
    n = modem_sdu(s, BBQ_RESPONSE, t0, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 1 && got[0] == sub0a.slot && txns[0] == 10);

    /* closing all sub 1 clients idles mux[1] without disturbing mux[0] */
    close_client(&b, &sub1a, 0x03);
    assert(bbq_mux_idle(&b, 1) == 0 && bbq_mux_idle(&b, 0) == 0);
    close_client(&b, &sub1b, 0x03);
    assert(bbq_mux_idle(&b, 1) == 1 && bbq_mux_idle(&b, 0) == 0);
}

static void test_shared_nas(void) {
    struct bbq_bridge b;
    struct client nas[NAS_CLIENTS];
    uint32_t bridge_txn[NAS_CLIENTS];
    uint8_t s[64], txns[BBQ_MAX_CLIENTS];
    int got[BBQ_MAX_CLIENTS];

    bbq_init(&b, find_server, (void *)0);
    for (unsigned i = 0; i < NAS_CLIENTS; i++) nas[i] = open_client(&b, i < 10 ? 0 : 1, 0x03);
    struct client wds = open_client(&b, 0, 0x01), uim = open_client(&b, 1, 0x0b);
    assert(bbq_mux_idle(&b, 0) == 0);

    /* every client uses one of three transactions; on the shared port each request gets its own */
    for (unsigned i = 0; i < NAS_CLIENTS; i++) {
        bridge_txn[i] = send_request(&b, &nas[i], i % 3 + 1);
        assert(bridge_txn[i] != 0);
        for (unsigned j = 0; j < i; j++) assert(bridge_txn[j] != bridge_txn[i]);
    }
    assert(b.mux[0].waiting == NAS_CLIENTS);
    /* WDS and UIM forward on their own ports and are not tracked */
    { uint8_t f[64];
      struct bbq_result r = bbq_host(&b, 0, f, qmi_request(f, 0x01, wds.cid, 9, 0x22), out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.slot == wds.slot && r.port == 40);
      assert(bbq_mux_track(&b, (unsigned)wds.slot, wds.generation, 9) == 0);
      r = bbq_host(&b, 1, f, qmi_request(f, 0x0b, uim.cid, 11, 0x2f), out, sizeof out);
      assert(r.action == BBQ_FORWARD && r.slot == uim.slot && r.port == 42);
      assert(bbq_mux_track(&b, (unsigned)uim.slot, uim.generation, 11) == 0);
      assert(b.mux[0].waiting == NAS_CLIENTS);
      uint32_t n = modem_sdu(s, BBQ_RESPONSE, 9, 0x22);
      r = bbq_modem(&b, (unsigned)wds.slot, 0, 40, s, n, out, sizeof out);
      assert(r.action == BBQ_REPLY && out[4] == 0x01 && out[5] == wds.cid && bbq_rd16(out + 7) == 9); }

    /* the responses, last first: each reaches its own client with the client's transaction and nothing else */
    for (unsigned k = NAS_CLIENTS; k-- > 0;) {
        uint32_t n = modem_sdu(s, BBQ_RESPONSE, bridge_txn[k], 0x4d);
        assert(receive(&b, 41, s, n, got, txns) == 1 && got[0] == nas[k].slot && txns[0] == k % 3 + 1);
    }
    assert(b.mux[0].waiting == 0 && b.mux[0].answered == NAS_CLIENTS && b.mux[0].dropped == 0);
    /* the same response again, and one nobody asked for: dropped and counted */
    { uint32_t n = modem_sdu(s, BBQ_RESPONSE, bridge_txn[0], 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 0);
      n = modem_sdu(s, BBQ_RESPONSE, 0x7777, 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 2); }

    /* an indication reaches every open NAS client once, on its channel under its cid, and no WDS or UIM client */
    { uint32_t n = modem_sdu(s, BBQ_INDICATION, 0, 0x51);
      unsigned count = receive(&b, 41, s, n, got, txns);
      assert(count == NAS_CLIENTS && b.mux[0].indications == 1);
      for (unsigned i = 0; i < NAS_CLIENTS; i++) {
          unsigned seen = 0;
          for (unsigned j = 0; j < count; j++) seen += got[j] == nas[i].slot;
          assert(seen == 1 && txns[i] == 0);
      }
      for (unsigned j = 0; j < count; j++) assert(got[j] != wds.slot && got[j] != uim.slot);
      /* from anywhere but the NAS server: nobody takes it */
      uint32_t dropped = b.dropped;
      assert(receive(&b, 40, s, n, got, txns) == 0 && b.dropped == dropped + 1);
      /* malformed: a bad TLV length or a request */
      s[5]++; assert(receive(&b, 41, s, n, got, txns) == 0); s[5]--;
      s[0] = BBQ_REQUEST; assert(receive(&b, 41, s, n, got, txns) == 0); s[0] = BBQ_INDICATION;
      assert(b.dropped == dropped + 3); }

    /* a client released with a request in flight: its entry goes, the late response is dropped, the others still answer */
    { uint32_t mine = send_request(&b, &nas[12], 5), other = send_request(&b, &nas[3], 5);
      assert(b.mux[0].waiting == 2);
      close_client(&b, &nas[12], 0x03);
      assert(b.client[nas[12].slot].state == BBQ_CLOSING && b.mux[0].waiting == 1);
      uint32_t n = modem_sdu(s, BBQ_RESPONSE, mine, 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 3);
      n = modem_sdu(s, BBQ_INDICATION, 0, 0x51);
      assert(receive(&b, 41, s, n, got, txns) == NAS_CLIENTS - 1);
      for (unsigned j = 0; j < NAS_CLIENTS - 1; j++) assert(got[j] != nas[12].slot);
      /* the freed slot goes to a new NAS client: the old transaction still finds nothing */
      bbq_slot_free(&b, (unsigned)nas[12].slot);
      nas[12] = open_client(&b, 1, 0x03);
      n = modem_sdu(s, BBQ_RESPONSE, mine, 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 4);
      n = modem_sdu(s, BBQ_RESPONSE, other, 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 1 && got[0] == nas[3].slot && txns[0] == 5); }

    /* a request that did not leave frees its entry */
    { uint32_t t = send_request(&b, &nas[0], 6);
      bbq_mux_untrack(&b, 0, t);
      assert(b.mux[0].waiting == 0);
      uint32_t n = modem_sdu(s, BBQ_RESPONSE, t, 0x4d);
      assert(receive(&b, 41, s, n, got, txns) == 0); }

    /* a request queued by a client that has gone since is not tracked */
    { assert(bbq_mux_track(&b, (unsigned)nas[0].slot, nas[0].generation + 1000, 1) == 0); }

    /* the shared port stays while any NAS client is open; CLOSING ones do not hold it */
    for (unsigned i = 0; i + 1 < NAS_CLIENTS; i++) {
        close_client(&b, &nas[i], 0x03);
        assert(bbq_mux_idle(&b, 0) == 0);
    }
    close_client(&b, &nas[NAS_CLIENTS - 1], 0x03);
    assert(bbq_mux_idle(&b, 0) == 1);
    bbq_mux_closed(&b, 0);
    struct client again = open_client(&b, 0, 0x03);
    assert(bbq_mux_idle(&b, 0) == 0 && again.slot >= 0);
}

static void test_restart(void) {
    struct bbq_bridge b;
    uint8_t s[64], txns[BBQ_MAX_CLIENTS];
    int got[BBQ_MAX_CLIENTS];

    bbq_init(&b, find_server, (void *)0);
    struct client a = open_client(&b, 0, 0x03), c = open_client(&b, 1, 0x03);
    uint32_t ta = send_request(&b, &a, 1), tc = send_request(&b, &c, 2);
    assert(ta && tc && b.mux[0].waiting == 2);
    uint32_t n = bbq_restart(&b, out, sizeof out);
    assert(n == 12 && bbq_rd16(out + 8) == BBQ_CTL_SYNC);
    assert(b.mux[0].waiting == 0 && b.mux[0].reopen == 1);
    /* a client that registers again before the next poll does not keep the old port */
    struct client fresh = open_client(&b, 0, 0x03);
    assert(bbq_mux_idle(&b, 0) == 1);
    bbq_mux_closed(&b, 0);
    assert(b.mux[0].reopen == 0 && bbq_mux_idle(&b, 0) == 0);
    n = modem_sdu(s, BBQ_RESPONSE, ta, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 1);
    uint32_t tf = send_request(&b, &fresh, 3);
    n = modem_sdu(s, BBQ_RESPONSE, tf, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 1 && got[0] == fresh.slot && txns[0] == 3);

    /* the NAS server changes: the response from the old one is dropped, the client revoked */
    uint32_t tg = send_request(&b, &fresh, 4);
    nas_generation++;
    n = modem_sdu(s, BBQ_RESPONSE, tg, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 2 && b.mux[0].waiting == 0);
    assert(bbq_revoke_stale(&b, (unsigned)fresh.slot, out, sizeof out).action == BBQ_REPLY);
    assert(bbq_mux_idle(&b, 0) == 1);
    nas_generation--;
}

static void test_table_full(void) {
    struct bbq_bridge b;
    uint32_t t[BBQ_MUX_PENDING + 1];
    uint8_t s[64], txns[BBQ_MAX_CLIENTS];
    int got[BBQ_MAX_CLIENTS];

    bbq_init(&b, find_server, (void *)0);
    struct client a = open_client(&b, 0, 0x03);
    for (unsigned i = 0; i < BBQ_MUX_PENDING; i++) {
        t[i] = bbq_mux_track(&b, (unsigned)a.slot, a.generation, i);
        assert(t[i] == i + 1);
    }
    assert(b.mux[0].waiting == BBQ_MUX_PENDING && b.mux[0].evicted == 0);
    /* one more gives up the oldest request */
    t[BBQ_MUX_PENDING] = bbq_mux_track(&b, (unsigned)a.slot, a.generation, 0x200);
    assert(t[BBQ_MUX_PENDING] == BBQ_MUX_PENDING + 1 && b.mux[0].evicted == 1 && b.mux[0].waiting == BBQ_MUX_PENDING);
    uint32_t n = modem_sdu(s, BBQ_RESPONSE, t[0], 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 1);
    n = modem_sdu(s, BBQ_RESPONSE, t[1], 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 1 && txns[0] == 1);
    /* the answered entry is taken first; when the table is full again the oldest in flight (sent third) is given up */
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 0x201) == BBQ_MUX_PENDING + 2 && b.mux[0].evicted == 1);
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 0x202) == BBQ_MUX_PENDING + 3 && b.mux[0].evicted == 2);
    n = modem_sdu(s, BBQ_RESPONSE, 3, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 0 && b.mux[0].dropped == 2);
    n = modem_sdu(s, BBQ_RESPONSE, 4, 0x4d);
    assert(receive(&b, 41, s, n, got, txns) == 1 && txns[0] == 3);
    /* a closed port gives up what was in flight on it */
    uint32_t waiting = b.mux[0].waiting;
    bbq_mux_closed(&b, 0);
    assert(b.mux[0].waiting == 0 && b.mux[0].evicted == 2 + waiting);

    /* transactions wrap past 65535 to 1, never 0, and skip one in flight */
    bbq_init(&b, find_server, (void *)0);
    a = open_client(&b, 0, 0x03);
    b.mux[0].next_txn = 1;
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 7) == 2);
    b.mux[0].next_txn = 0xfffe;
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 7) == 0xffff);
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 7) == 1);
    assert(bbq_mux_track(&b, (unsigned)a.slot, a.generation, 7) == 3);
}

int main(void) {
    test_table();
    test_shared_nas();
    test_dual_sub_isolation();
    test_restart();
    test_table_full();
    /* NAS Register Indications: every 0 becomes 1, other messages, services and wider TLVs are left alone */
    {
        uint8_t reg[BBQ_SDU_HDR + 13] = { BBQ_REQUEST, 9, 0, 0x03, 0, 13, 0,
                                          0x13, 1, 0, 0, 0x18, 1, 0, 1, 0x50, 2, 0, 0, 0 };
        assert(bbq_mux_keep_indications(0x03, reg, sizeof(reg)) == 1);
        assert(reg[BBQ_SDU_HDR + 3] == 1 && reg[BBQ_SDU_HDR + 7] == 1 && reg[BBQ_SDU_HDR + 11] == 0 && reg[BBQ_SDU_HDR + 12] == 0);
        reg[BBQ_SDU_HDR + 3] = 0;
        assert(bbq_mux_keep_indications(0x02, reg, sizeof(reg)) == 0 && reg[BBQ_SDU_HDR + 3] == 0);
        reg[3] = 0x02;
        assert(bbq_mux_keep_indications(0x03, reg, sizeof(reg)) == 0 && reg[BBQ_SDU_HDR + 3] == 0);
        reg[3] = 0x03; reg[0] = BBQ_RESPONSE;
        assert(bbq_mux_keep_indications(0x03, reg, sizeof(reg)) == 0);
        reg[0] = BBQ_REQUEST; reg[5] = 14;
        assert(bbq_mux_keep_indications(0x03, reg, sizeof(reg)) == 0);
    }
    /* QOS BIND_DATA_PORT (0x04/0x002b): append TLV 0x10 ep_id={4,1} when TLV 0x11 mux_id is sent alone */
    {
        struct bbq_bridge b;
        bbq_init(&b, find_server, (void *)0);
        struct client qos = open_client(&b, 0, BBQ_SERVICE_QOS);
        uint8_t bind[BBQ_HDR + BBQ_SDU_HDR + 4] = {
            1, 16, 0, 0, BBQ_SERVICE_QOS, qos.cid,
            BBQ_REQUEST, 5, 0, 0x2b, 0, 4, 0,
            0x11, 1, 0, 2,
        };
        struct bbq_result r = bbq_host(&b, 0, bind, sizeof(bind), out, sizeof(out));
        assert(r.action == BBQ_FORWARD && r.rewritten == 1 && r.port == 43 && r.len == BBQ_SDU_HDR + 15u);
        const uint8_t *sdu = out + BBQ_HDR;
        assert(bbq_rd16(sdu + 3) == BBQ_QOS_BIND_DATA_PORT && bbq_rd16(sdu + 5) == 15u);
        uint32_t vlen = 0;
        const uint8_t *ep = bbq_tlv(sdu + BBQ_SDU_HDR, 15u, 0x10u, &vlen);
        assert(ep != NULL && vlen == 8u && bbq_rd32(ep) == 4u && bbq_rd32(ep + 4) == 1u);
        const uint8_t *mux = bbq_tlv(sdu + BBQ_SDU_HDR, 15u, 0x11u, &vlen);
        assert(mux != NULL && vlen == 1u && mux[0] == 2u);
    }
    puts("bb shared port core: PASS");
    return 0;
}
'''

KERNEL_STUBS = r'''
#include <cassert>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
extern "C" {
#include "annibale_qrtr.h"
}
#include "annibale_bb_board.h"
#include "annibale_bb_qmux.h"
#include "annibale_bb_activation.h"
#include "annibale_bb_sahara.h"
using IOReturn = int;
using io_user_reference_t = uint64_t;
using OSAsyncReference64 = io_user_reference_t[8];
using thread_call_t = void *;
struct IOMemoryDescriptor;
struct IOLock { int unused; };
static bool locked;
static void IOLockLock(IOLock *) { assert(!locked); locked = true; }
static void IOLockUnlock(IOLock *) { assert(locked); locked = false; }
static void IOLockWakeup(IOLock *, void *, bool) { assert(locked); }
static void thread_call_enter(thread_call_t) { assert(locked); }
static void *IOMallocData(size_t n) { return malloc(n); }
static void IOFreeData(void *p, size_t) { free(p); }
static std::string logged;
static void IOLog(const char *format, ...) {
    char line[512];
    va_list ap;
    va_start(ap, format);
    vsnprintf(line, sizeof(line), format, ap);
    va_end(ap);
    logged += line;
}
static uint32_t bb_exec_stage;
/* The clock: nanoseconds the test moves on by hand. */
constexpr uint32_t kSecondScale = 1000000000u;
static uint64_t now_abs = 1000000000u;     /* never 0, as on the device */
static uint64_t mach_absolute_time() { return now_abs; }
static void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns) { *ns = abs; }   /* the clock counts nanoseconds */
static void clock_interval_to_deadline(uint32_t interval, uint32_t scale, uint64_t *deadline) { *deadline = now_abs + (uint64_t)interval * scale; }

/* The router: ports of node 1; the test hands the modem's messages to a port's receive callback. */
struct annibale_qrtr_port { annibale_qrtr_receive_t receive; void *context; bool open; };
static annibale_qrtr_port ports[64];
static unsigned opens, closes, sends;
static int send_error;
struct sent_t { annibale_qrtr_port *port; uint32_t node, to, len; uint8_t data[96]; };
static sent_t sent[256];
static annibale_qrtr_port *fake_open(annibale_qrtr_receive_t receive, annibale_qrtr_server_t, void *context) {
    assert(!locked && opens < 64);
    ports[opens] = { receive, context, true };
    return &ports[opens++];
}
static int fake_send(annibale_qrtr_port *port, uint32_t node, uint32_t to, const void *data, size_t length) {
    assert(!locked && port->open && length <= sizeof(sent[0].data) && sends < 256);
    if (send_error != 0) return send_error;
    sent[sends].port = port; sent[sends].node = node; sent[sends].to = to; sent[sends].len = (uint32_t)length;
    memcpy(sent[sends++].data, data, length);
    return 0;
}
static int fake_lookup(annibale_qrtr_port *, uint32_t, uint32_t, uint32_t) { return 0; }
static void fake_close(annibale_qrtr_port *port) { assert(!locked && port->open); port->open = false; ++closes; }
extern "C" const struct annibale_qrtr_ops annibale_qrtr = { fake_open, fake_send, fake_lookup, fake_close };
/* WDS, NAS and UIM of the MPSS */
static uint64_t mpss_generation = 1;
extern "C" uint64_t annibale_qrtr_mpss_server_find(uint32_t service, uint32_t *node, uint32_t *port) {
    switch (service) {
    case 0x01: *node = 0; *port = 40; return mpss_generation;
    case 0x03: *node = 0; *port = 41; return mpss_generation;
    case 0x0b: *node = 0; *port = 42; return mpss_generation;
    case BBQ_SERVICE_DPM: *node = 0; *port = 43; return mpss_generation;
    case BBQ_SERVICE_WDA: *node = 0; *port = 44; return mpss_generation;
    case 0x22: *node = 0; *port = 45; return mpss_generation;
    default: return 0;
    }
}
'''

KERNEL_CASES = COMMON + r'''
static IOLock lock_object;
static bool ipa_ready_stub = true;
extern "C" bool annibale_ipa_data_ready(void) { return ipa_ready_stub; }
extern "C" void annibale_pds_set_wanted(int, uint32_t) {}
static struct {
    unsigned v4_calls, fam_calls;
    uint8_t last_mux, last_ver;
    uint32_t last_ip, last_mtu;
    bool last_up;
} ipa_stub;
extern "C" void annibale_ipa_configure_pdp(uint8_t mux, uint32_t ip, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t mtu) {
    ipa_stub.v4_calls++; ipa_stub.last_mux = mux; ipa_stub.last_ip = ip; ipa_stub.last_mtu = mtu;
}
extern "C" void annibale_ipa_set_pdp_family_up(uint8_t mux, uint8_t ver, bool up, uint32_t mtu) {
    ipa_stub.fam_calls++; ipa_stub.last_mux = mux; ipa_stub.last_ver = ver; ipa_stub.last_up = up; ipa_stub.last_mtu = mtu;
}
extern "C" bool annibale_qmi_wds_parse_runtime(const uint8_t *tlvs, size_t len, uint32_t *ip, uint32_t *, uint32_t *,
                                                uint32_t *, uint32_t *, uint32_t *mtu) {
    uint32_t vlen = 0;
    const uint8_t *v = bbq_tlv(tlvs, (uint32_t)len, 0x1eu, &vlen);
    if (!v || vlen != 4u || bbq_rd32(v) == 0) return false;
    if (ip) *ip = bbq_rd32(v);
    v = bbq_tlv(tlvs, (uint32_t)len, 0x29u, &vlen);
    if (mtu && v && vlen == 4u) *mtu = bbq_rd32(v);
    return true;
}

struct got_t { unsigned channel; uint8_t service, cid, type; uint16_t txn, message, err; };
/* Every frame queued for the host on both QMUX channels, oldest first. */
static unsigned drain(got_t *got) {
    unsigned n = 0;
    IOLockLock(bb_lock);
    for (unsigned q = 0; q < 2; q++) {
        uint32_t channel = q == 0 ? BBB_QMUX1 : BBB_QMUX2;
        while (bb_frame_ready(channel)) {
            bb_frame f = bb_pop(channel);
            assert(f.len >= BBQ_HDR + BBQ_CTL_HDR && n < 128);
            got[n].channel = q; got[n].service = f.data[4]; got[n].cid = f.data[5]; got[n].type = f.data[6];
            got[n].txn = (uint16_t)(f.data[4] == 0 ? f.data[7] : bbq_rd16(f.data + 7));
            got[n].message = (uint16_t)(f.data[4] == 0 ? bbq_rd16(f.data + 8) : bbq_rd16(f.data + 9));
            got[n].err = 0xffffu;
            if (f.data[4] != 0 && f.data[6] == BBQ_RESPONSE && f.len >= BBQ_HDR + BBQ_SDU_HDR + 7u) {
                uint32_t rlen = 0;
                const uint8_t *rv = bbq_tlv(f.data + BBQ_HDR + BBQ_SDU_HDR, bbq_rd16(f.data + 11), 0x02u, &rlen);
                if (rv && rlen == 4u) got[n].err = (uint16_t)bbq_rd16(rv + 2);
            }
            n++;
            IOFreeData(f.data, f.len);
        }
    }
    IOLockUnlock(bb_lock);
    return n;
}
static void host(unsigned q, const uint8_t *f, uint32_t n) {
    IOLockLock(bb_lock);
    bb_host_qmux(q == 0 ? BBB_QMUX1 : BBB_QMUX2, f, n);
    IOLockUnlock(bb_lock);
}
struct client { unsigned channel; uint8_t service, cid; };
static client open_client(unsigned q, uint8_t service) {
    uint8_t f[32]; got_t got[128];
    host(q, f, get_client(f, service));
    assert(drain(got) == 1 && got[0].service == 0 && got[0].message == BBQ_CTL_GET_CLIENT_ID && got[0].channel == q);
    IOLockLock(bb_lock);
    int slot = -1;
    for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
        const bbq_client &c = bb_qmux.client[i];
        if (c.state == BBQ_OPEN && c.channel == q && c.service == service && c.cid == bb_qmux.last_cid[q][service]) slot = (int)i;
    }
    IOLockUnlock(bb_lock);
    assert(slot >= 0);
    return { q, service, bb_qmux.client[slot].cid };
}
static void close_client(const client &c) {
    uint8_t f[32]; got_t got[128];
    host(c.channel, f, release_client(f, c.service, c.cid));
    assert(drain(got) == 1 && got[0].message == BBQ_CTL_RELEASE_CLIENT_ID);
}
static void request(const client &c, uint32_t txn) {
    uint8_t f[64];
    host(c.channel, f, qmi_request(f, c.service, c.cid, txn, 0x4d));
}
static void deliver(annibale_qrtr_port *port, uint32_t from, uint8_t type, uint32_t txn) {
    uint8_t s[64];
    uint32_t n = modem_sdu(s, type, txn, type == BBQ_RESPONSE ? 0x4d : 0x51);
    port->receive(port->context, 0, from, s, n);
}
static std::string status() {
    char text[512];
    int n = annibale_bb_sahara_status(text, sizeof(text));
    assert(n > 0 && (size_t)n < sizeof(text));
    return text;
}

static void radio_diagnostics() {
    uint8_t signal[] = {BBQ_RESPONSE, 14,0, 0x4f,0, 23,0,
                        2,4,0,0,0,0,0, 0x14,6,0,0,0,0xa6,0xff,0,0, 0x17,4,0,0x9c,0xff,0,0};
    uint8_t voice[] = {BBQ_INDICATION, 2,0, 0x2e,0, 19,0,
                       1,8,0,1,7,9,0,1,4,0,0, 0x10,5,0,'P','H','O','N','E'};
    IOLockLock(bb_lock);
    size_t start = logged.size();
    bb_trace("modem", 1, 3, 7, signal, sizeof(signal));
    assert(logged.find("NAS signal", start) == std::string::npos);
    bb_radio_diag_arg = 1;
    bb_trace("modem-tx", 1, 3, 7, signal, sizeof(signal));
    signal[10] = 1;
    bb_trace("modem", 1, 3, 7, signal, sizeof(signal));
    signal[10] = 0;
    bb_trace("modem", 1, 3, 7, signal, sizeof(signal) - 1);
    assert(logged.find("NAS signal", start) == std::string::npos);
    bb_trace("modem", 1, 3, 7, signal, sizeof(signal));
    assert(logged.find("NAS signal ch=1 cid=7 txn=14 lte=1 lte_rsrp=-90 nr=1 nr_rsrp=-100", start) != std::string::npos);

    voice[19] = 6;  /* a truncated optional TLV after valid call info */
    bb_trace("modem", 1, 9, 1, voice, sizeof(voice));
    assert(logged.find("VOICE status", start) == std::string::npos);
    voice[19] = 5;
    bb_trace_lines = BB_TRACE_BUDGET;
    bb_trace("modem", 1, 9, 1, voice, sizeof(voice));
    assert(logged.find("VOICE status ch=1 cid=1 txn=2 call=7 state=9 type=0 direction=1 mode=4", start) != std::string::npos);
    assert(logged.find("PHONE", start) == std::string::npos);
    bb_radio_diag_arg = 0;
    IOLockUnlock(bb_lock);
}

int main() {
    got_t got[128];
    bb_lock = &lock_object;
    bb_published = 1;
    bbq_init(&bb_qmux, bb_find_server, NULL);

    /* 19 NAS clients over both channels, one WDS and one UIM; each asks once, the NAS clients all with transaction 5 */
    client nas[19];
    for (unsigned i = 0; i < 19; i++) nas[i] = open_client(i < 10 ? 0 : 1, 0x03);
    client wds = open_client(0, 0x01), uim = open_client(1, 0x0b);
    for (unsigned i = 0; i < 19; i++) request(nas[i], 5);
    request(wds, 9);
    request(uim, 11);
    annibale_bb_poll();
    assert(opens == 3 && sends == 21 && bb_tx_count == 0 && closes == 0);
    annibale_qrtr_port *shared = sent[0].port;
    uint16_t bridge[19];
    for (unsigned i = 0; i < 19; i++) {
        assert(sent[i].port == shared && sent[i].node == 0 && sent[i].to == 41 && sent[i].data[0] == BBQ_REQUEST);
        bridge[i] = (uint16_t)bbq_rd16(sent[i].data + 1);
        assert(bridge[i] != 0);
        for (unsigned j = 0; j < i; j++) assert(bridge[j] != bridge[i]);
    }
    assert(sent[19].port != shared && sent[19].to == 40 && bbq_rd16(sent[19].data + 1) == 9);
    assert(sent[20].port != shared && sent[20].port != sent[19].port && sent[20].to == 42 && bbq_rd16(sent[20].data + 1) == 11);
    /* the trace shows the client's transaction, as on the host line */
    assert(logged.find("qmi modem-tx ch 2 svc 0x3 cid 9 type 0 msg 0x4d txn 5 ") != std::string::npos);

    /* the responses, last first, each to its own client with transaction 5; WDS answers on its own port */
    for (unsigned k = 19; k-- > 0;) deliver(shared, 41, BBQ_RESPONSE, bridge[k]);
    deliver(sent[19].port, 40, BBQ_RESPONSE, 9);
    unsigned n = drain(got);
    assert(n == 20);
    for (unsigned i = 0; i < 19; i++) {
        unsigned seen = 0;
        for (unsigned j = 0; j < n; j++) {
            seen += got[j].service == 0x03 && got[j].cid == nas[i].cid && got[j].channel == nas[i].channel;
        }
        assert(seen == 1);
    }
    for (unsigned j = 0; j < n; j++) {
        assert(got[j].type == BBQ_RESPONSE && got[j].txn == (got[j].service == 0x01 ? 9 : 5));
    }

    /* an indication on the shared port: one copy per NAS client, 10 on qmux1 and 9 on qmux2 */
    deliver(shared, 41, BBQ_INDICATION, 0);
    n = drain(got);
    assert(n == 19);
    unsigned on_qmux1 = 0;
    for (unsigned j = 0; j < n; j++) {
        assert(got[j].service == 0x03 && got[j].type == BBQ_INDICATION && got[j].message == 0x51 && got[j].txn == 0);
        on_qmux1 += got[j].channel == 0;
    }
    assert(on_qmux1 == 10);
    /* the trace: one line per response, one line for the whole indication */
    auto lines = [](const char *needle) {
        unsigned count = 0;
        for (size_t at = logged.find(needle); at != std::string::npos; at = logged.find(needle, at + 1)) count++;
        return count;
    };
    assert(lines("qmi modem ch 1 svc 0x3 ") + lines("qmi modem ch 2 svc 0x3 ") == 19 + 1);
    assert(lines(" type 4 msg 0x51 ") == 1);

    /* a client closes with a request in flight: the late response is dropped and counted */
    assert(status().find(" mux_dropped=0 mux_evicted=0") != std::string::npos);
    request(nas[15], 6);
    annibale_bb_poll();
    assert(sends == 22 && sent[21].port == shared);
    close_client(nas[15]);
    deliver(shared, 41, BBQ_RESPONSE, bbq_rd16(sent[21].data + 1));
    assert(drain(got) == 0 && bb_qmux.mux[0].dropped == 1);
    assert(status().find(" mux_dropped=1 mux_evicted=0") != std::string::npos);
    deliver(shared, 41, BBQ_INDICATION, 0);
    assert(drain(got) == 18);

    /* a send the link refuses: the client's transaction stays in the queue, nothing is in flight; it goes next cycle */
    request(nas[0], 7);
    send_error = EAGAIN;
    annibale_bb_poll();
    assert(bb_tx_count == 1 && bb_qmux.mux[0].waiting == 0 && bbq_rd16(bb_txq[bb_tx_head].data + 1) == 7);
    send_error = 0;
    annibale_bb_poll();
    assert(bb_tx_count == 0 && sends == 23 && sent[22].port == shared && bb_qmux.mux[0].waiting == 1);
    deliver(shared, 41, BBQ_RESPONSE, bbq_rd16(sent[22].data + 1));
    assert(drain(got) == 1 && got[0].cid == nas[0].cid && got[0].txn == 7);
    for (const struct bb_pending &e : bb_pending) assert(e.generation == 0 || e.txn != 7);

    /* the shared port closes only when the last NAS client has closed; WDS and UIM keep theirs */
    for (unsigned i = 0; i < 19; i++) {
        if (i == 15 || i == 4) continue;
        close_client(nas[i]);
    }
    annibale_bb_poll();
    assert(shared->open && closes == 0);
    close_client(nas[4]);
    annibale_bb_poll();
    assert(!shared->open && closes == 1 && sent[19].port->open && sent[20].port->open);
    annibale_bb_report();
    assert(logged.find("shared port svc 0x3 sub 0 closed: 0 clients, in flight 0, answered 20, indications 2, dropped 1") != std::string::npos);

    /* the next NAS request opens a new shared port */
    client late = open_client(1, 0x03);
    request(late, 8);
    annibale_bb_poll();
    assert(opens == 4 && sends == 24 && sent[23].port != shared && sent[23].port->open);
    annibale_qrtr_port *second = sent[23].port;
    uint16_t before_restart = (uint16_t)bbq_rd16(sent[23].data + 1);

    /*
     * requests the modem leaves unanswered, on the shared port and on a client's own (UIM's 11 from the start, 13 now):
     * NOT_SUPPORTED after 20 s, late answers dropped
     */
    request(uim, 13);
    annibale_bb_poll();
    assert(sends == 25 && sent[24].port == sent[20].port && bbq_rd16(sent[24].data + 1) == 13);
    now_abs += 19ull * kSecondScale;
    annibale_bb_poll();
    assert(drain(got) == 0);
    now_abs += 2ull * kSecondScale;
    annibale_bb_poll();
    n = drain(got);
    assert(n == 3);
    for (unsigned j = 0; j < n; j++) {
        bool is_late = got[j].service == 0x03 && got[j].cid == late.cid && got[j].channel == 1 && got[j].txn == 8;
        bool is_uim = got[j].service == 0x0b && got[j].cid == uim.cid && got[j].channel == 1 && (got[j].txn == 11 || got[j].txn == 13);
        assert(got[j].type == BBQ_RESPONSE && got[j].message == 0x4d && (is_late || is_uim));
    }
    assert(lines("unanswered by the modem for 20 s; answered not supported") == 3);
    deliver(second, 41, BBQ_RESPONSE, before_restart);
    deliver(sent[20].port, 42, BBQ_RESPONSE, 13);
    deliver(sent[20].port, 42, BBQ_RESPONSE, 11);
    assert(drain(got) == 0 && bb_qmux.mux[0].dropped == 1);
    /* an answer in time still goes to the client, once */
    request(uim, 14);
    annibale_bb_poll();
    deliver(sent[25].port, 42, BBQ_RESPONSE, 14);
    now_abs += 30ull * kSecondScale;
    annibale_bb_poll();
    assert(drain(got) == 1 && got[0].txn == 14 && got[0].service == 0x0b);

    /*
     * modem_nas_usage=2: a registered serving system is followed by one data-centric usage request, on a port of its own; registered
     * again sends nothing, a new registration after a loss sends again on the same port
     */
    bb_usage_arg = 2;
    auto serving = [&](uint8_t reg) {
        uint8_t s[BBQ_SDU_HDR + 9] = { BBQ_INDICATION, 0, 0, 0x24, 0, 9, 0, 0x01, 6, 0, reg, 1, 1, 1, 1, 14 };
        second->receive(second->context, 0, 41, s, sizeof(s));
        annibale_bb_poll();
        return drain(got);
    };
    assert(serving(1) == 1 && got[0].message == 0x24 && got[0].type == BBQ_INDICATION);
    assert(opens == 5 && sends == 27 && sent[26].port == &ports[4] && sent[26].to == 41 && bbq_rd16(sent[26].data + 3) == 0x33);
    assert(sent[26].len == BBQ_SDU_HDR + 11 && sent[26].data[BBQ_SDU_HDR + 4] == 0x21 && sent[26].data[BBQ_SDU_HDR + 7] == 2);
    assert(sent[26].data[BBQ_SDU_HDR] == 0x17 && sent[26].data[BBQ_SDU_HDR + 3] == 0);
    assert(lines("NAS serving system sub 0: registration 1, CS 1, PS 1, radio 14") == 1);
    {
        uint8_t a[BBQ_SDU_HDR + 7] = { BBQ_RESPONSE, 1, 0, 0x33, 0, 7, 0, 0x02, 4, 0, 0, 0, 0, 0 };
        ports[4].receive(ports[4].context, 0, 41, a, sizeof(a));
        assert(drain(got) == 0 && lines("NAS usage preference sub 0 answer: error 0") == 1);
    }
    assert(serving(1) == 1 && sends == 27);
    assert(serving(2) == 1 && sends == 27 && lines("NAS serving system sub 0: registration 2") == 1);
    assert(serving(1) == 1 && opens == 5 && sends == 28 && sent[27].port == &ports[4]);
    bb_usage_arg = 0;


    /* the MPSS restarts: Sync on both channels, nothing in flight; a client that registers again gets a new port */
    annibale_bb_modem_reset();
    /* the messages before the stop, oldest first, the last request sent (UIM's 14, 30 s ago) among them */
    assert(lines("annibale-bb: before the stop: -") == 80 && lines("before the stop: -30000 ms t svc 0xb cid 1 type 0 msg 0x4d txn 14 ") == 1);
    n = drain(got);
    assert(n == 2 && got[0].message == BBQ_CTL_SYNC && got[1].message == BBQ_CTL_SYNC && got[0].channel != got[1].channel);
    assert(bb_qmux.mux[0].waiting == 0 && bb_qmux.mux[0].reopen == 1);
    client after = open_client(0, 0x03);
    request(after, 12);
    annibale_bb_poll();
    assert(!second->open && !sent[19].port->open && !sent[20].port->open && !ports[4].open && closes == 5);
    assert(opens == 6 && sends == 29 && sent[28].port != second && sent[28].port->open && bb_qmux.mux[0].reopen == 0);
    assert(bbq_rd16(sent[28].data + 1) != before_restart);
    deliver(sent[28].port, 41, BBQ_RESPONSE, before_restart);
    assert(drain(got) == 0 && bb_qmux.mux[0].dropped == 2);
    deliver(sent[28].port, 41, BBQ_RESPONSE, bbq_rd16(sent[28].data + 1));
    n = drain(got);
    assert(n == 1 && got[0].cid == after.cid && got[0].channel == 0 && got[0].txn == 12);

    /* Apple's COEX extensions are answered here with success; COEX's own messages go to the modem */
    client coex = open_client(0, 0x22);
    uint8_t f[64];
    for (uint16_t m : { 0x4b, 0x4d, 0x4e, 0x55, 0x58 }) {
        host(0, f, qmi_request(f, 0x22, coex.cid, 30, m));
        assert(drain(got) == 1 && got[0].type == BBQ_RESPONSE && got[0].message == m && got[0].txn == 30);
    }
    annibale_bb_poll();
    assert(sends == 29);
    host(0, f, qmi_request(f, 0x22, coex.cid, 31, 0x26));
    annibale_bb_poll();
    assert(drain(got) == 0 && sends == 30 && bbq_rd16(sent[29].data + 3) == 0x26 && sent[29].to == 45);

    /* NAS per-subscription shared ports: sub 0 and sub 1 each get their own shared QRTR port; sub >= 2 is answered locally */
    auto bind = [&](const client &c, uint16_t txn, uint16_t msg, uint8_t value) {
        uint8_t q[BBQ_HDR + BBQ_SDU_HDR + 4];
        q[0] = 1; bbq_wr16(q + 1, sizeof(q) - 1); q[3] = 0; q[4] = 0x03; q[5] = c.cid;
        q[6] = BBQ_REQUEST; bbq_wr16(q + 7, txn); bbq_wr16(q + 9, msg); bbq_wr16(q + 11, 4);
        q[13] = 0x01; q[14] = 1; q[15] = 0; q[16] = value;
        host(c.channel, q, sizeof(q));
        annibale_bb_poll();
        return drain(got);
    };
    client second_sub = open_client(1, 0x03);
    client third_sub = open_client(1, 0x03);
    unsigned before = sends;
    /* sub 1 bind and preferences go to a distinct shared QRTR port (mux[1]), separate from sub 0 (mux[0]) */
    assert(bind(second_sub, 40, 0x45, 1) == 0 && sends == before + 1 && bbq_rd16(sent[before].data + 3) == 0x45);
    annibale_qrtr_port *sub1_port = sent[before].port;
    assert(sub1_port != sent[28].port && sub1_port->open);
    assert(bind(second_sub, 41, 0x33, 0) == 0 && sends == before + 2 && sent[before + 1].port == sub1_port);
    /* sub 0 bind and preferences continue on mux[0] */
    assert(bind(after, 42, 0x45, 0) == 0 && sends == before + 3 && sent[before + 2].port == sent[28].port &&
           bbq_rd16(sent[before + 2].data + 3) == 0x45);
    assert(bind(after, 43, 0x33, 0) == 0 && sends == before + 4 && sent[before + 3].port == sent[28].port);
    /* sub 2 (>= BBQ_NAS_SUBS) is still answered locally */
    assert(bind(third_sub, 46, 0x45, 2) == 1 && got[0].message == 0x45 && got[0].txn == 46 && sends == before + 4);
    assert(bind(third_sub, 47, 0x33, 0) == 1 && got[0].message == 0x33 && sends == before + 4);
    assert(lines("NAS message 0x45 of cid") == 1 && lines("NAS message 0x33 of cid") == 1);
    close_client(third_sub);
    annibale_bb_poll();

    /* serving system on sub 1 reaches only sub 1 clients, updates nas2_reg, and sends sub 1 bind + usage preference */
    bb_usage_arg = 2;
    {
        unsigned sends_before_sub1_srv = sends;
        uint8_t srv1[BBQ_SDU_HDR + 9] = { BBQ_INDICATION, 0, 0, 0x24, 0, 9, 0, 0x01, 6, 0, 1, 1, 1, 1, 1, 12 };
        sub1_port->receive(sub1_port->context, 0, 41, srv1, sizeof(srv1));
        annibale_bb_poll();
        n = drain(got);
        assert(n == 1 && got[0].cid == second_sub.cid && got[0].channel == second_sub.channel && got[0].message == 0x24);
        assert(status().find("nas2_reg=1 nas2_radio=12") != std::string::npos);
        assert(lines("NAS serving system sub 1: registration 1, CS 1, PS 1, radio 12") == 1);
        /* sub 1 usage port sends Bind Subscription (0x45 sub=1) first, then Set System Selection Preference (0x33 usage=2) */
        assert(sends == sends_before_sub1_srv + 2);
        assert(bbq_rd16(sent[sends_before_sub1_srv].data + 3) == 0x45 &&
               sent[sends_before_sub1_srv].data[BBQ_SDU_HDR + 3] == 1);
        assert(bbq_rd16(sent[sends_before_sub1_srv + 1].data + 3) == 0x33 &&
               sent[sends_before_sub1_srv + 1].port == sent[sends_before_sub1_srv].port);
    }
    bb_usage_arg = 0;

    /* preferences with Apple's TLVs only are answered here on both sub 0 and sub 1; mixed 0x33 strips Apple TLVs */
    auto prefs = [&](const client &c, uint16_t txn, uint8_t type) {
        uint8_t q[BBQ_HDR + BBQ_SDU_HDR + 8];
        q[0] = 1; bbq_wr16(q + 1, sizeof(q) - 1); q[3] = 0; q[4] = 0x03; q[5] = c.cid;
        q[6] = BBQ_REQUEST; bbq_wr16(q + 7, txn); bbq_wr16(q + 9, 0x33); bbq_wr16(q + 11, 8);
        q[13] = 0xa5; q[14] = 1; q[15] = 0; q[16] = 1;
        q[17] = type; q[18] = 1; q[19] = 0; q[20] = 0;
        host(c.channel, q, sizeof(q));
        annibale_bb_poll();
        return drain(got);
    };
    unsigned before_prefs = sends;
    assert(prefs(after, 44, 0xa4) == 1 && got[0].message == 0x33 && got[0].txn == 44 && sends == before_prefs);
    assert(prefs(second_sub, 48, 0xa4) == 1 && got[0].message == 0x33 && got[0].txn == 48 && sends == before_prefs);
    assert(lines("with Apple's TLVs only (first 0xa5) answered here") == 2);
    assert(prefs(after, 45, 0x31) == 0 && sends == before_prefs + 1 && bbq_rd16(sent[before_prefs].data + 3) == 0x33);
    /* mixed 0x33 (0xa5 + 0x31) must strip the Apple TLV 0xa5 and forward only 0x31 on each subscription's port */
    assert(sent[before_prefs].len == BBQ_SDU_HDR + 4 && bbq_rd16(sent[before_prefs].data + 5) == 4);
    assert(sent[before_prefs].data[BBQ_SDU_HDR] == 0x31 && sent[before_prefs].port == sent[28].port);
    assert(prefs(second_sub, 49, 0x31) == 0 && sends == before_prefs + 2 && sent[before_prefs + 1].port == sub1_port);
    assert(sent[before_prefs + 1].len == BBQ_SDU_HDR + 4 && sent[before_prefs + 1].data[BBQ_SDU_HDR] == 0x31);
    assert(lines("stripped 1 Apple TLV(s)") == 2);

    /* Dual-slot BSP 0xb00c activation + UIM slot-isolated ICCID reads + 0x0032 card removal */
    {
        bb_act.extended = true;
        client bsp = open_client(0, BBA_SVC_BSP);
        uint8_t act_reg[BBQ_HDR + BBQ_SDU_HDR] = { 1, BBQ_HDR + BBQ_SDU_HDR - 1, 0, 0, BBA_SVC_BSP, bsp.cid,
                                                   BBQ_REQUEST, 1, 0, 0x0c, 0xb0, 0, 0 };
        host(0, act_reg, sizeof(act_reg));
        assert(drain(got) == 2 && got[0].type == BBQ_RESPONSE && got[1].type == BBQ_INDICATION &&
               got[1].message == BBA_ACTIVATION_REGISTER);

        client uim2 = open_client(0, BBA_SVC_UIM);
        auto request_iccid = [&](uint16_t txn, uint8_t sess_type) {
            uint8_t req[BBQ_HDR + BBQ_SDU_HDR + 14] = {
                1, BBQ_HDR + BBQ_SDU_HDR + 14 - 1, 0, 0, BBA_SVC_UIM, uim2.cid,
                BBQ_REQUEST, (uint8_t)txn, (uint8_t)(txn >> 8), 0x20, 0x00, 14, 0,
                0x01, 3, 0, sess_type, 1, 0, 0x02, 5, 0, 0xe2, 0x2f, 2, 0, 0x3f,
            };
            unsigned sb = sends;
            host(0, req, sizeof(req));
            annibale_bb_poll();
            assert(sends == sb + 1);
            return sent[sb].port;
        };
        auto answer_iccid = [&](auto *port, uint16_t txn, const uint8_t ef[10]) {
            uint8_t rsp[BBQ_SDU_HDR + 7 + 15] = {
                BBQ_RESPONSE, (uint8_t)txn, (uint8_t)(txn >> 8), 0x20, 0x00, 22, 0,
                0x02, 4, 0, 0, 0, 0, 0, 0x11, 12, 0, 10, 0,
            };
            memcpy(rsp + BBQ_SDU_HDR + 12, ef, 10);
            port->receive(port->context, 0, 42, rsp, sizeof(rsp));
        };
        const uint8_t ef1[10] = { 0x98, 0x10, 0x32, 0x54, 0x76, 0x98, 0x10, 0x32, 0x54, 0xf6 };
        const uint8_t ef2[10] = { 0x98, 0x68, 0x00, 0x21, 0x43, 0x65, 0x87, 0x09, 0x21, 0xf3 };
        answer_iccid(request_iccid(101, 0x00), 101, ef1);
        assert(drain(got) == 2 && bb_act.slot[0].iccid_known && !bb_act.slot[1].iccid_known);
        answer_iccid(request_iccid(102, 0x02), 102, ef2);
        assert(drain(got) == 2 && bb_act.slot[0].iccid_known && bb_act.slot[1].iccid_known);
        /* slot 1 ICCID must not be overwritten by slot 2 */
        assert(bb_act.slot[0].iccid[1] == 0x01 && bb_act.slot[1].iccid[1] == 0x86);
        /* UIM 0x0032 marking slot 2 absent clears slot 2 cache and re-indicates without touching slot 1 */
        uint8_t absent_sdu[BBQ_SDU_HDR + 24] = {
            BBQ_INDICATION, 0, 0, 0x32, 0x00, 24, 0,
            0x10, 21, 0, 0,0, 0xff,0xff, 0,1, 0xff,0xff, 2,
            1, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
        };
        auto *pending = request_iccid(103, 0x02);
        pending->receive(pending->context, 0, 42, absent_sdu, sizeof(absent_sdu));
        assert(drain(got) == 2 && bb_act.slot[0].iccid_known && !bb_act.slot[1].iccid_known);
        answer_iccid(pending, 103, ef2);
        assert(drain(got) == 1 && bb_act.slot[0].iccid_known && !bb_act.slot[1].iccid_known);
        bb_act.extended = false;
    }
    /* A late first GET must not release a waiting Bind during verification. */
    auto queue_bind = [&]() {
        client data = open_client(0, BBQ_SERVICE_WDS);
        uint8_t q[] = {1,16,0,0,1,data.cid, BBQ_REQUEST,51,0,0xa2,0,4,0, 0x11,1,0,2};
        host(0, q, sizeof(q));
        annibale_bb_poll();
        assert(sent[sends-1].to == 43 && bb_tx_count == 1);
    };
    auto answer = [&](unsigned idx, bool format, bool fail) {
        const sent_t &s = sent[idx];
        uint8_t a[] = {BBQ_RESPONSE,0,0,0,0,7,0, 2,4,0,0,0,0,0,
                       0x11,4,0,2,0,0,0, 0x12,4,0,5,0,0,0, 0x13,4,0,5,0,0,0};
        memcpy(a + 1, s.data + 1, 4);
        if (format) a[5] = 28;
        if (fail) { a[10] = 1; a[12] = 3; }
        assert(s.port->open);
        s.port->receive(s.port->context, s.node, s.to, a, BBQ_SDU_HDR + a[5]);
    };
    before = sends;
    queue_bind();
    answer(before, false, false);
    answer(before+1, false, false);
    answer(before+2, false, false);
    assert(sends == before + 4 && sent[before+3].to == 44);
    answer(before+1, true, false);
    annibale_bb_poll();
    assert(sends == before + 4 && bb_tx_count == 1);
    answer(before+3, true, false);
    annibale_bb_poll();
    assert(sends == before + 5 && sent[before+4].to == 40 && bb_tx_count == 0);
    assert(sent[before+4].len == BBQ_SDU_HDR + 15 && bbq_rd16(sent[before+4].data + 1) == 51);
    annibale_bb_modem_reset();
    drain(got);
    annibale_bb_poll();
    before = sends;
    queue_bind();
    answer(before, false, true);
    annibale_bb_poll();
    assert(sends == before + 1 && !bb_tx_count && drain(got) == 1);
    assert(got[0].txn == 51 && got[0].message == BBQ_WDS_BIND_MUX);
    assert(lines("local Bind failure") == 1);
    radio_diagnostics();
    /* WDS reconcile: IPv6-only runtime, IPv4 runtime, per-family teardown, and invalid IPv6 rejection */
    {
        ipa_stub = {};
        struct bbq_result r = {};
        r.slot = 1; r.wds_mux = 2; r.wds_ip_ver = 6; r.wds_event = BBQ_WDS_EVT_RUNTIME_OK;
        uint8_t v6_sdu[BBQ_SDU_HDR + 20 + 7] = { BBQ_RESPONSE, 1,0, 0x2d,0, 27,0,
            0x25, 17,0, 0x24,0x09,0x8a,0x00,0,0,0,0,0,0,0,0,0,0,0,1, 64,
            0x29, 4,0, 0x04,0x05,0,0 }; /* MTU 1284 */
        bb_wds_reconcile(&r, v6_sdu, sizeof(v6_sdu));
        assert(ipa_stub.fam_calls == 1 && ipa_stub.v4_calls == 0 && ipa_stub.last_mux == 2 &&
               ipa_stub.last_ver == 6 && ipa_stub.last_up && ipa_stub.last_mtu == 1284);
        /* IPv6 teardown must not disturb IPv4 on the same mux */
        r.wds_event = BBQ_WDS_EVT_DOWN;
        bb_wds_reconcile(&r, v6_sdu, BBQ_SDU_HDR);
        assert(ipa_stub.fam_calls == 2 && ipa_stub.v4_calls == 0 && ipa_stub.last_ver == 6 && !ipa_stub.last_up);
        /* IPv4 runtime */
        r.wds_ip_ver = 4; r.wds_event = BBQ_WDS_EVT_RUNTIME_OK;
        uint8_t v4_sdu[BBQ_SDU_HDR + 7] = { BBQ_RESPONSE, 2,0, 0x2d,0, 7,0, 0x1e, 4,0, 0x0a,0,0,2 };
        bb_wds_reconcile(&r, v4_sdu, sizeof(v4_sdu));
        assert(ipa_stub.v4_calls == 1 && ipa_stub.fam_calls == 2 && ipa_stub.last_ip == 0x0200000au);
        /* IPv4 teardown must not disturb IPv6 on the same mux */
        r.wds_event = BBQ_WDS_EVT_DOWN;
        bb_wds_reconcile(&r, v4_sdu, BBQ_SDU_HDR);
        assert(ipa_stub.v4_calls == 2 && ipa_stub.fam_calls == 3 && ipa_stub.last_ver == 4 && !ipa_stub.last_up);
        /* invalid IPv6 prefix length (> 128) is rejected */
        v6_sdu[BBQ_SDU_HDR + 19] = 129;
        r.wds_ip_ver = 6; r.wds_event = BBQ_WDS_EVT_RUNTIME_OK;
        bb_wds_reconcile(&r, v6_sdu, sizeof(v6_sdu));
        assert(ipa_stub.fam_calls == 3 && ipa_stub.v4_calls == 2);
        /* WDS 0x20 failure with 3GPP verbose call end reason synthesizes WDS 0x22 disconnected ind */
        client ims_v4 = open_client(0, BBQ_SERVICE_WDS);
        int ims_slot = -1;
        for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
            if (bb_qmux.client[i].state == BBQ_OPEN && bb_qmux.client[i].service == BBQ_SERVICE_WDS &&
                bb_qmux.client[i].cid == ims_v4.cid) ims_slot = (int)i;
        }
        assert(ims_slot >= 0);
        drain(got);
        struct bbq_result rf = {};
        rf.slot = ims_slot; rf.channel = 0; rf.service = BBQ_SERVICE_WDS; rf.cid = ims_v4.cid;
        rf.wds_mux = 2; rf.wds_ip_ver = 4; rf.wds_event = BBQ_WDS_EVT_START_FAIL;
        uint8_t fail_3gpp[] = {
            BBQ_RESPONSE, 7,0, 0x20,0, 19,0,
            0x02, 4,0, 1,0, 0x0e,0,        /* Result: failure, QMI_ERR_CALL_FAILED */
            0x10, 2,0, 1,0,                /* Call end reason: 1 */
            0x11, 4,0, 6,0, 51,0,          /* Verbose reason: type=6 (3GPP), reason=51 (IPv6 only) */
        };
        bb_wds_reconcile(&rf, fail_3gpp, sizeof(fail_3gpp));
        assert(drain(got) == 1 && got[0].type == BBQ_INDICATION && got[0].service == BBQ_SERVICE_WDS &&
               got[0].cid == ims_v4.cid && got[0].message == 0x0022u);
        /* Non-3GPP/MobileIP verbose reason (e.g. type=2 Internal) must not synthesize 0x22 */
        fail_3gpp[BBQ_SDU_HDR + 15] = 2;
        bb_wds_reconcile(&rf, fail_3gpp, sizeof(fail_3gpp));
        assert(drain(got) == 0);
    }
    /* WDS IPA readiness gate: Bind waits while IPA is not ready; Start is rejected locally if IPA is not ready */
    {
        annibale_bb_modem_reset();
        drain(got);
        annibale_bb_poll();
        client data2 = open_client(0, BBQ_SERVICE_WDS);
        ipa_ready_stub = false;
        before = sends;
        uint8_t bind_q[] = {1,16,0,0,1,data2.cid, BBQ_REQUEST,61,0,0xa2,0,4,0, 0x11,1,0,1};
        host(0, bind_q, sizeof(bind_q));
        annibale_bb_poll();
        assert(sends == before && bb_tx_count == 1 && drain(got) == 0);
        /* Once IPA becomes ready, DPM/WDA format negotiation begins */
        ipa_ready_stub = true;
        annibale_bb_poll();
        assert(sends == before + 1 && sent[before].to == 43 && bb_tx_count == 1);
        answer(before, false, false);
        answer(before + 1, false, false);
        answer(before + 2, false, false);
        answer(before + 3, true, false);
        annibale_bb_poll();
        assert(sends == before + 5 && sent[before + 4].to == 40 && bb_tx_count == 0);
        /* Now simulate IPA dropping before WDS Start: Start must be rejected locally, never sent to MPSS */
        ipa_ready_stub = false;
        unsigned sends_before_start = sends;
        uint8_t start_q[] = {1,16,0,0,1,data2.cid, BBQ_REQUEST,62,0,0x20,0,4,0, 0x19,1,0,4};
        host(0, start_q, sizeof(start_q));
        annibale_bb_poll();
        assert(sends == sends_before_start && bb_tx_count == 0 && drain(got) == 1);
        assert(got[0].txn == 62 && got[0].message == BBQ_WDS_START_NETWORK);
        assert(lines("local Start failure") == 1);
        ipa_ready_stub = true;
    }
    /* Apple private AUDIO (0xe1) NotifyIpVersion (0x0038) returns QMI success locally */
    {
        drain(got);
        uint8_t audio_open[32];
        host(0, audio_open, get_client(audio_open, 0xe1));
        assert(drain(got) == 1);
        uint8_t audio_req[32];
        uint32_t an = qmi_request(audio_req, 0xe1, 1, 77, 0x0038u);
        host(0, audio_req, an);
        assert(drain(got) == 1 && got[0].service == 0xe1 && got[0].txn == 77 &&
               got[0].message == 0x0038u && got[0].err == 0u);
        an = qmi_request(audio_req, 0xe1, 1, 78, 0x0099u);
        host(0, audio_req, an);
        assert(drain(got) == 1 && got[0].service == 0xe1 && got[0].txn == 78 &&
               got[0].message == 0x0099u && got[0].err == BBQ_ERR_NOT_SUPPORTED);
    }
    puts("bb shared port worker path: PASS");
    return 0;
}
'''


def excerpt(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


FLAGS = ["-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-fsanitize=address,undefined"]

# Each of these breaks one part of the design; the tests must reject every one.
MUTATIONS = (
    ("annibale_bb_qmux.h", "\tbbq_wr16(out + BBQ_HDR + 1, txn);\n\tr.action = BBQ_REPLY;", "\tr.action = BBQ_REPLY;"),
    ("annibale_bb_qmux.h", "\tbbq_mux_forget(b, slot);\n\tc->state =", "\tc->state ="),
    ("annibale_bb_qmux.h", "\t\tb->mux[m].reopen = 1;", "\t\t(void)b->mux[m].reopen;"),
    ("annibale_bb_qmux.h", "BBQ_SERVICE_NAS,        /* NAS sub 0 (primary) */", "0x02u,                  /* NAS sub 0 (primary) */"),
    ("annibale_bb_qmux.h", "return c->nas_sub < BBQ_NAS_SUBS ? (int)c->nas_sub : 0;", "return 0;"),
    ("annibale_bb_qmux.h", "\t\t*next = i;\n", "\t\t*next = BBQ_MAX_CLIENTS;\n"),
    ("AnnibaleBaseband.cpp", "\t\t\tbbq_wr16(tx.data + 1, txn);\n", "\n"),
    ("AnnibaleBaseband.cpp", "\t\t\t\tbbq_mux_untrack(&bb_qmux, (unsigned)mux, mux_txn);", "\t\t\t\t;"),
    ("AnnibaleBaseband.cpp", "bb_mux_port[m] == NULL || bbq_mux_idle(&bb_qmux, m)", "bb_mux_port[m] == NULL"),
    ("AnnibaleBaseband.cpp", "\t\tif (copies == 0) {\n", "\t\tif (copies < BBQ_MAX_CLIENTS) {\n"),
    ("AnnibaleBaseband.cpp", "\t\t\tbool late = e->answered;", "\t\t\tbool late = false;"),
    ("AnnibaleBaseband.cpp", "\tbb_pending_expire();\n", "\n"),
    ("AnnibaleBaseband.cpp", "\t\tif (pending != NULL && (error != 0 || !live)) {", "\t\tif (pending != NULL && !live) {"),
    ("AnnibaleBaseband.cpp", "\tif (v[0] != 1u) {\n\t\tsv.usage_sent = false;", "\tif (v[0] != 1u) {\n\t\t;"),
    ("AnnibaleBaseband.cpp", "\t\tbb_usage[sub].close = true;\n", "\n"),
    ("AnnibaleBaseband.cpp", "if (sub != 0 && !bb_usage_bound[sub]) {", "if (false && !bb_usage_bound[sub]) {"),
    ("AnnibaleBaseband.cpp", "message != 0x55u && message != 0x58u", "message != 0x58u"),
    ("AnnibaleBaseband.cpp", "\t\tif (v[0] < BBQ_NAS_SUBS) {\n\t\t\treturn false;\n\t\t}\n", "\n"),
    ("AnnibaleBaseband.cpp", "if (tlvs[i] < 0xa0u ||", "if (tlvs[i] < 0x10u ||"),
    ("AnnibaleBaseband.cpp", "if (new_len != 0) {", "if (false && new_len != 0) {"),
    ("AnnibaleBaseband.cpp", "bbq_rd16(tx.data + 3) == BBQ_WDS_START_NETWORK && !annibale_ipa_data_ready()", "false"),
)


def build(tmp, dev, bridge, quiet=False):
    """Compile and run both programs against the headers in `dev` and the bridge source text; True if all pass."""
    kernel = "\n".join((
        KERNEL_STUBS,
        excerpt(bridge, "#define BB_FRAME_MAX", "namespace {"),
        excerpt(bridge, "namespace {", "static IOLock *bb_lock;"),
        excerpt(bridge, "static IOLock *bb_lock;", "#define BB_TRACE_BUDGET"),
        excerpt(bridge, "#define BB_TRACE_BUDGET", "/* The sahara device side"),
        (IOKIT / "AnnibaleBasebandWds.inc").read_text(),
        excerpt(bridge, "/* ------------------------------------------------------------------ the modem side",
                "/* ------------------------------------------------------------------ asynchronous completions"),
        bridge[bridge.index("int\nannibale_bb_sahara_status"):],
        KERNEL_CASES))
    src, exe = Path(tmp) / "core.c", Path(tmp) / "core"
    src.write_text(CORE)
    runs = [(["cc", *extra, f"-std={std}", *FLAGS, "-I", str(dev), str(src), "-o", str(exe)], exe)
            for std, extra in (("c11", []), ("c++17", ["-x", "c++"]))]
    wsrc, wexe = Path(tmp) / "worker.cpp", Path(tmp) / "worker"
    wsrc.write_text(kernel)
    runs.append((["c++", "-std=c++17", *FLAGS, "-Wno-unused-variable", "-Wno-unused-const-variable",
                  "-I", str(dev), "-I", str(SYS), str(wsrc), "-o", str(wexe)], wexe))
    for cmd, binary in runs:
        subprocess.run(cmd, check=True)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        if not quiet:
            sys.stdout.write(result.stdout)
            sys.stderr.write(result.stderr)
        if result.returncode != 0:
            return False
    return True


def main():
    # the bridge source with its policy include in place; the mutations below named AnnibaleBaseband.cpp apply to both
    bridge = (IOKIT / "AnnibaleBaseband.cpp").read_text().replace(
        '#include "AnnibaleBasebandPolicy.inc"\n', (IOKIT / "AnnibaleBasebandPolicy.inc").read_text())
    bridge = bridge.replace(
        '#include "AnnibaleBasebandPds.inc"\n', (IOKIT / "AnnibaleBasebandPds.inc").read_text())
    bridge = bridge.replace('#include "AnnibaleBasebandRadio.inc"\n', (IOKIT / "AnnibaleBasebandRadio.inc").read_text())
    with tempfile.TemporaryDirectory() as tmp:
        if not build(tmp, DEV, bridge):
            sys.exit("bb shared port: FAILED")
        if "--mutations" in sys.argv:
            mutated = Path(tmp) / "dev"
            mutated.mkdir()
            for name, old, new in MUTATIONS:
                for header in DEV.glob("annibale_bb_*.h"):
                    (mutated / header.name).write_text(header.read_text())
                text = (mutated / name).read_text() if name.endswith(".h") else bridge
                assert text.count(old) == 1, f"{name}: mutation target not found once: {old!r}"
                if name.endswith(".h"):
                    (mutated / name).write_text(text.replace(old, new))
                    ok = build(tmp, mutated, bridge, quiet=True)
                else:
                    ok = build(tmp, DEV, text.replace(old, new), quiet=True)
                assert not ok, f"mutation not rejected: {name}: {old!r}"
            print(f"bb shared port: all {len(MUTATIONS)} mutations rejected")
    return 0


if __name__ == "__main__":
    sys.exit(main())
