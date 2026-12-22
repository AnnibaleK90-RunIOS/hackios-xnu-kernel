#!/usr/bin/env python3
"""Host ASan+UBSan tests for annibale_adsp_ipcrtr.inc, annibale_sensors_scan.inc, and annibale_sensors_ssc.inc."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INTENTS_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_adsp_intents.inc"
IPCRTR_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_adsp_ipcrtr.inc"
SCAN_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors_scan.inc"
SSC_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors_ssc.inc"
SENSORS_H = ROOT / "xnu/files/bsd/sys/annibale_sensors.h"
SENSORS_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors.c"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GLINK_INTENT        5u
#define GLINK_RX_INTENT_REQ 7u
#define GLINK_TX_DATA       9u
#define GLINK_TX_DATA_CONT  12u
#define Z_WAITOK            0
#define Z_ZERO              1
#define kalloc_type(T, fl)  ((T *)calloc(1, sizeof(T)))
#define kfree_type(T, p)    free(p)
#define bzero(p, n)         memset((p), 0, (n))
#ifndef __unused
#define __unused            __attribute__((unused))
#endif

static void *kalloc_data(size_t n, int flags) { (void)flags; return malloc(n); }
static void kfree_data(void *p, size_t n) { (void)n; free(p); }
static uint64_t clock_ticks = 12345678ULL;
static uint64_t mach_absolute_time(void) { return clock_ticks; }

typedef int lck_mtx_t;
static lck_mtx_t sensors_lck;
static void lck_mtx_lock(lck_mtx_t *l) { (void)l; }
static void lck_mtx_unlock(lck_mtx_t *l) { (void)l; }
static void say(const char *fmt, ...) { (void)fmt; }

__SENSORS_H__
_Static_assert(sizeof(struct annibale_sensor_sample) == 32, "original ALS/prox sample ABI");
_Static_assert(sizeof(struct annibale_sensors_state) == 64, "original state ABI");
_Static_assert(sizeof(struct annibale_accel_snapshot_v1) == 32, "accelerometer snapshot ABI");
_Static_assert(sizeof(struct annibale_motion_snapshot_v2) == 48, "timed snapshot ABI");
_Static_assert(ANNIBALE_SENSORS_GET_ACCEL_V2 != ANNIBALE_SENSORS_GET_ACCEL_V1, "distinct ioctl");
static struct annibale_sensors_state sensor_state;

/* ---- annibale_qrtr mock for annibale_sensors_ssc.inc ---- */
struct annibale_qrtr_port { int id; };
typedef void (*annibale_qrtr_receive_t)(void *, uint32_t, uint32_t, const void *, size_t);
typedef void (*annibale_qrtr_server_t)(void *, bool, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
struct annibale_qrtr_ops {
    struct annibale_qrtr_port *(*open)(annibale_qrtr_receive_t, annibale_qrtr_server_t, void *);
    int (*send)(struct annibale_qrtr_port *, uint32_t, uint32_t, const void *, size_t);
    int (*lookup)(struct annibale_qrtr_port *, uint32_t, uint32_t, uint32_t);
    void (*close)(struct annibale_qrtr_port *);
};

static struct annibale_qrtr_port g_mock_port = { 1 };
static uint32_t g_qrtr_tx_count = 0;
static uint8_t g_qrtr_tx_pkts[32][256];
static size_t g_qrtr_tx_lens[32];
static uint32_t g_qrtr_tx_nodes[32], g_qrtr_tx_ports[32];
static uint32_t g_qrtr_lookup_svc = 0, g_qrtr_fresh_calls = 0;
void annibale_qrtr_fresh(void) { g_qrtr_fresh_calls++; }

static struct annibale_qrtr_port *mock_open(annibale_qrtr_receive_t rx, annibale_qrtr_server_t srv, void *ctx) {
    (void)rx; (void)srv; (void)ctx;
    return &g_mock_port;
}
static unsigned send_attempts, fail_attempt;
static int send_failure;
static void (*on_send_failure)(void);

static int mock_send(struct annibale_qrtr_port *p, uint32_t node, uint32_t port, const void *data, size_t len) {
    (void)p;
    if (++send_attempts == fail_attempt) {
        if (on_send_failure) {
            on_send_failure();
        }
        return send_failure;
    }
    assert(g_qrtr_tx_count < 32 && len <= 256);
    memcpy(g_qrtr_tx_pkts[g_qrtr_tx_count], data, len);
    g_qrtr_tx_lens[g_qrtr_tx_count] = len;
    g_qrtr_tx_nodes[g_qrtr_tx_count] = node;
    g_qrtr_tx_ports[g_qrtr_tx_count] = port;
    g_qrtr_tx_count++;
    return 0;
}
static int mock_lookup(struct annibale_qrtr_port *p, uint32_t svc, uint32_t ver, uint32_t inst) {
    (void)p; (void)ver; (void)inst;
    g_qrtr_lookup_svc = svc;
    return 0;
}
static void mock_close(struct annibale_qrtr_port *p) { (void)p; }
static const struct annibale_qrtr_ops annibale_qrtr = { mock_open, mock_send, mock_lookup, mock_close };

/* ---- annibale_adsp_intents.inc + annibale_adsp_ipcrtr.inc mocks ---- */
static lck_mtx_t glink_intent_lock;
struct glink_remote_intent {
    struct glink_remote_intent *next;
    uint32_t id, size;
    bool free;
};
struct glink_intent_pool {
    struct glink_remote_intent *head;
};
static bool adsp_hw_up = true;
static uint32_t glink_our_q = 0x1000u;
static uint32_t glink_our_q_size = 0x4000u;
static uint32_t glink_tx_write_pos = 0;
static uint32_t g_open_calls = 0, g_poll_rx_calls = 0, g_intent_req_calls = 0;
static uint32_t g_intent_sizes[16], g_intent_count = 0;
static uint8_t g_last_tx[256];
static uint32_t g_last_tx_len = 0;
static bool g_q_write_ok = true;

static bool glink_q_write(uint32_t q_off, uint32_t q_sz, uint32_t *write_at, const void *buf, uint32_t len) {
    (void)q_off; (void)q_sz; (void)write_at;
    if (!g_q_write_ok) return false;
    if (len == 16) {
        const uint32_t *w = (const uint32_t *)buf;
        if ((w[0] & 0xffffu) == GLINK_INTENT && g_intent_count < 16) g_intent_sizes[g_intent_count++] = w[2];
    }
    if (len <= sizeof(g_last_tx)) { memcpy(g_last_tx, buf, len); g_last_tx_len = len; }
    return true;
}
static void glink_send_cmd2(uint16_t cmd, uint16_t p1, uint32_t p2) {
    (void)p1; (void)p2;
    if (cmd == GLINK_RX_INTENT_REQ) g_intent_req_calls++;
}
static void glink_send_open(uint16_t cid, const char *name) {
    assert(cid == 4u && strcmp(name, "IPCRTR") == 0);
    g_open_calls++;
}
static uint64_t now_us(void) { return 0; }
static void sleep_us(uint32_t us) { (void)us; }
static void glink_poll_rx(void) { g_poll_rx_calls++; }
static uint8_t g_smem[0x4000];
static bool smem_peek(uint32_t off, void *dst, uint32_t len) {
    assert(off + len <= sizeof(g_smem));
    memcpy(dst, g_smem + off, len);
    return true;
}
void annibale_qrtr_attach_node(uint32_t peer_node, int (*send)(const void *, uint32_t)) {
    (void)peer_node; (void)send;
}
void annibale_qrtr_input(const void *data, uint32_t length) { (void)data; (void)length; }

__INTENTS_INC__
__IPCRTR_INC__
__SCAN_FORBIDDEN__
__ENV_CHANNELS__
static uintptr_t tlmm_base;
static int hw_i2c_mode;
static bool hw_refused, front_online, back_online;
static bool front_ok, back_ok;
#define TLMM_GPIO_IN_OUT(pin) (pin)
#define rd(addr) ((void)(addr), 1u)
#define sns_bring_up(...) false
#define sns_read_regs(sda, scl, addr, reg16, reg, raw, len) env_read_regs(addr, raw, len)
static bool env_read_regs(unsigned addr, uint8_t *raw, size_t len) {
    memset(raw, 0, len);
    if (addr == ANNIBALE_GLS6151_I2C_ADDR) {
        assert(len == 6);
        raw[0] = 7;
        raw[2] = 64;
        return front_ok;
    }
    assert(addr == ANNIBALE_STK6A2X_I2C_ADDR && len == 2);
    raw[1] = 100;
    return back_ok;
}
__ENV_POLL__
struct sysctl_oid;
struct sysctl_req { int *newptr; };
static int sysctl_io_number(struct sysctl_req *req, int old, size_t size, int *out, void *changed) {
    (void)changed;
    assert(size == sizeof(int));
    *out = req->newptr ? *req->newptr : old;
    return 0;
}
__SYSCTL_ALS__
static uint32_t gyro_diag_enabled;
static uint32_t mag_diag_enabled;
__SSC_INC__

static void replace_service_during_send(void)
{
    ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1, 0, 5, 20);
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1, 0, 5, 20);
}

static uint32_t accel_diag_enabled;
static int mock_euid;
static int kauth_cred_get(void) { return mock_euid; }
static int suser(int uid, void *ignored) { (void)ignored; return uid != 0 ? EPERM : 0; }
static int annibale_spu_set_virtual_id(uint64_t value) { (void)value; return 0; }
static int annibale_spu_post_event(uint64_t registry_id, const void *data, uint32_t length)
{
    (void)registry_id; (void)data; (void)length;
    return 0;
}

static int accel_ioctl(unsigned long cmd, void *data)
{
    switch (cmd) {
__ACCEL_IOCTL_CASE__
    default: return ENOTTY;
    }
}

static size_t build_qmi_ind(uint8_t *out, const uint8_t *pb, size_t pb_len) {
    uint16_t txn = 1, msg = QMI_SNS_CLIENT_REPORT_IND;
    uint16_t tlv2_len = (uint16_t)(2u + pb_len);
    uint16_t body_len = (uint16_t)(3u + tlv2_len);
    uint16_t plen16 = (uint16_t)pb_len;
    out[0] = QMI_HDR_TYPE_IND;
    memcpy(out + 1, &txn, 2);
    memcpy(out + 3, &msg, 2);
    memcpy(out + 5, &body_len, 2);
    out[7] = 0x02u;
    memcpy(out + 8, &tlv2_len, 2);
    memcpy(out + 10, &plen16, 2);
    memcpy(out + 12, pb, pb_len);
    return 12u + pb_len;
}

static size_t build_event_msg(uint8_t *out, size_t cap, uint64_t lo, uint64_t hi,
                              uint32_t msg_id, const uint8_t *ep, size_t ep_len) {
    uint8_t suid_b[24], ev_b[160];
    struct pb_writer sw = { suid_b, sizeof(suid_b), 0, false };
    pb_put_fixed64(&sw, 1u, lo);
    pb_put_fixed64(&sw, 2u, hi);
    struct pb_writer ew = { ev_b, sizeof(ev_b), 0, false };
    pb_put_fixed32(&ew, 1u, msg_id);
    pb_put_fixed64(&ew, 2u, 999999ULL);
    pb_put_len_delim(&ew, 3u, ep, ep_len);
    struct pb_writer mw = { out, cap, 0, false };
    pb_put_len_delim(&mw, 1u, suid_b, sw.pos);
    pb_put_len_delim(&mw, 2u, ev_b, ew.pos);
    assert(!sw.overflow && !ew.overflow && !mw.overflow);
    return mw.pos;
}

int main(void) {
    /* 1. ADSP IPCRTR node 5 + bidirectional open + DTB intents */
    assert(QRTR_NODE_ADSP == 5u);
    adsp_ipcrtr_reset();
    adsp_ipcrtr_request_open();
    adsp_ipcrtr_their_cid = 9u;
    adsp_ipcrtr_our_ack = true;
    assert(adsp_ipcrtr_note_ready() && !adsp_ipcrtr_note_ready());
    assert(g_intent_count == 10u && g_intent_sizes[0] == 0x800u && g_intent_sizes[9] == 0x4400u);

    /* 2. TX framing & error paths (non-blocking intent path: never re-enters glink_poll_rx) */
    (void)glink_take_their_intent;
    uint8_t payload[20];
    for (uint32_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(0xa0u + i);
    g_poll_rx_calls = 0; g_intent_req_calls = 0;
    assert(adsp_qrtr_send(payload, 20u) == EAGAIN);
    assert(g_intent_req_calls == 1u && g_poll_rx_calls == 0u);
    glink_add_their_intent(&adsp_ipcrtr_intents, 77u, 256u);
    assert(adsp_qrtr_send(payload, sizeof(payload)) == 0 && g_last_tx_len == 36u && g_poll_rx_calls == 0u);
    assert(adsp_qrtr_send(payload, glink_our_q_size) == EMSGSIZE);
    /* Intent 77 is now busy -> next send returns EAGAIN without calling glink_poll_rx() */
    assert(adsp_qrtr_send(payload, 20u) == EAGAIN && g_intent_req_calls == 2u && g_poll_rx_calls == 0u);
    /* Complete intent 77 with reuse=true -> EIO on glink_q_write returns intent to free */
    glink_complete_their_intent(&adsp_ipcrtr_intents, 77u, true);
    g_q_write_ok = false; assert(adsp_qrtr_send(payload, 20u) == EIO && g_poll_rx_calls == 0u); g_q_write_ok = true;
    assert(adsp_qrtr_send(payload, 20u) == 0 && g_poll_rx_calls == 0u);
    glink_complete_their_intent(&adsp_ipcrtr_intents, 77u, false);

    /* 3. Fragmented RX reassembly across ring wrap + oversize recovery */
    uint8_t expect[120];
    for (uint32_t i = 0; i < sizeof(expect); i++) expect[i] = (uint8_t)(i * 3u + 7u);
    uint32_t q_sz = sizeof(g_smem), r0 = q_sz - 32u;
    for (uint32_t i = 0; i < 64u; i++) g_smem[(r0 + 16u + i) % q_sz] = expect[i];
    uint8_t *out_buf = NULL; uint32_t out_len = 0;
    adsp_ipcrtr_rx_chunk(GLINK_TX_DATA, 9u, 0u, q_sz, r0, 64u, 56u, &out_buf, &out_len);
    assert(out_buf == NULL);
    for (uint32_t i = 0; i < 56u; i++) g_smem[(128u + 16u + i) % q_sz] = expect[64u + i];
    adsp_ipcrtr_rx_chunk(GLINK_TX_DATA_CONT, 9u, 0u, q_sz, 128u, 56u, 0u, &out_buf, &out_len);
    assert(out_buf != NULL && out_len == 120u && memcmp(out_buf, expect, 120u) == 0);
    free(out_buf); out_buf = NULL; out_len = 0;
    adsp_ipcrtr_rx_chunk(GLINK_TX_DATA, 9u, 0u, q_sz, 0u, 100u, ADSP_IPCRTR_REASM_MAX, &out_buf, &out_len);
    adsp_ipcrtr_rx_chunk(GLINK_TX_DATA_CONT, 9u, 0u, q_sz, 0u, 100u, 0u, &out_buf, &out_len);
    assert(out_buf == NULL);

    /* 4. XPU reserved + connectivity pin hard-deny guard */
    const uint32_t blocked[] = { 16, 17, 18, 19, 36, 37, 38, 39, 48, 49, 50, 51, 74 };
    for (size_t i = 0; i < sizeof(blocked) / sizeof(blocked[0]); i++) assert(scan_pin_forbidden(blocked[i]));
    const uint32_t allowed[] = { 8, 9, 12, 13, 20, 21, 70, 71, 72, 73, 76, 77, 80, 81, 82, 83, 206, 207 };
    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); i++) assert(!scan_pin_forbidden(allowed[i]));

    /* 5. Integer-only IEEE-754 float32 -> u32 */
    assert(ssc_f32_bits_to_u32(0x00000000u, 100000u) == 0u);      /* 0.0 */
    assert(ssc_f32_bits_to_u32(0xc0a00000u, 100000u) == 0u);      /* -5.0 */
    assert(ssc_f32_bits_to_u32(0x3f000000u, 100000u) == 0u);      /* 0.5 */
    assert(ssc_f32_bits_to_u32(0x3f800000u, 100000u) == 1u);      /* 1.0 */
    assert(ssc_f32_bits_to_u32(0x43af2000u, 100000u) == 350u);    /* 350.25 */
    assert(ssc_f32_bits_to_u32(0x7f800000u, 100000u) == 100000u); /* +Inf */
    assert(ssc_f32_bits_to_u32(0x7fc00000u, 100000u) == 0u);      /* NaN */

    _Static_assert(sizeof(struct annibale_environment_snapshot_v1) == 48, "environment snapshot ABI");
    _Static_assert(sizeof(struct annibale_environment_snapshot_v2) == 144, "environment v2 ABI");
    _Static_assert(sizeof(struct annibale_environment_edge_v1) == 16, "environment edge ABI");
    struct annibale_environment_snapshot_v1 env = {0};
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == 0 && env.prox_received_at == 0);
    struct annibale_environment_snapshot_v2 env2 = {0};
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V2, &env2) == 0);
    assert(env2.front.als_received_at == 0 && env2.front.prox_received_at == 0);
    assert(env2.valid == 0 && env2.edge_count == 0 && env2.back_received_at == 0);
    struct annibale_sensors_state cal = { .prox_near_thresh = 1041 };
    assert(accel_ioctl(ANNIBALE_SENSORS_CALIBRATE, &cal) == 0);
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == 0 && env.prox_received_at == 0);

    /* 6. QMI SNS_CLIENT discovery -> deferred send in sensors_ssc_tick() (zero send inside QRTR callbacks) */
    sensors_ssc_init();
    assert(g_qrtr_lookup_svc == QMI_SVC_SNS_CLIENT && g_qrtr_fresh_calls == 1u && g_qrtr_tx_count == 0u);
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
    assert(g_qrtr_tx_count == 0u); /* no QRTR send inside qrtr_calling callback */
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == 4u && g_qrtr_tx_nodes[0] == 5u && g_qrtr_tx_ports[0] == 18u);

    /* Deliver SUID_EVENT for ambient_light and proximity */
    const uint64_t als_lo = 0x1122334455667788ULL, als_hi = 0x99aabbccddeeff00ULL;
    const uint64_t prox_lo = 0x0102030405060708ULL, prox_hi = 0x090a0b0c0d0e0f10ULL;
    uint8_t ep[80], pb[220], qmi[256];
    {
        uint8_t sb[24]; struct pb_writer sw = { sb, sizeof(sb), 0, false };
        pb_put_fixed64(&sw, 1u, als_lo); pb_put_fixed64(&sw, 2u, als_hi);
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, "ambient_light", 13u);
        pb_put_len_delim(&ew, 2u, sb, sw.pos);
        size_t plen = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH, SNS_SUID_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(ssc_als_suid.valid && ssc_als_suid.low == als_lo && ssc_als_suid.high == als_hi);
        assert(g_qrtr_tx_count == 4u); /* deferred until tick */
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == 5u);
    }
    {
        uint8_t sb[24]; struct pb_writer sw = { sb, sizeof(sb), 0, false };
        pb_put_fixed64(&sw, 1u, prox_lo); pb_put_fixed64(&sw, 2u, prox_hi);
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, "proximity", 9u);
        pb_put_len_delim(&ew, 2u, sb, sw.pos);
        size_t plen = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH, SNS_SUID_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(ssc_prox_suid.valid && ssc_prox_suid.low == prox_lo && g_qrtr_tx_count == 5u);
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == 6u);
    }

    /* Deliver ambient_light SNS_STD_SENSOR_EVENT (packed float32: 350.25f, 1401.0f) */
    {
        uint32_t vals[2] = { 0x43af2000u, 0x44af2000u };
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, vals, sizeof(vals));
        pb_put_tag(&ew, 2u, 0u); pb_put_varint(&ew, 3u);
        size_t plen = build_event_msg(pb, sizeof(pb), als_lo, als_hi, SNS_STD_SENSOR_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(sensor_state.sample.als_lux == 350u && sensor_state.sample.clear_raw == 1401u);
        assert((sensor_state.sample.source_flags & ANNIBALE_SENSOR_SRC_ADSP_SSC) != 0);
    }

    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == clock_ticks && env.prox_received_at == 0);
    uint64_t als_time = clock_ticks++;
    /* Deliver proximity SNS_PROXIMITY_EVENT (NEAR=1, raw_adc=1200 -> FAR=0) */
    {
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_tag(&ew, 1u, 0u); pb_put_varint(&ew, 1u);
        pb_put_tag(&ew, 2u, 0u); pb_put_varint(&ew, 1200u);
        pb_put_tag(&ew, 3u, 0u); pb_put_varint(&ew, 3u);
        size_t plen = build_event_msg(pb, sizeof(pb), prox_lo, prox_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        uint32_t previous_raw = sensor_state.sample.prox_raw;
        ssc_qrtr_rx(NULL, 5u, 19u, qmi, qlen);
        assert(sensor_state.sample.prox_raw == previous_raw);
        plen = build_event_msg(pb, sizeof(pb), als_lo, als_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew.pos);
        qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(sensor_state.sample.prox_raw == previous_raw);
        plen = build_event_msg(pb, sizeof(pb), prox_lo, prox_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew.pos);
        qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(sensor_state.sample.prox_near == 1u && sensor_state.sample.prox_distance_mm == 0u && sensor_state.sample.prox_raw == 1200u);

        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
        assert(env.als_received_at == als_time && env.prox_received_at == clock_ticks);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V2, &env2) == 0);
        assert((env2.valid & ANNIBALE_ENV_VALID_FRONT_ALS) != 0);
        assert(env2.edge_count == 1 && env2.edges[0].near == 1 && env2.edges[0].sequence == 0);
        uint64_t near_time = clock_ticks++;
        struct pb_writer ew2 = { ep, sizeof(ep), 0, false };
        pb_put_tag(&ew2, 1u, 0u); pb_put_varint(&ew2, 0u);
        pb_put_tag(&ew2, 3u, 0u); pb_put_varint(&ew2, 3u);
        plen = build_event_msg(pb, sizeof(pb), prox_lo, prox_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew2.pos);
        qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(sensor_state.sample.prox_near == 1u && sensor_state.sample.prox_raw == 1200u);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
        assert(env.prox_received_at == near_time);
        pb_put_tag(&ew2, 2u, 0u); pb_put_varint(&ew2, 0u);
        plen = build_event_msg(pb, sizeof(pb), prox_lo, prox_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew2.pos);
        qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(sensor_state.sample.prox_near == 0u && sensor_state.sample.prox_distance_mm == 50u && sensor_state.sample.prox_raw == 0u);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V2, &env2) == 0);
        assert(env2.edge_count == 2 && env2.edges[0].near == 1 && env2.edges[1].near == 0);
        assert(env2.edges[1].sequence == 1 && env2.edges[1].received_at == clock_ticks);
    }

    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == als_time && env.prox_received_at == clock_ticks && env.sample.prox_raw == 0);
    /* A missing type/status or an unknown near/far value does not advance the snapshot. */
    {
        uint64_t previous = prox_received_at;
        clock_ticks++;
        for (unsigned variant = 0; variant < 3; variant++) {
            struct pb_writer ew = { ep, sizeof(ep), 0, false };
            if (variant != 0) {
                pb_put_tag(&ew, 1, 0);
                pb_put_varint(&ew, variant == 2 ? 2u : 1u);
            }
            pb_put_tag(&ew, 2, 0);
            pb_put_varint(&ew, 470);
            if (variant != 1) {
                pb_put_tag(&ew, 3, 0);
                pb_put_varint(&ew, 3);
            }
            size_t len = build_event_msg(pb, sizeof(pb), prox_lo, prox_hi, SNS_PROXIMITY_MSGID_EVENT, ep, ew.pos);
            size_t qlen = build_qmi_ind(qmi, pb, len);
            ssc_qrtr_rx(NULL, 5, 18, qmi, qlen);
            assert(prox_received_at == previous && sensor_state.sample.prox_raw == 0);
        }
    }
    /* Verify QMI_SNS_CLIENT_REPORT_IND is 0x0021 and client_proc_type=1 (APSS) */
    assert(QMI_SNS_CLIENT_REPORT_IND == 0x0021u && QMI_SNS_CLIENT_JUMBO_IND == 0x0022u);
    assert(g_qrtr_tx_lens[0] >= 12u);
    {
        uint8_t want_susp[6] = { 0x1au, 0x04u, 0x08u, 0x01u, 0x10u, 0x00u };
        bool found_susp = false;
        for (size_t i = 0; i + sizeof(want_susp) <= g_qrtr_tx_lens[0]; i++) {
            if (memcmp(g_qrtr_tx_pkts[0] + i, want_susp, sizeof(want_susp)) == 0) found_susp = true;
        }
        assert(found_susp);
    }

    /* 7. accel: integer float -> milli, SUID events routed by source SUID, SNS_STD_SENSOR_CONFIG
     * subscription after the SUID sensor reports accel, samples, and a fresh start after SSC restart. */
    assert(ssc_f32_bits_to_milli(0x411ce80au) == 9806 && ssc_f32_bits_to_milli(0xc11ce80au) == -9806);
    assert(ssc_f32_bits_to_milli(0x3f000000u) == 500 && ssc_f32_bits_to_milli(0u) == 0);
    assert(ssc_f32_bits_to_milli(0x501502f9u) == INT32_MAX && ssc_f32_bits_to_milli(0xd01502f9u) == -INT32_MAX);
    assert(ssc_f32_bits_to_milli(0x7fc00000u) == 0);
    const uint64_t acc_lo = 0x2122232425262728ULL, acc_hi = 0x3132333435363738ULL;
    {
        /* msg 768 from the ambient_light SUID is its physical config event, never a SUID answer. */
        uint8_t sb[24]; struct pb_writer sw = { sb, sizeof(sb), 0, false };
        pb_put_fixed64(&sw, 1u, acc_lo); pb_put_fixed64(&sw, 2u, acc_hi);
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, "accel", 5u);
        pb_put_len_delim(&ew, 2u, sb, sw.pos);
        uint32_t cfg_before = ssc_cfg_logs;
        size_t plen = build_event_msg(pb, sizeof(pb), als_lo, als_hi, SNS_STD_SENSOR_MSGID_PHYS_CFG, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(!ssc_accel.suid.valid && ssc_cfg_logs == cfg_before + 1u);
        /* The SUID sensor's own update for "accel" (register_updates) starts the stream. */
        plen = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH, SNS_SUID_MSGID_EVENT, ep, ew.pos);
        qlen = build_qmi_ind(qmi, pb, plen);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(ssc_accel.suid.valid && ssc_accel.suid.low == acc_lo && ssc_accel.suid.high == acc_hi);
        uint32_t tx_before = g_qrtr_tx_count;
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == tx_before + 1u);
        const uint8_t want_msgid[5] = { 0x15u, 0x01u, 0x02u, 0x00u, 0x00u };       /* msg_id 513 */
        const uint8_t want_rate[5] = { 0x0du, 0x00u, 0x00u, 0xa0u, 0x40u };        /* sample_rate 5.0 */
        bool has_id = false, has_rate = false;
        for (size_t i = 0; i + 5u <= g_qrtr_tx_lens[tx_before]; i++) {
            has_id |= memcmp(g_qrtr_tx_pkts[tx_before] + i, want_msgid, 5u) == 0;
            has_rate |= memcmp(g_qrtr_tx_pkts[tx_before] + i, want_rate, 5u) == 0;
        }
        assert(has_id && has_rate);
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == tx_before + 1u); /* subscribed once */
    }
    {
        struct annibale_accel_snapshot_v1 before = {0}, after = {0};
        assert(ssc_motion_snapshot(&ssc_accel, &before, false) == EAGAIN);
        uint32_t vals[3] = { 0u, 0xc11ce80au, 0x3f000000u };
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, vals, sizeof(vals));
        pb_put_tag(&ew, 2u, 0u); pb_put_varint(&ew, 3u);
        size_t plen = build_event_msg(pb, sizeof(pb), acc_lo, acc_hi, SNS_STD_SENSOR_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, plen);
        uint32_t lux_before = sensor_state.sample.als_lux;
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(ssc_accel.sample.sequence == 1u && ssc_accel.sample.sensor_xyz_milli[0] == 0 && ssc_accel.sample.sensor_xyz_milli[1] == -9806 && ssc_accel.sample.sensor_xyz_milli[2] == 500);
        assert(sensor_state.sample.als_lux == lux_before);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ACCEL_V1, &before) == ENOTTY);
        accel_diag_enabled = 2;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ACCEL_V1, &before) == ENOTTY);
        accel_diag_enabled = 1;
        mock_euid = 501;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ACCEL_V1, &before) == EPERM);
        assert(before.sequence == 0);
        mock_euid = 0;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ACCEL_V1, &before) == 0);
        struct annibale_motion_snapshot_v2 timed_acc;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ACCEL_V2, &timed_acc) == 0);
        assert(!memcmp(&timed_acc.sample, &before, sizeof(before)) &&
               timed_acc.flags == ANNIBALE_MOTION_HAS_SSC_TICKS && timed_acc.ssc_ticks == 999999);
        assert(before.sequence == 1 && before.received_at == mach_absolute_time() && before.ssc_status == 3);
        const uint32_t nan_xyz[3] = { 0x7fc00000u, 0u, 0u };
        const uint32_t inf_xyz[3] = { 0u, 0xff800000u, 0u };
        ssc_handle_motion_sample(&ssc_accel, &ssc_accel.suid, nan_xyz, 3u, 1u, NULL);
        ssc_handle_motion_sample(&ssc_accel, &ssc_accel.suid, inf_xyz, 3u, 1u, NULL);
        assert(ssc_accel.sample.sequence == 1);
        assert(before.sensor_xyz_milli[0] == 0 && before.sensor_xyz_milli[1] == -9806 && before.sensor_xyz_milli[2] == 500);
        assert(ssc_motion_snapshot(&ssc_accel, &after, false) == 0 && memcmp(&before, &after, sizeof(before)) == 0);
    }
    {
        const uint64_t mag_lo = 0x4142434445464748ULL, mag_hi = 0x5152535455565758ULL;
        uint8_t sb[24]; struct pb_writer sw = { sb, sizeof(sb), 0, false };
        pb_put_fixed64(&sw, 1u, mag_lo); pb_put_fixed64(&sw, 2u, mag_hi);
        struct pb_writer ew = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&ew, 1u, "mag", 3u);
        pb_put_len_delim(&ew, 2u, sb, sw.pos);
        uint32_t tx_before = g_qrtr_tx_count;
        mag_diag_enabled = 1;
        size_t plen = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH,
            SNS_SUID_MSGID_EVENT, ep, ew.pos);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, build_qmi_ind(qmi, pb, plen));
        assert(ssc_mag.suid.valid && ssc_mag.suid.low == mag_lo && ssc_mag.suid.high == mag_hi);
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == tx_before + 1u);
        uint32_t vals[3] = { 0x41200000u, 0xc1200000u, 0x00000000u };
        struct pb_writer sample_writer = { ep, sizeof(ep), 0, false };
        pb_put_len_delim(&sample_writer, 1u, vals, sizeof(vals));
        pb_put_tag(&sample_writer, 2u, 0u); pb_put_varint(&sample_writer, 3u);
        plen = build_event_msg(pb, sizeof(pb), mag_lo, mag_hi, SNS_STD_SENSOR_MSGID_EVENT,
            ep, sample_writer.pos);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, build_qmi_ind(qmi, pb, plen));
        assert(ssc_mag.sample.sequence == 1u && ssc_mag.sample.sensor_xyz_milli[0] == 10000 &&
            ssc_mag.sample.sensor_xyz_milli[1] == -10000 && ssc_mag.sample.sensor_xyz_milli[2] == 0);
        mag_diag_enabled = 1;
        struct annibale_motion_snapshot_v2 mag_snapshot;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_MAG_V2, &mag_snapshot) == 0);
        assert(mag_snapshot.sample.sequence == 1u);
        mag_diag_enabled = 0;
    }
    {
        ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 19u);
        assert(ssc_srv_up && ssc_als_suid.valid && ssc_prox_suid.valid && ssc_accel.suid.valid);
        clock_ticks++;
        int injected_lux = 220;
        struct sysctl_req request = { .newptr = &injected_lux };
        assert(sysctl_als_lux(NULL, NULL, 0, &request) == 0);
        /* SSC restart: SUIDs are dropped, the next arrival looks everything up again. */
        ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
        assert(!ssc_als_suid.valid && !ssc_prox_suid.valid && !ssc_accel.suid.valid);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
        assert(env.als_received_at == clock_ticks && env.prox_received_at == 0 && env.sample.als_lux == 220);
        struct annibale_accel_snapshot_v1 snap = {0};
        assert(ssc_motion_snapshot(&ssc_accel, &snap, false) == EAGAIN && snap.sequence == 0);
        ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
        uint32_t tx_before = g_qrtr_tx_count;
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == tx_before + 4u);
        struct ssc_suid accel = { .low = acc_lo, .high = acc_hi, .valid = true };
        uint32_t xyz[3] = { 0x3f000000u, 0u, 0xc11ce80au };
        ssc_handle_motion_sample(&ssc_accel, &accel, xyz, 3u, 3u, NULL);
        assert(ssc_motion_snapshot(&ssc_accel, &snap, false) == EAGAIN && ssc_accel.sample.sequence == 1);
        ssc_accel.suid = accel;
        assert(ssc_motion_snapshot(&ssc_accel, &snap, false) == EAGAIN);
        ssc_handle_motion_sample(&ssc_accel, &accel, xyz, 3u, 3u, NULL);
        assert(ssc_motion_snapshot(&ssc_accel, &snap, false) == 0 && snap.sequence == 2);
        assert(snap.sensor_xyz_milli[0] == 500 && snap.sensor_xyz_milli[2] == -9806);
    }

    gyro_diag_enabled = 1;
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 19u);
    uint32_t gyro_lookup_start = g_qrtr_tx_count;
    fail_attempt = send_attempts + 5;
    send_failure = EAGAIN;
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == gyro_lookup_start + 4u);
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == gyro_lookup_start + 5u);

    const uint8_t want_gyro[] = {0x0a, 4, 'g', 'y', 'r', 'o', 0x10, 1};
    bool asked_gyro = false;
    unsigned last_lookup = g_qrtr_tx_count - 1;
    for (size_t i = 0; i + sizeof(want_gyro) <= g_qrtr_tx_lens[last_lookup]; i++) {
        asked_gyro |= memcmp(&g_qrtr_tx_pkts[last_lookup][i], want_gyro, sizeof(want_gyro)) == 0;
    }
    assert(asked_gyro);
    const uint64_t gyro_lo = 0x125u, gyro_hi = 0x569u;
    {
        uint8_t suid[24];
        struct pb_writer sw = {suid, sizeof(suid), 0, false};
        pb_put_fixed64(&sw, 1, gyro_lo);
        pb_put_fixed64(&sw, 2, gyro_hi);
        struct pb_writer ew = {ep, sizeof(ep), 0, false};
        pb_put_len_delim(&ew, 1, "gyro", 4);
        pb_put_len_delim(&ew, 2, suid, sw.pos);
        size_t len = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH,
            SNS_SUID_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, len);
        ssc_qrtr_rx(NULL, 5u, 19u, qmi, qlen);
        assert(ssc_gyro.suid.valid && ssc_gyro.suid.low == gyro_lo);
        assert(g_qrtr_tx_count == gyro_lookup_start + 5);
        fail_attempt = send_attempts + 1;
        send_failure = ENOMEM;
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == gyro_lookup_start + 5);
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == gyro_lookup_start + 6);
        const uint8_t cfg_id[] = {0x15, 1, 2, 0, 0};
        const uint8_t rate[] = {0x0d, 0, 0, 0xa0, 0x40};
        unsigned packet = g_qrtr_tx_count - 1;
        bool has_id = false, has_rate = false;
        for (size_t i = 0; i + 5 <= g_qrtr_tx_lens[packet]; i++) {
            has_id |= memcmp(&g_qrtr_tx_pkts[packet][i], cfg_id, sizeof(cfg_id)) == 0;
            has_rate |= memcmp(&g_qrtr_tx_pkts[packet][i], rate, sizeof(rate)) == 0;
        }
        assert(g_qrtr_tx_nodes[packet] == 5 && g_qrtr_tx_ports[packet] == 19 && has_id && has_rate);
        sensors_ssc_tick();
        assert(g_qrtr_tx_count == gyro_lookup_start + 6);
    }
    {
        annibale_motion_snapshot_v1 snap = {0};
        gyro_diag_enabled = 0;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == ENOTTY);
        gyro_diag_enabled = 1;
        mock_euid = 501;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == EPERM);
        mock_euid = 0;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == EAGAIN);
        uint32_t xyz[3] = {0x3f000000u, 0xbf800000u, 0};
        struct pb_writer ew = {ep, sizeof(ep), 0, false};
        pb_put_len_delim(&ew, 1, xyz, sizeof(xyz));
        pb_put_tag(&ew, 2, 0);
        pb_put_varint(&ew, 3);
        size_t len = build_event_msg(pb, sizeof(pb), gyro_lo, gyro_hi, SNS_STD_SENSOR_MSGID_EVENT, ep, ew.pos);
        size_t qlen = build_qmi_ind(qmi, pb, len);
        ssc_qrtr_rx(NULL, 5u, 18u, qmi, qlen);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == EAGAIN);
        ssc_qrtr_rx(NULL, 5u, 19u, qmi, qlen);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == 0);
        assert(snap.sequence == 1 && snap.received_at == mach_absolute_time() && snap.ssc_status == 3);
        assert(snap.sensor_xyz_milli[0] == 500 && snap.sensor_xyz_milli[1] == -1000 && snap.sensor_xyz_milli[2] == 0);
        assert(ssc_accel.sample.sequence == 2);
        struct annibale_motion_snapshot_v2 timed;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == 0);
        assert(!memcmp(&snap, &timed.sample, sizeof(snap)) && timed.ssc_ticks == 999999 &&
               timed.flags == ANNIBALE_MOTION_HAS_SSC_TICKS);
        uint32_t seq = snap.sequence;
        uint8_t timed_event[128];
        struct pb_writer outer = {pb, sizeof(pb), len, false};
        struct pb_writer inner = {timed_event, sizeof(timed_event), 0, false};
        pb_put_fixed32(&inner, 1, SNS_STD_SENSOR_MSGID_EVENT);
        pb_put_len_delim(&inner, 3, ep, ew.pos);
        size_t without_time = inner.pos;
        pb_put_fixed64(&inner, 2, 0);
        pb_put_len_delim(&outer, 2, timed_event, inner.pos);
        assert(!inner.overflow && !outer.overflow);
        qlen = build_qmi_ind(qmi, pb, outer.pos);
        ssc_qrtr_rx(NULL, 5, 19, qmi, qlen);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == 0);
        assert(timed.sample.sequence == seq + 2 && timed.ssc_ticks == 0 &&
               timed.flags == ANNIBALE_MOTION_HAS_SSC_TICKS);
        outer.pos = len;
        pb_put_len_delim(&outer, 2, timed_event, without_time);
        qlen = build_qmi_ind(qmi, pb, outer.pos);
        ssc_qrtr_rx(NULL, 5, 19, qmi, qlen);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == 0);
        assert(timed.sample.sequence == seq + 4 && timed.ssc_ticks == 0 && timed.flags == 0);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == 0 &&
               !memcmp(&snap, &timed.sample, sizeof(snap)));
        mock_euid = 501;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == EPERM);
        mock_euid = 0;
        gyro_diag_enabled = 0;
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == ENOTTY);
        gyro_diag_enabled = 1;
        ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1, 0, 5, 19);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V2, &timed) == EAGAIN);
        assert(accel_ioctl(ANNIBALE_SENSORS_GET_GYRO_V1, &snap) == EAGAIN);
    }

    /* Completion from the old service must not clear work for a new service at the same port. */
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1, 0, 5, 20);
    uint32_t delivered = g_qrtr_tx_count;
    fail_attempt = send_attempts + 1;
    send_failure = EMSGSIZE;
    on_send_failure = replace_service_during_send;
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == delivered);
    on_send_failure = NULL;
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == delivered + 5);
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == delivered + 5);

    /* A rejected local request does not keep the other lookups pending. */
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1, 0, 5, 21);
    delivered = g_qrtr_tx_count;
    fail_attempt = send_attempts + 2;
    send_failure = EMSGSIZE;
    sensors_ssc_tick();
    assert(g_qrtr_tx_count == delivered + 4);
    unsigned attempts_after_error = send_attempts;
    sensors_ssc_tick();
    assert(send_attempts == attempts_after_error);

    /* Polling with no front sample must not publish the last SSC or calibration values. */
    uint64_t prev_als = als_received_at, prev_prox = prox_received_at;
    hw_i2c_mode = 1;
    sensor_state.als_scale_milli = 1000;
    front_online = back_online = true;
    back_ok = true;
    clock_ticks++;
    poll_hardware_sensors();
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(sensor_state.back_als_lux > 0 && env.als_received_at == prev_als && env.prox_received_at == prev_prox);
    front_ok = true;
    poll_hardware_sensors();
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == clock_ticks && env.prox_received_at == clock_ticks);
    assert(env.sample.als_lux == 16 && env.sample.prox_raw == 7);

    struct annibale_sensor_sample injected = {.timestamp = 42, .als_lux = 40};
    clock_ticks++;
    assert(accel_ioctl(ANNIBALE_SENSORS_SET_STATE, &injected) == 0);
    assert(accel_ioctl(ANNIBALE_SENSORS_GET_ENVIRONMENT_V1, &env) == 0);
    assert(env.als_received_at == clock_ticks && env.prox_received_at == clock_ticks);
    assert(env.sample.timestamp == 42 && env.sample.als_lux == 40);
    /* Truncated / malformed QMI & protobuf fuzzing */
    uint8_t bad[16] = { QMI_HDR_TYPE_IND, 1, 0, 0x21, 0, 9, 0, 0x02, 6, 0, 4, 0, 0xff, 0xff, 0xff, 0xff };
    for (size_t n = 0; n <= sizeof(bad); n++) {
        ssc_qrtr_rx(NULL, 5u, 18u, bad, n);
    }

    printf("PASS: annibale_adsp_ipcrtr + sensors XPU guard + SNS_CLIENT SSC (ASan+UBSan)\n");
    return 0;
}
"""


def extract_scan_forbidden(text: str) -> str:
    start = text.index("static bool\nscan_pin_forbidden(")
    end = text.index("\nstatic void\nparse_scan_boot_arg(", start)
    return text[start:end]


def main() -> None:
    ssc_text = SSC_INC.read_text().replace("#include <sys/annibale_qrtr.h>", "")
    sensor_abi = SENSORS_H.read_text().replace("#include <sys/ioccom.h>", "#include <sys/ioctl.h>")
    sensor_c = SENSORS_C.read_text()
    begin = sensor_c.index("\tcase ANNIBALE_SENSORS_GET_ACCEL_V1:")
    end = sensor_c.index("\tdefault:", begin)
    env_begin = sensor_c.index("enum environment_channel {")
    env_state = sensor_c[env_begin:sensor_c.index("static int say(", env_begin)]
    code = (
        HARNESS.replace("__ENV_CHANNELS__", env_state).replace("__ENV_POLL__", sensor_c[sensor_c.index("static void\nupdate_proximity_from_raw_locked("):sensor_c.index("void\nannibale_sensors_report(")]).replace("__SYSCTL_ALS__", sensor_c[sensor_c.index("static int\nsysctl_als_lux("):sensor_c.index("static int\nsysctl_prox_near(")]).replace("__SENSORS_H__", sensor_abi).replace("__INTENTS_INC__", INTENTS_INC.read_text())
        .replace("__IPCRTR_INC__", IPCRTR_INC.read_text())
        .replace("__SCAN_FORBIDDEN__", extract_scan_forbidden(SCAN_INC.read_text()))
        .replace("__SSC_INC__", ssc_text)
        .replace("__ACCEL_IOCTL_CASE__", sensor_c[begin:end])
    )
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        src = td / "test_adsp_ipcrtr_ssc.c"
        exe = td / "test_adsp_ipcrtr_ssc"
        src.write_text(code)
        subprocess.run(
            [
                "clang",
                "-std=c11",
                "-O1",
                "-g",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer",
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
