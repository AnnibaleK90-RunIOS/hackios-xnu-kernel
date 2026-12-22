#!/usr/bin/env python3
"""Host test for the PDS service-6 route backed by the MPSS LOC service-16 endpoint."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"

SOURCE = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "annibale_bb_qmux.h"

static int native_pds;
static int loc_present = 1;
static uint64_t loc_generation = 0x101;
static uint32_t loc_port = 60;

static uint64_t find_server(void *ctx, uint32_t service, uint32_t *node, uint32_t *port) {
    (void)ctx;
    *node = 0;
    if (service == BBQ_SERVICE_PDS) {
        if (!native_pds) return 0;
        *port = 50;
        return 0x50;
    }
    if (service == BBQ_SERVICE_LOC) {
        if (!loc_present) return 0;
        *port = loc_port;
        return loc_generation;
    }
    return 0;
}

static uint8_t out[4096];

static uint32_t ctl_request(uint8_t *f, uint8_t id, const uint8_t *tlvs, uint32_t tlen) {
    uint32_t n = BBQ_HDR + BBQ_CTL_HDR + tlen;
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = 0; f[5] = 0;
    f[6] = 0; f[7] = 1; bbq_wr16(f + 8, id); bbq_wr16(f + 10, tlen);
    memcpy(f + 12, tlvs, tlen);
    return n;
}

static uint32_t get_client(uint8_t *f, uint8_t service) {
    uint8_t t[4] = { 0x01, 1, 0, service };
    return ctl_request(f, BBQ_CTL_GET_CLIENT_ID, t, sizeof(t));
}

static uint32_t qmi_request(uint8_t *f, uint8_t service, uint8_t cid, uint16_t msg) {
    uint32_t n = BBQ_HDR + BBQ_SDU_HDR + 4;
    f[0] = 1; bbq_wr16(f + 1, n - 1); f[3] = 0; f[4] = service; f[5] = cid;
    f[6] = BBQ_REQUEST; bbq_wr16(f + 7, 1); bbq_wr16(f + 9, msg); bbq_wr16(f + 11, 4);
    f[13] = 0x01; bbq_wr16(f + 14, 1); f[16] = 1;
    return n;
}

static void test_proxy_and_revoke(void) {
    struct bbq_bridge b;
    uint8_t f[32];
    struct bbq_result r;

    bbq_init(&b, find_server, NULL);
    b.find_loc = find_server;
    r = bbq_host(&b, 0, f, get_client(f, BBQ_SERVICE_PDS), out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.slot >= 0 && r.service == BBQ_SERVICE_PDS);
    assert(b.client[r.slot].pds_proxy && b.client[r.slot].node == 0 && b.client[r.slot].port == 60);
    struct bbq_client original = b.client[r.slot];
    unsigned slot = (unsigned)r.slot;

    r = bbq_host(&b, 0, f, qmi_request(f, BBQ_SERVICE_PDS, original.cid, 0x31), out, sizeof(out));
    assert(r.action == BBQ_PDS && r.slot == (int)slot && r.service == BBQ_SERVICE_PDS);

    loc_generation++;
    assert(!bbq_client_current(&b, &b.client[slot]));
    r = bbq_revoke_stale(&b, slot, out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.message == BBQ_CTL_REVOKE_CLIENT_ID);
    assert(b.client[slot].state == BBQ_FREE);

    r = bbq_host(&b, 0, f, get_client(f, BBQ_SERVICE_PDS), out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.slot >= 0 && b.client[r.slot].pds_proxy);
    slot = (unsigned)r.slot;
    original = b.client[slot];
    native_pds = 1;
    assert(!bbq_client_current(&b, &b.client[slot]));
    r = bbq_revoke_stale(&b, slot, out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.message == BBQ_CTL_REVOKE_CLIENT_ID);
    assert(b.client[slot].state == BBQ_FREE);

    native_pds = 0;
    loc_present = 0;
    r = bbq_host(&b, 0, f, get_client(f, BBQ_SERVICE_PDS), out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.slot == -1);
    assert(bbq_rd16(out + 17) == BBQ_ERR_INVALID_SERVICE_TYPE);
    (void)original;
}

static void test_native_precedence(void) {
    struct bbq_bridge b;
    uint8_t f[32];
    struct bbq_result r;

    native_pds = 1;
    loc_present = 1;
    bbq_init(&b, find_server, NULL);
    b.find_loc = find_server;
    r = bbq_host(&b, 0, f, get_client(f, BBQ_SERVICE_PDS), out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.slot >= 0 && r.service == BBQ_SERVICE_PDS);
    assert(!b.client[r.slot].pds_proxy && b.client[r.slot].port == 50);
    r = bbq_host(&b, 0, f, qmi_request(f, BBQ_SERVICE_PDS, b.client[r.slot].cid, 0x31), out, sizeof(out));
    assert(r.action == BBQ_FORWARD);
}

int main(void) {
    test_proxy_and_revoke();
    test_native_precedence();
    puts("PDS service route: PASS");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "pds.c"
        exe = Path(tmp) / "pds"
        src.write_text(SOURCE)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(DEV), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
