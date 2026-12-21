#!/usr/bin/env python3
"""Host test for the 105-byte PDS parsed-position wire layout consumed by 23G90 locationd."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"

SOURCE = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "annibale_bb_pds_wire.h"

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t rd64(const uint8_t *p) {
    return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32;
}

static double rdd(const uint8_t *p) {
    uint64_t bits = rd64(p);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static float rdf(const uint8_t *p) {
    uint32_t bits = rd32(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

int main(void) {
    uint8_t pos[105];
    struct bb_pds_fix fix;

    memset(&fix, 0, sizeof(fix));
    assert(bb_pds_encode_position(&fix, pos) == 0);

    fix.present = BB_PDS_FIX_UTC | BB_PDS_FIX_LEAP | BB_PDS_FIX_TIME_UNC | BB_PDS_FIX_LATLON |
        BB_PDS_FIX_H_ALT | BB_PDS_FIX_H_SPEED | BB_PDS_FIX_H_UNC | BB_PDS_FIX_H_CONF |
        BB_PDS_FIX_DOP | BB_PDS_FIX_MODE;
    fix.utc_ms = 0x0102030405060708ull;
    fix.leap_seconds = 18;
    fix.time_uncertainty_ms_u32 = 250;
    fix.latitude = 22.5;
    fix.longitude = 114.25;
    fix.ellipsoid_altitude = 42.5f;
    fix.horizontal_speed = 1.25f;
    fix.horizontal_uncertainty = 8.5f;
    fix.horizontal_confidence = 95;
    fix.pdop = 1.5f;
    fix.hdop = 1.0f;
    fix.vdop = 1.25f;
    fix.mode = 0;

    uint32_t valid = bb_pds_encode_position(&fix, pos);
    uint32_t want = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5) | (1u << 6) |
        (1u << 8) | (1u << 11) | (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 22);
    assert(valid == want && rd32(pos) == want);
    assert(pos[0x0e] == 18);
    assert(rd64(pos + 0x0f) == fix.utc_ms);
    assert(rd32(pos + 0x17) == 250);
    assert(rdd(pos + 0x1b) == fix.latitude);
    assert(rdd(pos + 0x23) == fix.longitude);
    assert(rdf(pos + 0x2b) == fix.ellipsoid_altitude);
    assert(rdf(pos + 0x33) == fix.horizontal_speed);
    assert(rdf(pos + 0x3f) == fix.horizontal_uncertainty);
    assert(pos[0x5b] == 95);
    assert(rdf(pos + 0x5c) == fix.pdop);
    assert(rdf(pos + 0x60) == fix.hdop);
    assert(rdf(pos + 0x64) == fix.vdop);
    assert(pos[0x68] == 0);
    assert(rd32(pos + 0x37) == 0 && rd32(pos + 0x3b) == 0 && rd32(pos + 0x47) == 0);
    assert(rd32(pos + 0x4f) == 0 && rd32(pos + 0x53) == 0);
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "position.c"
        exe = Path(tmp) / "position"
        src.write_text(SOURCE)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(DEV), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
        print("PDS parsed position layout: PASS")


if __name__ == "__main__":
    main()
