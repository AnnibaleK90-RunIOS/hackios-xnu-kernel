#!/usr/bin/env python3
"""Host test for one PDS 0x91 parsed-measurement record."""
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

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t rd64(const uint8_t *p) {
    return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32;
}

int main(void) {
    uint8_t record[101];
    struct bb_pds_measurement measurement;

    memset(&measurement, 0, sizeof(measurement));
    measurement.svid = 201;
    measurement.cn0 = 456;
    measurement.sv_time_ms = 123456789;
    measurement.sv_time_sub_ms = 0.25f;
    measurement.sv_time_unc_ms = 0.01f;
    measurement.doppler = -12.5f;
    measurement.doppler_unc = 0.25f;
    measurement.health = 1;
    measurement.flags = BB_PDS_MEAS_CN0_VALID | BB_PDS_MEAS_CP_VALID;

    assert(bb_pds_encode_measurement(&measurement, record) == 101);
    assert(rd16(record) == 201);
    assert((rd32(record + 2) & (1u << 10)) != 0);
    assert(record[9] == 0 && record[10] == 0);
    assert(record[11] == 1);
    assert(rd16(record + 17) == 456);
    assert(rd16(record + 19) == 0);
    assert(record[21] == 1 && rd16(record + 22) == 1);
    assert(rd32(record + 24) == 123456789);
    assert(rd32(record + 28) == 0x3e800000);
    assert((rd64(record + 44) & (1ull << 27)) != 0);
    assert((rd64(record + 44) & (1u << 4)) != 0);
    assert(rd32(record + 36) == 0xc1480000);
    assert(rd32(record + 40) == 0x3e800000);

    measurement.cn0 = 0;
    assert(bb_pds_encode_measurement(&measurement, record) == 0);
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "measurement.c"
        exe = Path(tmp) / "measurement"
        src.write_text(SOURCE)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(DEV), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
        print("PDS parsed measurement layout: PASS")


if __name__ == "__main__":
    main()
