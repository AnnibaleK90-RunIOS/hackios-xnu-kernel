#!/usr/bin/env python3
"""Host test of the activation answers (annibale_bb_activation.h): the 0xb00c indication's TLVs (default and bb_sim_activation=1), ChipInfo with the 64-bit serial,
and slot one's ICCID and IMSI taken from CommCenter's UIM Read Transparent exchange. The card values are made up."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"

PROGRAM = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "annibale_bb_qmux.h"
#include "annibale_bb_activation.h"

/* The value of TLV `type` in `tlvs`, checked to be `len` bytes. */
static const uint8_t *value(const uint8_t *tlvs, uint32_t n, uint32_t type, uint32_t len) {
    uint32_t got = 0;
    const uint8_t *v = bbq_tlv(tlvs, n, type, &got);
    assert(v != NULL && got == len);
    return v;
}

static uint32_t sdu(uint8_t *out, uint8_t type, uint16_t txn, uint16_t message, const uint8_t *tlvs, uint32_t len) {
    out[0] = type; bbq_wr16(out + 1, txn); bbq_wr16(out + 3, message); bbq_wr16(out + 5, len);
    memcpy(out + BBQ_SDU_HDR, tlvs, len);
    return BBQ_SDU_HDR + len;
}

int main(void) {
    uint8_t t[BBA_ACTIVATION_MAX], small[BBA_ACTIVATION_MAX - 1], m[256], ef[16], out[16];
    uint32_t n;

    /* the default: the five iPadOS 17 TLVs, no result, never the card even when known; 0x50 is 3 (kCardProvisioned) */
    n = bba_activation(t, sizeof(t), 0, NULL, NULL, NULL, NULL);
    assert(n == 20 && bbq_tlv(t, n, 0x52, &(uint32_t){0}) == NULL);
    assert(value(t, n, 0x01, 1)[0] == 0 && value(t, n, 0x50, 1)[0] == 3 && value(t, n, 0x57, 1)[0] == 1);

    /* extended, without the card: only the activation state, the flags and the result; the provisioned TLVs wait for ICCIDs */
    n = bba_activation(t, sizeof(t), 1, NULL, NULL, NULL, NULL);
    assert(n == 40);
    assert(value(t, n, 0x01, 1)[0] == 0);
    assert(bbq_tlv(t, n, 0x4f, &(uint32_t){0}) == NULL && bbq_tlv(t, n, 0x50, &(uint32_t){0}) == NULL);
    assert(value(t, n, 0x52, 1)[0] == 0 && value(t, n, 0x56, 1)[0] == 1 && value(t, n, 0x57, 1)[0] == 1);
    assert(value(t, n, 0x53, 1)[0] == 1 && value(t, n, 0x54, 1)[0] == 1);
    assert(value(t, n, 0x58, 1)[0] == 0 && value(t, n, 0x59, 1)[0] == 0 && value(t, n, 0x63, 1)[0] == 0 && value(t, n, 0x64, 1)[0] == 0);
    assert(bbq_tlv(t, n, 0x51, &(uint32_t){0}) == NULL);
    assert(bbq_tlv(t, n, 0x42, &(uint32_t){0}) == NULL);
    assert(bba_activation(small, sizeof(small), 1, NULL, NULL, NULL, NULL) == 0);

    /* EF_ICCID 98 10 32 54 76 98 10 32 54 f6 is 8901234567890123456 (padded with F) */
    const uint8_t ef_iccid[10] = { 0x98, 0x10, 0x32, 0x54, 0x76, 0x98, 0x10, 0x32, 0x54, 0xf6 };
    const uint8_t iccid[10] = { 0x89, 0x01, 0x23, 0x45, 0x67, 0x89, 0x01, 0x23, 0x45, 0x6f };
    assert(bba_iccid_from_ef(ef_iccid, 10, out) && memcmp(out, iccid, 10) == 0);
    assert(!bba_iccid_from_ef(ef_iccid, 9, out));

    /* EF_IMSI 08 09 10 10 32 54 76 98 is 001012345678 9 (odd parity, digit 1 above it): 0010123456789 */
    const uint8_t ef_imsi[9] = { 0x08, 0x09, 0x10, 0x10, 0x32, 0x54, 0x76, 0x98, 0xff };
    const uint8_t imsi[8] = { 0x00, 0x10, 0x12, 0x34, 0x56, 0x78, 0x9f, 0xff };
    assert(bba_imsi_from_ef(ef_imsi, 9, out) && memcmp(out, imsi, 8) == 0);
    const uint8_t ef_short[3] = { 0x02, 0x09, 0x10 };
    assert(!bba_imsi_from_ef(ef_short, 3, out));
    const uint8_t ef_empty[2] = { 0x00, 0xff };
    assert(!bba_imsi_from_ef(ef_empty, 2, out));

    /* with the card: ICCID and IMSI after the one-byte TLVs; the IMSI never alone */
    const uint8_t iccid2[10] = { 0x89, 0x86, 0x02, 0x45, 0x67, 0x89, 0x01, 0x23, 0x45, 0x6f };
    const uint8_t imsi2[8] = { 0x08, 0x00, 0x10, 0x12, 0x34, 0x56, 0x78, 0x9f };
    n = bba_activation(t, sizeof(t), 0, iccid, imsi, iccid2, imsi2);
    assert(n == 20 && bbq_tlv(t, n, 0x42, &(uint32_t){0}) == NULL);
    n = bba_activation(t, sizeof(t), 1, iccid, imsi, NULL, NULL);
    assert(n == 72);
    assert(value(t, n, 0x4f, 1)[0] == 2 && value(t, n, 0x50, 1)[0] == 3);
    assert(memcmp(value(t, n, 0x42, 10), iccid, 10) == 0 && memcmp(value(t, n, 0x43, 8), imsi, 8) == 0);
    assert(bbq_tlv(t, n, 0x46, &(uint32_t){0}) == NULL);
    n = bba_activation(t, sizeof(t), 1, iccid, imsi, iccid2, imsi2);
    assert(n == 100);
    assert(value(t, n, 0x51, 1)[0] == 3 && value(t, n, 0x50, 1)[0] == 3);
    assert(memcmp(value(t, n, 0x42, 10), iccid, 10) == 0 && memcmp(value(t, n, 0x43, 8), imsi, 8) == 0);
    assert(memcmp(value(t, n, 0x46, 10), iccid2, 10) == 0 && memcmp(value(t, n, 0x47, 8), imsi2, 8) == 0);
    n = bba_activation(t, sizeof(t), 1, NULL, imsi, NULL, NULL);
    assert(n == 40 && bbq_tlv(t, n, 0x43, &(uint32_t){0}) == NULL);
    n = bba_activation(t, sizeof(t), 1, NULL, NULL, iccid2, imsi2);
    assert(n == 72 && value(t, n, 0x51, 1)[0] == 3 && bbq_tlv(t, n, 0x42, &(uint32_t){0}) == NULL);
    assert(memcmp(value(t, n, 0x46, 10), iccid2, 10) == 0 && memcmp(value(t, n, 0x47, 8), imsi2, 8) == 0);

    /* ChipInfo: {chip id, serial} and the serial again as 64 bits */
    n = bba_chip_info(t, sizeof(t), 1, 0x001f30e1u, 0x4b393030u);
    const uint8_t chip[8] = { 0xe1, 0x30, 0x1f, 0x00, 0x30, 0x30, 0x39, 0x4b };
    const uint8_t serial64[8] = { 0x30, 0x30, 0x39, 0x4b, 0, 0, 0, 0 };
    assert(n == BBA_CHIP_INFO_MAX && memcmp(value(t, n, 0x01, 8), chip, 8) == 0 && memcmp(value(t, n, 0x10, 8), serial64, 8) == 0);
    assert(bba_chip_info(t, BBA_CHIP_INFO_MAX - 1, 1, 1, 2) == 0);
    n = bba_chip_info(t, sizeof(t), 0, 0x001f30e1u, 0x4b393030u);
    assert(n == 11 && memcmp(value(t, n, 0x01, 8), chip, 8) == 0);

    /* the request names the file; other messages and types name none */
    const uint8_t read_iccid[] = { 0x01, 0x03, 0x00, 0x00, 0x01, 0x00, 0x02, 0x05, 0x00, 0xe2, 0x2f, 0x02, 0x00, 0x3f };
    n = sdu(m, BBQ_REQUEST, 7, BBA_UIM_READ_TRANSPARENT, read_iccid, sizeof(read_iccid));
    assert(bba_uim_read_file(m, n) == BBA_EF_ICCID && bba_uim_read_session(m, n) == 0);
    assert(bba_uim_read_file(m, n - 1) == 0);
    uint8_t read_iccid_slot2[sizeof(read_iccid)];
    memcpy(read_iccid_slot2, read_iccid, sizeof(read_iccid));
    read_iccid_slot2[3] = 2;
    n = sdu(m, BBQ_REQUEST, 7, BBA_UIM_READ_TRANSPARENT, read_iccid_slot2, sizeof(read_iccid_slot2));
    assert(bba_uim_read_session(m, n) == 2);
    m[0] = BBQ_RESPONSE;
    assert(bba_uim_read_file(m, n) == 0);
    n = sdu(m, BBQ_REQUEST, 7, 0x0021, read_iccid, sizeof(read_iccid));
    assert(bba_uim_read_file(m, n) == 0);

    /* the answer's content, only from a successful read */
    uint8_t answer[7 + 3 + 2 + 10];
    const uint8_t ok[] = { 0x02, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 };
    memcpy(answer, ok, sizeof(ok));
    answer[7] = 0x11; answer[8] = 12; answer[9] = 0; answer[10] = 10; answer[11] = 0;
    memcpy(answer + 12, ef_iccid, 10);
    n = sdu(m, BBQ_RESPONSE, 7, BBA_UIM_READ_TRANSPARENT, answer, sizeof(answer));
    assert(bba_uim_read_content(m, n, ef, sizeof(ef)) == 10 && memcmp(ef, ef_iccid, 10) == 0);
    assert(bba_uim_read_content(m, n, ef, 9) == 0);
    answer[10] = 9;
    n = sdu(m, BBQ_RESPONSE, 7, BBA_UIM_READ_TRANSPARENT, answer, sizeof(answer));
    assert(bba_uim_read_content(m, n, ef, sizeof(ef)) == 0);
    answer[10] = 10; answer[3] = 1; answer[5] = 0x10;
    n = sdu(m, BBQ_RESPONSE, 7, BBA_UIM_READ_TRANSPARENT, answer, sizeof(answer));
    assert(bba_uim_read_content(m, n, ef, sizeof(ef)) == 0);
    puts("bb activation answers: PASS");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        for compiler, std, name in (("cc", "-std=c11", "test.c"), ("c++", "-std=c++17", "test.cpp")):
            src = Path(tmp) / name
            program = PROGRAM if compiler == "cc" else PROGRAM.replace("&(uint32_t){0}", "&unused")
            if compiler == "c++":
                program = program.replace("int main(void) {", "int main(void) {\n    uint32_t unused = 0;")
            src.write_text(program)
            exe = Path(tmp) / (name + ".out")
            subprocess.run([compiler, std, "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            "-fsanitize=address,undefined", "-I", str(DEV), str(src), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
