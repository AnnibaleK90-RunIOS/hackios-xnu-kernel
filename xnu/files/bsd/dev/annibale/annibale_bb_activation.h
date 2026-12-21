/*
 * Baseband activation as CommCenter reads it from Apple's modem (BSP service 0xe2, iOS 26.6.2 23G90), answered for a modem that has
 * no activation lock and no SIM lock. Portable: no kernel headers. iokit/Kernel/AnnibaleBaseband.cpp and
 * tools/tests/test-annibale-bb-activation.py include it, after annibale_bb_qmux.h.
 *
 * The layouts follow the Coachz bridge (Trogdor-ipadOS, BSD-2-Clause, baseband/coachz_bb_data.h, iPadOS 17.7.11). The bridge
 * sends those by default. The 23G90 additions below (TLV 0x52, the card's ICCID and IMSI, the 64-bit serial) are sent with
 * boot-arg bb_sim_activation=1 only: with them CommCenter sets up the carrier bundle, and the early rounds of 2026-12-08 lost
 * registration (P13 9.22.4). Round k36d, after the shared-port fixes, kept registration with them, and only with them does
 * CommCenter's SMS controller count the baseband as activated and send SMS (P13 9.22.5). The 23G90 dyld shared cache is the
 * source for them:
 *   - ActivationRegister 0xb00c is answered with no TLV; the state follows in an indication of the same id.
 *   - TLV 0x01: one byte of bsp::ActivationState, 0 kActivated. Any value but kActivated or kReady makes CommCenter drop the whole
 *     indication ("Activation state is not ready").
 *   - TLV 0x4f: service provisioned state; 2 is kProvisioned, as on iPadOS 17.
 *   - TLV 0x50: slot one's card provisioned state; 2 is kCardProvisionedStateProvisioned, as on iPadOS 17 (CommCenter logs
 *     "Received card provisioning status: kCardProvisionedStateProvisioned" for it).
 *   - TLV 0x52: the activation result, one byte (0x23e29d960); CommCenter takes 0 or 2 and logs "Baseband activation result is
 *     unexpected!" for anything else. 0 is sent.
 *   - TLV 0x56, 0x57: slot one and two accepted by the SIM lock, one byte, nonzero true.
 *   - TLV 0x42, 0x43: slot one's ICCID (10 bytes) and IMSI (8 bytes), BCD in reading order padded with F. Without the ICCID every
 *     activation query ends in "BB activated, but there is no SIM", and without both carrier bundle matching has no SIM to match:
 *     no bundle, no APN, no data context. They are read from the card by CommCenter itself (UIM Read Transparent, below) and sent
 *     once known. Never logged.
 *   - ChipInfo 0xb001: TLV 0x01 {u32 chip id, u32 serial} as before; on MAV25 (capabilities::radio::mav25Plus) TLV 0x10, a 64-bit
 *     serial number, too (0x23e350c84; "Missing 64-bit serial number" without it).
 */
#ifndef ANNIBALE_BB_ACTIVATION_H
#define ANNIBALE_BB_ACTIVATION_H

#include <stdint.h>

#define BBA_SVC_BSP                     0xe2u
#define BBA_SVC_UIM                     0x0bu
#define BBA_CHIP_INFO                   0xb001u
#define BBA_ACTIVATION_REGISTER         0xb00cu
#define BBA_UIM_READ_TRANSPARENT        0x0020u
#define BBA_EF_ICCID                    0x2fe2u
#define BBA_EF_IMSI                     0x6f07u
#define BBA_ICCID_BYTES                 10u
#define BBA_IMSI_BYTES                  8u
#define BBA_ACTIVATION_MAX              112u
#define BBA_CHIP_INFO_MAX               (3u + 8u + 3u + 8u)

/* One TLV at `out`, or 0 if it does not fit in `room`. */
static inline uint32_t
bba_tlv(uint8_t *out, uint32_t room, uint8_t type, const uint8_t *value, uint32_t len)
{
	if (room < 3u || len > room - 3u) {
		return 0;
	}
	out[0] = type;
	out[1] = (uint8_t)len;
	out[2] = (uint8_t)(len >> 8);
	for (uint32_t i = 0; i < len; i++) {
		out[3 + i] = value[i];
	}
	return 3u + len;
}

/*
 * The TLVs of the activation indication. Without `extended`, the five iPadOS 17 ones (TLV 0x01, 0x4f, 0x50, 0x56, 0x57); with
 * it, the 23G90 additions too: DSDS/NR allowed flags (0x53, 0x54), physical-slot flags (0x58, 0x59, 0x63, 0x64), the activation
 * result (0x52), slot two provisioned (0x51) when its identity is known, and slot one's / slot two's ICCID and IMSI (0x42/0x43,
 * 0x46/0x47; the IMSI only with its ICCID). 0 if `room` is short.
 *
 * Card provisioned (0x50/0x51) is 3, not 2: the 23G90 parser's LUT is 2 -> kNotProvisioned, 3 -> kCardProvisionedStateProvisioned
 * (breezeczz/unixnu-xigua, coachz_bb_data.h: cbd_activation_state_dual sends 3). Service provisioned (0x4f) stays 2 (kProvisioned).
 * As in the xigua dual-slot activation, the provisioned TLVs wait for the ICCIDs: 0x4f once any slot's ICCID is known, 0x50 once
 * slot one's is, 0x51 once slot two's is. The first indication carries only the activation state; the re-sent one after the
 * CommCenter ICCID/IMSI reads carries the provisioned states while the baseband is already activated.
 */
static inline uint32_t
bba_activation(uint8_t *tlvs, uint32_t room, int extended, const uint8_t *iccid, const uint8_t *imsi,
    const uint8_t *iccid2, const uint8_t *imsi2)
{
	static const uint8_t state = 0;               /* TLV 0x01: kActivated */
	static const uint8_t service_provisioned = 2; /* TLV 0x4f: kProvisioned */
	static const uint8_t card_provisioned = 3;    /* TLV 0x50/0x51: kCardProvisionedStateProvisioned (2 is kNotProvisioned) */
	static const uint8_t accepted = 1;            /* TLV 0x56/0x57 */
	static const uint8_t extra[][2] = {
		{ 0x53, 1 }, { 0x54, 1 }, { 0x58, 0 }, { 0x59, 0 }, { 0x63, 0 }, { 0x64, 0 }, { 0x52, 0 }
	};
	uint32_t w = 0;

	if (room < BBA_ACTIVATION_MAX) {
		return 0;
	}
	w += bba_tlv(tlvs + w, room - w, 0x01, &state, 1);
	if (!extended) {
		w += bba_tlv(tlvs + w, room - w, 0x4f, &service_provisioned, 1);
		w += bba_tlv(tlvs + w, room - w, 0x50, &card_provisioned, 1);
		w += bba_tlv(tlvs + w, room - w, 0x56, &accepted, 1);
		w += bba_tlv(tlvs + w, room - w, 0x57, &accepted, 1);
		return w;
	}
	if (iccid != BBQ_NULL || iccid2 != BBQ_NULL) {
		w += bba_tlv(tlvs + w, room - w, 0x4f, &service_provisioned, 1);
	}
	if (iccid != BBQ_NULL) {
		w += bba_tlv(tlvs + w, room - w, 0x50, &card_provisioned, 1);
	}
	if (iccid2 != BBQ_NULL) {
		w += bba_tlv(tlvs + w, room - w, 0x51, &card_provisioned, 1);
	}
	w += bba_tlv(tlvs + w, room - w, 0x56, &accepted, 1);
	w += bba_tlv(tlvs + w, room - w, 0x57, &accepted, 1);
	for (uint32_t i = 0; i < sizeof(extra) / sizeof(extra[0]); i++) {
		w += bba_tlv(tlvs + w, room - w, extra[i][0], &extra[i][1], 1);
	}
	if (iccid != BBQ_NULL) {
		w += bba_tlv(tlvs + w, room - w, 0x42, iccid, BBA_ICCID_BYTES);
		if (imsi != BBQ_NULL) {
			w += bba_tlv(tlvs + w, room - w, 0x43, imsi, BBA_IMSI_BYTES);
		}
	}
	if (iccid2 != BBQ_NULL) {
		w += bba_tlv(tlvs + w, room - w, 0x46, iccid2, BBA_ICCID_BYTES);
		if (imsi2 != BBQ_NULL) {
			w += bba_tlv(tlvs + w, room - w, 0x47, imsi2, BBA_IMSI_BYTES);
		}
	}
	return w;
}

/* The TLVs of the ChipInfo answer: {chip id, serial}, and with `extended` the 64-bit serial (the same serial, zero-extended). */
static inline uint32_t
bba_chip_info(uint8_t *tlvs, uint32_t room, int extended, uint32_t chip, uint32_t serial)
{
	uint8_t v[8];
	uint32_t w;

	if (room < BBA_CHIP_INFO_MAX) {
		return 0;
	}
	for (uint32_t i = 0; i < 4u; i++) {
		v[i] = (uint8_t)(chip >> (8 * i));
		v[4 + i] = (uint8_t)(serial >> (8 * i));
	}
	w = bba_tlv(tlvs, room, 0x01, v, 8);
	if (!extended) {
		return w;
	}
	for (uint32_t i = 0; i < 8u; i++) {
		v[i] = i < 4u ? (uint8_t)(serial >> (8 * i)) : 0;
	}
	return w + bba_tlv(tlvs + w, room - w, 0x10, v, 8);
}

/*
 * CommCenter reads EF_ICCID and EF_IMSI with UIM Read Transparent: TLV 0x02 {u16 file id, u8 path length, path}. The answer carries
 * TLV 0x11 {u16 content length, content}, stored as on the card (TS 31.102). The file a request reads, or 0.
 */
static inline uint32_t
bba_uim_read_file(const uint8_t *sdu, uint32_t n)
{
	uint32_t len = 0;
	const uint8_t *file;

	if (n < BBQ_SDU_HDR || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > n || sdu[0] != BBQ_REQUEST ||
	    bbq_rd16(sdu + 3) != BBA_UIM_READ_TRANSPARENT) {
		return 0;
	}
	file = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02, &len);
	return file != BBQ_NULL && len >= 3u ? bbq_rd16(file) : 0u;
}

/* The Session Type of a UIM Read Transparent request (TLV 0x01, first byte), or 0xff when absent. */
static inline uint32_t
bba_uim_read_session(const uint8_t *sdu, uint32_t n)
{
	uint32_t len = 0;
	const uint8_t *session;

	if (n < BBQ_SDU_HDR || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > n || sdu[0] != BBQ_REQUEST ||
	    bbq_rd16(sdu + 3) != BBA_UIM_READ_TRANSPARENT) {
		return 0xffu;
	}
	session = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &len);
	return session != BBQ_NULL && len >= 1u ? session[0] : 0xffu;
}

/* The content of a successful read answer, at most `room` bytes: its length, or 0. */
static inline uint32_t
bba_uim_read_content(const uint8_t *sdu, uint32_t n, uint8_t *out, uint32_t room)
{
	uint32_t len = 0;
	const uint8_t *v;

	if (n < BBQ_SDU_HDR || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > n || sdu[0] != BBQ_RESPONSE ||
	    bbq_rd16(sdu + 3) != BBA_UIM_READ_TRANSPARENT) {
		return 0;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02, &len);
	if (v == BBQ_NULL || len != 4u || bbq_rd16(v) != 0) {
		return 0;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x11, &len);
	if (v == BBQ_NULL || len < 2u || bbq_rd16(v) != len - 2u || len - 2u > room || len == 2u) {
		return 0;
	}
	for (uint32_t i = 0; i < len - 2u; i++) {
		out[i] = v[2 + i];
	}
	return len - 2u;
}

/* EF_ICCID keeps each digit pair low nibble first: swapped into reading order. */
static inline int
bba_iccid_from_ef(const uint8_t *ef, uint32_t n, uint8_t out[BBA_ICCID_BYTES])
{
	if (n != BBA_ICCID_BYTES) {
		return 0;
	}
	for (uint32_t i = 0; i < BBA_ICCID_BYTES; i++) {
		out[i] = (uint8_t)(ef[i] << 4 | ef[i] >> 4);
	}
	return 1;
}

/*
 * EF_IMSI: a length byte (the digit bytes that follow), then digit 1 in the high nibble of the first byte above the parity nibble,
 * then pairs low nibble first, F filling. Repacked in reading order, padded with F.
 */
static inline int
bba_imsi_from_ef(const uint8_t *ef, uint32_t n, uint8_t out[BBA_IMSI_BYTES])
{
	uint8_t digits[16];
	uint32_t count = 0;

	if (n < 2u || ef[0] == 0 || ef[0] > 8u || n < 1u + ef[0]) {
		return 0;
	}
	for (uint32_t i = 1; i <= ef[0]; i++) {
		uint8_t lo = ef[i] & 0xfu, hi = ef[i] >> 4;
		if (i > 1u) {
			if (lo > 9u) {
				break;
			}
			digits[count++] = lo;
		}
		if (hi > 9u) {
			break;
		}
		digits[count++] = hi;
	}
	if (count < 6u || count > 15u) {
		return 0;
	}
	for (uint32_t i = 0; i < BBA_IMSI_BYTES; i++) {
		uint8_t a = 2u * i < count ? digits[2u * i] : 0xfu, b = 2u * i + 1u < count ? digits[2u * i + 1u] : 0xfu;
		out[i] = (uint8_t)(a << 4 | b);
	}
	return 1;
}

#endif /* ANNIBALE_BB_ACTIVATION_H */
