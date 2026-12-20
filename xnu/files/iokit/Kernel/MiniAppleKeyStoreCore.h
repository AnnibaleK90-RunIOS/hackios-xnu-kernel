/*
 * MiniAppleKeyStoreCore.h: pure C++ software keybag core for MiniAppleKeyStore.
 *
 * Implements the kernel-side state machine and wire helpers for AppleKeyStore
 * selectors used by MobileKeyBag, keybagd, securityd, and LocalAuthentication:
 *   - PBKDF2-HMAC-SHA256 salted passcode verifier
 *   - Serialized keybag blob ('HKSB' v1) for aks_save_bag / aks_load_bag
 *   - Boot-time systembag.kb restore handshake with keybagd --init
 *   - Two-phase passcode change (aks_change_secret_opts -> save -> set_system -> epilogue)
 *   - Lock/unlock state machine, grace period, failed-attempt counting and backoff
 *   - Multi-byte DER device state / configuration encoding and parsing
 *
 * Free of IOKit headers so host unit tests compile and verify every path directly.
 */
#ifndef _IOKIT_MINIAPPLEKEYSTORECORE_H
#define _IOKIT_MINIAPPLEKEYSTORECORE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
	kMiniAKSReturnSuccess       = 0x00000000,
	kMiniAKSReturnError         = (int32_t)0xE00002BC, /* kIOReturnError -> MKB -1 */
	kMiniAKSReturnBadArgument   = (int32_t)0xE00002C2, /* kIOReturnBadArgument -> MKB -17 */
	kMiniAKSReturnBadPassword   = (int32_t)0xE00002CE, /* kIOReturnNotReady -> MKB -3 */
	kMiniAKSReturnBusy          = (int32_t)0xE00002D8, /* kIOReturnBusy -> MKB -13 */
	kMiniAKSReturnNoPermission  = (int32_t)0xE00002E2, /* kIOReturnNotPermitted -> MKB -2 */
	kMiniAKSReturnNotFound      = (int32_t)0xE00002F0, /* kIOReturnNotFound -> MKB -8 */
	kMiniAKSReturnNoSpace       = (int32_t)0xE00002BF, /* kIOReturnNoSpace */
};

enum {
	kMiniAKSStateLocked         = 0x0001u,
	kMiniAKSStateNoPin          = 0x0002u,
	kMiniAKSStateBeenUnlocked   = 0x0004u,
	kMiniAKSStateThreshold      = 0x0008u,
};

enum {
	kMiniAKSLockStateEvent      = 0xe3ffd00du,
	kMiniAKSFirstUnlockEvent    = 0xe3ffd00fu,
};

enum {
	kMiniAKSLockUnlocked        = 0u,
	kMiniAKSLockLocked          = 1u,
	kMiniAKSLockLocking         = 2u,
	kMiniAKSLockDisabled        = 3u,
};

enum {
	kMiniAKSMaxBags             = 16,
	kMiniAKSMaxSecretLen        = 256,
	kMiniAKSPbkdf2Iters         = 10000u,
	kMiniAKSBagBlobSize         = 136u,
	kMiniAKSBagMagic            = 0x42534B48u, /* 'HKSB' */
	kMiniAKSBagVersion          = 1u,
};

struct MiniAKSBag {
	bool     in_use;
	bool     from_load;
	bool     has_passcode;
	bool     locked;
	bool     unlocked_since_boot;
	bool     locking_pending;
	uint32_t generation;
	uint8_t  uuid[16];
	uint8_t  salt[16];
	uint32_t iterations;
	uint8_t  verifier[32];
	uint32_t failed_attempts;
	uint32_t max_unlock_attempts;
	uint32_t grace_period;
	uint32_t backoff_delay;
	uint64_t backoff_until;
	uint64_t lock_deadline;
};

struct MiniAKSState {
	bool       sys_loaded;
	bool       sys_probed_by_keybagd;
	bool       notify_state_set;
	MiniAKSBag bags[kMiniAKSMaxBags]; /* slot 0 = system bag, 1..15 = temp/loaded bags */
};

struct MiniAKSCallbacks {
	void (*fill_random)(void * ctx, uint8_t * buf, size_t len);
};

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Pure C++ SHA-256 / HMAC-SHA256 / PBKDF2-HMAC-SHA256 (RFC 6234 / RFC 2898)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_zero(void * ptr, size_t len)
{
	volatile uint8_t * vp = (volatile uint8_t *)ptr;
	while (len--) {
		*vp++ = 0;
	}
}

static inline bool
mini_aks_ct_eq(const uint8_t * a, const uint8_t * b, size_t len)
{
	uint8_t diff = 0;
	for (size_t i = 0; i < len; i++) {
		diff |= (uint8_t)(a[i] ^ b[i]);
	}
	return diff == 0;
}

static inline uint32_t
mini_aks_rd32le(const uint8_t * p)
{
	uint32_t v;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline void
mini_aks_wr32le(uint8_t * p, uint32_t v)
{
	memcpy(p, &v, sizeof(v));
}

static inline uint32_t
mini_aks_rotr32(uint32_t x, unsigned n)
{
	return (x >> n) | (x << (32u - n));
}

struct MiniAKSSha256Ctx {
	uint32_t h[8];
	uint64_t total_len;
	uint8_t  buf[64];
	size_t   buf_len;
};

static inline void
mini_aks_sha256_block(uint32_t h[8], const uint8_t block[64])
{
	static const uint32_t k[64] = {
		0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
		0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
		0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
		0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
		0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
		0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
		0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
		0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
		0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
		0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
		0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
		0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
		0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
		0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
		0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
		0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
	};
	uint32_t w[64];
	for (size_t i = 0; i < 16; i++) {
		w[i] = ((uint32_t)block[i * 4] << 24) |
		       ((uint32_t)block[i * 4 + 1] << 16) |
		       ((uint32_t)block[i * 4 + 2] << 8) |
		       ((uint32_t)block[i * 4 + 3]);
	}
	for (size_t i = 16; i < 64; i++) {
		uint32_t s0 = mini_aks_rotr32(w[i - 15], 7) ^ mini_aks_rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
		uint32_t s1 = mini_aks_rotr32(w[i - 2], 17) ^ mini_aks_rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}
	uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
	uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
	for (size_t i = 0; i < 64; i++) {
		uint32_t S1 = mini_aks_rotr32(e, 6) ^ mini_aks_rotr32(e, 11) ^ mini_aks_rotr32(e, 25);
		uint32_t ch = (e & f) ^ ((~e) & g);
		uint32_t temp1 = hh + S1 + ch + k[i] + w[i];
		uint32_t S0 = mini_aks_rotr32(a, 2) ^ mini_aks_rotr32(a, 13) ^ mini_aks_rotr32(a, 22);
		uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
		uint32_t temp2 = S0 + maj;
		hh = g; g = f; f = e; e = d + temp1;
		d = c; c = b; b = a; a = temp1 + temp2;
	}
	h[0] += a; h[1] += b; h[2] += c; h[3] += d;
	h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

static inline void
mini_aks_sha256_init(MiniAKSSha256Ctx * ctx)
{
	ctx->h[0] = 0x6a09e667u; ctx->h[1] = 0xbb67ae85u;
	ctx->h[2] = 0x3c6ef372u; ctx->h[3] = 0xa54ff53au;
	ctx->h[4] = 0x510e527fu; ctx->h[5] = 0x9b05688cu;
	ctx->h[6] = 0x1f83d9abu; ctx->h[7] = 0x5be0cd19u;
	ctx->total_len = 0;
	ctx->buf_len = 0;
}

static inline void
mini_aks_sha256_update(MiniAKSSha256Ctx * ctx, const uint8_t * data, size_t len)
{
	ctx->total_len += len;
	while (len > 0) {
		size_t take = 64u - ctx->buf_len;
		if (take > len) {
			take = len;
		}
		memcpy(ctx->buf + ctx->buf_len, data, take);
		ctx->buf_len += take;
		data += take;
		len -= take;
		if (ctx->buf_len == 64u) {
			mini_aks_sha256_block(ctx->h, ctx->buf);
			ctx->buf_len = 0;
		}
	}
}

static inline void
mini_aks_sha256_final(MiniAKSSha256Ctx * ctx, uint8_t out[32])
{
	uint64_t bit_len = ctx->total_len * 8u;
	ctx->buf[ctx->buf_len++] = 0x80u;
	if (ctx->buf_len > 56u) {
		memset(ctx->buf + ctx->buf_len, 0, 64u - ctx->buf_len);
		mini_aks_sha256_block(ctx->h, ctx->buf);
		ctx->buf_len = 0;
	}
	memset(ctx->buf + ctx->buf_len, 0, 56u - ctx->buf_len);
	for (size_t i = 0; i < 8; i++) {
		ctx->buf[56u + i] = (uint8_t)(bit_len >> (56u - 8u * i));
	}
	mini_aks_sha256_block(ctx->h, ctx->buf);
	for (size_t i = 0; i < 8; i++) {
		out[i * 4]     = (uint8_t)(ctx->h[i] >> 24);
		out[i * 4 + 1] = (uint8_t)(ctx->h[i] >> 16);
		out[i * 4 + 2] = (uint8_t)(ctx->h[i] >> 8);
		out[i * 4 + 3] = (uint8_t)(ctx->h[i]);
	}
}

static inline void
mini_aks_sha256(const uint8_t * data, size_t len, uint8_t out[32])
{
	MiniAKSSha256Ctx ctx;
	mini_aks_sha256_init(&ctx);
	if (len > 0 && data != NULL) {
		mini_aks_sha256_update(&ctx, data, len);
	}
	mini_aks_sha256_final(&ctx, out);
}

static inline void
mini_aks_hmac_sha256(const uint8_t * key, size_t key_len,
    const uint8_t * msg1, size_t msg1_len,
    const uint8_t * msg2, size_t msg2_len,
    uint8_t out[32])
{
	uint8_t kbuf[64];
	memset(kbuf, 0, sizeof(kbuf));
	if (key_len > 64u) {
		mini_aks_sha256(key, key_len, kbuf);
	} else if (key_len > 0 && key != NULL) {
		memcpy(kbuf, key, key_len);
	}
	uint8_t pad[64];
	for (size_t i = 0; i < 64u; i++) {
		pad[i] = (uint8_t)(kbuf[i] ^ 0x36u);
	}
	MiniAKSSha256Ctx ictx;
	mini_aks_sha256_init(&ictx);
	mini_aks_sha256_update(&ictx, pad, 64u);
	if (msg1_len > 0 && msg1 != NULL) {
		mini_aks_sha256_update(&ictx, msg1, msg1_len);
	}
	if (msg2_len > 0 && msg2 != NULL) {
		mini_aks_sha256_update(&ictx, msg2, msg2_len);
	}
	uint8_t inner[32];
	mini_aks_sha256_final(&ictx, inner);

	for (size_t i = 0; i < 64u; i++) {
		pad[i] = (uint8_t)(kbuf[i] ^ 0x5cu);
	}
	MiniAKSSha256Ctx octx;
	mini_aks_sha256_init(&octx);
	mini_aks_sha256_update(&octx, pad, 64u);
	mini_aks_sha256_update(&octx, inner, 32u);
	mini_aks_sha256_final(&octx, out);

	mini_aks_zero(kbuf, sizeof(kbuf));
	mini_aks_zero(pad, sizeof(pad));
	mini_aks_zero(inner, sizeof(inner));
	mini_aks_zero(&ictx, sizeof(ictx));
	mini_aks_zero(&octx, sizeof(octx));
}

static inline void
mini_aks_pbkdf2_sha256(const uint8_t * pwd, size_t pwd_len,
    const uint8_t * salt, size_t salt_len, uint32_t iters, uint8_t out[32])
{
	static const uint8_t blk1[4] = { 0, 0, 0, 1 };
	uint8_t u[32];
	uint8_t acc[32];
	if (iters == 0) {
		iters = 1;
	}
	mini_aks_hmac_sha256(pwd, pwd_len, salt, salt_len, blk1, 4u, u);
	memcpy(acc, u, 32u);
	for (uint32_t i = 1; i < iters; i++) {
		mini_aks_hmac_sha256(pwd, pwd_len, u, 32u, NULL, 0, u);
		for (size_t j = 0; j < 32u; j++) {
			acc[j] ^= u[j];
		}
	}
	memcpy(out, acc, 32u);
	mini_aks_zero(u, sizeof(u));
	mini_aks_zero(acc, sizeof(acc));
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * DER SET { SEQUENCE { UTF8String key, INTEGER value } } encoder and parser
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline size_t
mini_aks_der_put_u64(uint8_t * buf, size_t cap, size_t off, const char * key, uint64_t val)
{
	size_t klen = strlen(key);
	uint8_t vbytes[9];
	size_t vlen = 0;

	if (val == 0) {
		vbytes[0] = 0;
		vlen = 1;
	} else {
		uint8_t tmp[8];
		size_t n = 0;
		uint64_t x = val;
		while (x > 0) {
			tmp[n++] = (uint8_t)(x & 0xffu);
			x >>= 8;
		}
		if (tmp[n - 1] & 0x80u) {
			vbytes[vlen++] = 0x00u;
		}
		for (size_t i = 0; i < n; i++) {
			vbytes[vlen++] = tmp[n - 1 - i];
		}
	}

	size_t seq_inner = 2u + klen + 2u + vlen;
	if (off + 2u + seq_inner > cap || klen > 127u || seq_inner > 127u) {
		return off;
	}
	buf[off++] = 0x30u;
	buf[off++] = (uint8_t)seq_inner;
	buf[off++] = 0x0cu;
	buf[off++] = (uint8_t)klen;
	memcpy(buf + off, key, klen);
	off += klen;
	buf[off++] = 0x02u;
	buf[off++] = (uint8_t)vlen;
	memcpy(buf + off, vbytes, vlen);
	off += vlen;
	return off;
}

static inline size_t
mini_aks_der_finish_set(uint8_t * buf, size_t cap, size_t body_end)
{
	/* Reserve 3 bytes at start (0..3) while building, then shift to exact header size. */
	size_t body_len = body_end - 3u;
	if (body_len < 128u) {
		memmove(buf + 2u, buf + 3u, body_len);
		buf[0] = 0x31u;
		buf[1] = (uint8_t)body_len;
		return 2u + body_len;
	}
	if (body_len < 256u && 3u + body_len <= cap) {
		buf[0] = 0x31u;
		buf[1] = 0x81u;
		buf[2] = (uint8_t)body_len;
		return 3u + body_len;
	}
	return 0;
}

static inline bool
mini_aks_der_read_len(const uint8_t * buf, size_t len, size_t * io_off, size_t * out_len)
{
	if (*io_off >= len) {
		return false;
	}
	uint8_t b = buf[(*io_off)++];
	if ((b & 0x80u) == 0) {
		*out_len = b;
		return *out_len <= len - *io_off;
	}
	size_t n = b & 0x7fu;
	if (n == 0 || n > 4 || n > len - *io_off) {
		return false;
	}
	size_t v = 0;
	for (size_t i = 0; i < n; i++) {
		v = (v << 8) | buf[(*io_off)++];
	}
	*out_len = v;
	return *out_len <= len - *io_off;
}

static inline bool
mini_aks_apply_config_der(MiniAKSBag * bag, const uint8_t * der, size_t len)
{
	if (bag == NULL || der == NULL || len < 2 || der[0] != 0x31u) {
		return false;
	}
	size_t off = 1;
	size_t set_len = 0;
	if (!mini_aks_der_read_len(der, len, &off, &set_len)) {
		return false;
	}
	size_t end = off + set_len;
	while (off < end) {
		if (der[off++] != 0x30u) {
			return false;
		}
		size_t seq_len = 0;
		if (!mini_aks_der_read_len(der, end, &off, &seq_len)) {
			return false;
		}
		size_t seq_end = off + seq_len;
		if (off >= seq_end || der[off++] != 0x0cu) {
			off = seq_end;
			continue;
		}
		size_t klen = 0;
		if (!mini_aks_der_read_len(der, seq_end, &off, &klen)) {
			return false;
		}
		const char * key = (const char *)(der + off);
		off += klen;
		if (off >= seq_end) {
			off = seq_end;
			continue;
		}
		uint8_t vtag = der[off++];
		size_t vlen = 0;
		if (!mini_aks_der_read_len(der, seq_end, &off, &vlen)) {
			return false;
		}
		if (vtag == 0x02u && vlen > 0 && vlen <= 8) {
			uint64_t val = 0;
			for (size_t i = 0; i < vlen; i++) {
				val = (val << 8) | der[off + i];
			}
			if (klen == 2 && memcmp(key, "bd", 2) == 0) {
				bag->backoff_delay = (uint32_t)val;
			} else if (klen == 2 && memcmp(key, "gp", 2) == 0) {
				bag->grace_period = (uint32_t)val;
			} else if (klen == 3 && memcmp(key, "mua", 3) == 0) {
				bag->max_unlock_attempts = (uint32_t)val;
			}
		}
		off = seq_end;
	}
	return true;
}

/* Unpack sub_1E4AE8028 buffer used by aks_verify_password_with_opts (selector 0x2a). */
static inline bool
mini_aks_unpack_verify_buf(const uint8_t * packed, size_t packed_len,
    const uint8_t ** out_secret, size_t * out_secret_len,
    const uint8_t ** out_acm = NULL, size_t * out_acm_len = NULL)
{
	if (out_acm != NULL) {
		*out_acm = NULL;
	}
	if (out_acm_len != NULL) {
		*out_acm_len = 0;
	}
	if (packed == NULL || packed_len < 8u || out_secret == NULL || out_secret_len == NULL) {
		return false;
	}
	uint32_t count = mini_aks_rd32le(packed);
	if (count < 1u || count > 8u) {
		return false;
	}
	uint32_t len0 = mini_aks_rd32le(packed + 4u);
	if (len0 > packed_len - 8u || len0 > kMiniAKSMaxSecretLen) {
		return false;
	}
	*out_secret = packed + 8u;
	*out_secret_len = len0;
	if (count >= 2u) {
		size_t pad0 = (4u - (len0 & 3u)) & 3u;
		size_t off1 = 8u + (size_t)len0 + pad0;
		if (off1 + 4u > packed_len) {
			return false;
		}
		uint32_t len1 = mini_aks_rd32le(packed + off1);
		if (len1 > packed_len - (off1 + 4u)) {
			return false;
		}
		if (out_acm != NULL && out_acm_len != NULL) {
			*out_acm = packed + off1 + 4u;
			*out_acm_len = len1;
		}
	}
	return true;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Keybag State Machine & Serialization
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_default_uuid(uint8_t uuid[16])
{
	static const uint8_t kDefaultUUID[16] = {
		0x61, 0x6e, 0x6e, 0x69, 0x62, 0x61, 0x6c, 0x65,
		0x00, 0x6b, 0x65, 0x79, 0x62, 0x61, 0x67, 0x01
	};
	memcpy(uuid, kDefaultUUID, 16u);
}

static inline void
mini_aks_fill_bag_default(MiniAKSBag * bag)
{
	memset(bag, 0, sizeof(*bag));
	bag->in_use = true;
	bag->from_load = false;
	bag->has_passcode = false;
	bag->locked = false;
	bag->unlocked_since_boot = true;
	bag->generation = 1u;
	bag->iterations = kMiniAKSPbkdf2Iters;
	bag->max_unlock_attempts = 10u;
	bag->grace_period = 0u;
	bag->backoff_delay = 0u;
	mini_aks_default_uuid(bag->uuid);
}

static inline void
mini_aks_init(MiniAKSState * st)
{
	memset(st, 0, sizeof(*st));
	mini_aks_fill_bag_default(&st->bags[0]);
	st->sys_loaded = false;
	st->sys_probed_by_keybagd = false;
	st->notify_state_set = false;
}

static inline void
mini_aks_refresh_timers(MiniAKSBag * bag, uint64_t now_sec)
{
	if (bag->locking_pending && now_sec >= bag->lock_deadline) {
		bag->locking_pending = false;
		if (bag->has_passcode) {
			bag->locked = true;
		}
	}
	if (bag->backoff_until != 0 && now_sec >= bag->backoff_until) {
		bag->backoff_until = 0;
	}
}

static inline uint64_t
mini_aks_backoff_remaining(const MiniAKSBag * bag, uint64_t now_sec)
{
	if (bag->backoff_until > now_sec) {
		return bag->backoff_until - now_sec;
	}
	return 0;
}

static inline uint32_t
mini_aks_backoff_for_attempts(const MiniAKSBag * bag, uint32_t attempts)
{
	uint32_t sec = 0;
	if (attempts >= 8u) {
		sec = 3600u;
	} else if (attempts == 7u) {
		sec = 900u;
	} else if (attempts == 6u) {
		sec = 300u;
	} else if (attempts == 5u) {
		sec = 60u;
	}
	if (attempts >= 5u && bag->backoff_delay > sec) {
		sec = bag->backoff_delay;
	}
	return sec;
}

static inline void
mini_aks_set_bag_secret(MiniAKSBag * bag, const uint8_t * secret, size_t len,
    const MiniAKSCallbacks * cb, void * cb_ctx)
{
	if (secret == NULL || len == 0) {
		bag->has_passcode = false;
		bag->locked = false;
		bag->locking_pending = false;
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		mini_aks_zero(bag->salt, sizeof(bag->salt));
		mini_aks_zero(bag->verifier, sizeof(bag->verifier));
		return;
	}
	if (cb != NULL && cb->fill_random != NULL) {
		cb->fill_random(cb_ctx, bag->salt, sizeof(bag->salt));
	} else {
		for (size_t i = 0; i < sizeof(bag->salt); i++) {
			bag->salt[i] = (uint8_t)(0xA5u ^ (uint8_t)(bag->generation * 17u + i * 13u));
		}
	}
	bag->iterations = kMiniAKSPbkdf2Iters;
	mini_aks_pbkdf2_sha256(secret, len, bag->salt, sizeof(bag->salt), bag->iterations, bag->verifier);
	bag->has_passcode = true;
}

static inline bool
mini_aks_check_bag_secret(const MiniAKSBag * bag, const uint8_t * secret, size_t len)
{
	if (!bag->has_passcode) {
		return len == 0;
	}
	if (secret == NULL || len == 0 || len > kMiniAKSMaxSecretLen) {
		return false;
	}
	uint8_t derived[32];
	mini_aks_pbkdf2_sha256(secret, len, bag->salt, sizeof(bag->salt),
	    bag->iterations ? bag->iterations : kMiniAKSPbkdf2Iters, derived);
	bool match = mini_aks_ct_eq(derived, bag->verifier, sizeof(derived));
	mini_aks_zero(derived, sizeof(derived));
	return match;
}

static inline MiniAKSBag *
mini_aks_get_bag(MiniAKSState * st, int32_t handle)
{
	if (handle < 0 || handle >= kMiniAKSMaxBags) {
		return NULL;
	}
	if (handle == 0) {
		return &st->bags[0];
	}
	return st->bags[handle].in_use ? &st->bags[handle] : NULL;
}

static inline int32_t
mini_aks_alloc_slot(MiniAKSState * st)
{
	for (int32_t i = 1; i < kMiniAKSMaxBags; i++) {
		if (!st->bags[i].in_use) {
			return i;
		}
	}
	return -1;
}

/* System bag lookup with keybagd --init boot handshake. */
static inline int32_t
mini_aks_get_system(MiniAKSState * st, bool is_keybagd, int32_t * out_handle)
{
	if (st == NULL) {
		return kMiniAKSReturnBadArgument;
	}
	if (!st->sys_loaded) {
		if (is_keybagd && !st->sys_probed_by_keybagd) {
			st->sys_probed_by_keybagd = true;
			return kMiniAKSReturnNotFound;
		}
		mini_aks_fill_bag_default(&st->bags[0]);
		st->sys_loaded = true;
	}
	if (out_handle != NULL) {
		*out_handle = 0;
	}
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_create_bag(MiniAKSState * st, const uint8_t * secret, size_t secret_len,
    const MiniAKSCallbacks * cb, void * cb_ctx, int32_t * out_handle)
{
	if (st == NULL || out_handle == NULL || secret_len > kMiniAKSMaxSecretLen) {
		return kMiniAKSReturnBadArgument;
	}
	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	mini_aks_fill_bag_default(&st->bags[slot]);
	if (cb != NULL && cb->fill_random != NULL) {
		cb->fill_random(cb_ctx, st->bags[slot].uuid, sizeof(st->bags[slot].uuid));
	}
	mini_aks_set_bag_secret(&st->bags[slot], secret, secret_len, cb, cb_ctx);
	*out_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_save_bag(MiniAKSState * st, int32_t handle, uint8_t * out_buf, size_t * io_len)
{
	MiniAKSBag * bag = mini_aks_get_bag(st, handle);
	if (bag == NULL || out_buf == NULL || io_len == NULL) {
		return kMiniAKSReturnBadArgument;
	}
	if (*io_len < kMiniAKSBagBlobSize) {
		return kMiniAKSReturnNoSpace;
	}
	uint8_t blob[kMiniAKSBagBlobSize];
	memset(blob, 0, sizeof(blob));
	mini_aks_wr32le(blob + 0, kMiniAKSBagMagic);
	mini_aks_wr32le(blob + 4, kMiniAKSBagVersion);
	mini_aks_wr32le(blob + 8, bag->has_passcode ? 1u : 0u);
	mini_aks_wr32le(blob + 12, bag->generation);
	memcpy(blob + 16, bag->uuid, 16u);
	memcpy(blob + 32, bag->salt, 16u);
	mini_aks_wr32le(blob + 48, bag->iterations);
	memcpy(blob + 52, bag->verifier, 32u);
	mini_aks_wr32le(blob + 84, bag->failed_attempts);
	mini_aks_wr32le(blob + 88, bag->max_unlock_attempts);
	mini_aks_wr32le(blob + 92, bag->grace_period);
	mini_aks_wr32le(blob + 96, bag->backoff_delay);
	mini_aks_wr32le(blob + 100, 0u);
	mini_aks_sha256(blob, 104u, blob + 104u);

	memcpy(out_buf, blob, kMiniAKSBagBlobSize);
	*io_len = kMiniAKSBagBlobSize;
	mini_aks_zero(blob, sizeof(blob));
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_load_bag(MiniAKSState * st, const uint8_t * blob, size_t len, int32_t * out_handle)
{
	if (st == NULL || blob == NULL || out_handle == NULL || len < kMiniAKSBagBlobSize) {
		return kMiniAKSReturnBadArgument;
	}
	if (mini_aks_rd32le(blob + 0) != kMiniAKSBagMagic ||
	    mini_aks_rd32le(blob + 4) != kMiniAKSBagVersion) {
		return kMiniAKSReturnBadArgument;
	}
	uint8_t digest[32];
	mini_aks_sha256(blob, 104u, digest);
	bool valid = mini_aks_ct_eq(digest, blob + 104u, 32u);
	mini_aks_zero(digest, sizeof(digest));
	if (!valid) {
		return kMiniAKSReturnBadArgument;
	}

	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	MiniAKSBag * bag = &st->bags[slot];
	mini_aks_fill_bag_default(bag);
	bag->from_load = true;
	uint32_t flags = mini_aks_rd32le(blob + 8);
	bag->has_passcode = (flags & 1u) != 0;
	bag->generation = mini_aks_rd32le(blob + 12);
	memcpy(bag->uuid, blob + 16, 16u);
	memcpy(bag->salt, blob + 32, 16u);
	bag->iterations = mini_aks_rd32le(blob + 48);
	if (bag->iterations == 0 || bag->iterations > 200000u) {
		bag->iterations = kMiniAKSPbkdf2Iters;
	}
	memcpy(bag->verifier, blob + 52, 32u);
	bag->failed_attempts = mini_aks_rd32le(blob + 84);
	bag->max_unlock_attempts = mini_aks_rd32le(blob + 88);
	bag->grace_period = mini_aks_rd32le(blob + 92);
	bag->backoff_delay = mini_aks_rd32le(blob + 96);
	bag->locked = bag->has_passcode;
	bag->unlocked_since_boot = !bag->has_passcode;
	*out_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_unload_bag(MiniAKSState * st, int32_t handle)
{
	if (st == NULL || handle < 0 || handle >= kMiniAKSMaxBags) {
		return kMiniAKSReturnBadArgument;
	}
	if (handle == 0) {
		return kMiniAKSReturnSuccess;
	}
	mini_aks_zero(&st->bags[handle], sizeof(st->bags[handle]));
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_set_system(MiniAKSState * st, int32_t src_handle, int32_t target_uid,
    const uint8_t * secret, size_t secret_len, bool * out_changed)
{
	if (out_changed != NULL) {
		*out_changed = false;
	}
	if (st == NULL || target_uid != 0) {
		return kMiniAKSReturnBadArgument;
	}
	MiniAKSBag * src = mini_aks_get_bag(st, src_handle);
	if (src == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (src_handle != 0) {
		MiniAKSBag next = *src;
		next.in_use = true;
		if (src->from_load) {
			/* Restored from disk at boot: locked before first unlock if passcode is set. */
			if (next.has_passcode && secret != NULL && secret_len > 0 &&
			    mini_aks_check_bag_secret(&next, secret, secret_len)) {
				next.locked = false;
				next.unlocked_since_boot = true;
			} else {
				next.locked = next.has_passcode;
				next.unlocked_since_boot = !next.has_passcode;
			}
		} else {
			/* Live passcode change: remain unlocked with cleared failure state. */
			next.locked = false;
			next.locking_pending = false;
			next.unlocked_since_boot = true;
			next.failed_attempts = 0;
			next.backoff_until = 0;
		}
		st->bags[0] = next;
		mini_aks_zero(&next, sizeof(next));
	}
	st->sys_loaded = true;
	if (out_changed != NULL) {
		*out_changed = true;
	}
	return kMiniAKSReturnSuccess;
}

static inline uint32_t
mini_aks_compute_state_flags(MiniAKSBag * bag, uint64_t now_sec)
{
	mini_aks_refresh_timers(bag, now_sec);
	if (!bag->has_passcode) {
		return kMiniAKSStateNoPin | kMiniAKSStateBeenUnlocked;
	}
	uint32_t flags = 0;
	if (bag->locked) {
		flags |= kMiniAKSStateLocked;
	}
	if (bag->unlocked_since_boot) {
		flags |= kMiniAKSStateBeenUnlocked;
	}
	if (bag->max_unlock_attempts > 0 && bag->failed_attempts >= bag->max_unlock_attempts) {
		flags |= kMiniAKSStateThreshold;
	}
	return flags;
}

static inline uint32_t
mini_aks_compute_lock_state(MiniAKSBag * bag, uint64_t now_sec)
{
	mini_aks_refresh_timers(bag, now_sec);
	if (!bag->has_passcode) {
		return kMiniAKSLockDisabled;
	}
	if (bag->locked) {
		return kMiniAKSLockLocked;
	}
	if (bag->locking_pending) {
		return kMiniAKSLockLocking;
	}
	return kMiniAKSLockUnlocked;
}

static inline int32_t
mini_aks_lock_device(MiniAKSState * st, int32_t handle, bool now, uint64_t now_sec, bool * out_changed)
{
	if (out_changed != NULL) {
		*out_changed = false;
	}
	MiniAKSBag * bag = mini_aks_get_bag(st, handle);
	if (bag == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (!bag->has_passcode) {
		return kMiniAKSReturnSuccess;
	}
	if (now || bag->grace_period == 0) {
		bool was_locked = bag->locked;
		bag->locked = true;
		bag->locking_pending = false;
		bag->lock_deadline = 0;
		if (out_changed != NULL) {
			*out_changed = !was_locked;
		}
	} else if (!bag->locked) {
		bag->locking_pending = true;
		bag->lock_deadline = now_sec + bag->grace_period;
		if (out_changed != NULL) {
			*out_changed = true;
		}
	}
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_unlock_device(MiniAKSState * st, int32_t handle, const uint8_t * secret, size_t len,
    uint64_t now_sec, bool * out_changed)
{
	if (out_changed != NULL) {
		*out_changed = false;
	}
	MiniAKSBag * bag = mini_aks_get_bag(st, handle);
	if (bag == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(bag, now_sec);
	if (!bag->has_passcode) {
		bag->locked = false;
		bag->locking_pending = false;
		bag->unlocked_since_boot = true;
		return kMiniAKSReturnSuccess;
	}
	if (mini_aks_backoff_remaining(bag, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	if (mini_aks_check_bag_secret(bag, secret, len)) {
		bool was_locked = bag->locked || bag->locking_pending || !bag->unlocked_since_boot;
		bag->locked = false;
		bag->locking_pending = false;
		bag->lock_deadline = 0;
		bag->unlocked_since_boot = true;
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		if (out_changed != NULL) {
			*out_changed = was_locked;
		}
		return kMiniAKSReturnSuccess;
	}
	bag->failed_attempts++;
	uint32_t wait_sec = mini_aks_backoff_for_attempts(bag, bag->failed_attempts);
	if (wait_sec > 0) {
		bag->backoff_until = now_sec + wait_sec;
	}
	return kMiniAKSReturnBadPassword;
}

static inline int32_t
mini_aks_verify_password(MiniAKSState * st, int32_t handle, const uint8_t * secret, size_t len,
    uint64_t now_sec)
{
	MiniAKSBag * bag = mini_aks_get_bag(st, handle);
	if (bag == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(bag, now_sec);
	if (!bag->has_passcode) {
		return len == 0 ? kMiniAKSReturnSuccess : kMiniAKSReturnBadPassword;
	}
	if (mini_aks_backoff_remaining(bag, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	if (mini_aks_check_bag_secret(bag, secret, len)) {
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		return kMiniAKSReturnSuccess;
	}
	bag->failed_attempts++;
	uint32_t wait_sec = mini_aks_backoff_for_attempts(bag, bag->failed_attempts);
	if (wait_sec > 0) {
		bag->backoff_until = now_sec + wait_sec;
	}
	return kMiniAKSReturnBadPassword;
}

static inline int32_t
mini_aks_change_secret(MiniAKSState * st, int32_t handle,
    const uint8_t * old_secret, size_t old_len,
    const uint8_t * new_secret, size_t new_len,
    uint64_t now_sec, const MiniAKSCallbacks * cb, void * cb_ctx, int32_t * out_temp_handle)
{
	if (st == NULL || out_temp_handle == NULL ||
	    old_len > kMiniAKSMaxSecretLen || new_len > kMiniAKSMaxSecretLen) {
		return kMiniAKSReturnBadArgument;
	}
	if (handle == 0 && !st->sys_loaded) {
		mini_aks_fill_bag_default(&st->bags[0]);
		st->sys_loaded = true;
	}
	MiniAKSBag * cur = mini_aks_get_bag(st, handle);
	if (cur == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(cur, now_sec);
	if (cur->has_passcode && mini_aks_backoff_remaining(cur, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	if (!mini_aks_check_bag_secret(cur, old_secret, old_len)) {
		if (cur->has_passcode) {
			cur->failed_attempts++;
			uint32_t wait_sec = mini_aks_backoff_for_attempts(cur, cur->failed_attempts);
			if (wait_sec > 0) {
				cur->backoff_until = now_sec + wait_sec;
			}
		}
		return kMiniAKSReturnBadPassword;
	}
	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	MiniAKSBag * next = &st->bags[slot];
	*next = *cur;
	next->in_use = true;
	next->from_load = false;
	next->generation = cur->generation + 1u;
	next->failed_attempts = 0;
	next->backoff_until = 0;
	next->locked = false;
	next->locking_pending = false;
	next->unlocked_since_boot = true;
	mini_aks_set_bag_secret(next, new_secret, new_len, cb, cb_ctx);
	*out_temp_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline size_t
mini_aks_encode_device_state(MiniAKSBag * bag, uint64_t now_sec, uint8_t * buf, size_t cap)
{
	uint32_t ss = mini_aks_compute_state_flags(bag, now_sec);
	uint32_t sls = mini_aks_compute_lock_state(bag, now_sec);
	uint64_t sb = mini_aks_backoff_remaining(bag, now_sec);
	size_t off = 3u;

	off = mini_aks_der_put_u64(buf, cap, off, "sb", sb);
	off = mini_aks_der_put_u64(buf, cap, off, "sr", 0);
	off = mini_aks_der_put_u64(buf, cap, off, "ss", ss);
	off = mini_aks_der_put_u64(buf, cap, off, "sas", 0);
	off = mini_aks_der_put_u64(buf, cap, off, "sfa", bag->failed_attempts);
	off = mini_aks_der_put_u64(buf, cap, off, "sgs", bag->generation);
	off = mini_aks_der_put_u64(buf, cap, off, "sls", sls);
	off = mini_aks_der_put_u64(buf, cap, off, "sgpe", bag->grace_period > 0 ? 1u : 0u);
	off = mini_aks_der_put_u64(buf, cap, off, "srcd", 0);
	return mini_aks_der_finish_set(buf, cap, off);
}

static inline size_t
mini_aks_encode_configuration(const MiniAKSBag * bag, uint8_t * buf, size_t cap)
{
	size_t off = 3u;
	off = mini_aks_der_put_u64(buf, cap, off, "bd", bag->backoff_delay);
	off = mini_aks_der_put_u64(buf, cap, off, "gp", bag->grace_period);
	off = mini_aks_der_put_u64(buf, cap, off, "mua", bag->max_unlock_attempts);
	return mini_aks_der_finish_set(buf, cap, off);
}

#endif /* _IOKIT_MINIAPPLEKEYSTORECORE_H */
