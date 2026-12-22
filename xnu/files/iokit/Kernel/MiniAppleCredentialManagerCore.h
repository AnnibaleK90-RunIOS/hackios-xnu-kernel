/*
 * MiniAppleCredentialManagerCore.h: pure C++ implementation of the ACMLib
 * serialized command protocol ('DRCS' v2) used by LocalAuthenticationCore
 * and coreauthd over IOConnectCallStructMethod(selector = 0).
 *
 * Kept free of IOKit headers so host unit tests compile and verify every
 * wire command directly against the iOS 26.6.2 (23G90) ACMLib contract.
 */
#ifndef _IOKIT_MINIAPPLECREDENTIALMANAGERCORE_H
#define _IOKIT_MINIAPPLECREDENTIALMANAGERCORE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
	kACMStatusSuccess         = 0,
	kACMStatusInvalidParam    = -3,
	kACMStatusNoMem           = -4,
	kACMStatusCommError       = -5,
	kACMStatusNotFound        = -7,
	kACMStatusAccessDenied    = -14,
	kACMStatusInvalidState    = -15,
	kACMStatusBufferTooSmall  = -20,
};

enum {
	kACMMagicDRCS             = 0x53435244u, /* 'DRCS' */
	kACMProtocolVersion       = 2u,
};

enum {
	kACMCmdContextCreate            = 1,
	kACMCmdContextDelete            = 2,
	kACMCmdVerifyPolicy             = 3,
	kACMCmdContainsCredType         = 4,
	kACMCmdAddCredential            = 5,
	kACMCmdRemoveCredsByType        = 9,
	kACMCmdVerifyAclConstraint      = 11,
	kACMCmdContainsPassphrase       = 13,
	kACMCmdReplacePassphrase        = 15,
	kACMCmdRemovePassphrasePurpose  = 16,
	kACMCmdCreateWithExtFormLegacy  = 18,
	kACMCmdGetExtForm               = 19,
	kACMCmdGetEnvVar                = 25,
	kACMCmdKernelControl            = 26,
	kACMCmdPing29                   = 29,
	kACMCmdVerifyAclConstraintForOp = 32,
	kACMCmdContextCreateV2          = 36,
	kACMCmdCreateWithExtFormV2      = 37,
	kACMCmdSetData                  = 40,
	kACMCmdGetData                  = 41,
	kACMCmdSetEnvVar                = 44,
	kACMCmdGetInfo                  = 46,
	kACMCmdPing47                   = 47,
	kACMCmdSEPControl               = 51,
	kACMCmdContextCreateV2Flags     = 52,
	kACMCmdCopyData                 = 53,
};

enum {
	kACMCredTypePassphrase          = 2,
	kACMScopeContext                = 1,
	kACMScopeGlobal                 = 2,
};

enum {
	kACMReqPasscodeValidated        = 1,
	kACMReqPassphraseEntered        = 2,
	kACMReqBiometryMatched          = 3,
	kACMReqStateUnsatisfied         = 1,
	kACMReqStateSatisfied           = 2,
};

enum {
	kACMHandleSize                  = 16,
	kACMMaxContexts                 = 64,
	kACMMaxCredsPerCtx              = 8,
	kACMMaxGlobalCreds              = 16,
	kACMMaxPassphraseLen            = 128,
	kACMMaxDataSlots                = 32,
	kACMMaxDataBytes                = 0x0E00, /* LibCall_ACMContextSetData limit */
	kACMMaxEnvVars                  = 32,
	kACMMaxEnvVarBytes              = 2048,   /* var 36 allocates 2048B in ACMLib */
	kACMDataTypeEncodingSeed        = 13u,
	kACMDataTypePassphrase          = 7u,     /* profiled/MC ACMContextSetData new/old passcode */
	kACMRatchetResponseSize         = 0x014B, /* 331 bytes: 56B config + [0x100..0x14B) 75B status */
};

struct MiniACMCredential {
	bool     in_use;
	uint32_t type;
	uint32_t purpose;
	uint32_t scope;
	uint32_t data_len;
	uint8_t  data[kACMMaxPassphraseLen];
};

struct MiniACMContext {
	bool              in_use;
	uint8_t           handle[kACMHandleSize];
	uint32_t          cs_id;
	uint32_t          refcount;
	uint8_t           encoding_seed[32];
	MiniACMCredential creds[kACMMaxCredsPerCtx];
};

struct MiniACMDataSlot {
	bool     in_use;
	uint32_t ctx_cs_id;
	uint32_t data_type;
	uint32_t data_len;
	uint8_t  data[kACMMaxDataBytes];
};

struct MiniACMEnvVar {
	bool     in_use;
	uint32_t var_id;
	uint32_t data_len;
	uint8_t  data[kACMMaxEnvVarBytes];
};

struct MiniACMState {
	uint32_t          next_cs_id;
	MiniACMContext    contexts[kACMMaxContexts];
	MiniACMCredential global_creds[kACMMaxGlobalCreds];
	MiniACMDataSlot   data_slots[kACMMaxDataSlots];
	MiniACMEnvVar     env_vars[kACMMaxEnvVars];
	bool              has_stash_secret;
	uint8_t           stash_secret[32];
};

struct MiniACMCallbacks {
	bool (*has_passcode)(void * ctx);
	bool (*verify_passcode)(void * ctx, const uint8_t * secret, size_t len);
	void (*fill_random)(void * ctx, uint8_t * buf, size_t len);
	void (*log_unknown)(void * ctx, uint8_t cmd_id, uint32_t sub_code, size_t in_len);
};

static inline uint32_t
mini_acm_rd32(const uint8_t * p)
{
	uint32_t v;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline void
mini_acm_wr32(uint8_t * p, uint32_t v)
{
	memcpy(p, &v, sizeof(v));
}

static inline void
mini_acm_wr64(uint8_t * p, uint64_t v)
{
	memcpy(p, &v, sizeof(v));
}

static inline void
mini_acm_zero(void * p, size_t n)
{
	volatile uint8_t * vp = (volatile uint8_t *)p;
	while (n--) {
		*vp++ = 0;
	}
}

static inline bool
mini_acm_is_zero_handle(const uint8_t h[kACMHandleSize])
{
	uint8_t acc = 0;
	for (size_t i = 0; i < kACMHandleSize; i++) {
		acc |= h[i];
	}
	return acc == 0;
}

static inline void
mini_acm_init(MiniACMState * st)
{
	memset(st, 0, sizeof(*st));
	st->next_cs_id = 1;
}

static inline MiniACMContext *
mini_acm_find_ctx(MiniACMState * st, const uint8_t handle[kACMHandleSize])
{
	if (mini_acm_is_zero_handle(handle)) {
		return NULL;
	}
	for (size_t i = 0; i < kACMMaxContexts; i++) {
		if (st->contexts[i].in_use &&
		    memcmp(st->contexts[i].handle, handle, kACMHandleSize) == 0) {
			return &st->contexts[i];
		}
	}
	return NULL;
}

static inline void
mini_acm_release_ctx_data(MiniACMState * st, uint32_t cs_id)
{
	for (size_t i = 0; i < kACMMaxDataSlots; i++) {
		if (st->data_slots[i].in_use && st->data_slots[i].ctx_cs_id == cs_id) {
			mini_acm_zero(&st->data_slots[i], sizeof(st->data_slots[i]));
		}
	}
}

static inline void
mini_acm_destroy_ctx(MiniACMState * st, MiniACMContext * ctx)
{
	mini_acm_release_ctx_data(st, ctx->cs_id);
	mini_acm_zero(ctx, sizeof(*ctx));
}

static inline MiniACMContext *
mini_acm_alloc_ctx(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx)
{
	MiniACMContext * slot = NULL;
	for (size_t i = 0; i < kACMMaxContexts; i++) {
		if (!st->contexts[i].in_use) {
			slot = &st->contexts[i];
			break;
		}
	}
	if (slot == NULL || cb == NULL || cb->fill_random == NULL) {
		return NULL;
	}
	cb->fill_random(cb_ctx, slot->handle, sizeof(slot->handle));
	if (mini_acm_is_zero_handle(slot->handle) || mini_acm_find_ctx(st, slot->handle) != NULL) {
		mini_acm_zero(slot, sizeof(*slot));
		return NULL;
	}
	cb->fill_random(cb_ctx, slot->encoding_seed, sizeof(slot->encoding_seed));
	slot->cs_id = st->next_cs_id++;
	if (slot->cs_id == 0) {
		slot->cs_id = st->next_cs_id++;
	}
	slot->refcount = 1;
	slot->in_use = true;
	return slot;
}

static inline bool
mini_acm_skip_params(const uint8_t * buf, size_t len, size_t * io_off)
{
	size_t off = *io_off;
	if (off + 4 > len) {
		return false;
	}
	uint32_t count = mini_acm_rd32(buf + off);
	off += 4;
	if (count > 64) {
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		if (off + 8 > len) {
			return false;
		}
		uint32_t item_size = mini_acm_rd32(buf + off + 4);
		off += 8;
		if (item_size > len - off) {
			return false;
		}
		off += item_size;
	}
	*io_off = off;
	return true;
}

static inline void
mini_acm_remove_creds(MiniACMCredential * table, size_t cap,
    bool filter_type, uint32_t type, bool filter_purpose, uint32_t purpose)
{
	for (size_t i = 0; i < cap; i++) {
		if (!table[i].in_use) {
			continue;
		}
		if (filter_type && table[i].type != type) {
			continue;
		}
		if (filter_purpose && table[i].purpose != purpose) {
			continue;
		}
		mini_acm_zero(&table[i], sizeof(table[i]));
	}
}

static inline int32_t
mini_acm_store_cred(MiniACMCredential * table, size_t cap, uint32_t type,
    uint32_t purpose, uint32_t scope, const uint8_t * data, size_t data_len)
{
	if (data_len > kACMMaxPassphraseLen) {
		return kACMStatusInvalidParam;
	}
	/* Replace existing credential of the same (type, purpose) in this table if present. */
	MiniACMCredential * slot = NULL;
	for (size_t i = 0; i < cap; i++) {
		if (table[i].in_use && table[i].type == type && table[i].purpose == purpose) {
			slot = &table[i];
			break;
		}
	}
	if (slot == NULL) {
		for (size_t i = 0; i < cap; i++) {
			if (!table[i].in_use) {
				slot = &table[i];
				break;
			}
		}
	}
	if (slot == NULL) {
		slot = &table[0];
	}
	mini_acm_zero(slot, sizeof(*slot));
	slot->in_use = true;
	slot->type = type;
	slot->purpose = purpose;
	slot->scope = scope;
	slot->data_len = (uint32_t)data_len;
	if (data_len > 0 && data != NULL) {
		memcpy(slot->data, data, data_len);
	}
	return kACMStatusSuccess;
}

static inline bool
mini_acm_table_has_cred(const MiniACMCredential * table, size_t cap,
    uint32_t type, bool filter_purpose, uint32_t purpose)
{
	for (size_t i = 0; i < cap; i++) {
		if (!table[i].in_use || table[i].type != type) {
			continue;
		}
		if (filter_purpose && table[i].purpose != purpose) {
			continue;
		}
		return true;
	}
	return false;
}

static inline bool
mini_acm_table_verifies_passcode(const MiniACMCredential * table, size_t cap,
    const MiniACMCallbacks * cb, void * cb_ctx, bool * out_has_passphrase)
{
	for (size_t i = 0; i < cap; i++) {
		if (!table[i].in_use || table[i].type != kACMCredTypePassphrase) {
			continue;
		}
		if (out_has_passphrase != NULL) {
			*out_has_passphrase = true;
		}
		if (cb != NULL && cb->verify_passcode != NULL &&
		    cb->verify_passcode(cb_ctx, table[i].data, table[i].data_len)) {
			return true;
		}
	}
	return false;
}

/* Kernel-internal helper for MiniAppleKeyStore (isACM = 1 unlock / verify / change_secret). */
static inline bool
mini_acm_lookup_passphrase(MiniACMState * st, const uint8_t handle[kACMHandleSize],
    uint32_t purpose, uint8_t * out_buf, size_t * io_len)
{
	if (st == NULL || handle == NULL || io_len == NULL) {
		return false;
	}
	const MiniACMContext * ctx = mini_acm_find_ctx(st, handle);
	if (ctx == NULL) {
		return false;
	}
	const uint8_t * bytes = NULL;
	size_t length = 0;
	for (size_t index = 0; index < kACMMaxDataSlots; index++) {
		const MiniACMDataSlot * slot = &st->data_slots[index];
		if (slot->in_use && slot->ctx_cs_id == ctx->cs_id && slot->data_type == kACMDataTypePassphrase) {
			bytes = slot->data;
			length = slot->data_len;
			break;
		}
	}
	if (bytes == NULL) {
		for (size_t index = 0; index < kACMMaxCredsPerCtx; index++) {
			const MiniACMCredential * credential = &ctx->creds[index];
			if (credential->in_use && credential->type == kACMCredTypePassphrase &&
			    (purpose == UINT32_MAX || credential->purpose == purpose)) {
				bytes = credential->data;
				length = credential->data_len;
				break;
			}
		}
	}
	if (bytes == NULL || (out_buf != NULL && *io_len < length)) {
		return false;
	}
	if (out_buf != NULL) {
		memcpy(out_buf, bytes, length);
	}
	*io_len = length;
	return true;
}

/* Kernel-internal helper for MiniAppleKeyStore (selector 0x2a verify + stash into ACM). */
static inline bool
mini_acm_stash_passphrase(MiniACMState * st, const uint8_t handle[kACMHandleSize],
    uint32_t purpose, const uint8_t * secret, size_t len)
{
	if (st == NULL || len > kACMMaxPassphraseLen) {
		return false;
	}

	MiniACMContext * ctx = mini_acm_find_ctx(st, handle);
	if (ctx == NULL) {
		return false;
	}
	return mini_acm_store_cred(ctx->creds, kACMMaxCredsPerCtx,
	    kACMCredTypePassphrase, purpose, kACMScopeContext, secret, len) == kACMStatusSuccess;
}
static inline int32_t
mini_acm_handle_add_credential(MiniACMState * st, const uint8_t * payload, size_t len, bool replace_passphrase)
{
	/* SerializeAddCredential: handle[16] + raw ACMCredential (32 + data_size) + u32 scope. */
	if (len < kACMHandleSize + 32 + 4) {
		return kACMStatusInvalidParam;
	}
	const uint8_t * handle = payload;
	const uint8_t * cred = payload + kACMHandleSize;
	uint32_t cred_type = mini_acm_rd32(cred + 0);
	uint32_t cred_data_size = mini_acm_rd32(cred + 28);
	size_t cred_total = 32u + (size_t)cred_data_size;
	if (kACMHandleSize + cred_total + 4 > len) {
		return kACMStatusInvalidParam;
	}
	uint32_t scope = mini_acm_rd32(payload + kACMHandleSize + cred_total);

	MiniACMCredential * table = NULL;
	size_t cap = 0;
	if (scope == kACMScopeGlobal) {
		table = st->global_creds;
		cap = kACMMaxGlobalCreds;
	} else {
		MiniACMContext * ctx = mini_acm_find_ctx(st, handle);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
		table = ctx->creds;
		cap = kACMMaxCredsPerCtx;
	}

	uint32_t purpose = 0;
	const uint8_t * secret = NULL;
	size_t secret_len = 0;

	if (cred_type == kACMCredTypePassphrase) {
		/* Passphrase layout: +0x20 u32 purpose, +0x24 u32 len, +0x28 bytes[len]. */
		if (cred_data_size < 8) {
			return kACMStatusInvalidParam;
		}
		purpose = mini_acm_rd32(cred + 32);
		uint32_t p_len = mini_acm_rd32(cred + 36);
		if (8u + (size_t)p_len > cred_data_size || p_len > kACMMaxPassphraseLen) {
			return kACMStatusInvalidParam;
		}
		secret = cred + 40;
		secret_len = p_len;
		if (replace_passphrase) {
			mini_acm_remove_creds(table, cap, true, kACMCredTypePassphrase, true, purpose);
		}
	} else {
		if (cred_data_size > 0) {
			secret = cred + 32;
			secret_len = cred_data_size < kACMMaxPassphraseLen ? cred_data_size : kACMMaxPassphraseLen;
		}
	}
	return mini_acm_store_cred(table, cap, cred_type, purpose, scope, secret, secret_len);
}

static inline int32_t
mini_acm_handle_verify_policy(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	/* SerializeVerifyPolicy: handle[16] + policy\0 (<=129B) + u8 preflight + u32 purpose + params. */
	if (len < kACMHandleSize + 1 + 1 + 4 + 4) {
		return kACMStatusInvalidParam;
	}
	MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
	if (ctx == NULL) {
		return kACMStatusNotFound;
	}

	const char * policy = (const char *)(payload + kACMHandleSize);
	size_t max_pol = len - kACMHandleSize;
	if (max_pol > 129) {
		max_pol = 129;
	}
	size_t pol_len = 0;
	while (pol_len < max_pol && policy[pol_len] != '\0') {
		pol_len++;
	}
	if (pol_len == max_pol) {
		return kACMStatusInvalidParam;
	}
	size_t off = kACMHandleSize + pol_len + 1;
	if (off + 1 + 4 > len) {
		return kACMStatusInvalidParam;
	}
	/* uint8_t preflight = payload[off]; uint32_t purpose = mini_acm_rd32(payload + off + 1); */
	off += 5;
	if (!mini_acm_skip_params(payload, len, &off)) {
		return kACMStatusInvalidParam;
	}

	bool has_passcode = (cb != NULL && cb->has_passcode != NULL) ? cb->has_passcode(cb_ctx) : false;
	bool biometry_only = (strcmp(policy, "DeviceOwnerAuthenticationWithBiometrics") == 0);
	bool is_ratchet_policy = (strcmp(policy, "BiometricRatchetAuthentication") == 0);

	uint32_t satisfied = 0;
	uint32_t req_type = kACMReqPasscodeValidated;
	uint32_t req_payload_len = 4;

	if (biometry_only) {
		satisfied = 0;
		req_type = kACMReqBiometryMatched;
		req_payload_len = 221;
	} else {
		bool has_cred = false;
		bool ok = mini_acm_table_verifies_passcode(ctx->creds, kACMMaxCredsPerCtx, cb, cb_ctx, &has_cred);
		if (!ok) {
			ok = mini_acm_table_verifies_passcode(st->global_creds, kACMMaxGlobalCreds, cb, cb_ctx, &has_cred);
		}
		if (ok) {
			satisfied = 1;
		} else if (!has_passcode && (is_ratchet_policy || !has_cred)) {
			/* On a no-passcode device, BiometricRatchetAuthentication (1026) and uncredentialed
			 * owner checks succeed when no passcode is configured, unless a wrong non-empty
			 * passphrase was explicitly supplied. */
			satisfied = is_ratchet_policy ? 1u : 0u;
		}
	}

	size_t need = 4u + 16u + (size_t)req_payload_len;
	if (out_buf == NULL || *io_out_len < need) {
		return kACMStatusBufferTooSmall;
	}
	memset(out_buf, 0, need);
	mini_acm_wr32(out_buf + 0, satisfied);
	mini_acm_wr32(out_buf + 4, req_type);
	mini_acm_wr32(out_buf + 8, satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied);
	mini_acm_wr32(out_buf + 12, 1u); /* priority */
	mini_acm_wr32(out_buf + 16, req_payload_len);
	*io_out_len = need;
	return kACMStatusSuccess;
}

static inline int32_t
mini_acm_handle_verify_acl(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    bool has_op, const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	/* SerializeVerifyAclConstraint: handle[16] + u32 clen + constraint[clen]
	 * (+ u32 olen + op[olen] when cmd==32) + u8 preflight + u32 purpose + params. */
	if (len < kACMHandleSize + 4) {
		return kACMStatusInvalidParam;
	}
	MiniACMContext * ctx = NULL;
	if (!mini_acm_is_zero_handle(payload)) {
		ctx = mini_acm_find_ctx(st, payload);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
	}

	size_t off = kACMHandleSize;
	uint32_t clen = mini_acm_rd32(payload + off);
	off += 4;
	if (clen > len - off) {
		return kACMStatusInvalidParam;
	}
	const uint8_t *constraint = payload + off;
	bool key_operation = false;
	off += clen;
	if (has_op) {
		if (off + 4 > len) {
			return kACMStatusInvalidParam;
		}
		uint32_t olen = mini_acm_rd32(payload + off);
		off += 4;
		if (olen > len - off) {
			return kACMStatusInvalidParam;
		}
		const uint8_t *operation = payload + off;
		key_operation = (olen == 2 && (!memcmp(operation, "oe", 2) || !memcmp(operation, "od", 2))) ||
		    (olen == 4 && !memcmp(operation, "odel", 4));
		off += olen;
	}
	if (off + 5 > len) {
		return kACMStatusInvalidParam;
	}
	off += 5; /* u8 preflight + u32 purpose */
	if (!mini_acm_skip_params(payload, len, &off) || off != len) {
		return kACMStatusInvalidParam;
	}

	bool unconditional = false;
	if (clen >= 2 && constraint[0] == 1) {
		if (clen != 3 || constraint[1] != 1) {
			return kACMStatusInvalidParam;
		}
		if (!key_operation || (constraint[2] != 1 && constraint[2] != 0xff)) {
			return kACMStatusAccessDenied;
		}
		unconditional = true;
	}
	bool has_passcode = (cb != NULL && cb->has_passcode != NULL) ? cb->has_passcode(cb_ctx) : false;
	bool has_cred = false;
	bool ok = unconditional;
	if (!ok && ctx != NULL) {
		ok = mini_acm_table_verifies_passcode(ctx->creds, kACMMaxCredsPerCtx, cb, cb_ctx, &has_cred);
	}
	if (!ok) {
		ok = mini_acm_table_verifies_passcode(st->global_creds, kACMMaxGlobalCreds, cb, cb_ctx, &has_cred);
	}
	uint32_t satisfied = (ok || (!has_passcode && !has_cred)) ? 1u : 0u;
	uint32_t req_payload_len = 4u;
	size_t need = 4u + 16u + (size_t)req_payload_len;
	if (out_buf == NULL || *io_out_len < need) {
		return kACMStatusBufferTooSmall;
	}
	memset(out_buf, 0, need);
	mini_acm_wr32(out_buf + 0, satisfied);
	mini_acm_wr32(out_buf + 4, kACMReqPasscodeValidated);
	mini_acm_wr32(out_buf + 8, satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied);
	mini_acm_wr32(out_buf + 12, 1u);
	mini_acm_wr32(out_buf + 16, req_payload_len);
	*io_out_len = need;
	return kACMStatusSuccess;
}

static inline int32_t
mini_acm_handle_sep_control(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	/* LibSer_SEPControl_Serialize: handle[16] + params + u32 data_len + data[data_len]. */
	if (len < kACMHandleSize + 4 + 4) {
		return kACMStatusInvalidParam;
	}
	size_t off = kACMHandleSize;
	if (!mini_acm_skip_params(payload, len, &off)) {
		return kACMStatusInvalidParam;
	}
	if (off + 4 > len) {
		return kACMStatusInvalidParam;
	}
	uint32_t data_len = mini_acm_rd32(payload + off);
	off += 4;
	if (data_len > len - off) {
		return kACMStatusInvalidParam;
	}
	const uint8_t * data = payload + off;

	/* Output is always LibSer_SEPControlResponse: u32 resp_len + resp[resp_len]. */
	uint32_t resp_len = 0;
	if (data_len >= 12) {
		uint32_t op = mini_acm_rd32(data + 0);
		uint32_t sub = mini_acm_rd32(data + 4);
		if (op == 1 && sub == 2) {
			/* ratchetStatusWithConfig: 0x14B (331B) config + status. */
			resp_len = kACMRatchetResponseSize;
			if (out_buf == NULL || *io_out_len < 4u + resp_len) {
				return kACMStatusBufferTooSmall;
			}
			memset(out_buf, 0, 4u + resp_len);
			mini_acm_wr32(out_buf, resp_len);
			/* status starts at +0x100 inside resp: state=0 (NotStarted), grace_state at +0x4A = 3 (null). */
			out_buf[4u + 0x100u + 0x4Au] = 3u;
			*io_out_len = 4u + resp_len;
			return kACMStatusSuccess;
		} else if (op == 1 && (sub == 1 || sub == 4)) {
			/* resetRatchet / notifyBiometricMatchOperationStartAttempted */
			resp_len = 0;
		} else if (op == 4 && sub == 0) {
			/* setSecretForPasscodeStash: { 4, 0, 1, secret[32] } */
			if (data_len >= 44) {
				memcpy(st->stash_secret, data + 12, 32);
				st->has_stash_secret = true;
			}
			resp_len = 0;
		} else if (cb != NULL && cb->log_unknown != NULL) {
			cb->log_unknown(cb_ctx, kACMCmdSEPControl, (op << 16) | (sub & 0xFFFFu), data_len);
		}
	}

	if (out_buf != NULL && *io_out_len >= 4) {
		mini_acm_wr32(out_buf, resp_len);
		*io_out_len = 4;
	} else {
		*io_out_len = 0;
	}
	return kACMStatusSuccess;
}

static inline int32_t
mini_acm_dispatch(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const uint8_t * in_buf, size_t in_len, uint8_t * out_buf, size_t * io_out_len)
{
	if (st == NULL || in_buf == NULL || in_len < 8 || io_out_len == NULL) {
		return kACMStatusInvalidParam;
	}
	uint32_t magic = mini_acm_rd32(in_buf + 0);
	uint8_t cmd_id = in_buf[4];
	uint8_t version = in_buf[7];
	if (magic != kACMMagicDRCS || version != kACMProtocolVersion) {
		return kACMStatusInvalidParam;
	}

	const uint8_t * payload = in_buf + 8;
	size_t plen = in_len - 8;
	size_t out_cap = *io_out_len;

	switch (cmd_id) {
	case kACMCmdPing29:
	case kACMCmdPing47:
		*io_out_len = 0;
		return kACMStatusSuccess;

	case kACMCmdContextCreate: {
		if (out_buf == NULL || out_cap < 17) {
			return kACMStatusBufferTooSmall;
		}
		MiniACMContext * ctx = mini_acm_alloc_ctx(st, cb, cb_ctx);
		if (ctx == NULL) {
			return kACMStatusNoMem;
		}
		memcpy(out_buf, ctx->handle, kACMHandleSize);
		out_buf[16] = 0;
		*io_out_len = 17;
		return kACMStatusSuccess;
	}

	case kACMCmdContextCreateV2:
	case kACMCmdContextCreateV2Flags: {
		/* LibCall_ACMContextCreate requires exact 0x15 (21B): handle[16] + u8 flags + u32 cs_id. */
		if (out_buf == NULL || out_cap < 21) {
			return kACMStatusBufferTooSmall;
		}
		MiniACMContext * ctx = mini_acm_alloc_ctx(st, cb, cb_ctx);
		if (ctx == NULL) {
			return kACMStatusNoMem;
		}
		memcpy(out_buf, ctx->handle, kACMHandleSize);
		out_buf[16] = 0;
		mini_acm_wr32(out_buf + 17, ctx->cs_id);
		*io_out_len = 21;
		return kACMStatusSuccess;
	}

	case kACMCmdContextDelete: {
		if (plen < kACMHandleSize) {
			return kACMStatusInvalidParam;
		}
		MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
		if (ctx != NULL) {
			if (ctx->refcount > 1) {
				ctx->refcount--;
			} else {
				mini_acm_destroy_ctx(st, ctx);
			}
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdCreateWithExtFormLegacy:
	case kACMCmdCreateWithExtFormV2: {
		/* cmd 37 requires exact 9B: u32 exists + u8 flags + u32 cs_id; cmd 18 requires exact 5B. */
		size_t need = (cmd_id == kACMCmdCreateWithExtFormV2) ? 9u : 5u;
		if (plen < kACMHandleSize) {
			return kACMStatusInvalidParam;
		}
		if (out_buf == NULL || out_cap < need) {
			return kACMStatusBufferTooSmall;
		}
		MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
		memset(out_buf, 0, need);
		if (ctx != NULL) {
			ctx->refcount++;
			mini_acm_wr32(out_buf + 0, 1u);
			out_buf[4] = 0;
			if (need == 9u) {
				mini_acm_wr32(out_buf + 5, ctx->cs_id);
			}
		}
		*io_out_len = need;
		return kACMStatusSuccess;
	}

	case kACMCmdGetExtForm: {
		if (plen < kACMHandleSize) {
			return kACMStatusInvalidParam;
		}
		if (mini_acm_find_ctx(st, payload) == NULL) {
			return kACMStatusNotFound;
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdVerifyPolicy:
		return mini_acm_handle_verify_policy(st, cb, cb_ctx, payload, plen, out_buf, io_out_len);

	case kACMCmdVerifyAclConstraint:
		return mini_acm_handle_verify_acl(st, cb, cb_ctx, false, payload, plen, out_buf, io_out_len);

	case kACMCmdVerifyAclConstraintForOp:
		return mini_acm_handle_verify_acl(st, cb, cb_ctx, true, payload, plen, out_buf, io_out_len);

	case kACMCmdContainsCredType: {
		if (plen < 24 || out_buf == NULL || out_cap < 4) {
			return kACMStatusInvalidParam;
		}
		uint32_t cred_type = mini_acm_rd32(payload + 16);
		uint32_t scope = mini_acm_rd32(payload + 20);
		bool found = false;
		if (scope == kACMScopeGlobal) {
			found = mini_acm_table_has_cred(st->global_creds, kACMMaxGlobalCreds, cred_type, false, 0);
		} else {
			MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
			if (ctx == NULL) {
				return kACMStatusNotFound;
			}
			found = mini_acm_table_has_cred(ctx->creds, kACMMaxCredsPerCtx, cred_type, false, 0);
		}
		mini_acm_wr32(out_buf, found ? 1u : 0u);
		*io_out_len = 4;
		return kACMStatusSuccess;
	}

	case kACMCmdAddCredential:
		*io_out_len = 0;
		return mini_acm_handle_add_credential(st, payload, plen, false);

	case kACMCmdReplacePassphrase:
		*io_out_len = 0;
		return mini_acm_handle_add_credential(st, payload, plen, true);

	case kACMCmdRemoveCredsByType: {
		if (plen < 24) {
			return kACMStatusInvalidParam;
		}
		uint32_t cred_type = mini_acm_rd32(payload + 16);
		uint32_t scope = mini_acm_rd32(payload + 20);
		if (scope == kACMScopeGlobal) {
			mini_acm_remove_creds(st->global_creds, kACMMaxGlobalCreds, true, cred_type, false, 0);
		} else {
			MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
			if (ctx == NULL) {
				return kACMStatusNotFound;
			}
			mini_acm_remove_creds(ctx->creds, kACMMaxCredsPerCtx, true, cred_type, false, 0);
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdContainsPassphrase: {
		if (plen < 24 || out_buf == NULL || out_cap < 4) {
			return kACMStatusInvalidParam;
		}
		uint32_t purpose = mini_acm_rd32(payload + 16);
		uint32_t scope = mini_acm_rd32(payload + 20);
		bool found = false;
		if (scope == kACMScopeGlobal) {
			found = mini_acm_table_has_cred(st->global_creds, kACMMaxGlobalCreds,
			    kACMCredTypePassphrase, true, purpose);
		} else {
			MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
			if (ctx == NULL) {
				return kACMStatusNotFound;
			}
			found = mini_acm_table_has_cred(ctx->creds, kACMMaxCredsPerCtx,
			    kACMCredTypePassphrase, true, purpose);
		}
		mini_acm_wr32(out_buf, found ? 1u : 0u);
		*io_out_len = 4;
		return kACMStatusSuccess;
	}

	case kACMCmdRemovePassphrasePurpose: {
		if (plen < 24) {
			return kACMStatusInvalidParam;
		}
		uint32_t purpose = mini_acm_rd32(payload + 16);
		uint32_t scope = mini_acm_rd32(payload + 20);
		if (scope == kACMScopeGlobal) {
			mini_acm_remove_creds(st->global_creds, kACMMaxGlobalCreds,
			    true, kACMCredTypePassphrase, true, purpose);
		} else {
			MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
			if (ctx == NULL) {
				return kACMStatusNotFound;
			}
			mini_acm_remove_creds(ctx->creds, kACMMaxCredsPerCtx,
			    true, kACMCredTypePassphrase, true, purpose);
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdGetEnvVar: {
		if (plen < 4) {
			return kACMStatusInvalidParam;
		}
		uint32_t var_id = mini_acm_rd32(payload);
		for (size_t i = 0; i < kACMMaxEnvVars; i++) {
			if (st->env_vars[i].in_use && st->env_vars[i].var_id == var_id) {
				if (out_buf == NULL || out_cap < st->env_vars[i].data_len) {
					return kACMStatusBufferTooSmall;
				}
				if (st->env_vars[i].data_len > 0) {
					memcpy(out_buf, st->env_vars[i].data, st->env_vars[i].data_len);
				}
				*io_out_len = st->env_vars[i].data_len;
				return kACMStatusSuccess;
			}
		}
		*io_out_len = 0;
		return kACMStatusNotFound;
	}

	case kACMCmdSetEnvVar: {
		/* u32 var + u32 ver(2) + u32 data_len + handle1[16] + handle2[16] + data[data_len] */
		if (plen < 44) {
			return kACMStatusInvalidParam;
		}
		uint32_t var_id = mini_acm_rd32(payload + 0);
		uint32_t data_len = mini_acm_rd32(payload + 8);
		if (data_len > plen - 44 || data_len > kACMMaxEnvVarBytes) {
			return kACMStatusInvalidParam;
		}
		if (data_len == 0) {
			for (size_t i = 0; i < kACMMaxEnvVars; i++) {
				if (st->env_vars[i].in_use && st->env_vars[i].var_id == var_id) {
					mini_acm_zero(&st->env_vars[i], sizeof(st->env_vars[i]));
				}
			}
			*io_out_len = 0;
			return kACMStatusSuccess;
		}
		MiniACMEnvVar * slot = NULL;
		for (size_t i = 0; i < kACMMaxEnvVars; i++) {
			if (st->env_vars[i].in_use && st->env_vars[i].var_id == var_id) {
				slot = &st->env_vars[i];
				break;
			}
		}
		if (slot == NULL) {
			for (size_t i = 0; i < kACMMaxEnvVars; i++) {
				if (!st->env_vars[i].in_use) {
					slot = &st->env_vars[i];
					break;
				}
			}
		}
		if (slot == NULL) {
			return kACMStatusNoMem;
		}
		slot->in_use = true;
		slot->var_id = var_id;
		slot->data_len = data_len;
		memcpy(slot->data, payload + 44, data_len);
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdSetData: {
		/* handle[16] + u32 type + u32 data_len + data[data_len] + params */
		if (plen < 24) {
			return kACMStatusInvalidParam;
		}
		MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
		uint32_t data_type = mini_acm_rd32(payload + 16);
		uint32_t data_len = mini_acm_rd32(payload + 20);
		if (data_type == kACMDataTypeEncodingSeed) {
			return kACMStatusAccessDenied;
		}
		if (data_type == 0 || data_len > plen - 24 || data_len > kACMMaxDataBytes) {
			return kACMStatusInvalidParam;
		}
		size_t off = 24u + (size_t)data_len;
		if (!mini_acm_skip_params(payload, plen, &off)) {
			return kACMStatusInvalidParam;
		}
		if (data_len == 0) {
			for (size_t i = 0; i < kACMMaxDataSlots; i++) {
				if (st->data_slots[i].in_use &&
				    st->data_slots[i].ctx_cs_id == ctx->cs_id &&
				    st->data_slots[i].data_type == data_type) {
					mini_acm_zero(&st->data_slots[i], sizeof(st->data_slots[i]));
				}
			}
			*io_out_len = 0;
			return kACMStatusSuccess;
		}
		MiniACMDataSlot * slot = NULL;
		for (size_t i = 0; i < kACMMaxDataSlots; i++) {
			if (st->data_slots[i].in_use &&
			    st->data_slots[i].ctx_cs_id == ctx->cs_id &&
			    st->data_slots[i].data_type == data_type) {
				slot = &st->data_slots[i];
				break;
			}
		}
		if (slot == NULL) {
			for (size_t i = 0; i < kACMMaxDataSlots; i++) {
				if (!st->data_slots[i].in_use) {
					slot = &st->data_slots[i];
					break;
				}
			}
		}
		if (slot == NULL) {
			return kACMStatusNoMem;
		}
		slot->in_use = true;
		slot->ctx_cs_id = ctx->cs_id;
		slot->data_type = data_type;
		slot->data_len = data_len;
		memcpy(slot->data, payload + 24, data_len);
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdGetData: {
		/* handle[16] + u32 type + u8 flags + params */
		if (plen < 21) {
			return kACMStatusInvalidParam;
		}
		MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
		uint32_t data_type = mini_acm_rd32(payload + 16);
		uint8_t flags = payload[20];
		size_t off = 21;
		if (!mini_acm_skip_params(payload, plen, &off)) {
			return kACMStatusInvalidParam;
		}
		const uint8_t * bytes = NULL;
		size_t length = 0;
		if (data_type == kACMDataTypeEncodingSeed) {
			bytes = ctx->encoding_seed;
			length = sizeof(ctx->encoding_seed);
		} else {
			for (size_t index = 0; index < kACMMaxDataSlots; index++) {
				const MiniACMDataSlot * slot = &st->data_slots[index];
				if (slot->in_use && slot->ctx_cs_id == ctx->cs_id && slot->data_type == data_type) {
					bytes = slot->data;
					length = slot->data_len;
					break;
				}
			}
		}
		if (bytes == NULL) {
			*io_out_len = 0;
			return kACMStatusNotFound;
		}
		size_t required = (flags & 1u) ? sizeof(uint32_t) : length;
		if (out_buf == NULL || out_cap < required) {
			return kACMStatusBufferTooSmall;
		}
		if (flags & 1u) {
			mini_acm_wr32(out_buf, (uint32_t)length);
		} else {
			memcpy(out_buf, bytes, length);
		}
		*io_out_len = required;
		return kACMStatusSuccess;
	}

	case kACMCmdCopyData: {
		/* u32 ver(1) + srcHandle[16] + dstHandle[16] + u32 srcType + u32 dstType (44B) */
		if (plen < 44) {
			return kACMStatusInvalidParam;
		}
		MiniACMContext * src_ctx = mini_acm_find_ctx(st, payload + 4);
		MiniACMContext * dst_ctx = mini_acm_find_ctx(st, payload + 20);
		if (src_ctx == NULL || dst_ctx == NULL) {
			return kACMStatusNotFound;
		}
		uint32_t src_type = mini_acm_rd32(payload + 36);
		uint32_t dst_type = mini_acm_rd32(payload + 40);
		if (src_type == kACMDataTypeEncodingSeed || dst_type == kACMDataTypeEncodingSeed) {
			return kACMStatusAccessDenied;
		}
		MiniACMDataSlot * src_slot = NULL;
		for (size_t i = 0; i < kACMMaxDataSlots; i++) {
			if (st->data_slots[i].in_use &&
			    st->data_slots[i].ctx_cs_id == src_ctx->cs_id &&
			    st->data_slots[i].data_type == src_type) {
				src_slot = &st->data_slots[i];
				break;
			}
		}
		if (src_slot == NULL) {
			return kACMStatusNotFound;
		}
		MiniACMDataSlot * dst_slot = NULL;
		for (size_t i = 0; i < kACMMaxDataSlots; i++) {
			if (st->data_slots[i].in_use &&
			    st->data_slots[i].ctx_cs_id == dst_ctx->cs_id &&
			    st->data_slots[i].data_type == dst_type) {
				dst_slot = &st->data_slots[i];
				break;
			}
		}
		if (dst_slot == NULL) {
			for (size_t i = 0; i < kACMMaxDataSlots; i++) {
				if (!st->data_slots[i].in_use) {
					dst_slot = &st->data_slots[i];
					break;
				}
			}
		}
		if (dst_slot == NULL) {
			return kACMStatusNoMem;
		}
		dst_slot->in_use = true;
		dst_slot->ctx_cs_id = dst_ctx->cs_id;
		dst_slot->data_type = dst_type;
		dst_slot->data_len = src_slot->data_len;
		if (src_slot->data_len > 0) {
			memcpy(dst_slot->data, src_slot->data, src_slot->data_len);
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdGetInfo: {
		/* u32 ver(1) + handle[16] + u32 info_type (24B); out: u32 present + u64 value (>=12B) */
		if (plen < 24 || out_buf == NULL || out_cap < 12) {
			return kACMStatusInvalidParam;
		}
		MiniACMContext * ctx = mini_acm_find_ctx(st, payload + 4);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
		uint32_t info_type = mini_acm_rd32(payload + 20);
		memset(out_buf, 0, 12);
		/* Present = 0 causes ACMLib to return -15 (info not available) without comm error. */
		if (info_type == 1) {
			mini_acm_wr32(out_buf + 0, 1u);
			mini_acm_wr64(out_buf + 4, (uint64_t)ctx->cs_id);
		}
		*io_out_len = 12;
		return kACMStatusSuccess;
	}

	case kACMCmdKernelControl: {
		uint32_t ctrl = plen >= 4 ? mini_acm_rd32(payload) : 0;
		if (cb != NULL && cb->log_unknown != NULL) {
			cb->log_unknown(cb_ctx, cmd_id, ctrl, plen);
		}
		*io_out_len = 0;
		return kACMStatusSuccess;
	}

	case kACMCmdSEPControl:
		return mini_acm_handle_sep_control(st, cb, cb_ctx, payload, plen, out_buf, io_out_len);

	default:
		if (cb != NULL && cb->log_unknown != NULL) {
			cb->log_unknown(cb_ctx, cmd_id, 0, plen);
		}
		*io_out_len = 0;
		return kACMStatusInvalidParam;
	}
}

#endif /* _IOKIT_MINIAPPLECREDENTIALMANAGERCORE_H */
