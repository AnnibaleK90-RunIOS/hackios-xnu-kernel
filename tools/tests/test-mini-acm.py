#!/usr/bin/env python3
"""Host unit tests for MiniAppleCredentialManagerCore.h ('DRCS' v2 protocol)."""

import os
import subprocess
import tempfile

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
INC_DIR = os.path.join(REPO, "xnu", "files", "iokit", "Kernel")

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MiniAppleCredentialManagerCore.h"

struct TestEnv {
	bool has_passcode;
	const char * passcode;
	uint32_t rng_seq;
	int unknown_count;
};

static bool cb_has_passcode(void * ctx) {
	return ((TestEnv *)ctx)->has_passcode;
}

static bool cb_verify_passcode(void * ctx, const uint8_t * s, size_t n) {
	TestEnv * e = (TestEnv *)ctx;
	if (!e->has_passcode) {
		return n == 0;
	}
	size_t plen = strlen(e->passcode);
	return n == plen && memcmp(s, e->passcode, plen) == 0;
}

static void cb_fill_random(void * ctx, uint8_t * buf, size_t len) {
	TestEnv * e = (TestEnv *)ctx;
	uint32_t sequence = ++e->rng_seq;
	for (size_t i = 0; i < len; i++) {
		buf[i] = (uint8_t)(sequence + i);
	}
}

static void cb_log_unknown(void * ctx, uint8_t cmd_id, uint32_t sub, size_t len) {
	(void)cmd_id; (void)sub; (void)len;
	((TestEnv *)ctx)->unknown_count++;
}

static const MiniACMCallbacks kCB = {
	cb_has_passcode, cb_verify_passcode, cb_fill_random, cb_log_unknown
};

static size_t build_cmd(uint8_t * dst, uint8_t cmd_id, const void * payload, size_t plen) {
	mini_acm_wr32(dst, kACMMagicDRCS);
	dst[4] = cmd_id;
	dst[5] = 0;
	dst[6] = 0;
	dst[7] = kACMProtocolVersion;
	if (plen > 0) {
		memcpy(dst + 8, payload, plen);
	}
	return 8 + plen;
}

static size_t build_add_passphrase(uint8_t * dst, const uint8_t handle[16],
    uint32_t purpose, const char * pw, uint32_t scope) {
	size_t pwlen = strlen(pw);
	uint32_t data_size = (uint32_t)(8 + pwlen);
	size_t cred_total = 32 + data_size;
	memset(dst, 0, 16 + cred_total + 4);
	memcpy(dst, handle, 16);
	uint8_t * cred = dst + 16;
	mini_acm_wr32(cred + 0, kACMCredTypePassphrase);
	mini_acm_wr32(cred + 28, data_size);
	mini_acm_wr32(cred + 32, purpose);
	mini_acm_wr32(cred + 36, (uint32_t)pwlen);
	if (pwlen > 0) {
		memcpy(cred + 40, pw, pwlen);
	}
	mini_acm_wr32(dst + 16 + cred_total, scope);
	return 16 + cred_total + 4;
}

static size_t build_verify_policy(uint8_t * dst, const uint8_t handle[16],
    const char * policy, uint8_t preflight, uint32_t purpose) {
	size_t off = 0;
	memcpy(dst + off, handle, 16); off += 16;
	size_t plen = strlen(policy) + 1;
	memcpy(dst + off, policy, plen); off += plen;
	dst[off++] = preflight;
	mini_acm_wr32(dst + off, purpose); off += 4;
	mini_acm_wr32(dst + off, 0); off += 4; /* 0 params */
	return off;
}

int main(void) {
	MiniACMState st;
	mini_acm_init(&st);
	TestEnv env = { false, "", 0x10, 0 };

	uint8_t req[4096], resp[4096];
	size_t rlen, olen;
	int32_t rc;

	/* 1. Ping */
	rlen = build_cmd(req, kACMCmdPing29, NULL, 0);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 0);

	/* 2. Bad magic / version rejected */
	req[0] = 0;
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == kACMStatusInvalidParam);

	/* 3. Context create v2 (cmd 36 & 52) must return exact 21 bytes (0x15) */
	rlen = build_cmd(req, kACMCmdContextCreateV2, NULL, 0);
	olen = 21;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 21);
	uint8_t h1[16];
	memcpy(h1, resp, 16);
	assert(resp[16] == 0);
	assert(mini_acm_rd32(resp + 17) == 1);

	/* Legacy cmd 1 must return exact 17 bytes (0x11) */
	rlen = build_cmd(req, kACMCmdContextCreate, NULL, 0);
	olen = 17;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 17);

	/* 4. ExternalForm round-trip (cmd 19, cmd 37 -> 9B, cmd 18 -> 5B) */
	rlen = build_cmd(req, kACMCmdGetExtForm, h1, 16);
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);

	rlen = build_cmd(req, kACMCmdCreateWithExtFormV2, h1, 16);
	olen = 9;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 9);
	assert(mini_acm_rd32(resp) == 1);
	assert(mini_acm_rd32(resp + 5) == 1);

	uint8_t bogus[16] = { 0xFF };
	rlen = build_cmd(req, kACMCmdCreateWithExtFormV2, bogus, 16);
	olen = 9;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 9 && mini_acm_rd32(resp) == 0);

	uint8_t seedRequest[25] = {};
	memcpy(seedRequest, h1, sizeof(h1));
	mini_acm_wr32(seedRequest + 16, 13);
	seedRequest[20] = 1;
	rlen = build_cmd(req, kACMCmdGetData, seedRequest, sizeof(seedRequest));
	olen = 4;
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0);
	assert(olen == 4 && mini_acm_rd32(resp) == 32);
	seedRequest[20] = 0;
	rlen = build_cmd(req, kACMCmdGetData, seedRequest, sizeof(seedRequest));
	uint8_t firstSeed[32];
	olen = sizeof(firstSeed) - 1;
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == kACMStatusBufferTooSmall);
	olen = sizeof(firstSeed);
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, firstSeed, &olen) == 0);
	assert(olen == sizeof(firstSeed));
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0);
	assert(memcmp(firstSeed, resp, sizeof(firstSeed)) == 0);
	memcpy(seedRequest, st.contexts[1].handle, 16);
	rlen = build_cmd(req, kACMCmdGetData, seedRequest, sizeof(seedRequest));
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0);
	assert(memcmp(firstSeed, resp, sizeof(firstSeed)) != 0);
	uint8_t writeSeed[29] = {};
	memcpy(writeSeed, h1, sizeof(h1));
	mini_acm_wr32(writeSeed + 16, 13);
	mini_acm_wr32(writeSeed + 20, 1);
	rlen = build_cmd(req, kACMCmdSetData, writeSeed, sizeof(writeSeed));
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen) == kACMStatusAccessDenied);
	uint8_t copySeed[44] = {1};
	memcpy(copySeed + 4, h1, sizeof(h1));
	memcpy(copySeed + 20, st.contexts[1].handle, sizeof(h1));
	for (unsigned direction = 0; direction < 2; direction++) {
		mini_acm_wr32(copySeed + 36, direction ? 13 : 42);
		mini_acm_wr32(copySeed + 40, direction ? 42 : 13);
		rlen = build_cmd(req, kACMCmdCopyData, copySeed, sizeof(copySeed));
		assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen) == kACMStatusAccessDenied);
	}
	assert(!mini_acm_stash_passphrase(&st, bogus, 0, firstSeed, sizeof(firstSeed)));
	uint8_t nullHandle[16] = {};
	assert(!mini_acm_stash_passphrase(&st, nullHandle, 0, firstSeed, sizeof(firstSeed)));

	/* 5. Env var DTO key 0x2b: unset -> -7, set -> read back -> delete */
	uint8_t ev_get[4];
	mini_acm_wr32(ev_get, 0x2b);
	rlen = build_cmd(req, kACMCmdGetEnvVar, ev_get, 4);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == kACMStatusNotFound);

	uint8_t ev_set[44 + 4];
	memset(ev_set, 0, sizeof(ev_set));
	mini_acm_wr32(ev_set + 0, 0x2b);
	mini_acm_wr32(ev_set + 4, 2);
	mini_acm_wr32(ev_set + 8, 4);
	mini_acm_wr32(ev_set + 44, 0x01020304u);
	rlen = build_cmd(req, kACMCmdSetEnvVar, ev_set, sizeof(ev_set));
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);

	rlen = build_cmd(req, kACMCmdGetEnvVar, ev_get, 4);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 4 && mini_acm_rd32(resp) == 0x01020304u);

	/* 6. SEPControl ratchetStatusWithConfig {1, 2, 0} -> 4 + 0x14B bytes */
	uint8_t sep_in[16 + 4 + 4 + 12];
	memset(sep_in, 0, sizeof(sep_in));
	memcpy(sep_in, h1, 16);
	mini_acm_wr32(sep_in + 16, 0);  /* 0 params */
	mini_acm_wr32(sep_in + 20, 12); /* data_len */
	mini_acm_wr32(sep_in + 24, 1);  /* op */
	mini_acm_wr32(sep_in + 28, 2);  /* sub */
	mini_acm_wr32(sep_in + 32, 0);  /* flags */
	rlen = build_cmd(req, kACMCmdSEPControl, sep_in, sizeof(sep_in));
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 4 + kACMRatchetResponseSize);
	assert(mini_acm_rd32(resp) == kACMRatchetResponseSize);
	assert(mini_acm_rd32(resp + 4 + 0x100) == 0);
	assert(resp[4 + 0x100 + 0x4A] == 3);

	/* 7. No-passcode policy verification: empty passphrase + BiometricRatchetAuthentication */
	uint8_t add_buf[256];
	size_t add_len = build_add_passphrase(add_buf, h1, 0, "", kACMScopeContext);
	rlen = build_cmd(req, kACMCmdAddCredential, add_buf, add_len);
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);

	uint8_t ver_buf[256];
	size_t ver_len = build_verify_policy(ver_buf, h1, "BiometricRatchetAuthentication", 0, 0);
	rlen = build_cmd(req, kACMCmdVerifyPolicy, ver_buf, ver_len);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 24);
	assert(mini_acm_rd32(resp + 0) == 1); /* satisfied */
	assert(mini_acm_rd32(resp + 4) == kACMReqPasscodeValidated);
	assert(mini_acm_rd32(resp + 8) == kACMReqStateSatisfied);
	assert(mini_acm_rd32(resp + 16) == 4);

	/* Biometry-only must remain unsatisfied on K90 */
	ver_len = build_verify_policy(ver_buf, h1, "DeviceOwnerAuthenticationWithBiometrics", 1, 0);
	rlen = build_cmd(req, kACMCmdVerifyPolicy, ver_buf, ver_len);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 4 + 16 + 221);
	assert(mini_acm_rd32(resp + 0) == 0);
	assert(mini_acm_rd32(resp + 4) == kACMReqBiometryMatched);

	/* 8. Passcode configured: wrong fails, right succeeds, lookup works */
	env.has_passcode = true;
	env.passcode = "123456";

	ver_len = build_verify_policy(ver_buf, h1, "DeviceOwnerAuthentication", 0, 0);
	rlen = build_cmd(req, kACMCmdVerifyPolicy, ver_buf, ver_len);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && mini_acm_rd32(resp + 0) == 0);

	add_len = build_add_passphrase(add_buf, h1, 0, "123456", kACMScopeContext);
	rlen = build_cmd(req, kACMCmdReplacePassphrase, add_buf, add_len);
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);

	rlen = build_cmd(req, kACMCmdVerifyPolicy, ver_buf, ver_len);
	olen = sizeof(resp);
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && mini_acm_rd32(resp + 0) == 1);

	uint8_t looked[32];
	size_t lsz = sizeof(looked);
	assert(mini_acm_lookup_passphrase(&st, h1, 0, looked, &lsz));
	assert(lsz == 6 && memcmp(looked, "123456", 6) == 0);

	/* 8b. VerifyAclConstraint (cmd 11) and VerifyAclConstraintForOp (cmd 32) */
	{
		uint8_t acl11[16 + 4 + 2 + 1 + 4 + 4];
		memset(acl11, 0, sizeof(acl11));
		memcpy(acl11, h1, 16);
		mini_acm_wr32(acl11 + 16, 2);
		acl11[20] = 0x31; acl11[21] = 0x00;
		acl11[22] = 0; /* preflight */
		mini_acm_wr32(acl11 + 23, 0); /* purpose */
		mini_acm_wr32(acl11 + 27, 0); /* params count */
		rlen = build_cmd(req, kACMCmdVerifyAclConstraint, acl11, sizeof(acl11));
		olen = sizeof(resp);
		rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
		assert(rc == 0 && olen == 24 && mini_acm_rd32(resp) == 1);

		uint8_t acl32[16 + 4 + 1 + 4 + 4 + 1 + 4 + 4]; /* 38 bytes payload, matching live coreauthd log */
		memset(acl32, 0, sizeof(acl32));
		memcpy(acl32, h1, 16);
		mini_acm_wr32(acl32 + 16, 1);
		acl32[20] = 0x01;
		mini_acm_wr32(acl32 + 21, 4);
		memcpy(acl32 + 25, "dacl", 4);
		acl32[29] = 0; /* preflight */
		mini_acm_wr32(acl32 + 30, 0);
		mini_acm_wr32(acl32 + 34, 0);
		rlen = build_cmd(req, kACMCmdVerifyAclConstraintForOp, acl32, sizeof(acl32));
		olen = sizeof(resp);
		rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
		assert(rc == 0 && olen == 24 && mini_acm_rd32(resp) == 1);

		/* Null handle on passcode-configured device must return unsatisfied (0) */
		memset(acl32, 0, 16);
		rlen = build_cmd(req, kACMCmdVerifyAclConstraintForOp, acl32, sizeof(acl32));
		olen = sizeof(resp);
		rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
		assert(rc == 0 && olen == 24 && mini_acm_rd32(resp) == 0);

		mini_acm_wr32(acl32 + 16, 3);
		memset(acl32 + 20, 1, 3);
		mini_acm_wr32(acl32 + 23, 2);
		memcpy(acl32 + 27, "oe", 2);
		auto check_acl = [&](size_t size) {
			rlen = build_cmd(req, kACMCmdVerifyAclConstraintForOp, acl32, size);
			olen = sizeof(resp);
			return mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
		};
		assert(check_acl(sizeof(acl32)) == 0 && mini_acm_rd32(resp) == 1);
		assert(check_acl(sizeof(acl32) - 1) == kACMStatusInvalidParam);
		acl32[28] = 'd';
		assert(check_acl(sizeof(acl32)) == 0 && mini_acm_rd32(resp) == 1);
		acl32[28] = 'x';
		assert(check_acl(sizeof(acl32)) == kACMStatusAccessDenied);
		acl32[28] = 'e';
		memcpy(acl32, h1, 16);
		acl32[22] = 0;
		assert(check_acl(sizeof(acl32)) == kACMStatusAccessDenied);
		acl32[21] = 2;
		assert(check_acl(sizeof(acl32)) == kACMStatusInvalidParam);
	}

	/* 9. Context SetData / GetData (flags=1 size probe + flags=0 read) / CopyData */
	uint8_t sd[24 + 5 + 4];
	memset(sd, 0, sizeof(sd));
	memcpy(sd, h1, 16);
	mini_acm_wr32(sd + 16, 42);
	mini_acm_wr32(sd + 20, 5);
	memcpy(sd + 24, "hello", 5);
	mini_acm_wr32(sd + 29, 0);
	rlen = build_cmd(req, kACMCmdSetData, sd, sizeof(sd));
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);

	uint8_t gd[21 + 4];
	memset(gd, 0, sizeof(gd));
	memcpy(gd, h1, 16);
	mini_acm_wr32(gd + 16, 42);
	gd[20] = 1; /* query length */
	rlen = build_cmd(req, kACMCmdGetData, gd, sizeof(gd));
	olen = 4;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 4 && mini_acm_rd32(resp) == 5);

	gd[20] = 0; /* fetch data */
	rlen = build_cmd(req, kACMCmdGetData, gd, sizeof(gd));
	olen = 5;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen);
	assert(rc == 0 && olen == 5 && memcmp(resp, "hello", 5) == 0);

	/* 9b. SetData(type=7) fallback lookup for profiled / MC new passcode flow */
	{
		uint8_t h2[16];
		rlen = build_cmd(req, kACMCmdContextCreateV2, NULL, 0);
		olen = sizeof(resp);
		assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0 && olen == 21);
		memcpy(h2, resp, 16);

		uint8_t sd7[24 + 4 + 4];
		memset(sd7, 0, sizeof(sd7));
		memcpy(sd7, h2, 16);
		mini_acm_wr32(sd7 + 16, kACMDataTypePassphrase);
		mini_acm_wr32(sd7 + 20, 4);
		memcpy(sd7 + 24, "test", 4);
		mini_acm_wr32(sd7 + 28, 0);
		rlen = build_cmd(req, kACMCmdSetData, sd7, sizeof(sd7));
		olen = 0;
		assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen) == 0);

		uint8_t outp[32];
		size_t outlen = sizeof(outp);
		assert(mini_acm_lookup_passphrase(&st, h2, 0xFFFFFFFFu, outp, &outlen));
		assert(outlen == 4 && memcmp(outp, "test", 4) == 0);
	}

	rlen = build_cmd(req, kACMCmdContextCreateV2, NULL, 0);
	for (size_t index = 3; index < kACMMaxContexts; index++) {
		olen = sizeof(resp);
		assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0);
	}
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == kACMStatusNoMem);
	memcpy(seedRequest, h1, sizeof(h1));
	rlen = build_cmd(req, kACMCmdGetData, seedRequest, sizeof(seedRequest));
	olen = sizeof(resp);
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == 0);
	assert(olen == sizeof(firstSeed) && memcmp(firstSeed, resp, olen) == 0);

	/* 10. Refcount delete: first delete keeps context alive, second removes it */
	rlen = build_cmd(req, kACMCmdContextDelete, h1, 16);
	olen = 0;
	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);
	assert(mini_acm_find_ctx(&st, h1) != NULL);

	rc = mini_acm_dispatch(&st, &kCB, &env, req, rlen, NULL, &olen);
	assert(rc == 0);
	assert(mini_acm_find_ctx(&st, h1) == NULL);

	memcpy(seedRequest, h1, sizeof(h1));
	rlen = build_cmd(req, kACMCmdGetData, seedRequest, sizeof(seedRequest));
	olen = sizeof(resp);
	assert(mini_acm_dispatch(&st, &kCB, &env, req, rlen, resp, &olen) == kACMStatusNotFound);

	printf("test-mini-acm: all assertions passed\n");
	return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="mini-acm-test-") as td:
        src = os.path.join(td, "test.cpp")
        exe = os.path.join(td, "test")
        with open(src, "w", encoding="utf-8") as f:
            f.write(HARNESS)
        subprocess.check_call(
            ["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", INC_DIR, src, "-o", exe]
        )
        subprocess.check_call([exe])


if __name__ == "__main__":
    main()
