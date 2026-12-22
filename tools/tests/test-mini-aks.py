#!/usr/bin/env python3
"""Host unit tests for MiniAppleKeyStoreCore.h."""

import os
import hashlib
import subprocess
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
INC_DIR = os.path.join(ROOT, "xnu", "files", "iokit", "Kernel")

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MiniAppleKeyStoreCore.h"
#include "MiniAKSRefKey.h"
#include <CommonCrypto/CommonCryptor.h>
#include <vector>

static uint8_t gRngSeed = 1;
static void test_rng(void * ctx, uint8_t * buf, size_t len) {
	(void)ctx;
	for (size_t i = 0; i < len; i++) {
		buf[i] = gRngSeed++;
	}
}

static const MiniAKSCallbacks kCB = { .fill_random = test_rng };

static bool hex_eq(const uint8_t * buf, const char * hex) {
	size_t n = strlen(hex) / 2;
	for (size_t i = 0; i < n; i++) {
		unsigned int v = 0;
		sscanf(hex + i * 2, "%2x", &v);
		if (buf[i] != (uint8_t)v) return false;
	}
	return true;
}

static uint64_t find_der_val(const uint8_t * der, size_t len, const char * target) {
	assert(len >= 2 && der[0] == 0x31);
	size_t off = 1, set_len = 0;
	assert(mini_aks_der_read_len(der, len, &off, &set_len));
	size_t end = off + set_len;
	size_t tlen = strlen(target);
	while (off < end) {
		assert(der[off++] == 0x30);
		size_t slen = 0;
		assert(mini_aks_der_read_len(der, end, &off, &slen));
		size_t send = off + slen;
		assert(der[off++] == 0x0c);
		size_t klen = 0;
		assert(mini_aks_der_read_len(der, send, &off, &klen));
		const char * key = (const char *)(der + off);
		off += klen;
		assert(der[off++] == 0x02);
		size_t vlen = 0;
		assert(mini_aks_der_read_len(der, send, &off, &vlen));
		uint64_t val = 0;
		for (size_t i = 0; i < vlen; i++) val = (val << 8) | der[off + i];
		if (klen == tlen && memcmp(key, target, tlen) == 0) return val;
		off = send;
	}
	assert(!"key not found");
	return 0;
}

using Buffer = std::vector<uint8_t>;

static Buffer tlv(uint8_t tag, Buffer value) {
	assert(value.size() < 256);
	Buffer encoded{tag};
	if (value.size() > 127) encoded.push_back(0x81);
	encoded.push_back(value.size());
	encoded.insert(encoded.end(), value.begin(), value.end());
	return encoded;
}

static Buffer dictionary(std::initializer_list<std::pair<const char *, Buffer>> fields) {
	Buffer body;
	for (auto &field : fields) {
		Buffer pair = tlv(12, Buffer(field.first, field.first + strlen(field.first)));
		pair.insert(pair.end(), field.second.begin(), field.second.end());
		Buffer sequence = tlv(48, pair);
		body.insert(body.end(), sequence.begin(), sequence.end());
	}
	return tlv(49, body);
}

static bool host_ctr(const uint8_t *key, const uint8_t *iv, MiniAKSRef::Bytes input, uint8_t *output) {
	CCCryptorRef cipher = nullptr;
	assert(CCCryptorCreateWithMode(kCCEncrypt, kCCModeCTR, kCCAlgorithmAES, ccNoPadding,
	    iv, key, 32, nullptr, 0, 0, kCCModeOptionCTR_BE, &cipher) == kCCSuccess);
	size_t bytes = 0;
	assert(CCCryptorUpdate(cipher, input.data, input.len, output, input.len, &bytes) == kCCSuccess);
	CCCryptorRelease(cipher);
	return bytes == input.len;
}

static void test_ref_key() {
	using namespace MiniAKSRef;
	uint8_t root[32], output[320];
	test_rng(nullptr, root, sizeof(root));
	Writer reply = {output, sizeof(output), 0};
	auto call = [&](Buffer wire) -> int32_t {
		Request request = {};
		reply.used = 0;
		int32_t status = request.parse({wire.data(), wire.size()});
		return status ? status : process(request, root, kCB, host_ctr, reply);
	};
	Buffer allow{1,1,1}, deny{1,1,0}, op{12,2,'o','c'};
	Buffer external = dictionary({{"acl", dictionary({{"dacl", allow}})}});
	Buffer create = dictionary({{"acmh",tlv(4,Buffer(16,1))}, {"bc",{2,1,10}}, {"ed",external}, {"kt",{2,1,0}}, {"o",op}});
	assert(create.size() == 83 && external.size() == 22);
	assert(call(create) == 0);
	Buffer blob(output, output + reply.used);
	Buffer plain(32, 42);
	Buffer encrypt = dictionary({{"rk",blob}, {"o", {12,2,'o','e'}}, {"d",tlv(4,plain)}});
	assert(call(encrypt) == 0);
	Buffer cipher(output, output + reply.used);
	assert(call(encrypt) == 0 && memcmp(output, cipher.data(), cipher.size()));
	auto read = [&]() { return call(dictionary({{"rk",blob}, {"o", {12,2,'o','d'}}, {"d",cipher}})); };
	assert(read() == 0 && Buffer(output, output + reply.used) == tlv(4,plain));
	assert(call(dictionary({{"rk",blob}, {"o", {12,4,'o','d','e','l'}}})) == 0 && !reply.used);
	assert(call(dictionary({{"o",{12,4,'o','c','w','e'}}, {"bc",{2,1,10}}, {"kt",{2,1,0}},
	    {"ed",external}, {"d",tlv(4,plain)}})) == 0);
	Bytes pair, sealed, created;
	Bytes combined{output, reply.used};
	assert(combined.unpack(48, pair) && pair.take(4, sealed) && pair.take(4, created) && !pair.len);
	blob.assign(created.data, created.data + created.len);
	cipher.assign(sealed.data, sealed.data + sealed.len);
	assert(read() == 0 && Buffer(output, output + reply.used) == tlv(4,plain));
	root[0] ^= 1;
	assert(read() == decodeError && !reply.used);
	root[0] ^= 1;
	for (size_t index = 2; index < cipher.size(); index++) {
		cipher[index] ^= 1;
		assert(read() == decodeError && !reply.used);
		cipher[index] ^= 1;
	}
	blob.back() ^= 1;
	assert(read() == decodeError);
	assert(call(create) == 0);
	blob.assign(output, output + reply.used);
	assert(read() == decodeError);
	for (auto acl : {dictionary({{"dacl",deny}}), dictionary({{"dacl",allow},{"od",deny}}),
	    dictionary({{"dacl",allow},{"dacl",allow}}), dictionary({{"od",allow}}), dictionary({{"prp",allow}}),
	    dictionary({{"oe", dictionary({{"pk",allow}})}})}) {
		assert(call(dictionary({{"bc",{2,1,10}}, {"ed",dictionary({{"acl",acl}})}, {"kt",{2,1,0}}, {"o",op}})) == unsupported);
	}
	assert(call(dictionary({{"bc",{2,1,12}}, {"ed",external}, {"kt",{2,1,0}}, {"o",op}})) == unsupported);
	create.pop_back();
	assert(call(create) == invalid);
}

int main(void) {
	test_ref_key();
	/* 1. SHA-256 ("abc") RFC 6234 vector */
	uint8_t h[32];
	mini_aks_sha256((const uint8_t *)"abc", 3, h);
	assert(hex_eq(h, "@SHA256_ABC@"));

	/* 2. PBKDF2-HMAC-SHA256 RFC 6070 / OpenSSL test vector: password="password", salt="salt", c=2 */
	mini_aks_pbkdf2_sha256((const uint8_t *)"password", 8, (const uint8_t *)"salt", 4, 2, h);
	assert(hex_eq(h, "@PBKDF2_VEC@"));

	/* 3. keybagd --init first-boot handshake (no systembag.kb on disk) */
	MiniAKSState st;
	mini_aks_init(&st);
	int32_t handle = -1;
	/* 1st call from keybagd -> NotFound so keybagd tries filesystem */
	assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnNotFound);
	/* 2nd call from keybagd (after file missing) -> lazy default bag, NO reboot! */
	assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnSuccess && handle == 0);
	assert(st.sys_loaded && !st.bags[0].has_passcode);
	assert(mini_aks_compute_state_flags(&st.bags[0], 100) == 0x6);
	assert(mini_aks_compute_lock_state(&st.bags[0], 100) == kMiniAKSLockDisabled);

	/* 4. Two-phase set passcode: "" -> "123456" */
	int32_t temp = -1;
	assert(mini_aks_change_secret(&st, 0, NULL, 0, (const uint8_t *)"123456", 6, 100, &kCB, NULL, &temp) == 0);
	assert(temp >= 1);
	uint8_t saved[512];
	size_t saved_len = sizeof(saved);
	assert(mini_aks_save_bag(&st, temp, saved, &saved_len) == 0 && saved_len == kMiniAKSBagBlobSize);
	bool changed = false;
	assert(mini_aks_set_system(&st, temp, 0, (const uint8_t *)"123456", 6, &changed) == 0 && changed);
	assert(mini_aks_unload_bag(&st, temp) == 0);
	assert(st.bags[0].has_passcode && !st.bags[0].locked && st.bags[0].unlocked_since_boot);
	assert(mini_aks_compute_state_flags(&st.bags[0], 100) == kMiniAKSStateBeenUnlocked);
	assert(mini_aks_compute_lock_state(&st.bags[0], 100) == kMiniAKSLockUnlocked);

	/* 5. Lock, wrong passcode counter + backoff, then correct unlock */
	assert(mini_aks_lock_device(&st, 0, true, 105, &changed) == 0 && changed);
	assert(mini_aks_compute_state_flags(&st.bags[0], 105) == (kMiniAKSStateLocked | kMiniAKSStateBeenUnlocked));
	assert(mini_aks_compute_lock_state(&st.bags[0], 105) == kMiniAKSLockLocked);

	for (int i = 1; i <= 4; i++) {
		assert(mini_aks_unlock_device(&st, 0, (const uint8_t *)"000000", 6, 110, &changed) == kMiniAKSReturnBadPassword);
		assert(st.bags[0].failed_attempts == (uint32_t)i);
		assert(mini_aks_backoff_remaining(&st.bags[0], 110) == 0);
	}
	/* 5th failure triggers 60s backoff */
	assert(mini_aks_unlock_device(&st, 0, (const uint8_t *)"000000", 6, 110, &changed) == kMiniAKSReturnBadPassword);
	assert(st.bags[0].failed_attempts == 5);
	assert(mini_aks_backoff_remaining(&st.bags[0], 110) == 60);
	/* During backoff, even correct passcode returns Busy */
	assert(mini_aks_unlock_device(&st, 0, (const uint8_t *)"123456", 6, 130, &changed) == kMiniAKSReturnBusy);
	/* Check multi-byte DER device state encoding (backoff=40, sfa=5, sls=1) */
	uint8_t der[256];
	size_t der_len = mini_aks_encode_device_state(&st.bags[0], 130, der, sizeof(der));
	assert(der_len > 0);
	assert(find_der_val(der, der_len, "sb") == 40);
	assert(find_der_val(der, der_len, "sfa") == 5);
	assert(find_der_val(der, der_len, "sls") == kMiniAKSLockLocked);
	/* After backoff expires (170), correct passcode unlocks and clears attempts */
	assert(mini_aks_unlock_device(&st, 0, (const uint8_t *)"123456", 6, 170, &changed) == 0 && changed);
	assert(!st.bags[0].locked && st.bags[0].failed_attempts == 0);

	/* 6. Reboot persistence: fresh kernel state loads saved blob via keybagd --init */
	MiniAKSState boot2;
	mini_aks_init(&boot2);
	assert(mini_aks_get_system(&boot2, true, &handle) == kMiniAKSReturnNotFound);
	int32_t loaded = -1;
	assert(mini_aks_load_bag(&boot2, saved, saved_len, &loaded) == 0 && loaded >= 1);
	assert(mini_aks_set_system(&boot2, loaded, 0, NULL, 0, &changed) == 0);
	assert(mini_aks_unload_bag(&boot2, loaded) == 0);
	/* Second aks_get_system(0) returns 0, bag is locked BFU (ss = 0x01, sls = 1) */
	assert(mini_aks_get_system(&boot2, true, &handle) == 0 && handle == 0);
	assert(mini_aks_compute_state_flags(&boot2.bags[0], 10) == kMiniAKSStateLocked);
	assert(mini_aks_compute_lock_state(&boot2.bags[0], 10) == kMiniAKSLockLocked);
	assert(mini_aks_verify_password(&boot2, 0, (const uint8_t *)"123456", 6, 11) == 0);
	assert(mini_aks_compute_state_flags(&boot2.bags[0], 11) == kMiniAKSStateLocked);
	assert(mini_aks_compute_lock_state(&boot2.bags[0], 11) == kMiniAKSLockLocked);
	/* Corrupt blob rejected */
	saved[20] ^= 0xff;
	assert(mini_aks_load_bag(&boot2, saved, saved_len, &loaded) == kMiniAKSReturnBadArgument);
	/* Unlock BFU with saved passcode -> transitions to unlocked_since_boot = true */
	assert(mini_aks_unlock_device(&boot2, 0, (const uint8_t *)"123456", 6, 15, &changed) == 0 && changed);
	assert(mini_aks_compute_state_flags(&boot2.bags[0], 15) == kMiniAKSStateBeenUnlocked);
	assert(mini_aks_lock_device(&boot2, 0, false, 16, &changed) == 0 && changed);
	assert(mini_aks_compute_lock_state(&boot2.bags[0], 16) == kMiniAKSLockLocked);
	assert(mini_aks_lock_device(&boot2, 0, false, 17, &changed) == 0 && !changed);
	assert(mini_aks_unlock_device(&boot2, 0, NULL, 0, 18, &changed) == kMiniAKSReturnBadPassword && !changed);
	assert(mini_aks_compute_lock_state(&boot2.bags[0], 18) == kMiniAKSLockLocked);
	assert(mini_aks_unlock_device(&boot2, 0, (const uint8_t *)"123456", 6, 19, &changed) == 0 && changed);

	/* 7. Change passcode ("123456" -> "654321") and then remove ("654321" -> "") */
	assert(mini_aks_change_secret(&boot2, 0, (const uint8_t *)"wrong", 5, (const uint8_t *)"654321", 6, 20, &kCB, NULL, &temp) == kMiniAKSReturnBadPassword);
	assert(mini_aks_change_secret(&boot2, 0, (const uint8_t *)"123456", 6, (const uint8_t *)"654321", 6, 20, &kCB, NULL, &temp) == 0);
	assert(mini_aks_set_system(&boot2, temp, 0, (const uint8_t *)"654321", 6, &changed) == 0);
	assert(mini_aks_unload_bag(&boot2, temp) == 0);
	assert(mini_aks_verify_password(&boot2, 0, (const uint8_t *)"654321", 6, 25) == 0);
	assert(mini_aks_change_secret(&boot2, 0, (const uint8_t *)"654321", 6, NULL, 0, 30, &kCB, NULL, &temp) == 0);
	assert(mini_aks_set_system(&boot2, temp, 0, NULL, 0, &changed) == 0);
	assert(mini_aks_unload_bag(&boot2, temp) == 0);
	assert(!boot2.bags[0].has_passcode && mini_aks_compute_lock_state(&boot2.bags[0], 30) == kMiniAKSLockDisabled);

	/* 8. Configuration DER roundtrip with >127 values (gp=300, bd=600, mua=6) */
	MiniAKSBag cfg = boot2.bags[0];
	cfg.backoff_delay = 600;
	cfg.grace_period = 300;
	cfg.max_unlock_attempts = 6;
	size_t clen = mini_aks_encode_configuration(&cfg, der, sizeof(der));
	assert(clen > 0);
	assert(mini_aks_apply_config_der(&boot2.bags[0], der, clen));
	assert(boot2.bags[0].backoff_delay == 600 && boot2.bags[0].grace_period == 300 && boot2.bags[0].max_unlock_attempts == 6);

	/* 9. Packed buffer unpack for aks_verify_password_with_opts */
	uint8_t packed[4 + 4 + 8 + 4];
	memset(packed, 0, sizeof(packed));
	mini_aks_wr32le(packed + 0, 2);
	mini_aks_wr32le(packed + 4, 6);
	memcpy(packed + 8, "654321", 6);
	const uint8_t * sec = NULL;
	size_t slen = 0;
	assert(mini_aks_unpack_verify_buf(packed, sizeof(packed), &sec, &slen));
	assert(slen == 6 && memcmp(sec, "654321", 6) == 0);
	const uint8_t *handleBytes = NULL;
	size_t handleLen = 0;
	assert(!mini_aks_unpack_verify_buf(packed, sizeof(packed) - 1, &sec, &slen, &handleBytes, &handleLen));
	mini_aks_wr32le(packed + 16, 16);
	assert(!mini_aks_unpack_verify_buf(packed, sizeof(packed), &sec, &slen, &handleBytes, &handleLen));

	printf("test-mini-aks: all assertions passed\n");
	return 0;
}
'''


def main():
    sha_abc = hashlib.sha256(b"abc").hexdigest()
    pbkdf2_vec = hashlib.pbkdf2_hmac("sha256", b"password", b"salt", 2, dklen=32).hex()
    code = HARNESS.replace("@SHA256_ABC@", sha_abc).replace("@PBKDF2_VEC@", pbkdf2_vec)
    with tempfile.TemporaryDirectory(prefix="mini-aks-test-") as td:
        src = os.path.join(td, "test.cpp")
        exe = os.path.join(td, "test")
        with open(src, "w", encoding="utf-8") as f:
            f.write(code)
        subprocess.check_call(
            ["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", INC_DIR, src, "-o", exe]
        )
        subprocess.check_call([exe])


if __name__ == "__main__":
    main()
