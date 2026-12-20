#pragma once

#include "MiniAppleKeyStoreCore.h"

namespace MiniAKSRef {

enum : int32_t {
	unsupported = (int32_t)0xe00002c7,
	invalid = (int32_t)0xe00002c2,
	decodeError = (int32_t)0xe007c013,
};

struct Bytes {
	const uint8_t *data;
	size_t len;

	bool equals(const char *text) const
	{
		return len == strlen(text) && data && !memcmp(data, text, len);
	}

	bool take(uint8_t tag, Bytes &part)
	{
		size_t offset = 1, length = 0;
		if (len < 2 || data[0] != tag || !mini_aks_der_read_len(data, len, &offset, &length) ||
		    (offset > 2 && (length < 128 || !data[2]))) {
			return false;
		}
		part = { data + offset, length };
		data += offset + length;
		len -= offset + length;
		return true;
	}

	bool unpack(uint8_t tag, Bytes &part) const
	{
		Bytes copy = *this;
		return copy.take(tag, part) && !copy.len;
	}

	bool number(uint8_t value) const
	{
		Bytes body;
		return unpack(2, body) && body.len == 1 && body.data[0] == value;
	}
};

struct Dict {
	struct Entry {
		Bytes key, value;
	};
	Entry entries[10];
	size_t count;

	Bytes get(const char *key) const
	{
		for (size_t index = 0; index < count; index++) {
			if (entries[index].key.equals(key)) {
				return entries[index].value;
			}
		}
		return {};
	}

	bool parse(Bytes encoded)
	{
		Bytes body;
		count = 0;
		if (!encoded.unpack(0x31, body)) {
			return false;
		}
		while (body.len) {
			Bytes pair, key, value;
			if (count == 10 || !body.take(0x30, pair) || !pair.take(0x0c, key) || !key.len ||
			    key.len > 16 || !pair.len || !pair.unpack(pair.data[0], value)) {
				return false;
			}
			for (size_t index = 0; index < count; index++) {
				Bytes previous = entries[index].key;
				if (key.len == previous.len && !memcmp(key.data, previous.data, key.len)) {
					return false;
				}
			}
			entries[count++] = {key, pair};
		}
		return true;
	}
};

static inline bool
allows(Bytes external, const char *operation)
{
	Dict fields;
	if (!fields.parse(external) || fields.count != 1 || !fields.parse(fields.get("acl"))) {
		return false;
	}
	for (size_t index = 0; index < fields.count; index++) {
		Bytes key = fields.entries[index].key, flag;
		if (!(key.equals("dacl") || key.equals("oe") || key.equals("od") || key.equals("odel")) ||
		    !fields.entries[index].value.unpack(1, flag) || flag.len != 1 ||
		    (flag.data[0] != 1 && flag.data[0] != 0xff)) {
			return false;
		}
	}
	return fields.get(operation).data || fields.get("dacl").data;
}

struct Writer {
	uint8_t *data;
	size_t capacity;
	size_t used;

	bool put(Bytes bytes)
	{
		if (!bytes.len || bytes.len > capacity - used) {
			return false;
		}
		memcpy(data + used, bytes.data, bytes.len);
		used += bytes.len;
		return true;
	}

	bool header(uint8_t tag, size_t length)
	{
		if (length > 255 || capacity - used < length + (length > 127 ? 3 : 2)) {
			return false;
		}
		data[used++] = tag;
		if (length > 127) {
			data[used++] = 0x81;
		}
		data[used++] = (uint8_t)length;
		return true;
	}

	bool octet(Bytes bytes)
	{
		return header(4, bytes.len) && put(bytes);
	}
};

struct Request {
	Bytes external, input, identity;
	bool create, encrypt, remove;

	int32_t parse(Bytes request)
	{
		Dict fields;
		Bytes operation;
		if (!fields.parse(request) || !fields.get("o").unpack(0x0c, operation)) {
			return invalid;
		}
		create = operation.equals("oc") || operation.equals("ocwe");
		encrypt = operation.equals("oe") || operation.equals("ocwe");
		remove = operation.equals("odel");
		if (!create && !encrypt && !remove && !operation.equals("od")) {
			return unsupported;
		}
		if (encrypt || operation.equals("od")) {
			if (!fields.get("d").unpack(4, input) || !input.len ||
			    (encrypt ? input.len > 64 : input.len <= 48 || input.len > 112)) {
				return invalid;
			}
		}
		if (create) {
			if (fields.get("rk").data || !fields.get("bc").number(10) || !fields.get("kt").number(0)) {
				return unsupported;
			}
			external = fields.get("ed");
			if (fields.get("ad").data) {
				return invalid;
			}
		} else {
			Bytes blob = fields.get("rk");
			if (!fields.parse(blob) || fields.count != 2) {
				return decodeError;
			}
			external = fields.get("ed");
			if (!fields.parse(fields.get("rk")) || fields.count != 4 || !fields.get("bc").number(10) ||
			    !fields.get("kv").number(1) || !fields.get("kt").number(0) ||
			    !fields.get("id").unpack(4, identity) || identity.len != 48) {
				return decodeError;
			}
		}
		if (external.len > 48 || !allows(external, remove ? "odel" : (encrypt || create) ? "oe" : "od")) {
			return unsupported;
		}
		return 0;
	}
};

static inline bool
makeBlob(Writer &blob, Bytes external, Bytes identity)
{
	static const uint8_t ed[] = { 12, 2, 'e', 'd' };
	static const uint8_t rk[] = { 12, 2, 'r', 'k' };
	static const uint8_t id[] = { 12, 2, 'i', 'd' };
	uint8_t inner[96];
	size_t used = mini_aks_der_put_u64(inner, sizeof(inner), 0, "bc", 10);
	used = mini_aks_der_put_u64(inner, sizeof(inner), used, "kt", 0);
	used = mini_aks_der_put_u64(inner, sizeof(inner), used, "kv", 1);
	size_t innerSize = used + 8 + identity.len;
	return blob.header(0x31, 6 + external.len + 8 + innerSize) &&
	       blob.header(0x30, 4 + external.len) && blob.put({ed, sizeof(ed)}) && blob.put(external) &&
	       blob.header(0x30, 6 + innerSize) && blob.put({rk, sizeof(rk)}) && blob.header(0x31, innerSize) &&
	       blob.put({inner, used}) && blob.header(0x30, 6 + identity.len) && blob.put({id, sizeof(id)}) && blob.octet(identity);
}

struct Material {
	uint8_t encryption[32], authentication[32];
	~Material() { mini_aks_zero(this, sizeof(*this)); }
};

using Cipher = bool (*)(const uint8_t *, const uint8_t *, Bytes, uint8_t *);

static inline int32_t
process(const Request &request, const uint8_t root[32], const MiniAKSCallbacks &callbacks, Cipher crypt, Writer &reply)
{
	uint8_t identity[48];
	if (request.create) {
		callbacks.fill_random(NULL, identity, 16);
	} else {
		memcpy(identity, request.identity.data, 16);
	}
	static const uint8_t domain[] = "HKRK-v1:bag0:cku:sym";
	Material keys;
	mini_aks_hmac_sha256(root, 32, domain, sizeof(domain), identity, 16, keys.authentication);
	mini_aks_hmac_sha256(keys.authentication, 32, request.external.data, request.external.len, NULL, 0, identity + 16);
	if (!request.create && !mini_aks_ct_eq(identity, request.identity.data, sizeof(identity))) {
		return decodeError;
	}
	if (request.remove) {
		return 0;
	}
	uint8_t encoded[160];
	Writer blob = {encoded, sizeof(encoded), 0};
	if (request.create) {
		if (!makeBlob(blob, request.external, {identity, sizeof(identity)})) {
			return kMiniAKSReturnNoSpace;
		}
		if (!request.encrypt) {
			return reply.put({encoded, blob.used}) ? 0 : kMiniAKSReturnNoSpace;
		}
	}
	static const uint8_t enc[] = "HKRK-CTR", mac[] = "HKRK-MAC";
	mini_aks_hmac_sha256(root, 32, enc, sizeof(enc), identity, sizeof(identity), keys.encryption);
	mini_aks_hmac_sha256(root, 32, mac, sizeof(mac), identity, sizeof(identity), keys.authentication);
	Bytes input = request.input;
	uint8_t tag[32];
	if (!request.encrypt) {
		mini_aks_hmac_sha256(keys.authentication, 32, input.data, input.len - 32, NULL, 0, tag);
		if (!mini_aks_ct_eq(tag, input.data + input.len - 32, 32)) {
			return decodeError;
		}
		if (!reply.header(4, input.len - 48)) {
			return kMiniAKSReturnNoSpace;
		}
		if (!crypt(keys.encryption, input.data, {input.data + 16, input.len - 48}, reply.data + reply.used)) {
			return kMiniAKSReturnError;
		}
		reply.used += input.len - 48;
		return 0;
	}
	uint8_t cipher[114];
	Writer payload = {cipher, sizeof(cipher), 0};
	if (!payload.header(4, input.len + 48)) {
		return kMiniAKSReturnNoSpace;
	}
	uint8_t *iv = cipher + payload.used;
	callbacks.fill_random(NULL, iv, 16);
	if (!crypt(keys.encryption, iv, input, iv + 16)) {
		return kMiniAKSReturnError;
	}
	mini_aks_hmac_sha256(keys.authentication, 32, iv, input.len + 16, NULL, 0, iv + 16 + input.len);
	payload.used += input.len + 48;
	if (!request.create) {
		return reply.put({cipher, payload.used}) ? 0 : kMiniAKSReturnNoSpace;
	}
	size_t total = payload.used + blob.used + 4 + (blob.used > 127);
	return reply.header(0x30, total) && reply.octet({cipher, payload.used}) && reply.octet({encoded, blob.used}) ?
	       0 : kMiniAKSReturnNoSpace;
}

}
