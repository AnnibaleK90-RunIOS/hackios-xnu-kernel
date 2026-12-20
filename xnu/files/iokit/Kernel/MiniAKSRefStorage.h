#pragma once

#include <sys/fcntl.h>
#include <sys/mount.h>
#include <sys/proc_private.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
#include <corecrypto/ccmode.h>
#include <corecrypto/ccmode_impl.h>

extern "C" const struct ccmode_ctr mc_aes_ctr_crypt;

namespace MiniAKSRef {

static bool
cryptCTR(const uint8_t *key, const uint8_t *iv, Bytes input, uint8_t *output)
{
	alignas(16) uint8_t storage[512];
	ccctr_ctx *context = (ccctr_ctx *)storage;
	const struct ccmode_ctr *mode = &mc_aes_ctr_crypt;
	bool success = mode->size <= sizeof(storage) && !mode->init(mode, context, 32, key, iv) &&
	    !mode->ctr(context, input.len, input.data, output);
	mini_aks_zero(storage, sizeof(storage));
	return success;
}

static bool
isKeychainService()
{
	vnode_t actual = proc_getexecutablevnode(current_proc());
	if (!actual) {
		return false;
	}
	vnode_t expected = NULLVP;
	bool matches = false;
	if (!vnode_lookup("/usr/libexec/securityd", VNODE_LOOKUP_NOFOLLOW_ANY, &expected, vfs_context_kernel())) {
		matches = actual == expected;
		vnode_put(expected);
	}
	vnode_put(actual);
	return matches;
}

static int
transferKey(vnode_t file, vnode_t directory, bool create, uint8_t key[32])
{
	vfs_context_t context = vfs_context_kernel();
	struct vnode_attr attributes = {};
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_uid);
	VATTR_WANTED(&attributes, va_mode);
	VATTR_WANTED(&attributes, va_nlink);
	VATTR_WANTED(&attributes, va_data_size);
	if (!vnode_isreg(file) || vnode_mount(file) != vnode_mount(directory) ||
	    vnode_getattr(file, &attributes, context) || !VATTR_IS_SUPPORTED(&attributes, va_uid) ||
	    !VATTR_IS_SUPPORTED(&attributes, va_mode) || !VATTR_IS_SUPPORTED(&attributes, va_nlink) ||
	    !VATTR_IS_SUPPORTED(&attributes, va_data_size) || attributes.va_uid ||
	    (attributes.va_mode & 07777) != 0600 || attributes.va_nlink != 1 ||
	    attributes.va_data_size != (create ? 0 : 32)) {
		return EACCES;
	}
	if (create) {
		read_random(key, 32);
	}
	int residual = 0;
	int error = vn_rdwr(create ? UIO_WRITE : UIO_READ, file, (caddr_t)key, 32, 0, UIO_SYSSPACE,
	    create ? IO_SYNC | IO_UNIT : 0, vfs_context_ucred(context), &residual, vfs_context_proc(context));
	static const uint8_t zero[32] = {};
	if (error || residual || mini_aks_ct_eq(key, zero, 32)) {
		return EIO;
	}
	if (create) {
		error = VNOP_FSYNC(file, MNT_WAIT, context);
		if (!error) {
			error = VNOP_FSYNC(directory, MNT_WAIT, context);
		}
	}
	return error;
}

static int
loadKey(uint8_t key[32], bool allowCreate)
{
	static const char path[] = "/private/var/.mini-aks-ref-v1";
	vfs_context_t context = vfs_context_kernel();
	vnode_t directory = NULLVP, file = NULLVP;
	int error = vnode_lookup("/private/var", VNODE_LOOKUP_NOFOLLOW_ANY, &directory, context);
	if (error) {
		return error;
	}
	if (!vnode_isdir(directory) || !vnode_isvroot(directory)) {
		vnode_put(directory);
		return EXDEV;
	}
	bool create = false;
	error = vnode_open(path, FREAD | O_NONBLOCK, 0, VNODE_LOOKUP_NOFOLLOW_ANY, &file, context);
	if (error == ENOENT && allowCreate) {
		create = true;
		error = vnode_open(path, FWRITE | O_NONBLOCK | O_CREAT | O_EXCL, 0600,
		    VNODE_LOOKUP_NOFOLLOW_ANY, &file, context);
	}
	if (!error) {
		error = transferKey(file, directory, create, key);
		int closeError = vnode_close(file, create ? FWRITE : FREAD, context);
		if (!error) {
			error = closeError;
		}
	}
	vnode_put(directory);
	return error;
}

}
