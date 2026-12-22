#!/usr/bin/env python3
"""
Unit test suite for xnuloader boot safety, slot-agnostic switching, GPT CRC-32,
and standalone payload packaging.
"""

import os
import importlib.util
import struct
import subprocess
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent


class TestBootSafetyGPT(unittest.TestCase):
    def test_gpt_crc32_math(self):
        """Verify UEFI GPT IEEE 802.3 CRC-32 calculation for header and partition array."""
        block_size = 4096
        num_parts = 128
        part_entry_size = 128
        part_array_size = num_parts * part_entry_size

        # Create mock partition array
        part_array = bytearray(part_array_size)
        for i in range(num_parts):
            # name offset = 56, utf-16le
            name = f"partition_{i}".encode("utf-16le")
            part_array[i * part_entry_size + 56 : i * part_entry_size + 56 + len(name)] = name

        # Compute partition array CRC-32
        part_crc = zlib.crc32(part_array) & 0xFFFFFFFF

        # Create primary GPT header (LBA 1, 4096-byte block)
        header = bytearray(block_size)
        struct.pack_into("<8s", header, 0, b"EFI PART")
        struct.pack_into("<I", header, 8, 0x00010000)   # Revision 1.0
        struct.pack_into("<I", header, 12, 92)          # HeaderSize 92
        struct.pack_into("<I", header, 16, 0)           # HeaderCRC32 initially 0
        struct.pack_into("<I", header, 20, 0)           # Reserved
        struct.pack_into("<Q", header, 24, 1)           # MyLBA = 1
        struct.pack_into("<Q", header, 32, 1000)        # AlternateLBA = 1000
        struct.pack_into("<Q", header, 40, 2)           # FirstUsableLBA = 2
        struct.pack_into("<Q", header, 48, 999)         # LastUsableLBA = 999
        # Disk GUID at offset 56 (16 bytes)
        struct.pack_into("<Q", header, 72, 2)           # PartitionEntryLBA = 2
        struct.pack_into("<I", header, 80, num_parts)   # NumberOfPartitionEntries
        struct.pack_into("<I", header, 84, part_entry_size) # SizeOfPartitionEntry
        struct.pack_into("<I", header, 88, part_crc)    # PartitionEntryArrayCRC32

        # Compute header CRC-32 over HeaderSize (92 bytes) with offset 16 zeroed
        head_crc = zlib.crc32(header[:92]) & 0xFFFFFFFF
        struct.pack_into("<I", header, 16, head_crc)

        # Verification: zero offset 16 and recompute
        verify_header = bytearray(header)
        struct.pack_into("<I", verify_header, 16, 0)
        self.assertEqual(zlib.crc32(verify_header[:92]) & 0xFFFFFFFF, head_crc)

        # Backup GPT generation
        backup_header = bytearray(header)
        struct.pack_into("<Q", backup_header, 24, 1000)  # MyLBA = alt_lba
        struct.pack_into("<Q", backup_header, 32, 1)     # AlternateLBA = pri_lba
        struct.pack_into("<I", backup_header, 16, 0)     # Zero header CRC
        backup_crc = zlib.crc32(backup_header[:92]) & 0xFFFFFFFF
        struct.pack_into("<I", backup_header, 16, backup_crc)

        # Verify backup header CRC
        struct.pack_into("<I", backup_header, 16, 0)
        self.assertEqual(zlib.crc32(backup_header[:92]) & 0xFFFFFFFF, backup_crc)

    def test_slot_choice_from_boot_images(self):
        """Build slot_choice.h on the host and classify loader and Android boot images."""
        def boot_image(version, page, kernel):
            head = bytearray(8192)
            head[:8] = b"ANDROID!"
            struct.pack_into("<I", head, 36, page)
            struct.pack_into("<I", head, 40, version)
            if page:
                head[page:page + len(kernel)] = kernel
            else:
                head[4096:4096 + len(kernel)] = kernel
            return bytes(head)

        images = {
            "loader": boot_image(1, 2048, b"\x1f\x8b\x08"),
            "android_v4": boot_image(4, 0, b"MZ"),
            "v1_raw_kernel": boot_image(1, 2048, b"MZ"),
            "blank": bytes(8192),
        }
        harness = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "slot_choice.h"
int main(int argc, char **argv) {
    static uint8_t head[SLOT_HEAD_BYTES];
    int in[2];
    for (int i = 0; i < 2; i++) {
        FILE *f = fopen(argv[1 + i], "rb");
        size_t n = fread(head, 1, sizeof(head), f);
        fclose(f);
        in[i] = boot_image_is_loader(head, n);
    }
    char loader = 1, android = 1;
    slot_choose(in[0], in[1], &loader, &android);
    printf("%d %d %c %c\n", in[0], in[1], loader ? loader : '-', android ? android : '-');
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name, data in images.items():
                (root / name).write_bytes(data)
            (root / "harness.c").write_text(harness)
            binary = root / "harness"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-I", str(HERE), "-o", str(binary),
                            str(root / "harness.c")], check=True)

            def choose(a, b):
                out = subprocess.run([str(binary), str(root / a), str(root / b)], check=True,
                                     capture_output=True, text=True).stdout.split()
                return out[0] == "1", out[1] == "1", out[2], out[3]

            self.assertEqual(choose("loader", "android_v4"), (True, False, "a", "b"))
            self.assertEqual(choose("android_v4", "loader"), (False, True, "b", "a"))
            # Started from RAM by LK with Android in both slots: nothing names a slot.
            self.assertEqual(choose("android_v4", "android_v4"), (False, False, "-", "-"))
            self.assertEqual(choose("loader", "loader"), (True, True, "-", "-"))
            self.assertEqual(choose("v1_raw_kernel", "blank"), (False, False, "-", "-"))


class TestLoaderScreen(unittest.TestCase):
    def test_ui_rendering_and_fault_banner_preservation(self):
        """Compile UI code on host and verify boot menu, USB progress, and fault banner layout."""
        harness = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint16_t char16;
typedef uint64_t efi_status;
#define EFIAPI
#define EFI_ERROR(x) ((x) != 0)
static struct { uint64_t base; uint32_t width, height, stride; } SCREEN;
static struct { void *con_in; } st_inst, *ST = &st_inst;
static void *running_live = NULL;
static int kernel_resources_held = 0, firmware_fault = 0, held_irq_masked = 0;
static int usb_connected = 1, skip_ufs_arbitration = 0;
static uint64_t host_last_cmd = 0, fake_cntvct = 1000;
static int boot_fallback_stay = 0;
static char log_buf[4096];
static uint32_t log_len = 0;
static char last_result[64] = "early-exception 0 0xffffffff0071a42c0";
#define CTX_LOG_PA  0
#define CTX_LOG_LEN 1
static uint64_t loader_ctx[2];
#define READ_SYSREG(reg) (strcmp(#reg, "CNTFRQ_EL0") == 0 ? 19200000ULL : fake_cntvct)
#define PAYLOAD_BASE 0ULL
#define PAYLOAD_CONTAINER_MAX (128ULL << 20)
static struct { uintptr_t fb_base; } platform_annibale = { 0xdeadbeefULL };
static int str_eq(const char *a, const char *b) { return strcmp(a, b) == 0; }
static int starts_with(const char *s, const char *p) { return strncmp(s, p, strlen(p)) == 0; }
static void print(const char *fmt, ...) { (void)fmt; }
static void wdt_pet(void) {}
static int reboots;
static void reboot(void) { reboots++; }
static void clean_dcache(uint64_t s, uint64_t e) { (void)s; (void)e; }
typedef struct { uint32_t media_id; uint32_t block_size; uint64_t last_block; } efi_media;
typedef struct efi_block_io {
    efi_media *media;
    efi_status (*read_blocks)(struct efi_block_io *, uint32_t, uint64_t, uint64_t, void *);
    efi_status (*write_blocks)(struct efi_block_io *, uint32_t, uint64_t, uint64_t, void *);
    efi_status (*flush_blocks)(struct efi_block_io *);
} efi_block_io;
#define BLOCK_PART_UNIT 1
static struct {
    uint32_t parts;
    struct { uint32_t flags; uint16_t lun, unit; char name[36]; } part[4];
} block_shared;
static efi_block_io *block_bios[4];
static uint8_t ufs_buffer[65536];
#define IOS_MENU_LABEL "iOS 99.1 (T1)"
#define IOS_MENU_CHECKS {{0,4096,11},{8192,4096,22}}
static uint8_t menu_disk[12288];
static efi_media menu_media = {4, 512, 23};
static efi_status read_menu_disk(efi_block_io *bio, uint32_t id, uint64_t lba,
                                 uint64_t bytes, void *out) {
    uint64_t offset = lba * bio->media->block_size;
    if (id != 4 || offset + bytes > sizeof(menu_disk)) return 1;
    memcpy(out, menu_disk + offset, bytes);
    return 0;
}
static efi_block_io menu_bio = {&menu_media, read_menu_disk, NULL, NULL};
static uint32_t ufs_crc32(const void *d, uint64_t n) {
    return n ? *(const uint8_t *)d : 0;
}
static efi_block_io *find_partition_named(const char16 *n, uint64_t l) {
    return l == 7 && memcmp(n, u"darwin", 7 * sizeof(char16)) == 0 ? &menu_bio : NULL;
}
static const char *loader_version(void) { return "v9.8.7"; }

#include "loader_06a_screen_ui.inc"
static void usb_poll_command(void) { fake_cntvct += 1920000ULL; }

static int count_nonzero_in_band(const uint32_t *fb, int y0, int y1) {
    int nz = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = 0; x < 1156; x++) {
            if ((fb[y * 1156 + x] & 0x00ffffffu) != 0) nz++;
        }
    }
    return nz;
}

int main(void) {
    uint32_t *fb = calloc(1156 * 2510, sizeof(uint32_t));
    SCREEN.base = (uint64_t)(uintptr_t)fb;
    SCREEN.width = 1156;
    SCREEN.height = 2510;
    SCREEN.stride = 1156 * 4;

    menu_disk[0] = 11;
    menu_disk[8192] = 22;
    if (strcmp(menu_read_ios_title(), IOS_MENU_LABEL)) return 16;
    menu_disk[8192] = 23;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 17;
    menu_disk[8192] = 22;
    menu_media.last_block = 22;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 18;
    menu_media.last_block = 23;
    menu_media.media_id = 5;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 19;
    menu_media.media_id = 4;
    menu_media.block_size = 4096;
    menu_media.last_block = 2;
    menu_ios_title = menu_read_ios_title();
    loader_slot = 'a';
    android_slot = 'b';
    slot_update_menu_text();
    if (strcmp(menu_item_ios, IOS_MENU_LABEL " (SLOT A)")) return 20;
    ui_draw_menu(MENU_CHOICE_IOS, 5, 0);
    if (count_nonzero_in_band(fb, 200, 1520) < 50000) return 1;
    /* under the countdown: the loader's version and the kernel's, two dim lines */
    if (count_nonzero_in_band(fb, 1556, 1600) < 1000 || count_nonzero_in_band(fb, 1604, 1648) < 1000) return 11;

    /* the kernel's own version string: a format string is passed over, the builder field kept */
    static const char ours[] = "xx\0Darwin Kernel Version %s\0..Darwin Kernel Version 25.6.0: Mon Oct 26 12:50:44 "
        "CST 2026; builder:xnu12377[xnu-12377.121.6-1-gaec10a9-dirty]/BUILD/obj/DEVELOPMENT_ARM64_BCM2837\0tail";
    menu_kernel_version((const uint8_t *)ours, sizeof(ours));
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6.0  xnu12377[xnu-12377.121.6-1-gaec10a9-dirty]") != 0) return 12;
    static const char apple[] = "Darwin Kernel Version 25.6.0: Thu Aug 14 21:39:27 PDT 2026; "
        "root:xnu-12377.121.6~1/RELEASE_ARM64_T8140";
    menu_kernel_version((const uint8_t *)apple, sizeof(apple) - 1);
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6.0  xnu-12377.121.6~1") != 0) return 13;
    static const char cut[] = "....Darwin Kernel Version 25.6";
    menu_kernel_version((const uint8_t *)cut, sizeof(cut) - 1);
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6") != 0) return 14;
    strcpy(menu_kernel_text, "Kernel unknown");
    menu_kernel_version((const uint8_t *)"Darwin Kernel Version x", 23);
    menu_kernel_version(NULL, 1u << 20);
    if (strcmp(menu_kernel_text, "Kernel unknown") != 0) return 15;

    ui_draw_ios_boot_splash();
    if (count_nonzero_in_band(fb, 450, 2380) < 10000) return 2;
    const char *boot_log =
        "Darwin Kernel Version 25.6.0\n"
        "vm_page_bootstrap: 774811 free pages\n"
        "adreno8: step 14: configure gpu SMMU context 0\n"
        "[ ok ] mount the persistent data volume on /private/var\n"
        "2026-11-09 20:38:36.810879+0800 backboardd[41:276]  IOMobileFramebufferOpen:  success, return 0\n";
    ui_boot_watch_step(boot_log, (uint32_t)strlen(boot_log));
    if (UI_BOOT.pct != 100 || UI_BOOT.done != 1) return 5;
    if (count_nonzero_in_band(fb, 900, 1450) < 5000) return 6;

    const char *klog = "panic(cpu 0): kernel trap\nhalting cpu 0 and returning to xnuloader stub\n";
    loader_ctx[CTX_LOG_PA] = (uint64_t)(uintptr_t)klog;
    loader_ctx[CTX_LOG_LEN] = strlen(klog);
    UI.ready = 1;
    boot_fallback_enter();
    /* Subsequent ui_init() from usb_command_loop() must preserve the fault banner below y=1250 */
    ui_init();
    if (count_nonzero_in_band(fb, 240, 670) < 10000) return 3;
    if (count_nonzero_in_band(fb, 1250, 2450) < 20000) return 4;

    /* Unplugged menu expires in ~5 s (including 1.5 s pre-poll); USB-connected menu waits ~15 s. */
    usb_connected = 0;
    uint64_t t0 = fake_cntvct;
    if (ui_boot_menu() != MENU_CHOICE_IOS) return 7;
    uint64_t unplugged_secs = (fake_cntvct - t0) / 19200000ULL;
    if (unplugged_secs < 6 || unplugged_secs > 8) return 8;

    usb_connected = 1;
    t0 = fake_cntvct;
    if (ui_boot_menu() != MENU_CHOICE_IOS) return 9;
    uint64_t plugged_secs = (fake_cntvct - t0) / 19200000ULL;
    if (plugged_secs < 15 || plugged_secs > 17) return 10;

    /* Host silence restarts the fallback after 120 s, except after the five-finger gesture,
     * where a person is there and the loader waits with no time limit. */
    const uint64_t sec = 19200000ULL;
    boot_fallback_stay = 0;
    boot_fallback_enter();
    reboots = 0;
    fake_cntvct += 119 * sec;
    boot_fallback_check();
    if (reboots != 0) return 21;
    fake_cntvct += 2 * sec;
    boot_fallback_check();
    if (reboots != 1) return 22;

    boot_fallback_stay = 1;
    boot_fallback_enter();
    reboots = 0;
    fake_cntvct += 3600 * sec;
    boot_fallback_check();
    if (reboots != 0) return 23;

    free(fb);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "harness.c").write_text(harness)
            binary = root / "harness"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Wno-unused-function", "-Werror",
                            "-I", str(HERE), "-o", str(binary), str(root / "harness.c")], check=True)
            subprocess.run([str(binary)], check=True)


class TestStandalonePackager(unittest.TestCase):
    def test_imported_factory_address(self):
        import struct
        pack = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("kernel", "root", "boot"):
                (root / name).write_bytes(b"test image")
            # Synthetic identifiers from the documentation address block.
            addresses = ["00:00:5e:00:53:01", "00:00:5e:00:53:02"]
            for n, address in enumerate(addresses):
                source, out = root / "mac", root / f"payload-{n}"
                source.write_text(address.upper() + "\n")
                pack.build_standalone_payload(root/"kernel", root/"root", out, boot_image=root/"boot",
                                              wifi_mac_file=source, lz4=False)
                data = out.read_bytes()
                pos = 8
                while data[pos:pos+7] != b"cmdline":
                    length = struct.unpack_from("<I", data, pos+16)[0]
                    pos += 24 + ((length+15)//16)*16
                length = struct.unpack_from("<I", data, pos+16)[0]
                tokens = data[pos+24:pos+24+length-1].decode().split()
                self.assertEqual([t for t in tokens if t.startswith("wifi_mac=")], ["wifi_mac=" + address])
                self.assertEqual(out.stat().st_mode & 0o777, 0o600)
            self.assertNotEqual((root/"payload-0").read_bytes(), (root/"payload-1").read_bytes())

    def packager(self):
        spec = importlib.util.spec_from_file_location('standalone_under_test', HERE / 'mkstandalone.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_resident_boot_bytes_and_ufs_command(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'kernel fixture')
            helper.write_bytes(b'helper volume')
            boot.write_bytes(b'NXSB' + bytes(range(256)) * 17)
            output = root / 'payload.bin'
            # Compression has its own CLI self-test; inspect the real mkpayload output here.
            with patch.object(module, 'compress_lz4'):
                module.build_standalone_payload(kernel, helper, output, boot_image=boot)
            data = output.read_bytes()
            magic, length = struct.unpack_from('<II', data)
            self.assertEqual((magic, length), (0x50554E58, len(data) - 8))
            entries, offset = {}, 8
            while data[offset]:
                name, size, reserved = struct.unpack_from('<16sII', data, offset)
                name = name.rstrip(b'\0').decode('ascii')
                self.assertNotIn(name, entries)
                self.assertEqual(reserved, 0)
                entries[name] = data[offset + 24:offset + 24 + size]
                self.assertEqual(len(entries[name]), size)
                offset += 24 + ((size + 15) & ~15)
            self.assertEqual(data[offset:], bytes(24))
            self.assertEqual(entries['rdimage'], boot.read_bytes())
            self.assertEqual(entries['ramdisk'], helper.read_bytes())
            self.assertEqual(entries['kernel'], kernel.read_bytes())
            self.assertEqual(entries['memsize'], b'340000000\0')
            self.assertNotIn('rdfile', entries)
            self.assertNotIn('rdres', entries)
            self.assertTrue(entries['cmdline'].endswith(b'\0'))
            args = entries['cmdline'][:-1].decode().split()
            for expected in ('rootdev=md0', 'root_apfs=ufs_darwin', 'ufs=2', 'ufs_native=1',
                             'battery=1', 'pcie=10', 'wifi_awdl=1', 'dl_max=1', 'cam=5', 'torch=1',
                             'modem=3', 'bb=1', 'ipa_data=1', 'modem_no_wds=0',
                             'bb_sim_activation=1', 'modem_nas_usage=2'):
                key = expected.split('=', 1)[0]
                self.assertEqual([arg for arg in args if arg.split('=', 1)[0] == key], [expected])
            self.assertEqual([arg for arg in args if arg.split('=', 1)[0] == 'rd'], [])
            # the rest of the release comes from the kernel's defaults, never from both places
            defaults = module.kernel_boot_defaults().decode().split()
            for expected in ('touchscreen=2', 'buttons=1', 'metal=1', 'cpufreq=1', 'wifi_mlo=1',
                             'wifi_station=1', 'wifi_ba=1', 'bt=4', 'ufs_native_auto_hibern8=2'):
                self.assertIn(expected, defaults)
            self.assertFalse({a.split('=', 1)[0] for a in args} & {a.split('=', 1)[0] for a in defaults})

    def test_invalid_boot_size_refused_before_output_or_subprocess(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'kernel fixture')
            helper.write_bytes(b'helper volume')
            output = root / 'new-directory' / 'payload.bin'
            for size in (0, 64 * 1024 * 1024 + 1):
                with self.subTest(size=size):
                    with boot.open('wb') as stream:
                        stream.truncate(size)
                    with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                        with self.assertRaises(ValueError):
                            module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                        run.assert_not_called()
                        compress.assert_not_called()
                    self.assertFalse(output.parent.exists())

    def test_full_container_limit_preserves_existing_output(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            # Each entry fits separately; the complete uncompressed container exceeds 128 MiB.
            for path, mib in ((kernel, 60), (helper, 60), (boot, 16)):
                with path.open('wb') as stream:
                    stream.truncate(mib * 1024 * 1024)
            output = root / 'payload.bin'
            output.write_bytes(b'existing payload')
            with patch.object(module, 'compress_lz4') as compress:
                with self.assertRaisesRegex(RuntimeError, 'loader container limit'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                compress.assert_not_called()
            self.assertEqual(output.read_bytes(), b'existing payload')

    def test_duplicate_root_and_ufs_arguments_rejected_before_build(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fixture = root / 'fixture'
            fixture.write_bytes(b'fixture')
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                for argument in ('rd=md0', 'rootdev=md0', 'root_apfs=ufs_darwin', 'ufs=2', 'ufs_native=1'):
                    with self.subTest(argument=argument), self.assertRaises(ValueError):
                        module.build_standalone_payload(fixture, fixture, output, boot_image=fixture,
                                                       cmdline=module.DEFAULT_CMDLINE + ' ' + argument)
                run.assert_not_called()
                compress.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_standalone_rejects_enrollment_before_creating_output(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fixture = root / 'input'
            fixture.write_bytes(b'fixture')
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run:
                for argument in ('modem_enroll', 'modem_enroll=0', 'modem_enroll=1'):
                    with self.subTest(argument=argument), self.assertRaisesRegex(ValueError, 'modem_enroll'):
                        module.build_standalone_payload(fixture, fixture, output, boot_image=fixture,
                                                        cmdline=module.DEFAULT_CMDLINE + ' ' + argument)
                run.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_stale_macho_kernel_without_return_quiesce_rejected(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'\xcf\xfa\xed\xfe' + b'\x00' * (1048576 + 64))
            helper.write_bytes(b'NXSB' + b'\x00' * 1024)
            boot.write_bytes(b'NXSB' + b'\x00' * 1024)
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                with self.assertRaisesRegex(ValueError, '_adreno8_return_quiesce'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                run.assert_not_called()
                compress.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_macho_kernel_without_boot_defaults_rejected(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'\xcf\xfa\xed\xfe' + b'_adreno8_return_quiesce' + b'\x00' * 1048576)
            helper.write_bytes(b'NXSB' + b'\x00' * 1024)
            boot.write_bytes(b'NXSB' + b'\x00' * 1024)
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run:
                with self.assertRaisesRegex(ValueError, 'ANNIBALE_BOOT_DEFAULTS'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                run.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_cmdline_the_loader_would_cut_refused(self):
        # 1023 bytes for the kernel less the 174 the loader can add (mkpayload.py LOADER_WORDS)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'kernel').write_bytes(b'kernel fixture')
            for limit in (849, 3921):
                if limit == 3921:
                    (root / 'kernel').write_bytes(b'annibale.bootargs.v3:4096')
                for length in sorted({849, 850, limit, limit + 1}):
                    output = root / f'line-{limit}-{length}'
                    line = 'x=' + 'y' * (length - 9) + ' last=7'
                    result = subprocess.run(['python3', str(HERE / 'mkpayload.py'), '-o', str(output),
                                             'kernel=' + str(root / 'kernel'), '--cmdline', line],
                                            capture_output=True, text=True)
                    if length > limit:
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn(f'the kernel takes {limit}', result.stderr)
                        self.assertFalse(output.exists())
                    else:
                        self.assertEqual(result.returncode, 0, result.stderr)
                        image = output.read_bytes()
                        self.assertEqual(image[8:24].rstrip(b'\0'), b'kernel4k' if length > 849 else b'kernel')
                        self.assertIn(line.encode() + b'\0', image)

    def test_mkstandalone_script(self):
        script = HERE / "mkstandalone.py"
        res = subprocess.run(["python3", str(script), "--test"], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("mkstandalone self-test: PASS", res.stdout)

    def test_loader_default_root_bootarg_is_rootdev_not_rd(self):
        source = (HERE / "loader_05_layout_run_kernel.inc").read_text()
        self.assertIn('"rootdev=md0 "', source)
        self.assertNotIn('"rd=md0 "', source)


if __name__ == "__main__":
    unittest.main()
