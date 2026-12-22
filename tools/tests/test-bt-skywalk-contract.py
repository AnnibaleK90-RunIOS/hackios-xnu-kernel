#!/usr/bin/env python3
"""Exercise the production Skywalk TX and kernel-control ABI without a device."""

from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_skywalk_state.inc"


def cut_function(text: str, name: str) -> str:
    match = re.search(r"^static [^\n]+\n" + name + r"\(.*?^}\n", text, re.S | re.M)
    if not match:
        raise RuntimeError(f"{name} is missing")
    return match.group(0)


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BTSK_SAY(...) ((void)0)
#define bt_say(...) ((void)0)
#define BT_SKY_UUID_GET        0x40105412
#define BT_SKY_ACTUAL_GET      0x400c5413
#define BT_SKY_CHANNEL_SPEC    0x800c5414
#define BT_TERMIOS_GET         0x40487413
#define BT_TERMIOS_SET         0x80487414
#define BT_TERMIOS_CFLAGS      0x38b00
#define BT_TERMIOS_COMPAT_BAUD 2400000

typedef int errno_t;
typedef int boolean_t;
typedef struct { int locked; } lck_mtx_t;
typedef void *kern_channel_t;
typedef void *kern_channel_ring_t;
typedef void *kern_channel_slot_t;
typedef void *kern_nexus_t;
struct mock_packet;
struct mock_buflet;
typedef struct mock_packet *kern_packet_t;
typedef struct mock_buflet *kern_buflet_t;

struct bt_termios64 {
    uint64_t iflag, oflag, cflag, lflag;
    uint8_t cc[20];
    uint32_t pad;
    uint64_t ispeed, ospeed;
};

struct mock_buflet {
    uint8_t data[2048];
    uint32_t offset, length, limit;
};
struct mock_packet {
    struct mock_buflet buflet;
    uint32_t total;
};
struct mock_slot {
    struct mock_packet *packet;
};

static struct mock_slot slots[3];
static unsigned slot_count, next_slot, advanced_slot;
static unsigned put_calls, put_length;
static uint8_t put_data[2048];
static errno_t put_error;

static lck_mtx_t ring_lock;
static lck_mtx_t *bt_ring_lock = &ring_lock;
static kern_channel_t btsk_active_ch = (void *)0x1000;
static kern_channel_ring_t btsk_txring = (void *)0x2000;
static kern_channel_ring_t btsk_rxring = (void *)0x3000;
static uint32_t btsk_busy;
static int btsk_up = 1;
static bool btsk_closing;
static uint64_t btsk_bufsz = 2048, btsk_tx_slots = 128, btsk_rx_slots = 128;
static uint32_t bt_spec_requested[3];
static uint32_t hardware_baud = 3000000;
static uint64_t bt_stat_tx_bad_packets;

static void lck_mtx_lock(lck_mtx_t *lock) { assert(!lock->locked); lock->locked = 1; }
static void lck_mtx_unlock(lck_mtx_t *lock) { assert(lock->locked); lock->locked = 0; }
static void wakeup(void *event) { (void)event; }
static uint32_t annibale_bt_uart_get_baud(void) { return hardware_baud; }
static bool btsk_uuid(uint8_t uuid[16]) {
    for (unsigned i = 0; i < 16; i++) uuid[i] = (uint8_t)(0xa0 + i);
    return true;
}

static errno_t bt_ios_put(const uint8_t *data, uint32_t length) {
    put_calls++;
    put_length = length;
    if (length <= sizeof(put_data)) memcpy(put_data, data, length);
    return put_error;
}

static void *kern_channel_get_next_slot(kern_channel_ring_t ring, void *previous, void *unused) {
    (void)ring; (void)unused;
    if (previous == NULL) next_slot = 0;
    else next_slot++;
    return next_slot < slot_count ? &slots[next_slot] : NULL;
}
static struct mock_packet *kern_channel_slot_get_packet(kern_channel_ring_t ring, void *slot) {
    (void)ring;
    return ((struct mock_slot *)slot)->packet;
}
static struct mock_buflet *kern_packet_get_next_buflet(struct mock_packet *packet, void *previous) {
    (void)previous;
    return packet != NULL ? &packet->buflet : NULL;
}
static uint32_t kern_packet_get_data_length(struct mock_packet *packet) {
    return packet != NULL ? packet->total : 0;
}
static uint8_t *kern_buflet_get_data_address(struct mock_buflet *buflet) { return buflet->data; }
static uint32_t kern_buflet_get_data_offset(struct mock_buflet *buflet) { return buflet->offset; }
static uint32_t kern_buflet_get_data_length(struct mock_buflet *buflet) { return buflet->length; }
static uint32_t kern_buflet_get_data_limit(struct mock_buflet *buflet) { return buflet->limit; }
static void kern_channel_advance_slot(kern_channel_ring_t ring, void *slot) {
    (void)ring;
    advanced_slot = (unsigned)((struct mock_slot *)slot - slots);
}

@FUNCTIONS@

static void reset_io(void) {
    slot_count = next_slot = advanced_slot = 0;
    put_calls = put_length = 0;
    put_error = 0;
    memset(put_data, 0, sizeof(put_data));
    memset(slots, 0, sizeof(slots));
}

static void check_full_packet(void) {
    reset_io();
    slot_count = 1;
    slots[0].packet = &(struct mock_packet){ .total = 9 };
    slots[0].packet->buflet.offset = 3;
    slots[0].packet->buflet.length = 9;
    slots[0].packet->buflet.limit = sizeof(slots[0].packet->buflet.data);
    for (unsigned i = 0; i < 9; i++) slots[0].packet->buflet.data[3 + i] = (uint8_t)(0x30 + i);

    assert(bt_sk_sync_tx((kern_channel_ring_t)0x2000) == 0);
    assert(put_calls == 1 && put_length == 9);
    assert(memcmp(put_data, slots[0].packet->buflet.data + 3, 9) == 0);
    assert(advanced_slot == 0 && btsk_busy == 0);
}

static void check_bad_packet(void) {
    reset_io();
    slot_count = 1;
    slots[0].packet = &(struct mock_packet){ .total = 40 };
    slots[0].packet->buflet.length = 32;
    slots[0].packet->buflet.limit = 2048;

    assert(bt_sk_sync_tx((kern_channel_ring_t)0x2000) == EPROTO);
    assert(put_calls == 0 && advanced_slot == 0 && btsk_busy == 0);
}

static void check_errors(void) {
    reset_io();
    slot_count = 1;
    slots[0].packet = &(struct mock_packet){ .total = 4 };
    slots[0].packet->buflet.length = 4;
    slots[0].packet->buflet.limit = 2048;
    put_error = EBUSY;
    assert(bt_sk_sync_tx((kern_channel_ring_t)0x2000) == EBUSY);
    assert(advanced_slot == 0 && btsk_busy == 0);

    reset_io();
    slot_count = 1;
    slots[0].packet = &(struct mock_packet){ .total = 4 };
    slots[0].packet->buflet.length = 4;
    slots[0].packet->buflet.limit = 2048;
    put_error = EIO;
    assert(bt_sk_sync_tx((kern_channel_ring_t)0x2000) == EIO);
    assert(advanced_slot == 0 && btsk_busy == 0);
}

static void check_channel_spec(void) {
    uint32_t spec[3] = {1024, 63, 63};

    btsk_bufsz = 2048;
    btsk_tx_slots = 128;
    btsk_rx_slots = 128;
    assert(bt_kctl_setopt_impl(BT_SKY_CHANNEL_SPEC, spec, sizeof(spec)) == 0);
    assert(memcmp(bt_spec_requested, spec, sizeof(spec)) == 0);
    assert(bt_kctl_setopt_impl(BT_SKY_CHANNEL_SPEC, spec, sizeof(spec) - 1) == EINVAL);
    spec[0] = 4096;
    assert(bt_kctl_setopt_impl(BT_SKY_CHANNEL_SPEC, spec, sizeof(spec)) == EINVAL);
    assert(bt_kctl_setopt_impl(BT_SKY_CHANNEL_SPEC, NULL, sizeof(spec)) == EINVAL);
    assert(bt_kctl_setopt_impl(0x1234, spec, sizeof(spec)) == ENOPROTOOPT);
}

static void check_termios_and_get(void) {
    struct bt_termios64 termios;
    uint8_t uuid[16];
    uint32_t actual[3];
    size_t length;

    assert(sizeof(termios) == 72);
    length = sizeof(termios);
    assert(bt_kctl_getopt_impl(BT_TERMIOS_GET, &termios, &length) == 0);
    assert(length == 72 && termios.cflag == BT_TERMIOS_CFLAGS);
    assert(termios.ispeed == 3000000 && termios.ospeed == 3000000);
    assert(bt_kctl_setopt_impl(BT_TERMIOS_SET, &termios, sizeof(termios)) == 0);
    termios.ospeed = termios.ispeed = 2400000;
    assert(bt_kctl_setopt_impl(BT_TERMIOS_SET, &termios, sizeof(termios)) == 0);
    termios.ispeed = 0;
    termios.ospeed = 115200;
    assert(bt_kctl_setopt_impl(BT_TERMIOS_SET, &termios, sizeof(termios)) == EINVAL);
    termios.ospeed = termios.ispeed = 3000000;
    termios.cflag ^= 1;
    assert(bt_kctl_setopt_impl(BT_TERMIOS_SET, &termios, sizeof(termios)) == EINVAL);
    assert(hardware_baud == 3000000);

    length = sizeof(uuid);
    assert(bt_kctl_getopt_impl(BT_SKY_UUID_GET, uuid, &length) == 0);
    assert(length == 16 && uuid[0] == 0xa0 && uuid[15] == 0xaf);
    length = sizeof(actual);
    assert(bt_kctl_getopt_impl(BT_SKY_ACTUAL_GET, actual, &length) == 0);
    assert(length == 12 && actual[0] == 2048 && actual[1] == 128 && actual[2] == 128);
    length = 8;
    assert(bt_kctl_getopt_impl(BT_SKY_UUID_GET, uuid, &length) == EINVAL);
    assert(bt_kctl_getopt_impl(0x1234, actual, &length) == ENOPROTOOPT);
    assert(bt_kctl_getopt_impl(BT_SKY_UUID_GET, NULL, &length) == EINVAL);
}

int main(void) {
    check_full_packet();
    check_bad_packet();
    check_errors();
    check_channel_spec();
    check_termios_and_get();
    puts("PASS: Skywalk full-packet TX and kernel-control ABI");
    return 0;
}
"""


def main() -> int:
    source = SOURCE.read_text()
    functions = "\n".join(
        cut_function(source, name)
        for name in (
            "bt_sk_enter",
            "bt_sk_leave",
            "bt_sk_sync_tx",
            "bt_kctl_setopt_impl",
            "bt_kctl_getopt_impl",
        )
    )
    with tempfile.TemporaryDirectory() as directory:
        unit = Path(directory) / "skywalk_contract.c"
        binary = unit.with_suffix("")
        unit.write_text(HARNESS.replace("@FUNCTIONS@", functions))
        subprocess.run(
            [
                "clang",
                "-std=c11",
                "-O1",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                str(unit),
                "-o",
                str(binary),
            ],
            check=True,
        )
        return subprocess.run([str(binary)], check=True).returncode


if __name__ == "__main__":
    sys.exit(main())
