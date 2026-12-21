#!/usr/bin/env python3
"""Verify that annibale_bt_hci.c's hci_event() frames H4 packets by their length.

After the rampatch the WCN7850 sends its log as ACL packets on handle 0x2edc. Their payload holds 04 bytes; a reader
that takes any 04 for an event's start reads a wrong length and swallows the HCI Reset's Command Complete behind it
(kernel log: "bt: stop: reset: HCI Reset after the firmware failed (0 bytes, status 0xff)").

hci_event() and the defines it uses are cut out of the kernel source and run against a fake UART that hands over the
chip's bytes four at a time. --source FILE runs the cases against another copy of annibale_bt_hci.c.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HCI_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_hci.c"
IOS_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_ios.c"
IOS_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_skywalk_state.inc"
PRIVATE_H = ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_private.h"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_USEC 1000ULL
#define bt_say(...) ((void)0)
#ifndef BT_UART_RX_BYTES
#define BT_UART_RX_BYTES 4096u
#endif
@DEFINES@

static uint8_t chip[8192];
static uint32_t chip_len, chip_pos;
static uint8_t rx[BT_UART_RX_BYTES];
static uint32_t rx_len, acks;
static uint64_t now_ns;
static uint64_t after_ns;
static bool tx_failed;

static uint64_t mach_absolute_time(void) { return now_ns; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
static void delay_for_interval(uint64_t n, uint64_t unit) { now_ns += n * unit; }
static uint32_t annibale_bt_uart_poll(void)
{
	uint32_t got = 0;

	while (got < 4 && chip_pos < chip_len && rx_len < sizeof(rx) &&
	    now_ns >= after_ns) {
		rx[rx_len++] = chip[chip_pos++];
		got++;
	}
	return got;
}
static const uint8_t *annibale_bt_uart_rx(uint32_t *length) { *length = rx_len; return rx; }
static void annibale_bt_uart_take(uint32_t n)
{
	n = n < rx_len ? n : rx_len;
	memmove(rx, rx + n, rx_len - n);
	rx_len -= n;
}
static bool annibale_bt_uart_write(const uint8_t *data, uint32_t n)
{
	acks += n == 1 && data[0] == 0xfc;
	return !tx_failed;
}
static void annibale_bt_hex(const char *what, const uint8_t *data, uint32_t n) { (void)data; printf("  %s: %u bytes\n", what, n); }

static void feed(const uint8_t *bytes, uint32_t n) { memcpy(chip + chip_len, bytes, n); chip_len += n; }
static void reset_chip(void)
{
	chip_len = chip_pos = rx_len = acks = 0;
	now_ns = after_ns = 0;
	tx_failed = false;
}

@FUNCTION@

static const uint8_t reset_done[7] = { 0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00 };

static void expect_reset_done(const char *name)
{
	uint8_t ev[64];
	uint32_t n = hci_event(ev, sizeof(ev), hci_deadline(3000));

	printf("%s: %u bytes\n", name, n);
	assert(n == sizeof(reset_done));
	assert(memcmp(ev, reset_done, sizeof(reset_done)) == 0);
}

/* Match a command reply behind a burst, including vendor event lengths seen at ROM startup. */
static void check_command_queue(void)
{
	uint8_t vendor[249] = {4, 0xff}, event[64];
	const uint8_t sizes[] = {198, 246};
	const uint8_t status[] = {4, 0x0f, 4, 0, 1, 3, 0x0c};
	const uint8_t other_complete[] = {4, 0x0e, 4, 1, 0x09, 0x10, 0};
	const uint8_t other_status[] = {4, 0x0f, 4, 0, 1, 0x09, 0x10};

	for (unsigned i = 0; i < sizeof(sizes); i++) {
		reset_chip();
		vendor[2] = sizes[i];
		for (unsigned j = 0; j < 16; j++) {
			feed(vendor, 3u + sizes[i]);
		}
		feed(other_complete, sizeof(other_complete));
		feed(other_status, sizeof(other_status));
		const uint8_t *reply = i ? status : reset_done;
		feed(reply, sizeof(reset_done));
		feed(reset_done, sizeof(reset_done));
		assert(hci_cmd(0x0c03, NULL, 0, event, sizeof(event), 500) == sizeof(reset_done));
		assert(memcmp(event, reply, sizeof(reset_done)) == 0);
		expect_reset_done("subsequent reply");
	}

	/* The unrelated event uses the first 4 ms of the caller's 5 ms budget. */
	reset_chip();
	const uint8_t unrelated[] = {4, 0xff, 0};
	feed(unrelated, sizeof(unrelated));
	after_ns = 4 * NSEC_PER_MSEC;
	assert(hci_cmd(0x0c03, NULL, 0, event, sizeof(event), 5) == 0);
	assert(chip_pos == sizeof(unrelated) && now_ns == 5 * NSEC_PER_MSEC);

	reset_chip();
	feed(unrelated, sizeof(unrelated));
	feed(status, sizeof(status));
	tx_failed = true;
	assert(hci_cmd(0x0c03, NULL, 0, event, sizeof(event), 5) == 0);
	assert(chip_pos == 0 && now_ns == 0);
}

int main(void)
{
	check_command_queue();
	/* 1. two SoC log packets (ACL 0x2edc) whose payload holds 04, then the Command Complete */
	static const uint8_t log1[] = { 0x02, 0xdc, 0x2e, 0x18, 0x00, 0x14, 0x00, 0xff, 0x01, 0x00, 0x19, 0x33, 0x07,
	    0x04, 0x0c, 0x40, 0x00, 0x60, 0x14, 0x00, 0x80, 0x00, 0x00, 0x00, 0x70, 0x0f, 0x00, 0x04, 0x3c };
	static const uint8_t log2[] = { 0x02, 0xdc, 0x2e, 0x08, 0x00, 0x04, 0xff, 0x00, 0x00, 0x89, 0x00, 0x04, 0x00 };
	reset_chip();
	feed(log1, sizeof(log1));
	feed(log2, sizeof(log2));
	feed(reset_done, sizeof(reset_done));
	expect_reset_done("log packets ahead");

	/* 2. in-band sleep bytes and a wake indication between packets: dropped, the wake acknowledged */
	static const uint8_t ibs[] = { 0xfe, 0xfd, 0xfc };
	reset_chip();
	feed(ibs, sizeof(ibs));
	feed(log2, sizeof(log2));
	feed(reset_done, sizeof(reset_done));
	expect_reset_done("in-band sleep bytes");
	assert(acks == 1);

	/* 3. a 02 of line noise announcing more than the buffer holds: dropped as one byte */
	static const uint8_t noise[] = { 0x02, 0x00, 0x00, 0xff, 0xff };
	reset_chip();
	feed(noise, sizeof(noise));
	feed(reset_done, sizeof(reset_done));
	expect_reset_done("noise with a huge length");

	/* 4. a log packet still arriving when the time is up: no event */
	reset_chip();
	feed(log1, 10);
	{
		uint8_t ev[64];
		assert(hci_event(ev, sizeof(ev), hci_deadline(5)) == 0);
	}
	puts("PASS");
	return 0;
}
"""


IOS_HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

@BT_RING_DEFINE@
#define IBS_WAKE_ACK   0xfc
#define IBS_WAKE_IND   0xfd
#define IBS_SLEEP_IND  0xfe
#define NSEC_PER_MSEC  1000000ULL
#define NVM_TAG_BD_ADDR    2
#define BT_BAUD 115200u
#define BT_BAUD_HIGH 3000000u
#define QCA_BAUDRATE_3000000 0x0e
#define QCA_BAUDRATE_115200 0
#define NVM_TAG_HCI        17
#define NVM_TAG_DEEP_SLEEP 27
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define bzero(p, n) memset((p), 0, (n))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define bt_say(...) ((void)0)
#define BTSK_SAY(...) ((void)0)

typedef int errno_t;
typedef void *lck_mtx_t;
typedef void *kern_nexus_provider_t;
typedef void *kern_nexus_t;
typedef void *kern_channel_t;
typedef void *kern_channel_ring_t;
typedef void *kern_pbufpool_t;
typedef void *proc_t;
typedef uint32_t nexus_port_t;
typedef int boolean_t;
#define PZERO 0
struct selinfo { int dummy; };
struct edit { uint32_t at; uint8_t value; };

static uint8_t bt_ring_mem[BT_RING];
static uint8_t *bt_ring = bt_ring_mem;
static uint32_t bt_ring_in, bt_ring_out, bt_ring_staged;
static uint8_t bt_h4_type;
static uint32_t bt_h4_hdr_pos, bt_h4_rem, bt_h4_len_lo;
static bool bt_h4_discard;
static lck_mtx_t bt_ring_lock_obj;
static lck_mtx_t *bt_ring_lock = &bt_ring_lock_obj;
static struct selinfo bt_sel;
static int bt_serving = 1;
static bool bt_ibs_asleep;
static uint64_t bt_stat_host_tx_bytes, bt_stat_wire_tx_bytes, bt_stat_wire_rx_bytes;
static uint64_t bt_stat_host_tx_frames, bt_stat_rx_frames, bt_stat_local_replies;
static uint64_t bt_stat_bad_h4, bt_stat_stale_bytes, bt_stat_session_drops;
static uint64_t bt_stat_cmd_tx, bt_stat_acl_tx, bt_stat_sco_tx;
static uint64_t bt_stat_event_rx, bt_stat_acl_rx, bt_stat_sco_rx, bt_stat_acl_completed;
static uint32_t bt_stat_last_opcode, bt_stat_last_status;
@BAUD_STATE@
static kern_pbufpool_t btsk_rx_pp;
static kern_pbufpool_t btsk_pending_pp;
static kern_channel_t btsk_active_ch;
static kern_channel_t btsk_pending_ch;
static void *btsk_txring, *btsk_rxring;
static uint32_t btsk_session, btsk_busy;
static bool btsk_closing;
static volatile int btsk_up, bt_kctl_up;

static uint8_t mock_uart_rx[8192];
static uint32_t mock_uart_rx_len;
static bool mock_uart_write_ok = true;
static uint32_t mock_uart_writes;
static uint32_t mock_baud = 115200u;
static uint8_t mock_bd_addr[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };

static bool locked;
static void lck_mtx_lock(lck_mtx_t *l) {
    assert(l == bt_ring_lock && !locked);
    locked = true;
}
static void lck_mtx_unlock(lck_mtx_t *l) {
    assert(l == bt_ring_lock && locked);
    locked = false;
}
static void wakeup(void *ch) { (void)ch; }
static void selwakeup(struct selinfo *s) { (void)s; }
static int msleep(void *ch, lck_mtx_t *l, int pri, const char *w, void *t) {
    (void)ch; (void)l; (void)pri; (void)w; (void)t; return 0;
}
static int kern_channel_notify(void *ring, unsigned flags) { (void)ring; (void)flags; return 0; }
static uint64_t ticks;
static void (*on_delay)(void);
static uint64_t mach_absolute_time(void) { return ticks; }
static void clock_interval_to_deadline(uint32_t n, uint32_t u, uint64_t *out) { *out = ticks + (uint64_t)n * u; }
static void delay_for_interval(uint64_t n, uint64_t u) {
    ticks += n * u;
    if (on_delay && !locked) {
        void (*f)(void) = on_delay;
        on_delay = NULL;
        f();
    }
}
static bool PE_parse_boot_argn(const char *k, void *v, int sz) { (void)k; (void)v; (void)sz; return false; }
static bool PE_parse_boot_arg_str(const char *k, char *v, int sz) { (void)k; (void)v; (void)sz; return false; }
static uint32_t annibale_bt_uart_poll(void) { return mock_uart_rx_len; }
static const uint8_t *annibale_bt_uart_rx(uint32_t *len) { *len = mock_uart_rx_len; return mock_uart_rx; }
static void annibale_bt_uart_take(uint32_t n) {
    if (n > mock_uart_rx_len) n = mock_uart_rx_len;
    memmove(mock_uart_rx, mock_uart_rx + n, mock_uart_rx_len - n);
    mock_uart_rx_len -= n;
}
static const uint8_t *during_write;
static unsigned during_count;
static bool annibale_bt_uart_write(const uint8_t *d, uint32_t n) {
    mock_uart_writes++;
    if (n == 5 && d[0] == 1 && d[1] == 0x48 && d[2] == 0xfc && during_count) {
        assert(mock_uart_rx_len + during_count <= sizeof(mock_uart_rx));
        memcpy(mock_uart_rx + mock_uart_rx_len, during_write, during_count);
        mock_uart_rx_len += during_count;
        during_count = 0;
    }
    return mock_uart_write_ok;
}
#define annibale_bt_hex(...) ((void)0)
static uint32_t annibale_bt_uart_get_baud(void) { return mock_baud; }
static bool reject_switch;
static bool flow_enabled = true;
static void annibale_bt_uart_flow_control(bool enable) {
    assert(locked && flow_enabled != enable);
    flow_enabled = enable;
}
static unsigned baud_calls;
static bool annibale_bt_uart_set_baud(uint32_t b) {
    assert(locked && !flow_enabled);
    baud_calls++;
    if (reject_switch && b != mock_baud) {
        return false;
    }
    mock_baud = b;
    return true;
}
static errno_t kern_nexus_get_pbufpool(kern_nexus_t nx, kern_pbufpool_t *tx, kern_pbufpool_t *rx) {
    (void)nx; *tx = (void *)0x1001; *rx = (void *)0x1002; return 0;
}
static void AnnibaleBTGetAddress(uint8_t out[6]) { memcpy(out, mock_bd_addr, 6); }
static errno_t bt_sk_pre_connect(kern_nexus_t, nexus_port_t, kern_channel_t, void **);
static errno_t bt_sk_connected(kern_channel_t);
static void bt_sk_pre_disconnect(kern_channel_t);
static void bt_sk_disconnected(kern_channel_t);
static void btsk_kick(void) {}

@IOS_FUNCS@
@NVM_EDITS@

static const uint8_t baud_cmd[] = {1, 0x48, 0xfc, 1, 0x0e};
static const uint8_t completion[] = {4, 14, 4, 1, 0x48, 0xfc, 0};
static uint8_t consumed[7];

static void queue_before_read(const uint8_t *p, unsigned n) {
    assert(mock_uart_rx_len == 0);
    memcpy(mock_uart_rx, p, n);
    mock_uart_rx_len = n;
    lck_mtx_lock(bt_ring_lock);
    bt_ring_fill();
    lck_mtx_unlock(bt_ring_lock);
}

static void read_completion_during_wait(void) {
    /* The WCN7850 can return the completion at the requested speed. */
    assert(mock_baud == BT_BAUD_HIGH && flow_enabled);
    assert(bt_ios_put(baud_cmd, sizeof(baud_cmd)) == EBUSY);
    queue_before_read(completion, sizeof(completion));
    lck_mtx_lock(bt_ring_lock);
    assert(bt_ring_peek(consumed, sizeof(consumed)) == sizeof(consumed));
    bt_ring_out += sizeof(consumed);
    lck_mtx_unlock(bt_ring_lock);
}

static void request_during_switch(void) {
    const uint8_t reset[] = {1, 3, 12, 0};
    unsigned writes = mock_uart_writes;
    assert(bt_ios_put(reset, sizeof(reset)) == EBUSY && mock_uart_writes == writes);
    queue_before_read(completion, sizeof(completion));
    assert(bt_ios_put(baud_cmd, sizeof(baud_cmd)) == EBUSY);
}

static void check_baud_ownership(void) {
    const uint8_t low[] = {1,0x48,0xfc,1,0};
    uint8_t refused[] = {4,14,4,1,0x48,0xfc,0x0c};
    uint8_t rejected_status[] = {4,15,4,0x12,1,0x48,0xfc};
    uint8_t acl[] = {2,1,0,7,0,4,14,4,1,0x48,0xfc,0};
    uint8_t invalid[][6] = {{1,0x48,0xfc,1,3}, {1,0x48,0xfc,0}, {1,0x48,0xfc,2,0,0}};
    const unsigned invalid_lengths[] = {5,4,6};
    bt_ring_out = bt_ring_in = bt_ring_staged = 0;
    mock_uart_writes = baud_calls = 0;
    for (unsigned i = 0; i < 3; i++) {
        assert(bt_ios_put(invalid[i], invalid_lengths[i]) == EINVAL);
    }
    assert(!mock_uart_writes && !baud_calls && !bt_ring_used());

    /* Old published frame, the tail of an older fragment and an ACL lookalike. */
    queue_before_read(completion, sizeof(completion));
    queue_before_read(completion, 3);
    uint8_t after[4 + sizeof(acl)];
    memcpy(after, completion + 3, 4);
    memcpy(after + 4, acl, sizeof(acl));
    during_write = after; during_count = sizeof(after);
    uint64_t started = ticks;
    assert(bt_ios_put(low, sizeof(low)) == ETIMEDOUT && !baud_calls);
    assert(ticks - started == 200 * NSEC_PER_MSEC);
    assert(bt_ring_used() == 14 + sizeof(acl));
    assert(bt_ios_put(baud_cmd, 5) == EBUSY && mock_uart_writes == 1);
    queue_before_read(completion, 7); /* retires the timed-out command */
    bt_ring_out = bt_ring_in;

    /* Nonzero wire statuses retain their original bytes and generate exactly one event. */
    for (unsigned i = 0; i < 2; i++) {
        during_write = i ? rejected_status : refused; during_count = 7;
        assert(bt_ios_put(baud_cmd, 5) == 0 && !baud_calls && bt_ring_used() == 7);
        assert(bt_ring_peek(consumed, 7) == 7 && !memcmp(consumed, during_write, 7));
        bt_ring_out = bt_ring_in;
    }
    /* A reader drains the event before the sender next acquires the mutex. */
    on_delay = read_completion_during_wait;
    assert(bt_ios_put(baud_cmd, 5) == 0 && baud_calls == 1 && mock_baud == BT_BAUD_HIGH);
    assert(!memcmp(consumed, completion, 7) && !bt_ring_used());

    on_delay = request_during_switch;
    assert(bt_ios_put(low, sizeof(low)) == 0 && mock_baud == BT_BAUD && baud_calls == 2);
    bt_ring_out = bt_ring_in;
    reject_switch = true;
    during_write = completion; during_count = 7;
    assert(bt_ios_put(baud_cmd, 5) == EIO && baud_calls == 4 && mock_baud == BT_BAUD);
    assert(bt_ring_used() == 7 && !locked && flow_enabled);
    bt_ring_out = bt_ring_in;
    reject_switch = false;
    mock_uart_write_ok = false;
    assert(bt_ios_put(baud_cmd, 5) == EIO && !bt_ring_used() && flow_enabled);
    assert(bt_ios_put(baud_cmd, 5) == EBUSY);
    mock_uart_write_ok = true;
    queue_before_read(refused, 7);
    bt_ring_out = bt_ring_in;
}


int main(void) {
    /* 1. One Skywalk session owns the stream; an old delayed close cannot clobber its successor. */
    void *ch_ctx = NULL;
    kern_channel_t ch1 = (kern_channel_t)0x1111, ch2 = (kern_channel_t)0x2222;
    assert(btsk_pre_connect(NULL, NULL, NULL, 0, ch1, &ch_ctx) == 0);
    assert(btsk_pre_connect(NULL, NULL, NULL, 0, ch2, &ch_ctx) == EBUSY);
    assert(btsk_connected(NULL, NULL, ch1) == 0 && btsk_up == 1 && btsk_rx_pp != NULL && btsk_active_ch == ch1);
    btsk_pre_disconnect(NULL, NULL, ch1);
    assert(btsk_up == 0 && btsk_closing);
    btsk_disconnected(NULL, NULL, ch1);
    assert(btsk_up == 0 && btsk_rx_pp == NULL && btsk_active_ch == NULL);
    assert(btsk_pre_connect(NULL, NULL, NULL, 0, ch2, &ch_ctx) == 0);
    assert(btsk_connected(NULL, NULL, ch2) == 0 && btsk_active_ch == ch2);
    btsk_pre_disconnect(NULL, NULL, ch1);
    btsk_disconnected(NULL, NULL, ch1);
    assert(btsk_up == 1 && btsk_rx_pp != NULL && btsk_active_ch == ch2);
    btsk_pre_disconnect(NULL, NULL, ch2);
    btsk_disconnected(NULL, NULL, ch2);
    assert(btsk_up == 0 && btsk_rx_pp == NULL && btsk_active_ch == NULL);

    /* A closed session drops published replies and skips the remaining old wire frame. */
    assert(btsk_pre_connect(NULL, NULL, NULL, 0, ch1, &ch_ctx) == 0);
    assert(btsk_connected(NULL, NULL, ch1) == 0);
    const uint8_t old_event[] = {4, 0x0e, 4, 1, 0x03, 0x0c, 0};
    const uint8_t old_partial[] = {2, 1, 0, 6, 0, 0xaa};
    assert(bt_answer_vendor((const uint8_t[]){1, 0x5b, 0x0c, 1, 1}, 5) == 1);
    assert(bt_ring_used() == 7);
    memcpy(mock_uart_rx, old_partial, sizeof(old_partial));
    mock_uart_rx_len = sizeof(old_partial);
    bt_ring_fill();
    assert(bt_h4_rem == 5);
    btsk_pre_disconnect(NULL, NULL, ch1);
    btsk_disconnected(NULL, NULL, ch1);
    assert(bt_ring_used() == 0 && bt_h4_discard);
    const uint8_t old_tail[] = {1, 2, 3, 4, 5};
    memcpy(mock_uart_rx, old_tail, sizeof(old_tail));
    memcpy(mock_uart_rx + sizeof(old_tail), old_event, sizeof(old_event));
    mock_uart_rx_len = sizeof(old_tail) + sizeof(old_event);
    bt_ring_fill();
    assert(!bt_h4_discard && bt_ring_used() == sizeof(old_event));
    assert(btsk_pre_connect(NULL, NULL, NULL, 0, ch2, &ch_ctx) == 0);
    assert(btsk_connected(NULL, NULL, ch2) == 0);
    assert(bt_ring_used() == 0);
    const uint8_t new_event[] = {4, 0x0e, 4, 1, 0x03, 0x0c, 0};
    memcpy(mock_uart_rx, new_event, sizeof(new_event));
    mock_uart_rx_len = sizeof(new_event);
    bt_ring_fill();
    assert(bt_ring_used() == sizeof(new_event));
    assert(bt_ring_peek(consumed, sizeof(new_event)) == sizeof(new_event));
    assert(!memcmp(consumed, new_event, sizeof(new_event)));
    btsk_pre_disconnect(NULL, NULL, ch2);
    btsk_disconnected(NULL, NULL, ch2);

    /* 2. H4 ACL full 16-bit length (4096 bytes = 0x1000) preserves embedded IBS bytes. */
    bt_ring_in = bt_ring_staged = bt_ring_out = 0;
    mock_uart_rx[0] = 0x02; mock_uart_rx[1] = 0x40; mock_uart_rx[2] = 0x20;
    mock_uart_rx[3] = 0x00; mock_uart_rx[4] = 0x10; /* 4096 bytes */
    memset(mock_uart_rx + 5, 0xfd, 4096); /* IBS_WAKE_IND inside ACL payload */
    mock_uart_rx_len = 5u + 4096u;
    mock_uart_writes = 0;
    bt_ring_fill();
    assert(bt_ring_used() == 4101u && mock_uart_writes == 0);

    /* Number Of Completed Packets returns controller credits without changing the packet byte stream. */
    const uint8_t completed[] = {0x04, 0x13, 0x05, 0x01, 0x01, 0x20, 0x34, 0x02};
    bt_ring_in = bt_ring_staged = bt_ring_out = 0;
    memcpy(mock_uart_rx, completed, sizeof(completed));
    mock_uart_rx_len = sizeof(completed);
    bt_ring_fill();
    assert(bt_stat_acl_completed == 0x234u);

    /* A normal ACL arrives in two UART reads, with a local command reply between them. */
    const uint8_t acl[] = {0x02, 0x40, 0x20, 0x06, 0, 1, 2, 3, 4, 5, 6};
    const uint8_t local[] = {0x01, 0x5b, 0x0c, 0x01, 0x01};
    bt_ring_in = bt_ring_staged = bt_ring_out = BT_RING - 4;
    memcpy(mock_uart_rx, acl, 6);
    mock_uart_rx_len = 6;
    bt_ring_fill();
    assert(bt_ring_used() == 0);
    assert(bt_answer_vendor(local, sizeof(local)) == 1 && bt_ring_used() == 7);
    memcpy(mock_uart_rx, acl + 6, sizeof(acl) - 6);
    mock_uart_rx_len = sizeof(acl) - 6;
    bt_ring_fill();
    assert(bt_ring_used() == 7 + sizeof(acl));
    assert(bt_ring[bt_ring_out % BT_RING] == 4);
    for (unsigned i = 0; i < sizeof(acl); i++)
        assert(bt_ring[(bt_ring_out + 7 + i) % BT_RING] == acl[i]);

    /* Preserve the unread UART tail while the complete-frame ring has no room. */
    bt_ring_in = bt_ring_staged = BT_RING - 2;
    bt_ring_out = 0;
    memcpy(mock_uart_rx, acl, sizeof(acl)); mock_uart_rx_len = sizeof(acl);
    bt_ring_fill();
    assert(mock_uart_rx_len == sizeof(acl) - 2 && bt_ring_in == BT_RING - 2);
    int queue_result = bt_answer_vendor(local, sizeof(local));
    assert(queue_result == -ENOBUFS);
    bt_ring_out = bt_ring_in;
    bt_ring_fill();
    assert(mock_uart_rx_len == 0 && bt_ring_used() == sizeof(acl));
    for (unsigned i = 0; i < sizeof(acl); i++)
        assert(bt_ring[(bt_ring_out + i) % BT_RING] == acl[i]);

    /* The largest H4 ACL frame may arrive over many separate UART reads. */
    bt_ring_in = bt_ring_staged = bt_ring_out = UINT32_MAX - 3;
    const uint8_t max_header[] = {2, 0x40, 0x20, 0xff, 0xff};
    memcpy(mock_uart_rx, max_header, sizeof(max_header));
    mock_uart_rx_len = sizeof(max_header);
    bt_ring_fill();
    for (uint32_t remain = UINT16_MAX; remain != 0; ) {
        uint32_t bytes = remain < sizeof(mock_uart_rx) ? remain : sizeof(mock_uart_rx);
        memset(mock_uart_rx, 0x35, bytes);
        mock_uart_rx_len = bytes;
        bt_ring_fill();
        assert(mock_uart_rx_len == 0);
        remain -= bytes;
        assert(bt_ring_used() == (remain ? 0u : 5u + UINT16_MAX));
    }

    /* 3. bt_answer_vendor framing guard: 512-byte chunk not swallowed; exact command answered. */
    uint8_t chunk[512];
    memset(chunk, 0, sizeof(chunk));
    chunk[0] = 0x01; chunk[1] = 0x01; chunk[2] = 0xfc; chunk[3] = 0x06;
    assert(!bt_answer_vendor(chunk, sizeof(chunk)));
    assert(bt_answer_vendor(chunk, 10u));

    check_baud_ownership();

    /* 5. nvm_edits patches tag 2 with AnnibaleBTGetAddress() in little-endian wire order. */
    uint8_t nvm_blob[4 + 12 + 2 + 12 + 6] = {
        0x02, 32, 0, 0,
        17, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x80, 0x0e,
        2, 0, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6,
    };
    struct edit edits[12];
    unsigned edit_cnt = 0;
    assert(nvm_edits(nvm_blob, sizeof(nvm_blob), edits, &edit_cnt) && edit_cnt == 8u);
    for (unsigned b = 0; b < 6; b++) {
        assert(edits[2 + b].value == mock_bd_addr[5 - b]);
    }

    puts("PASS: Skywalk sessions, fragmented/max ACL, ring backpressure, local completions, 0xFC48 & BD_ADDR (ASan+UBSan)");
    return 0;
}
"""


def cut_function(text: str, name: str) -> str:
    m = re.search(r"^static [^\n]+\n" + name + r"\(.*?^}\n", text, re.S | re.M)
    if not m:
        sys.exit(f"{name} not found")
    return m.group(0)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", type=Path, default=HCI_C)
    args = ap.parse_args()
    text = args.source.read_text()
    defines = "\n".join(re.findall(r"^#define (?:H4_\w+|QCA_DEBUG_HANDLE|OP_EDL|EV_COMMAND_(?:COMPLETE|STATUS))\s+.*$", text, re.M))
    rx_bytes = re.search(r"^#define BT_UART_RX_BYTES\s+.*$", PRIVATE_H.read_text(), re.M)
    if rx_bytes:
        defines = rx_bytes.group(0) + "\n" + defines
    functions = "\n".join(cut_function(text, name) for name in ("hci_deadline", "hci_event", "hci_send", "hci_cmd"))
    source = HARNESS.replace("@DEFINES@", defines).replace("@FUNCTION@", functions)
    ios_text = IOS_C.read_text()
    ios_inc = IOS_INC.read_text()
    ring_define = re.search(r"^#define BT_RING\s+.*$", ios_text, re.M).group(0)
    ios_funcs = "\n".join(
        cut_function(ios_text, fn) for fn in (
            "bt_ring_used", "bt_finish_wire_frame", "bt_insert_reply", "bt_ring_drop_session_locked",
            "bt_ring_fill", "bt_wake_locked", "bt_uart_send_locked", "btsk_pre_connect", "btsk_connected",
            "btsk_pre_disconnect", "btsk_disconnected", "bt_change_baud", "bt_answer_vendor", "bt_ios_put",
            "bt_ring_peek")) + "\n" + "\n".join(
        cut_function(ios_inc, fn) for fn in (
            "bt_sk_enter", "bt_sk_leave", "bt_sk_kick", "bt_sk_pre_connect", "bt_sk_connected",
            "bt_sk_pre_disconnect", "bt_sk_disconnected"))
    state = ios_text[ios_text.index("enum bt_baud_owner {"):ios_text.index("SYSCTL_INT", ios_text.index("enum bt_baud_owner {"))]
    ios_source = IOS_HARNESS.replace("@BAUD_STATE@", state).replace("@BT_RING_DEFINE@", ring_define).replace("@IOS_FUNCS@", ios_funcs).replace("@NVM_EDITS@", cut_function(text, "nvm_edits"))
    with tempfile.TemporaryDirectory() as td:
        c = Path(td) / "bt_hci_event.c"
        exe = Path(td) / "bt_hci_event"
        c.write_text(source)
        subprocess.run(["clang", "-std=c11", "-O1", "-Wall", "-Wno-unused-function", str(c), "-o", str(exe)],
                       check=True)
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            return r.returncode
        ic = Path(td) / "bt_ios_session.c"
        iexe = Path(td) / "bt_ios_session"
        ic.write_text(ios_source)
        subprocess.run(["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-function", "-Wno-unused-parameter", "-fsanitize=address,undefined", str(ic), "-o", str(iexe)],
                       check=True)
        r2 = subprocess.run([str(iexe)], capture_output=True, text=True)
        sys.stdout.write(r2.stdout)
        sys.stderr.write(r2.stderr)
        return r2.returncode


if __name__ == "__main__":
    sys.exit(main())
