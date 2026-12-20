#!/usr/bin/env python3
"""Check BT startup and connection state when worker creation or ROM setup fails."""
from pathlib import Path
import subprocess
import tempfile

DRIVERS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def definition(source, name):
    name_start = source.index("\n" + name + "(") + 1
    start = source.rindex("\n", 0, name_start - 1) + 1
    return source[start:source.index("\n}", name_start) + 2]


STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void bt_say(const char *fmt, ...) {
    (void)fmt;
}
#define KERN_SUCCESS 0
typedef int thread_t, wait_result_t, kern_ctl_ref, errno_t, kern_return_t;
struct sockaddr_ctl {
    unsigned sc_unit;
};
struct proc;
static int bt_serving, bt_ended, bt_kctl_up;
static unsigned bt_kctl_unit, bt_opens, creates, waits, runs;
static bool allocation_ok, bringup_ok;
static bool before_wlan, power_ok;
static unsigned queries, resets, success_at, uart_opens, configurations;
static bool annibale_bt_uart_open(void) {
    assert(++uart_opens == 1);
    return true;
}
static bool annibale_bt_uart_config(uint32_t sampling) {
    assert(configurations == queries && sampling == (queries == (before_wlan ? 2u : 1u) ? 32u : 16u));
    configurations++;
    return true;
}
static bool annibale_bt_uart_reset(void) {
    assert(before_wlan && ++resets == queries && !creates);
    return power_ok;
}
static bool rom_version(const char *when) {
    assert(!strcmp(when, "from ROM") && !creates);
    return ++queries == success_at;
}
static void report_rom_events(void) {}
static void annibale_bt_uart_status(const char *when) { (void)when; }
static void discard_startup_rx(void) {}
static unsigned annibale_bt_uart_poll(void) { return 0; }
static int current_thread(void) {
    return 1;
}
static void thread_terminate(thread_t self) {
    assert(self == 1);
}
static void thread_deallocate(thread_t self) {
    assert(self == 1);
}
static int kernel_thread_start(void (*start)(void *, wait_result_t), void *arg, thread_t *t) {
    __atomic_fetch_add(&creates, 1, __ATOMIC_RELAXED);
    if (!allocation_ok) {
        return 3;
    }
    *t = 1;
    start(arg, 0);
    return 0;
}
static void bring_up(uint32_t steps) {
    assert(steps == 4);
    runs++;
    if (bringup_ok) {
        __atomic_store_n(&bt_serving, 1, __ATOMIC_RELEASE);
    }
}
static void ms(unsigned n) {
    assert(n == 50);
    waits += n;
}
static bool PE_parse_boot_argn(const char *key, uint32_t *v, unsigned size) {
    assert(size == sizeof(*v));
    *v = !strcmp(key, "bt") ? 4 : 1;
    return true;
}
"""

CASES = r"""
static void *start(void *ctx) {
    (void)ctx;
    annibale_bt_start(before_wlan);
    return NULL;
}
int main(int argc, char **argv) {
    assert(argc == 2);
    allocation_ok = strcmp(argv[1], "allocation-failure") != 0;
    before_wlan = strcmp(argv[1], "late") != 0;
    power_ok = strcmp(argv[1], "reset-failure") != 0;
    success_at = !strcmp(argv[1], "recover") ? 2 : !strcmp(argv[1], "fallback") ? 3 :
                 !strcmp(argv[1], "rom-failure") || !before_wlan || !power_ok ? 0 : 1;
    bringup_ok = success_at && allocation_ok && strcmp(argv[1], "download-failure");
    pthread_t p[32];
    for (unsigned i = 0; i < 32; i++) {
        assert(!pthread_create(&p[i], NULL, start, NULL));
    }
    for (unsigned i = 0; i < 32; i++) {
        assert(!pthread_join(p[i], NULL));
    }
    assert(uart_opens == 1 && queries == (success_at ? success_at : !power_ok ? 1u : before_wlan ? 3u : 2u));
    assert(resets == (!power_ok ? 1u : before_wlan ? queries - 1 : 0u) && waits == 50 * queries);
    waits = 0;
    void *ctx = NULL;
    struct sockaddr_ctl addr = {8};
    int err = bt_kctl_connect(0, &addr, &ctx);
    int open_err = bt_dev_open(0, 0, 0, NULL);
    printf("%s workers=%u executed=%u ready=%u ended=%u connect=%d open=%d up=%d waits_ms=%u\n",
           argv[1], creates, runs, bt_serving, bt_ended, err, open_err, bt_kctl_up, waits);
    assert(creates == !!success_at && runs == (success_at && allocation_ok));
    assert(bt_serving == (int)bringup_ok);
    assert((err == 0) == bringup_ok && (open_err == 0) == bringup_ok);
    assert(bt_ended == !bringup_ok && bt_kctl_up == bringup_ok && waits == 0);
    return 0;
}
"""

hci = (DRIVERS / "annibale_bt_hci.c").read_text()
ios = (DRIVERS / "annibale_bt_ios.c").read_text()
functions = [
    definition(hci, "rom_answers"),
    definition(ios, "annibale_bt_ios_ended"),
    definition(hci, "bt_thread"),
    definition(hci, "annibale_bt_start"),
    definition(ios, "bt_kctl_connect"),
    definition(ios, "bt_dev_open"),
]

with tempfile.TemporaryDirectory(prefix="bt-startup-state-") as tmp:
    src = Path(tmp) / "state.c"
    exe = src.with_suffix("")
    src.write_text("\n".join([STUBS, *functions, CASES]))
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    "-pthread", str(src), "-o", str(exe)], check=True)
    for scenario in ("allocation-failure", "rom-failure", "download-failure", "reset-failure",
                     "success", "recover", "fallback", "late"):
        subprocess.run([str(exe), scenario], check=True, timeout=10)
