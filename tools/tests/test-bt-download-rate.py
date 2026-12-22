#!/usr/bin/env python3
"""Exercise the ROM speed change and NVM transport tag using the production HCI code."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / "xnu/files/bsd/dev/annibale/annibale_bt_hci.c").read_text()


def function(name):
    start = source.index("static bool\n" + name + "(")
    return source[start:source.index("\n}", start) + 2]


private = (root / "xnu/files/bsd/dev/annibale/annibale_bt_private.h").read_text()
constants = [line for line in (source + "\n" + private).splitlines()
             if line.startswith(("#define OP_QCA_SET_BAUDRATE", "#define QCA_BAUDRATE_", "#define NVM_TAG_", "#define OP_EDL ", "#define EV_COMMAND_"))]
stubs = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define BT_BAUD 115200u
#define BT_BAUD_HIGH 3000000u
#define bt_say(...) ((void)0)
static struct { uint32_t soc; uint16_t rom; } chip = {5, 1};
static uint32_t requested, host_baud;
static bool enabled = true, tx_ok, host_ok, version_ok, change_chip;
static unsigned step;
static uint32_t requested_steps;
static bool PE_parse_boot_argn(const char *name, uint32_t *v, unsigned size) {
    assert(size == sizeof(*v));
    if (strcmp(name, "bt_baud") == 0) {
        *v = requested;
        return requested != 0;
    }
    assert(strcmp(name, "bt") == 0);
    *v = requested_steps;
    return requested_steps != 0;
}
static void annibale_bt_uart_flow_control(bool value) {
    assert(value != enabled);
    enabled = value;
}
static bool testing_edl;
static unsigned reply_index;
static uint64_t hci_deadline(uint32_t wait_ms) {
    assert(wait_ms == 2000);
    return 2100;
}
static uint32_t hci_event(uint8_t *out, uint32_t cap, uint64_t deadline) {
    static const uint8_t late_board[] = {4, 14, 8, 1, 0, 252, 0, 35, 2, 0, 0};
    static const uint8_t nvm_reply[] = {4, 14, 5, 1, 0, 252, 0, 30};
    assert(cap >= sizeof(late_board) && deadline == 2100);
    if (reply_index++ == 0) {
        memcpy(out, late_board, sizeof(late_board));
        return sizeof(late_board);
    }
    assert(reply_index == 2);
    memcpy(out, nvm_reply, sizeof(nvm_reply));
    return sizeof(nvm_reply);
}
static bool hci_send(uint16_t op, const uint8_t *p, unsigned n) {
    if (testing_edl) {
        assert(op == 0xfc00 && p[0] == 30 && n == 1);
        return true;
    }
    assert(!enabled && step++ == 0 && host_baud == 115200);
    assert(op == 0xfc48 && n == 1 && p[0] == 0x0e);
    return tx_ok;
}
static void ms(unsigned value) {
    assert(!enabled && step++ == 1 && value >= 1 && value <= 10);
}
static bool annibale_bt_uart_set_baud(uint32_t rate) {
    assert(!enabled && step++ == 2 && rate == 3000000);
    if (host_ok) {
        host_baud = rate;
    }
    return host_ok;
}
static uint32_t annibale_bt_uart_get_baud(void) { return host_baud; }
static bool rom_version(const char *when) {
    (void)when;
    assert(enabled && step++ == 3 && host_baud == 3000000);
    if (change_chip) {
        chip.rom++;
    }
    return version_ok;
}
static void AnnibaleBTGetAddress(uint8_t out[6]) { memset(out, 0, 6); }
"""
cases = r"""
int main(void) {
    testing_edl = true;
    uint8_t cmd = 30, event[24];
    assert(hci_cmd(0xfc00, &cmd, 1, event, sizeof(event), 2000) == 8);
    assert(event[7] == 30 && reply_index == 2);
    testing_edl = false;
    uint8_t tag[18] = {2, 14, 0, 0, 17, 0, 2, 0};
    tag[16] = 0x81;
    tag[17] = 0x11;
    for (unsigned mode = 0; mode < 7; mode++) {
        host_baud = 115200;
        step = 0;
        requested = mode == 0 || mode == 2 ? 0 : 3000000;
        requested_steps = mode == 2 || mode == 6 ? 4 : 0;
        tx_ok = mode != 2;
        host_ok = mode != 3;
        version_ok = mode != 4;
        change_chip = mode == 5;
        assert(select_download_rate() == (mode == 0 || mode == 1 || mode == 6));
        assert(enabled);
        if (mode == 0 || mode == 1 || mode == 6) {
            struct edit edits[12];
            unsigned count;
            assert(step == (mode == 0 ? 0u : 4u));
            assert(nvm_edits(tag, sizeof(tag), edits, &count) && count == 2);
            assert(edits[0].at == 16 && edits[0].value == 1);
            assert(edits[1].at == 17 && edits[1].value == (mode == 0 ? 0 : 0x0e));
        }
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    unit = Path(tmp) / "rate.c"
    binary = unit.with_suffix("")
    edit = source[source.index("struct edit {"):source.index("};", source.index("struct edit {")) + 2]
    unit.write_text("\n".join([stubs, *constants, edit, function("nvm_edits"),
                               function("select_download_rate"),
                               source[source.index("static uint32_t\nhci_cmd("):source.index("/* status 0 in a Command Complete")], cases]))
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    str(unit), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
