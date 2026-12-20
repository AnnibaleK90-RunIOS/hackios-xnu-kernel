#!/usr/bin/env python3
"""Exercise GENI FIFO tail reads and independent M/S completion handling."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "xnu/files/bsd/dev/annibale/annibale_bt_uart.c").read_text()
registers = source[source.index("#define SE_GENI_FORCE_DEFAULT"):source.index("static vm_offset_t", source.index("#define SE_GENI_FORCE_DEFAULT"))]
def function(signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2]


stub = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
"""
model = r"""
typedef uintptr_t vm_offset_t;
static const uintptr_t se = 0x10000, gcc = 0x80000, tlmm = 0x20000;
static uint32_t rcg[64], rcg_writes, clock_writes, live_clock_writes;
static bool update_stuck;
static uint32_t reg[1024], rx_len, rx_fifo_overruns, pops, starts, fifo_word;
static uint8_t rx_buf[4096];
#define NSEC_PER_MSEC 1000000u
#define BT_BAUD 115200u
#define BT_BAUD_HIGH 3000000u
static uint32_t uart_oversampling = 16, se_hz = 7372800, se_clock_select, current_baud;
static uint32_t stuck_mask, config_writes, commands, aborts;
static uint64_t ticks = 1;
static bool emulate_timeout;
static bool uart_pins = true, reset_ok, drain_fifo;
static unsigned resets;
static void annibale_bt_uart_status(const char *when);
static void pins(vm_offset_t base, bool enabled) {
    assert(base == tlmm && enabled != uart_pins && !(reg[SE_GENI_STATUS / 4] & (GENI_M_ACTIVE | GENI_S_ACTIVE)));
    uart_pins = enabled;
}
static bool mhi_pcie_reset_bt(void) {
    assert(!uart_pins && !resets++);
    return reset_ok;
}
static unsigned ios_reads, payload_writes, log_count;
static char messages[16][256];
static void us(unsigned n) { ticks += (uint64_t)n * 1000; }
static void delay(unsigned n) { us(n); }
static uint64_t mach_absolute_time(void) { return ticks; }
static void nanoseconds_to_absolutetime(uint64_t n, uint64_t *out) { *out = n; }
static void bt_say(const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    assert(log_count < 16);
    vsnprintf(messages[log_count++], sizeof(messages[0]), format, ap);
    va_end(ap);
}
static uint32_t rd(uintptr_t addr) {
    if (addr >= gcc) {
        return rcg[(addr - gcc - GCC_QUP2_S6_RCG) / 4];
    }
    unsigned off = addr - se;
    if (off == SE_GENI_IOS) {
        ios_reads++;
    }
    if (off == SE_GENI_RX_FIFO) {
        if (drain_fifo) {
            assert(!uart_pins && (reg[SE_GENI_RX_FIFO_STATUS / 4] & 0x1ffffffu));
            reg[SE_GENI_RX_FIFO_STATUS / 4]--;
        }
        pops++;
        return fifo_word;
    }
    return reg[off / 4];
}
static void wr(uintptr_t addr, uint32_t value) {
    if (addr >= gcc) {
        unsigned i = (addr - gcc - GCC_QUP2_S6_RCG) / 4;
        rcg_writes++;
        live_clock_writes += !!(reg[SE_GENI_STATUS / 4] & (GENI_M_ACTIVE | GENI_S_ACTIVE));
        rcg[i] = !i && !update_stuck ? value & ~1u : value;
        return;
    }
    unsigned off = addr - se;
    if (off == SE_GENI_CLK_SEL || off == SE_GENI_M_CLK_CFG || off == SE_GENI_S_CLK_CFG) {
        live_clock_writes += !!(reg[SE_GENI_STATUS / 4] & (GENI_M_ACTIVE | GENI_S_ACTIVE));
        reg[off / 4] = value;
        clock_writes++;
    }
    if (off == SE_GENI_RX_PACK0 || off == SE_GENI_RX_PACK1 || off == SE_GENI_TX_PACK0 || off == SE_GENI_TX_PACK1) {
        assert(!(reg[SE_GENI_STATUS / 4] & (GENI_M_ACTIVE | GENI_S_ACTIVE)));
        reg[off / 4] = value;
    }
    if (off == SE_GSI_EVENT_EN || off == SE_GENI_FORCE_DEFAULT) {
        config_writes++;
    }
    if (off == SE_GENI_M_CMD0) {
        commands++;
        reg[SE_GENI_STATUS / 4] |= GENI_M_ACTIVE;
    } else if (off == SE_GENI_TX_FIFO) {
        payload_writes++;
        if (emulate_timeout) {
            reg[SE_GENI_IOS / 4] = 2;
            reg[SE_GENI_RX_FIFO_STATUS / 4] = 0x9000002f;
        } else {
            reg[SE_GENI_STATUS / 4] &= ~GENI_M_ACTIVE;
            reg[SE_GENI_M_IRQ_STATUS / 4] |= CMD_DONE;
        }
    } else if (off == SE_GENI_M_CMD_CTRL && value == CMD_CANCEL) {
        if (!(stuck_mask & GENI_M_ACTIVE)) {
            reg[SE_GENI_STATUS / 4] &= ~GENI_M_ACTIVE;
        }
        reg[SE_GENI_S_IRQ_STATUS / 4] |= CMD_DONE | S_RX_FIFO_WR_ERR;
    } else if (off == SE_GENI_S_CMD_CTRL && value == CMD_CANCEL) {
        if (!(stuck_mask & GENI_S_ACTIVE)) {
            reg[SE_GENI_STATUS / 4] &= ~GENI_S_ACTIVE;
        }
    } else if ((off == SE_GENI_M_CMD_CTRL || off == SE_GENI_S_CMD_CTRL) && value == CMD_ABORT) {
        aborts++;
    } else if (off == SE_GENI_M_IRQ_CLEAR) {
        reg[SE_GENI_M_IRQ_STATUS / 4] &= ~value;
    } else if (off == SE_GENI_S_IRQ_CLEAR) {
        reg[SE_GENI_S_IRQ_STATUS / 4] &= ~value;
    } else if (off == SE_GENI_S_CMD0) {
        assert(value == (UART_START_READ << OPCODE_SHIFT));
        starts++;
    }
}
"""
cases = r"""
enum baud_case { BAUD_SUCCESS, M_BUSY, S_BUSY, NO_PRESET, UPDATE_TIMEOUT, ALREADY_UPDATING };

static void check_baud(uint32_t baud, bool dfs, enum baud_case status, unsigned oversampling) {
    uint32_t old_rate = baud == 115200 ? 3000000 : 115200;
    uint32_t old_hz = old_rate == 115200 ? 7372800 : (old_rate * oversampling);
    uint32_t m = baud == 115200 ? 384 : oversampling / 4, n = baud == 115200 ? 15625 : 25;
    uint32_t hz = baud == 115200 ? 7372800 : baud * oversampling;
    memset(rcg, 0, sizeof(rcg));
    memset(reg, 0, sizeof(reg));
    starts = rcg_writes = clock_writes = live_clock_writes = log_count = 0;
    current_baud = old_rate;
    se_hz = old_hz;
    se_clock_select = 2;
    uart_oversampling = oversampling;
    rx_len = 2;
    rx_buf[0] = 4;
    rx_buf[1] = 14;
    rcg[RCG_DFSR / 4] = dfs;
    if (dfs) {
        for (unsigned i = 0; i < 8; i++) {
            rcg[RCG_PERF_CFG(i) / 4] = 2u << 8;
        }
    }
    if (status != NO_PRESET) {
        rcg[RCG_PERF_CFG(5) / 4] = 1u | (6u << 8) | (2u << 12);
        rcg[RCG_PERF_M(5) / 4] = m;
        rcg[RCG_PERF_N(5) / 4] = ~(n - m) & 0xffffu;
    }
    reg[SE_GENI_STATUS / 4] = GENI_M_ACTIVE | GENI_S_ACTIVE;
    stuck_mask = status == M_BUSY ? GENI_M_ACTIVE : status == S_BUSY ? GENI_S_ACTIVE : 0;
    update_stuck = status == UPDATE_TIMEOUT;
    if (status == ALREADY_UPDATING) {
        rcg[0] = 1;
    }
    bool ok = annibale_bt_uart_set_baud(baud);
    assert(live_clock_writes == 0);
    assert(ok == (status == BAUD_SUCCESS));
    assert(starts == (unsigned)ok && clock_writes == (ok ? 3u : 0u));
    assert(rcg_writes == (!dfs && (ok || update_stuck) ? 5u : 0u));
    assert(current_baud == (ok ? baud : old_rate));
    assert(se_hz == (ok ? hz : old_hz));
    assert(se_clock_select == (ok ? (dfs ? 5u : 0u) : 2u));
    assert(rx_len == 2 && rx_buf[0] == 4 && rx_buf[1] == 14 && uart_oversampling == oversampling);
    if (ok) {
        uint32_t clock = ((hz / (baud * oversampling)) << 4) | 1u;
        assert(reg[SE_GENI_M_CLK_CFG / 4] == clock && reg[SE_GENI_S_CLK_CFG / 4] == clock);
        assert(reg[SE_GENI_CLK_SEL / 4] == se_clock_select);
        assert((reg[SE_GENI_TX_PACK1 / 4] >> 10) & 1u);
        if (baud == BT_BAUD_HIGH) {
            assert(reg[SE_GENI_RX_PACK0 / 4] == 15 && reg[SE_GENI_RX_PACK1 / 4] == 0);
            fifo_word = 0x44332211;
            reg[SE_GENI_RX_FIFO_STATUS / 4] = 7;
            assert(annibale_bt_uart_poll() == 7 && pops == 7 && rx_len == 9);
            for (unsigned i = 2; i < 9; i++) assert(rx_buf[i] == 0x11);
        } else {
            assert(reg[SE_GENI_RX_PACK0 / 4] == reg[SE_GENI_TX_PACK0 / 4]);
            assert(reg[SE_GENI_RX_PACK1 / 4] == reg[SE_GENI_TX_PACK1 / 4]);
        }
    }
}

int main(int argc, char **argv) {
    assert(argc == 2);
    if (!strncmp(argv[1], "baud-", 5)) {
        unsigned baud, dfs, status, oversampling;
        assert(sscanf(argv[1], "baud-%u-%u-%u-%u", &baud, &dfs, &status, &oversampling) == 4);
        check_baud(baud, dfs, status, oversampling);
    } else if (strcmp(argv[1], "cancel") == 0) {
        reg[SE_GENI_STATUS / 4] = GENI_M_ACTIVE;
        stop_command(SE_GENI_M_CMD_CTRL, GENI_M_ACTIVE);
        assert(annibale_bt_uart_poll() == 0);
        assert(starts == 1 && rx_fifo_overruns == 1);
        assert(annibale_bt_uart_poll() == 0 && starts == 1 && rx_fifo_overruns == 1);
    } else if (!strncmp(argv[1], "reset-", 6)) {
        reg[SE_GENI_STATUS / 4] = GENI_M_ACTIVE | GENI_S_ACTIVE;
        stuck_mask = !strcmp(argv[1], "reset-m") ? GENI_M_ACTIVE : !strcmp(argv[1], "reset-s") ? GENI_S_ACTIVE : 0;
        reg[SE_HW_PARAM_1 / 4] = 48u << 16;
        reg[SE_GENI_RX_FIFO_STATUS / 4] = 0x9000002f;
        reg[SE_GENI_TX_FIFO_STATUS / 4] = !strcmp(argv[1], "reset-tx");
        rx_len = 4093;
        reset_ok = strcmp(argv[1], "reset-power") != 0;
        drain_fifo = strcmp(argv[1], "reset-rx") != 0;
        assert(annibale_bt_uart_reset() == !strcmp(argv[1], "reset-ok"));
        assert(uart_pins && resets == !stuck_mask && !starts);
        assert(pops == (stuck_mask ? 0u : drain_fifo ? 47u : 48u));
        assert(rx_len == (stuck_mask ? 4093u : 0u));
    } else if (!strcmp(argv[1], "busy-tx")) {
        const uint8_t version[] = {1, 0, 0xfc, 1, 0x19};
        const uint8_t reset[] = {1, 3, 0x0c, 0};
        emulate_timeout = true;
        stuck_mask = GENI_M_ACTIVE;
        assert(!annibale_bt_uart_write(version, sizeof(version)));
        assert(reg[SE_GENI_STATUS / 4] & GENI_M_ACTIVE);
        assert(commands == 1 && payload_writes == 2);
        emulate_timeout = false;
        assert(!annibale_bt_uart_write(reset, sizeof(reset)));
        assert(commands == 1 && payload_writes == 2);
        reg[SE_GENI_STATUS / 4] &= ~GENI_M_ACTIVE;
        assert(annibale_bt_uart_write(reset, sizeof(reset)));
        assert(commands == 2 && payload_writes == 3);
    } else if (!strncmp(argv[1], "configure-", 10)) {
        stuck_mask = !strcmp(argv[1], "configure-m") ? GENI_M_ACTIVE :
            !strcmp(argv[1], "configure-s") ? GENI_S_ACTIVE : 0;
        reg[SE_GENI_STATUS / 4] = GENI_M_ACTIVE | GENI_S_ACTIVE;
        bool ok = annibale_bt_uart_config(16);
        assert(ok == (stuck_mask == 0));
        assert(config_writes == (ok ? 2u : 0) && starts == (ok ? 1u : 0));
        assert(aborts == (stuck_mask ? 1u : 0));
        assert(ticks == (stuck_mask ? 2000001u : 1u));
    } else if (!strcmp(argv[1], "trace")) {
        uint8_t command[] = {1, 0, 0xfc, 1, 0x19};
        assert(annibale_bt_uart_config(16));
        emulate_timeout = true;
        rx_len = 4093;
        assert(!annibale_bt_uart_write(command, sizeof(command)));
        assert(!trace_next_rom_tx && !tracing_rom_tx && ios_reads == 6 && payload_writes == 2);
        assert(rom_tx_samples[ROM_RX_START].seen && rom_tx_samples[ROM_TX_QUEUED].ios == 2);
        assert(rom_tx_samples[ROM_BEFORE_TX].ios == 0 && rom_tx_samples[ROM_RX_NO_ROOM].ios == 2);
        assert(rom_tx_samples[ROM_RX_NO_ROOM].rx_fifo == 0x9000002f);
        assert(rom_tx_samples[ROM_TX_DEADLINE].status & GENI_M_ACTIVE);
        assert(rom_tx_samples[ROM_RX_NO_ROOM].ticks < rom_tx_samples[ROM_TX_DEADLINE].ticks);
        assert(rom_tx_samples[ROM_TX_STOPPED].seen && !(rom_tx_samples[ROM_TX_STOPPED].status & GENI_M_ACTIVE));
        unsigned first = log_count - 5;
        assert(strstr(messages[first-1], "ROM TX rx-start"));
        assert(strstr(messages[first], "ROM TX before-tx") && strstr(messages[first], "cts=1"));
        assert(strstr(messages[first+1], "ROM TX tx-queued") && strstr(messages[first+1], "cts=0"));
        assert(strstr(messages[first+2], "ROM TX rx-no-room") && strstr(messages[first+2], "cts=0"));
        assert(strstr(messages[first+3], "ROM TX tx-deadline") && strstr(messages[first+3], "buffered=4093"));
        assert(strstr(messages[first+4], "ROM TX tx-stopped"));
        emulate_timeout = false;
        assert(annibale_bt_uart_write(command, sizeof(command)) && ios_reads == 6);
        assert(log_count == first+5 && payload_writes == 4);
        assert(annibale_bt_uart_config(32));
        assert(annibale_bt_uart_write(command, sizeof(command)));
        assert(log_count == first+7 && ios_reads == 9 && payload_writes == 6);
        assert(!rom_tx_samples[ROM_RX_NO_ROOM].seen && !rom_tx_samples[ROM_TX_DEADLINE].seen);
    } else {
        for (unsigned room = 1; room <= 3; room++) {
            for (unsigned tail = 1; tail <= 4; tail++) {
                rx_len = sizeof(rx_buf) - room;
                pops = 0;
                fifo_word = 0x44332211;
                reg[SE_GENI_RX_FIFO_STATUS / 4] = 0x80000001u | (tail % 4) << 28;
                unsigned expected = tail <= room ? tail : 0;
                assert(annibale_bt_uart_poll() == expected && pops == !!expected);
                assert(rx_len == sizeof(rx_buf) - room + expected);
                for (unsigned i = 0; i < expected; i++) {
                    assert(rx_buf[sizeof(rx_buf) - room + i] == ((fifo_word >> (i * 8)) & 0xffu));
                }
            }
        }
        rx_len = 4093;
        pops = 0;
        reg[SE_GENI_RX_FIFO_STATUS / 4] = 0x9000002fu;
        assert(annibale_bt_uart_poll() == 0 && pops == 0 && rx_len == 4093);
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    unit = Path(tmp) / "uart.c"
    exe = unit.with_suffix("")
    unit.write_text("\n".join([stub, registers,
                              source[source.index("#define GCC_QUP2_S6_RCG"):source.index("/* ---- pins")],
                              model, function("static uint32_t\nrcg_hz("),
                              source[source.index("enum rom_tx_point {"):source.index("uint32_t\nannibale_bt_uart_get_baud(")],
                              source[source.index("static bool tx_stop_pending;"):source.index("/* geni_se_config_packing")],
                              function("static void\npacking("),
                              function("bool\nannibale_bt_uart_config("), function("bool\nannibale_bt_uart_set_baud("),
                              function("void\nannibale_bt_uart_irq_clear("),
                              function("uint32_t\nannibale_bt_uart_poll("),
                              function("void\nannibale_bt_uart_status("),
                              function("static bool\nuart_fifo_write("),
                              function("bool\nannibale_bt_uart_write("), cases]))
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    str(unit), "-o", str(exe)], check=True)
    failures = []
    checks = ["cancel", "tail", "trace", "busy-tx", "configure-m", "configure-s", "configure-idle"]
    checks.extend("reset-" + case for case in ("ok", "m", "s", "power", "rx", "tx"))
    for rate in (115200, 3000000):
        for dfs, statuses in ((0, (0, 1, 2, 4, 5)), (1, (0, 1, 2, 3, 5))):
            for status in statuses:
                for oversampling in (16, 32):
                    checks.append(f"baud-{rate}-{dfs}-{status}-{oversampling}")
    for case in checks:
        result = subprocess.run([str(exe), case], capture_output=True, text=True)
        if result.returncode:
            failures.append(case + ": " + result.stderr.strip())
    if failures:
        raise AssertionError("\n".join(failures))
print("PASS: GENI command completion, FIFO tail reads and baud transitions")
