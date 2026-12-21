#!/usr/bin/env python3
"""Run the loader's longest command line through the ARM64 XNU boot_args reader."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
loader = root / 'xnuloader'
xnu = Path(os.environ.get('XNU26_SRC', root / 'xnu-src/xnu-12377.121.6'))
if not (xnu / 'pexpert/pexpert/arm64/boot.h').is_file():
    print('SKIP: apply xnu26/patches first')
    raise SystemExit(77)


def block(path, begin, end=None):
    text = path.read_text()
    start = text.index(begin)
    return text[start:text.index(end, start) if end else None]


base = loader / 'loader_01_base_log_dt.inc'
run = loader / 'loader_05_layout_run_kernel.inc'
code = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <stddef.h>
#define PAGE_SIZE_MAX 0x4000
#define print(...) abort()
#include <stdlib.h>
#define boot_args loader_args
''' + block(base, 'struct boot_video {', '#define MH_MAGIC_64') + r'''
#undef boot_args
static struct { int uart; } platform = {1}, *PLAT = &platform;
static int starts_with(const char *p, const char *s) { return strncmp(p,s,strlen(s)) == 0; }
static char *compose(struct loader_args *ba, const char *cmdline, int extended) {
    struct { const char *cmdline; int extended_cmdline; } pi = {cmdline, extended};
    int more_cores = 0, rd_size = 1, wdt_armed = 1, block_enabled = 1, battery_requested = 1;
    int usb_run_requested = 1, low_dma_requested = 1, block_shared, charger_shared;
    uint64_t low_dma = 1;
    #define LOW_DMA_SIZE (128ull << 20)
''' + block(run, 'ba->revision =', 'ba->version =') + block(run, 'int own_serial =', '/* --- device tree') + r'''
    return line;
}
#undef BOOT_LINE_LENGTH
''' + block(xnu / 'pexpert/pexpert/arm64/boot.h', '#define BOOT_LINE_LENGTH',
            '#define SOC_DEVICE_TYPE_BUFFER_SIZE') + r'''
static struct {void *bootArgs;} PE_state;
''' + block(xnu / 'pexpert/arm/pe_bootargs.c', 'char *\nPE_boot_args(') + r'''
_Static_assert(offsetof(boot_args, bootFlags) == offsetof(struct loader_args, bootFlags), "flags");
_Static_assert(offsetof(boot_args, memSizeActual) == offsetof(struct loader_args, memSizeActual), "RAM");
_Static_assert(sizeof(boot_args) == sizeof(struct loader_args), "ABI");
int main(void) {
    for (int ext = 0; ext <= 1; ext++) {
        struct loader_args ba = {.memSizeActual = 0x340000000ULL};
        char payload[4096];
        int capacity = ext ? 4096 : 1024;
        int n = capacity - BOOT_LINE_RESERVED - 1;
        memset(payload, 'x', n);
        strcpy(payload+n-7, " last=7");
        char *line = compose(&ba, payload, ext);
        PE_state.bootArgs = &ba;
        assert(PE_boot_args() == line);
        assert(strlen(line) == (size_t)capacity - 1);
        assert(strstr(line, " last=7 autounlock=1"));
        assert(ba.memSizeActual == 0x340000000ULL && !ba.bootFlags);
    }
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'boot-line'
    subprocess.run(['clang', '-std=c11', '-Wall', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', binary], input=code, text=True, check=True)
    subprocess.run([binary], check=True)
