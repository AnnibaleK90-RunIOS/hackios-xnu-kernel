from pathlib import Path
import subprocess
import tempfile

base = Path(__file__).resolve().parents[2] / 'xnu/files/bsd/dev/annibale'
src = (base / 'annibale_ipa_gsi.inc').read_text()
start = src.index('#define GSI_REG_GENERIC_CMD')
end = src.index('\n}', src.index('ipa_q6_halt_all_gsi_channels(void)')) + 2
harness = r'''
#include <assert.h>
#include <errno.h>
#include <stdint.h>
static unsigned irq, scratch, calls, mode;
static uint32_t ipa_gsi_rd(unsigned off) {
    assert(off == 0x25200 || off == 0x25400);
    return off == 0x25200 ? irq : scratch;
}
static void ipa_gsi_wr(unsigned off, unsigned val) {
    if (off == 0x25208) { assert(val == 2); irq &= ~val; return; }
    if (off == 0x25400) { assert(val == 31); scratch = val; return; }
    unsigned ch = (val >> 5) & 255;
    assert(off == 0x25018 && val == (0x2001 | (ch << 5)) && ch < 9);
    calls++;
    if (mode == 3 && ch == 2) return;
    irq |= 2;
    scratch |= ((mode && ch == 4) ? mode : 1) << 5;
}
''' + src[start:end] + r'''
int main(void) {
    scratch = 255; irq = 3;
    assert(ipa_gsi_generic_modem_cmd(9) == EINVAL);
    assert(!ipa_q6_halt_all_gsi_channels() && calls == 9 && irq == 1);
    mode = 2; assert(!ipa_q6_halt_all_gsi_channels());
    mode = 4; assert(ipa_q6_halt_all_gsi_channels() == 16);
    calls = 0; mode = 6; assert(ipa_q6_halt_all_gsi_channels() == 16 && calls == 18);
    calls = 0; mode = 3; assert(ipa_q6_halt_all_gsi_channels() == 508 && calls == 3);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'halt'
    subprocess.run(['cc', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                    '-fno-sanitize-recover=all', '-x', 'c', '-', '-o', exe],
                   input=harness, text=True, check=True)
    subprocess.run([exe], check=True)
print('PASS: Q6 HALT command, result mask, retry and timeout')
