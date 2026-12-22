#!/usr/bin/env python3
"""Simulate pool pressure, delayed beacon loss and a TX still using the old peer."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
lx = root / 'wifi/lx/src'


def function(path, name):
    text = path.read_text()
    pos = text.index('\n' + name + '(')
    return text[text.rindex('\n', 0, pos):text.index('\n}', pos)+2] + '\n'


base = (lx / 'lx_base.c').read_text()
code = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define LX_DATA_BUDGET 64
struct ieee80211_vif {int id;};
struct lx_radio {
    bool joined, beacon_missed, loss_pending;
    int last_error, answer;
    struct ieee80211_vif *vif;
};
static struct lx_radio station, *the_radio = &station;
static struct { unsigned free_count, free_slots[256]; } pool;
static int locked, wakes, sleeps, loss, left;
static bool disconnect;
enum { ANSWER_GONE = 1, THREAD_UNINT = 0, LCK_SLEEP_DEFAULT = 0 };
#define printf(...) ((void)0)
static void lx_os_lock(void) { assert(!locked++); }
static void lx_os_unlock(void) { assert(!--locked); }
static void lx_os_wakeup(const void *p) { assert(locked && p == &station.joined); wakes++; }
static void lx_os_station_lost(int e) { assert(!locked && e == ECONNRESET); loss++; }
static void station_leave(struct lx_radio *r) {
    assert(!locked && r->loss_pending && !r->joined);
    r->loss_pending = false;
    left++;
}
''' + base[base.index('#define TX_RESERVE'):base.index('dma_addr_t\nlkpi_dma_map_single')]
mac = lx / 'lx_80211.c'
for name in ['linuxkpi_ieee80211_beacon_loss', 'station_lost_locked', 'linuxkpi_ieee80211_connection_loss']:
    code += function(mac, name)
code += function(lx / 'lx_join.c', 'boundary_finish_loss')
code += r'''
static void lx_os_sleep(const void *key, unsigned long long ns) {
    assert(locked && !ns && key == &station.joined && ++sleeps <= 2);
    if (disconnect) {
        lx_os_unlock();
        linuxkpi_ieee80211_connection_loss(station.vif);
        lx_os_lock();
    } else {
        pool_release_locked(0);
    }
}
typedef void *event_t;
static int lx_queue_lock;
static bool lx_link_attached = true, lx_sending, lx_draining, link_up;
static uint32_t lx_queue_in, lx_queue_out;
static uint64_t lx_queue_dropped;
static void annibale_net_link_state(bool up) { assert(!lx_queue_lock); link_up = up; }
static void lck_mtx_lock(int *lock) { assert(!(*lock)++); }
static void lck_mtx_unlock(int *lock) { assert(!--*lock); }
static void lck_mtx_sleep(int *lock, int mode, event_t event, int how) {
    assert(*lock && !mode && !how && !link_up && lx_draining && lx_sending && event == &lx_sending);
    lx_queue_out++;
    lx_sending = false;
}
''' + function(lx / 'lx_base.c', 'lx_tx_ready')
code += function(root / 'xnu/files/bsd/dev/annibale/annibale_lx.c', 'lx_os_net_link')
code += r'''
int main(void) {
    struct ieee80211_vif ap = {0}, other = {1};
    station.vif = &ap;
    station.joined = true;
    linuxkpi_ieee80211_beacon_loss(&other);
    linuxkpi_ieee80211_connection_loss(&ap);
    assert(station.joined && !loss);
    pool.free_count = TX_RESERVE - 1;
    assert(lx_tx_ready(&station.joined) && sleeps == 2 && wakes == 1 && !tx_waiting);
    linuxkpi_ieee80211_beacon_loss(&ap);
    disconnect = true;
    pool.free_count = sleeps = 0;
    assert(!lx_tx_ready(&station.joined) && wakes == 2 && loss == 1 && !tx_waiting);
    linuxkpi_ieee80211_connection_loss(&ap);
    assert(loss == 1 && station.last_error == ECONNRESET && !station.joined);
    assert(boundary_finish_loss() && !boundary_finish_loss() && left == 1);
    lx_os_net_link(1);
    lx_sending = true;
    lx_queue_out = UINT32_MAX - 1;
    lx_queue_in = 2;
    lx_os_net_link(0);
    assert(!lx_sending && !lx_draining && lx_queue_in == lx_queue_out && lx_queue_dropped == 3);
    lx_os_net_link(1);
    assert(link_up && !lx_queue_lock && !locked);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'disconnect'
    subprocess.run(['clang', '-std=c11', '-Wall', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', binary], input=code, text=True, check=True)
    subprocess.run([binary], check=True)
