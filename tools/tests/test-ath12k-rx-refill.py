#!/usr/bin/env python3
"""Compile patched ath12k peer lookup and ring refill with a finite DMA pool."""
from pathlib import Path
import subprocess
import tempfile

ath = Path(__file__).resolve().parents[2] / 'xnu-deps/build/ath12k/src/ath12k'
if not (ath / 'dp_rx.c').is_file():
    print('SKIP: run tools/mk-ath12k.sh fetch first')
    raise SystemExit(77)


def section(name, begin, end):
    text = (ath / name).read_text()
    start = text.index(begin)
    return text[start:text.index(end, start)]


code = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint16_t u16;
typedef uint32_t u32;
typedef uintptr_t dma_addr_t;
#define min(a,b) ((a) < (b) ? (a) : (b))
#define max(a,b) ((a) > (b) ? (a) : (b))
#define RCU_LOCKDEP_WARN(...) ((void)0)
#define rcu_dereference(p) (p)
#define WRITE_ONCE(a,b) ((a) = (b))
#define ATH12K_PEER_ML_ID_VALID 0x2000
#define ATH12K_DP_PEER_ID_INVALID 0x4000
struct ath12k_dp_peer { int tag; };
struct ath12k_base { int tag; };
struct list_head { int count; };
struct dp_srng { int ring_id; };
struct hal_srng { int lock, available; };
enum hal_rx_buf_return_buf_manager { RBM };
struct hal_params { enum hal_rx_buf_return_buf_manager rx_buf_rbm; };
struct hal { struct hal_params *hal_params; struct hal_srng srng_list[1]; };
struct ath12k_dp {
    struct ath12k_base *ab;
    struct hal *hal;
    int device_id, rx_desc_lock;
    struct list_head rx_desc_free_list;
};
struct dp_hw { struct ath12k_dp_peer *dp_peers[ATH12K_DP_PEER_ID_INVALID]; };
struct ath12k_pdev_dp { struct ath12k_dp *dp; struct dp_hw *dp_hw; };
struct sk_buff { void *data; dma_addr_t paddr; };
struct ath12k_buffer_addr { int unused; };
struct ath12k_rx_desc_info { struct sk_buff *skb; u32 cookie; };
static struct ath12k_rx_desc_info fake_desc;
static struct sk_buff fake_skb;
static struct ath12k_buffer_addr entry;
static int buffers, posted;
#define spin_lock_bh(p) assert(!(*(p))++)
#define spin_unlock_bh(p) assert(--(*(p)) == 0)
#define ath12k_hal_srng_access_begin(ab,s) assert((ab) && (s)->lock)
#define ath12k_hal_srng_access_end(ab,s) assert((s)->lock)
#define ath12k_hal_srng_src_num_free(ab,s,sync) ((s)->available)
#define ath12k_hal_srng_src_get_next_entry(ab,s) ((s)->available-- > 0 ? &entry : NULL)
#define ath12k_hal_rx_buf_addr_info_set(h,d,p,c,m) do { assert((m)==RBM && (c)==0); posted++; } while (0)
#define list_empty(l) (!(l)->count)
#define list_first_entry_or_null(l,t,f) ((l)->count ? &fake_desc : NULL)
#define list_del(l) ((void)used_list->count--)
#define dev_alloc_skb(size) (buffers > 0 ? (--buffers, &fake_skb) : NULL)
#define dev_kfree_skb_any(s) buffers++
#define IS_ALIGNED(p,a) true
#define skb_pull(s,n) ((void)0)
#define dma_map_single(...) 1
#define dma_mapping_error(dev,p) (!(p))
#define dma_unmap_single(...) ((void)0)
#define ATH12K_SKB_RXCB(s) (s)
static int ath12k_dp_list_cut_nodes(struct list_head *dst, struct list_head *src, int n) {
    dst->count = min(src->count, n);
    src->count -= dst->count;
    return dst->count;
}
static void ath12k_dp_rx_enqueue_free(struct ath12k_dp *dp, struct list_head *l) {
    dp->rx_desc_free_list.count += l->count;
    l->count = 0;
}
'''
code += section('dp.h', 'struct dp_rxdma_ring {', '};') + '};\n'
code += section('dp_peer.c', '#define ATH12K_DP_PEER_TABLE_DEVICE_ID_SHIFT',
                'EXPORT_SYMBOL(ath12k_dp_peer_find_by_peerid)')
code += section('dp_rx.c', 'int ath12k_dp_rx_bufs_replenish(', 'EXPORT_SYMBOL(ath12k_dp_rx_bufs_replenish)')
code += r'''
int main(void) {
    struct hal_params params = {0};
    struct hal hal = {.hal_params = &params};
    struct ath12k_base ab = {0};
    struct ath12k_dp dp = {.ab=&ab, .hal=&hal};
    struct dp_hw hw = {0};
    struct ath12k_pdev_dp pdev = {&dp, &hw};
    struct ath12k_dp_peer peer = {1};
    assert(!ath12k_dp_peer_find_by_peerid(&pdev, 0));
    hw.dp_peers[0] = &peer;
    assert(ath12k_dp_peer_find_by_peerid(&pdev, 0) == &peer);
    assert(!ath12k_dp_peer_find_by_peerid(&pdev, ATH12K_DP_PEER_ID_INVALID));
    struct dp_rxdma_ring ring = {.bufs_max=16};
    struct list_head list = {0};
    dp.rx_desc_free_list.count = 16;
    hal.srng_list->available = 16;
    buffers = 12;
    assert(ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 0) == 12);
    assert(ring.refill_pending == 4);
    /* Two more completions before memory recovers. Only one slot is visible. */
    list.count = 2;
    hal.srng_list->available = 1;
    buffers = 1;
    assert(ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 2) == 1);
    assert(ring.refill_pending == 5 && !list.count);
    hal.srng_list->available = 16;
    assert(!ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 3));
    assert(ring.refill_pending == 5);
    buffers = 20;
    assert(ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 3) == 3);
    assert(ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 3) == 2);
    assert(!ath12k_dp_rx_bufs_replenish(&dp, &ring, &list, 3));
    assert(!ring.refill_pending && posted == 18 && !dp.rx_desc_free_list.count);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'refill'
    subprocess.run(['clang', '-std=c11', '-Wall', '-Werror', '-fsanitize=address,undefined',
                    '-x', 'c', '-', '-o', binary], input=code, text=True, check=True)
    subprocess.run([binary], check=True)
