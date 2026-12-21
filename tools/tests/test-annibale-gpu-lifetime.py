#!/usr/bin/env python3
"""Execute AnnibaleGPU's production BO methods with checked descriptor ownership.

gemNew() buffers are mocked as IOKit makes them: memory no task maps (TASK_NULL), wired by
prepare(), reached by the kernel only through the physical aperture (phystokv_range, bzero_phys):
getBytesNoCopy() on one aborts, and every aperture address must fall inside a live descriptor."""

from pathlib import Path
import argparse
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "xnu/files/iokit/Kernel/AnnibaleGPU.cpp"
MEMORY = SOURCE.with_name("AnnibaleGPUMemory.inc")
SUBMIT = SOURCE.with_name("AnnibaleGPUSubmit.inc")
WAIT = SOURCE.with_name("AnnibaleGPUWait.inc")


def function(source, name):
    position = source.index("\n" + name + "(")
    start = source.rfind("\n", 0, position - 1) + 1
    return source[start : source.index("\n}\n", position) + 3]


PRELUDE = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <algorithm>
using IOByteCount = uint64_t;
using addr64_t = uint64_t;
using user_addr_t = uint64_t;
using vm_size_t = uint64_t;
using task_t = void *;
using vm_map_address_t = uint64_t;
using IOOptionBits = uint32_t;
using UInt32 = uint32_t;
using pid_t = int;
using IOReturn = int;
struct IOExternalMethodArguments;
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnNoMemory,
       kIOReturnNotReady, kIOReturnNotFound, kIOReturnUnsupported,
       kIOReturnVMError, kIOReturnTimeout, kIOReturnNoResources, kIOReturnNoSpace };
enum { GPU_REFUSE_NOT_READY = 1, GPU_REFUSE_NO_RANGE = 2, GPU_REFUSE_NO_TABLE = 3 };
#define GPU_KEEP_FROM (256u << 10)
#define GPU_CLIENT_QUEUES 16
enum { kIOMemoryMapperNone, kIODirectionInOut = 1,
       kIOMemoryPageable = 2, kIOMapWriteCombineCache = 4, kIODirectionOut = 8, kIOMemoryPurgeable = 16 };
enum { kIOMapGuardedSmall = 0x100, kIOMapReadOnly = 0x200 };
enum { kIOMemoryLedgerTagGraphics = 4, VM_LEDGER_FLAG_FROM_KERNEL = 4 };
#define TASK_NULL ((task_t) 0)
constexpr IOReturn KERN_PROTECTION_FAILURE = 100;
#ifndef HOST_PAGE_SIZE
#define HOST_PAGE_SIZE 16384
#endif
constexpr uint64_t PAGE_SIZE = HOST_PAGE_SIZE;
constexpr uint64_t NSEC_PER_USEC = 1000, NSEC_PER_MSEC = 1000000,
                   NSEC_PER_SEC = 1000000000;
static int kernel_task_storage;
static void *kernel_task = &kernel_task_storage;
static uint64_t now;
static uint64_t mach_absolute_time() { return now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static void delay_for_interval(uint64_t n, uint64_t unit) { now += n * unit; }
static uint64_t round_page_64(uint64_t n) { return (n + PAGE_SIZE - 1) & ~(PAGE_SIZE - 1); }
static void IOLog(const char *, ...) {}
static void annibale_tl(const char *, ...) {}
static void proc_selfname(char *name, int size) { snprintf(name, size, "test"); }
static void proc_name(int, char *name, int size) { snprintf(name, size, "test"); }
static int copyin(user_addr_t from, void *to, size_t size) {
    memcpy(to, reinterpret_cast<void *>(from), size); return 0;
}
#define TUNABLE(type, name, key, value) type name = value
#define IONew(type, count) new type[count]
#define IODelete(ptr, type, count) delete[] ptr
#define OSDynamicCast(type, ptr) dynamic_cast<type *>(ptr)
#define OSSafeReleaseNULL(ptr) do { if (ptr) { (ptr)->release(); (ptr) = nullptr; } } while (0)
struct IOLock { unsigned depth = 0; };
static IOLock lock; static IOLock *gGPULock = &lock;
static unsigned releases_in_lock, drops_in_lock;
static void IOLockLock(IOLock *l) { assert(l && l->depth++ == 0); }
static void IOLockUnlock(IOLock *l) { assert(l && l->depth-- == 1); }
struct gpu_io_stat { uint64_t queueing, span; };
static void gpuLockIoctl(uint32_t) { IOLockLock(gGPULock); }
static uint64_t ioLock(struct gpu_io_stat *, uint32_t selector) { gpuLockIoctl(selector); return 0; }
static void ioUnlock(struct gpu_io_stat *, uint64_t) { IOLockUnlock(gGPULock); }
static void depthWaitEntry(uint32_t, uint32_t) {}
static void depthWaitExit(uint32_t, uint64_t) {}
static void *current_proc() { return nullptr; }
static int proc_pid(void *) { return 1; }
static void *current_thread() { return nullptr; }
static uint64_t thread_tid(void *) { return 1; }
#define GPU_LOCK_NOTICE_US 2000
#define GPU_IMPORT_NOTICE_US 2000
static void gpuNoteSubmit(pid_t) {}

static task_t last_task;
static unsigned last_options;
static bool fail_allocation;
static IOReturn prepare_answer, ownership_answer;
static bool protect_inout;
class IOMemoryDescriptor {
public:
    unsigned refs = 1;
    bool freed = false;
    bool unmapped = false, wired = true;    /* unmapped: no kernel address; wired: prepared */
    bool prepare_fail = false;
    uint64_t size, segment_limit = UINT64_MAX;
    uint64_t phys_base;                     /* where its pages are, contiguous, apart from every other descriptor's */
    uint8_t *bytes;
    IOMemoryDescriptor *parent = nullptr;
    static std::vector<IOMemoryDescriptor *> allocated;
    static uint64_t next_phys;
    explicit IOMemoryDescriptor(uint64_t n) : size(n), phys_base(next_phys), bytes((uint8_t *)calloc(1, n)) {
        assert(bytes); allocated.push_back(this);
        next_phys += ((n + 0xfffff) & ~0xfffffull) + 0x100000;
    }
    virtual ~IOMemoryDescriptor() { free(bytes); }
    void retain() { assert(!freed && refs); ++refs; }
    void release() {
        assert(!freed && refs);
        if (gGPULock->depth != 0) ++releases_in_lock;
        if (--refs == 0) { freed = true; if (parent) parent->release(); }
    }
    uint64_t getLength() const { assert(!freed); return size; }
    static IOMemoryDescriptor *withAddressRange(uint64_t, uint64_t n, int direction, task_t) {
        auto *m = new IOMemoryDescriptor(n);
        m->wired = false;
        if (direction == kIODirectionInOut && protect_inout) m->prepare_fail = true;
        return m;
    }
    IOReturn prepare() { assert(!freed); if (prepare_fail) return KERN_PROTECTION_FAILURE; wired = true; return kIOReturnSuccess; }
    void *getBytesNoCopy() { assert(!freed && !unmapped); return bytes; }
    addr64_t getPhysicalSegment(uint64_t from, IOByteCount *length, int) {
        assert(!freed && wired && from < size);
        *length = std::min(size - from, segment_limit);
        return phys_base + from;
    }
};
std::vector<IOMemoryDescriptor *> IOMemoryDescriptor::allocated;
uint64_t IOMemoryDescriptor::next_phys = 0x100000000ull;
class IOBufferMemoryDescriptor : public IOMemoryDescriptor {
public:
    using IOMemoryDescriptor::IOMemoryDescriptor;
    static uint64_t next_segment_limit;
    task_t owner = nullptr;
    int ledger_tag = 0;
    unsigned ledger_flags = 0, prepares = 0;
    bool owned_unwired = false;
    static IOBufferMemoryDescriptor *inTaskWithOptions(task_t task, unsigned options, uint64_t size, uint64_t) {
        last_task = task; last_options = options;
        if (fail_allocation) return nullptr;
        auto *m = new IOBufferMemoryDescriptor(size);
        /* a buffer in no task has no kernel address and is wired only by prepare() */
        m->unmapped = task == TASK_NULL;
        m->wired = !m->unmapped;
        m->segment_limit = next_segment_limit; return m;
    }
    IOReturn setOwnership(task_t task, int tag, unsigned flags) {
        assert(!freed); owner = task; ledger_tag = tag; ledger_flags = flags; owned_unwired = !wired;
        return ownership_answer;
    }
    IOReturn prepare() { assert(!freed); ++prepares; wired = wired || prepare_answer == kIOReturnSuccess; return prepare_answer; }
};
uint64_t IOBufferMemoryDescriptor::next_segment_limit = UINT64_MAX;
/* The physical aperture: an address for every live descriptor's page, and nothing else. */
static IOMemoryDescriptor *aperture_owner(uint64_t pa) {
    for (auto *m : IOMemoryDescriptor::allocated)
        if (!m->freed && pa >= m->phys_base && pa < m->phys_base + m->size) return m;
    return nullptr;
}
static vm_map_address_t phystokv_range(uint64_t pa, vm_size_t *max_len) {
    auto *m = aperture_owner(pa); assert(m);
    *max_len = std::min<uint64_t>(*max_len, m->phys_base + m->size - pa);
    return reinterpret_cast<vm_map_address_t>(m->bytes + (pa - m->phys_base));
}
static uint64_t zeroed_bytes;
static void bzero_phys(addr64_t pa, vm_size_t length) {
    auto *m = aperture_owner(pa); assert(m && length <= m->phys_base + m->size - pa);
    memset(m->bytes + (pa - m->phys_base), 0, length); zeroed_bytes += length;
}
class IOSubMemoryDescriptor : public IOMemoryDescriptor {
public:
    using IOMemoryDescriptor::IOMemoryDescriptor;
    static IOSubMemoryDescriptor *withSubRange(IOMemoryDescriptor *p, uint64_t from, uint64_t n, int) {
        if (from > p->size || n > p->size - from) return nullptr;
        auto *m = new IOSubMemoryDescriptor(n); p->retain(); m->parent = p; return m;
    }
};
struct MiniIOSurface {
    IOMemoryDescriptor *memory;
    IOMemoryDescriptor *backing = nullptr;
    uint64_t backingOffset = 0;
    uint8_t *kbase;
    uint8_t *kpixels = nullptr;
    unsigned held = 1;
    uint32_t drawn = 0;
    uint32_t cpuSyncedFence = 0;
    void *client = nullptr;
    struct { uint64_t allocSize; uint32_t offset, bytesPerRow, width, height, pixelFormat, planeCount; } info{};
    struct Shared { uint32_t seed = 0; } state;
    Shared *shared() { return &state; }
};
enum { MINISURF_PROBE_IMPORT = 3 };
static void MiniIOSurfaceProbe(MiniIOSurface *, uint32_t, uint32_t) {}
static MiniIOSurface *surface_lookup;
static MiniIOSurface *MiniIOSurfaceCopy(uint32_t) {
    if (surface_lookup) ++surface_lookup->held;
    return surface_lookup;
}
static void MiniIOSurfaceDrop(MiniIOSurface *s) {
    if (gGPULock->depth != 0) ++drops_in_lock;
    assert(s->held); if (--s->held == 0) s->memory->release();
}
struct IOUserClient {
    bool inactive = false;
    bool isInactive() { return inactive; }
    void terminate() { inactive = true; }
    void free() {}
};
static bool a830;
static bool annibale_platform_is_annibale() { return a830; }
static bool ready, mapped_ok, unmap_ok, fence_done, recover_ok;
static unsigned map_calls, unmap_calls, freed_addresses, done_calls, submit_calls, map_fail_at;
static uint32_t submit_answer;
static uint64_t next_address, last_base, base_phys, wrong_pages;
static uint32_t gpu_log, gpu_va;
static bool gGPUSaidSetIova, gWaitLines, gGPUIoLog;
static uint32_t annibale_gpu_last();
static bool gpuWait(uint32_t fence, uint64_t milliseconds);
static bool annibale_gpu_ready() { return ready; }
static uint64_t space_used, space_limit;      /* the bytes reserved, and how many the address space has room for */
static uint64_t annibale_gpu_address(uint64_t size, uint32_t *refusal) {
    if (!ready) { if (refusal) *refusal = GPU_REFUSE_NOT_READY; return 0; }
    if (size > space_limit - space_used) { if (refusal) *refusal = GPU_REFUSE_NO_RANGE; return 0; }
    space_used += size;
    uint64_t result = next_address; next_address += size; last_base = result; return result;
}
static uint64_t final_no_range_size;
static uint32_t final_pending_fence;
static void adreno8_bo_report_final_no_range(uint64_t size, uint32_t fence) {
    final_no_range_size = size;
    final_pending_fence = fence;
}
static void annibale_gpu_address_free(uint64_t, uint64_t size) { ++freed_addresses; space_used -= size; }
static bool annibale_gpu_map(uint64_t address, uint64_t phys, bool) {
    /* every 4 KB of a buffer is entered at its own physical page */
    if (address == last_base) base_phys = phys;
    else wrong_pages += phys - base_phys != address - last_base;
    return ++map_calls != map_fail_at;
}
static bool annibale_gpu_mapped() { return mapped_ok; }
static bool annibale_gpu_unmap(uint64_t, uint64_t) { ++unmap_calls; return unmap_ok; }
static unsigned busy_for;                       /* annibale_gpu_done() says no so many times first */
static bool (*done_hook)(uint32_t);
static bool annibale_gpu_done(uint32_t f) { ++done_calls; return done_hook ? done_hook(f) : (fence_done && done_calls > busy_for); }
static uint32_t annibale_gpu_last() { return 7; }
static uint32_t retired_now, retired_slot1, retired_slots[16];
static uint32_t unhealthy_slots, slot_last[16];
static int32_t last_submit_slot = -1;
static unsigned slot_releases;
static bool annibale_gpu_context_healthy(int32_t slot) {
    return ready && (slot < 0 || (slot < 16 && !(unhealthy_slots & (1u << slot))));
}
static void annibale_gpu_context_release(int32_t slot) { if (slot >= 0) ++slot_releases; }
static uint32_t annibale_gpu_last_for(int32_t slot) {
    return (slot >= 0 && slot < 16 && slot_last[slot]) ? slot_last[slot] : annibale_gpu_last();
}
static uint32_t annibale_gpu_depth_target(int32_t slot, uint32_t depth) {
    uint32_t l = annibale_gpu_last_for(slot);
    uint32_t r = l & 0x07ffffffu;
    return (!depth || r < depth) ? 0u : ((l & 0xf8000000u) | (r - depth + 1u));
}
static uint32_t annibale_gpu_retired() { return retired_now; }
static uint32_t annibale_gpu_retired_for(uint32_t f) {
    uint32_t s = (f >> 27) & 0xfu;
    return s ? (retired_slots[s] ? retired_slots[s] : (s == 1 ? retired_slot1 : 0)) : retired_now;
}
static bool cp_progress_ok;
static uint64_t cp_progress_sig;
static uint64_t (*cp_progress_hook)(bool *ok);
static bool annibale_gpu_progress(uint64_t *sig) {
    if (cp_progress_hook) { bool ok = false; *sig = cp_progress_hook(&ok); return ok; }
    *sig = cp_progress_sig; return cp_progress_ok;
}
static uint32_t context_depth = 4;
static uint32_t adreno8_context_depth() { return context_depth; }
static uint32_t annibale_gpu_submit(const uint64_t *, const uint32_t *, uint32_t count) {
    assert(count); ++submit_calls; return submit_answer;
}
static uint32_t annibale_gpu_submit_slot(int32_t slot, const uint64_t *a, const uint32_t *w, uint32_t count) {
    last_submit_slot = slot; return annibale_gpu_submit(a, w, count);
}
static unsigned flush_calls;
static void *last_flush_ptr;
static uint64_t last_flush_size, flushed_bytes;
static void annibale_gpu_to_memory(void *start, uint64_t size) {
    if (start != nullptr || size != 0) {
        auto *at = static_cast<uint8_t *>(start);
        assert(std::any_of(IOMemoryDescriptor::allocated.begin(), IOMemoryDescriptor::allocated.end(),
            [&](IOMemoryDescriptor *m) { return !m->freed && at >= m->bytes && at + size <= m->bytes + m->size; }));
        ++flush_calls;
        last_flush_ptr = start;
        last_flush_size = size;
        flushed_bytes += size;
    }
}
static void annibale_gpu_report(const char *) {}
static bool annibale_gpu_recover() { return recover_ok; }
static void annibale_gpu_worked(uint64_t *time, uint32_t *count, uint32_t by[7]) {
    *time = *count = 0; memset(by, 0, 7 * sizeof(*by));
}
static void annibale_gpu_space(uint64_t *, uint32_t *, uint64_t *, unsigned *, unsigned *, uint64_t *, uint32_t *) {}
static void annibale_gpu_speed(uint32_t *mhz, uint32_t *changes) { *mhz = *changes = 0; }
static uint32_t annibale_gpu_irqs() { return 0; }
static void annibale_gpu_pause(uint32_t, uint32_t poll_us, uint32_t) { delay_for_interval(poll_us, NSEC_PER_USEC); }
'''


CASES = r'''
static void reset() {
    assert(gGPULock->depth == 0);
    for (auto *m : IOMemoryDescriptor::allocated) delete m;
    IOMemoryDescriptor::allocated.clear();
    a830 = false; ready = mapped_ok = unmap_ok = fence_done = true;
    recover_ok = false;
    map_calls = unmap_calls = freed_addresses = done_calls = submit_calls = map_fail_at = 0;
    releases_in_lock = drops_in_lock = 0;
    wrong_pages = busy_for = 0; context_depth = 4; done_hook = nullptr;
    retired_now = retired_slot1 = 0; unhealthy_slots = 0; last_submit_slot = -1; slot_releases = 0;
    memset(retired_slots, 0, sizeof(retired_slots)); memset(slot_last, 0, sizeof(slot_last));
    cp_progress_ok = false; cp_progress_sig = 0; cp_progress_hook = nullptr;
    submit_answer = 17; next_address = 0x40000000; now = 0;
    gGPUReported = gGPUCached = gGPUCoherent = false; gGPUKeep = 0;
    flush_calls = 0; last_flush_ptr = nullptr; last_flush_size = flushed_bytes = zeroed_bytes = 0;
    IOBufferMemoryDescriptor::next_segment_limit = UINT64_MAX; IOMemoryDescriptor::next_phys = 0x100000000ull;
    last_task = nullptr; last_options = 0; fail_allocation = false;
    prepare_answer = ownership_answer = kIOReturnSuccess;
    protect_inout = false;
    surface_lookup = nullptr; memset(&gGPUStat, 0, sizeof(gGPUStat));
    space_used = 0; space_limit = UINT64_MAX; memset(gGPUClients, 0, sizeof(gGPUClients));
}
static AnnibaleGPUUserClient client() {
    AnnibaleGPUUserClient c{}; c.fBuffers = new gpu_buffer[GPU_BUFFERS]{}; c.fKept = new gpu_kept[GPU_KEPT]{}; return c;
}
static gpu_buffer *allocate(AnnibaleGPUUserClient &c, uint64_t size = PAGE_SIZE) {
    msm_gem_new request{size, 0, 0}; struct gpu_io_stat io{};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnSuccess);
    return &c.fBuffers[request.handle - 1];
}
static void healthy() {
    reset(); auto c = client(); auto *b = allocate(c); auto *m = b->memory;
    c.freeBuffer(b); assert(m->freed && unmap_calls == 1 && freed_addresses == 1); c.free();
}
static void stopped() {
    reset(); auto c = client(); auto *b = allocate(c); auto *m = b->memory;
    b->fence = 7; ready = false; c.freeBuffer(b);
    assert(c.fLeftCount == 1 && !m->freed && done_calls == 0);
    c.reap(); c.clientClose(); assert(!m->freed && done_calls == 0 && freed_addresses == 0); c.free();
}
static void failed_reap() {
    reset(); auto c = client(); auto *b = allocate(c); auto *m = b->memory;
    b->fence = 7; fence_done = false; c.freeBuffer(b); assert(c.fLeftCount == 1);
    fence_done = true; unmap_ok = false; c.reap();
    assert(c.fLeftCount == 1 && !m->freed && gGPUReported && freed_addresses == 0);
    c.reap(); assert(unmap_calls == 1); c.clientClose(); assert(!m->freed); c.free();
}
static void completed_reap() {
    for (bool cached : {false, true}) {
        reset(); auto c = client(); gGPUKeep = cached; auto *b = allocate(c, GPU_KEEP_FROM); auto *m = b->memory;
        b->fence = 7; fence_done = false; c.freeBuffer(b); assert(c.fLeftCount == 1);
        fence_done = true; c.reap(); assert(c.fLeftCount == 0);
        if (cached) {
            assert(!m->freed && c.fKeptBytes == GPU_KEEP_FROM && unmap_calls == 0);
            assert(c.dropKept(&c.fKept[0]) && m->freed);
        } else assert(m->freed && unmap_calls == 1 && freed_addresses == 1);
        c.free();
    }
}
static void failed_free() {
    reset(); auto c = client(); auto *b = allocate(c); auto *m = b->memory;
    unmap_ok = false; c.freeBuffer(b);
    assert(!m->freed && m->refs == 1 && b->memory == m && c.fBufferCount == 1);
    assert(gGPUReported && freed_addresses == 0);
    msm_gem_new request{PAGE_SIZE, 0, 0}; struct gpu_io_stat io{}; assert(c.gemNew(&request, nullptr, &io) == kIOReturnNotReady); c.free();
}
static void partial_map() {
    for (bool commit_failure : {false, true}) for (bool cleanup : {false, true}) {
        reset(); auto c = client(); map_fail_at = commit_failure ? 0 : 2;
        mapped_ok = !commit_failure; unmap_ok = cleanup;
        msm_gem_new request{2 * PAGE_SIZE, 0, 0}; struct gpu_io_stat io{};
        assert(c.gemNew(&request, nullptr, &io) == kIOReturnNotReady);
        auto *m = IOMemoryDescriptor::allocated.back();
        assert(m->freed == cleanup && freed_addresses == unsigned(cleanup));
        assert(unmap_calls == 1 && (cleanup || (m->refs == 1 && gGPUReported))); c.free();
    }
    reset(); auto c = client(); IOBufferMemoryDescriptor::next_segment_limit = 1024;
    msm_gem_new request{PAGE_SIZE, 0, 0}; struct gpu_io_stat io{};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNotReady);
    assert(map_calls == 0 && IOMemoryDescriptor::allocated.back()->freed); c.free();
}
static void segments() {
    for (uint64_t limit : {uint64_t(4096), uint64_t(8192), uint64_t(PAGE_SIZE), UINT64_MAX}) {
        reset(); auto c = client(); IOBufferMemoryDescriptor::next_segment_limit = limit;
        allocate(c, 3 * PAGE_SIZE);
        assert(map_calls == 4 * PAGE_SIZE / 4096 && wrong_pages == 0); c.free();
    }
}
static void kept() {
    reset(); auto c = client(); gGPUKeep = 1; auto *b = allocate(c, GPU_KEEP_FROM); auto *m = b->memory;
    c.freeBuffer(b); assert(!m->freed && c.fKeptBytes == GPU_KEEP_FROM);
    unmap_ok = false; assert(!c.dropKept(&c.fKept[0]));
    assert(!m->freed && c.fKept[0].memory == m && c.fKeptBytes == GPU_KEEP_FROM);
    c.clientClose(); assert(!m->freed); c.free();
    reset(); c = client(); gGPUKeep = 1;
    for (unsigned i = 0; i < GPU_KEPT; ++i) {
        auto *memory = new IOBufferMemoryDescriptor(GPU_KEEP_FROM);
        assert(c.keep(memory, i * GPU_KEEP_FROM, GPU_KEEP_FROM, 0));
    }
    auto *extra = new IOBufferMemoryDescriptor(GPU_KEEP_FROM); unmap_ok = false;
    assert(!c.keep(extra, 0xf0000000, GPU_KEEP_FROM, 0));
    assert(unmap_calls == 1 && !extra->freed); extra->release(); c.free();
    reset(); c = client(); gGPUKeep = 1; b = allocate(c, GPU_KEEP_FROM); m = b->memory;
    c.freeBuffer(b); b = allocate(c, GPU_KEEP_FROM);
    assert(b->memory == m && c.fKeptBytes == 0 && unmap_calls == 0);
    c.freeBuffer(b); assert(c.dropKept(&c.fKept[0]) && m->freed); c.free();
    reset(); c = client(); gGPUKeep = 1; b = allocate(c, GPU_KEEP_FROM); m = b->memory;
    c.freeBuffer(b); unmap_ok = false; now = (GPU_KEPT_SECONDS + 1ull) * NSEC_PER_SEC;
    msm_gem_new request{GPU_KEEP_FROM, 0, 0}; struct gpu_io_stat io{};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNotReady && !m->freed && c.fKept[0].memory == m); c.free();
}
static void failed_surface() {
    reset(); auto c = client(); auto *root = new IOBufferMemoryDescriptor(3 * PAGE_SIZE);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.info.allocSize = 2 * PAGE_SIZE;
    surface_lookup = &s; map_fail_at = 2; unmap_ok = false;
    annibale_surface request{}; struct gpu_io_stat io{};
    assert(c.surfaceBuffer(&request, &io) == kIOReturnNotReady);
    assert(c.fBufferCount == 1 && c.fBuffers[request.handle - 1].memory == root && !c.fBuffers[request.handle - 1].pooled);
    MiniIOSurfaceDrop(&s); assert(!root->freed && root->refs == 1); c.free();
}
static void surface_ownership() {
    for (bool cleanup : {false, true}) {
        reset(); auto c = client(); auto *root = new IOBufferMemoryDescriptor(2 * PAGE_SIZE);
        MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.info.allocSize = PAGE_SIZE;
        surface_lookup = &s; annibale_surface request{}; struct gpu_io_stat io{};
        assert(c.surfaceBuffer(&request, &io) == kIOReturnSuccess && s.held == 2);
        auto *b = &c.fBuffers[request.handle - 1]; auto *sub = b->memory;
        unmap_ok = cleanup; c.freeBuffer(b); MiniIOSurfaceDrop(&s);
        assert(root->freed == cleanup && sub->freed == cleanup);
        if (!cleanup) {
            assert(b->memory == sub && b->surface == &s && s.held == 1);
            c.clientClose(); assert(!root->freed && !sub->freed);
        }
        c.free();
    }
}
static void full_pending() {
    reset(); auto c = client(); std::vector<IOMemoryDescriptor *> backing;
    for (unsigned i = 0; i <= GPU_LEFT; ++i) {
        auto *b = allocate(c); b->fence = 7; backing.push_back(b->memory);
    }
    gGPUReported = true;
    for (unsigned i = 0; i <= GPU_LEFT; ++i) c.freeBuffer(&c.fBuffers[i]);
    assert(c.fLeftCount == GPU_LEFT && c.fBufferCount == 1 && c.fBuffers[GPU_LEFT].memory == backing.back());
    c.clientClose(); c.free();
    for (auto *m : backing) assert(!m->freed && m->refs == 1);
    assert(done_calls == 0 && freed_addresses == 0);
}
static void long_pass() {
    /* fLeft is full while one submission runs for about 7 s (a camera still-image pass): the next
       free waits it out across more than one GPU_PATIENCE_MS wait and nothing is reported */
    reset(); auto c = client(); std::vector<IOMemoryDescriptor *> backing;
    for (unsigned i = 0; i <= GPU_LEFT; ++i) {
        auto *b = allocate(c); b->fence = 7; backing.push_back(b->memory);
    }
    busy_for = 7 * 5000;                        /* gpuWait() looks every 200 us */
    IOLockLock(gGPULock);
    for (unsigned i = 0; i <= GPU_LEFT; ++i) c.freeBuffer(&c.fBuffers[i]);
    c.reap();
    IOLockUnlock(gGPULock);
    assert(!gGPUReported && !MiniIOSurfaceGPUStopped() && now > GPU_PATIENCE_MS * NSEC_PER_MSEC);
    assert(c.fLeftCount == 0 && c.fBufferCount == 0);
    for (auto *m : backing) assert(m->freed);
    c.free();

    /* a core whose retired timestamp stands still: reported after GPU_STALL_MS, the last buffer kept */
    reset(); c = client(); backing.clear(); retired_now++;
    for (unsigned i = 0; i <= GPU_LEFT; ++i) {
        auto *b = allocate(c); b->fence = 7; backing.push_back(b->memory);
    }
    fence_done = false;
    IOLockLock(gGPULock);
    for (unsigned i = 0; i <= GPU_LEFT; ++i) c.freeBuffer(&c.fBuffers[i]);
    IOLockUnlock(gGPULock);
    assert(gGPUReported && MiniIOSurfaceGPUStopped() && now >= GPU_STALL_MS * NSEC_PER_MSEC);
    assert(c.fLeftCount == GPU_LEFT && c.fBufferCount == 1 && !backing.back()->freed);
    c.clientClose(); c.free();
}
static void failed_submit() {
    for (bool recovered : {false, true}) {
        reset(); auto c = client(); auto *b = allocate(c); auto *m = b->memory;
        msm_gem_submit_bo bo{0, 1, 0}; msm_gem_submit_cmd cmd{};
        cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
        msm_gem_submit request{}; request.nr_cmds = request.nr_bos = 1;
        request.bos = reinterpret_cast<uint64_t>(&bo); request.cmds = reinterpret_cast<uint64_t>(&cmd);
        submit_answer = 0; recover_ok = recovered; struct gpu_io_stat io{};
        assert(c.submit(&request, &io) == kIOReturnTimeout && gGPUReported && b->fence == 0);
        assert(submit_calls == (recovered ? 2u : 1u)); c.freeBuffer(b);
        assert(!m->freed && freed_addresses == 0);
        MiniIOSurface surface{}; assert(!MiniIOSurfaceDrawn(&surface, 0)); c.free();
    }
}
static void queue_room() {
    /* A830: with the queue full, submit waits for the oldest through gpuWait() before the backend is called */
    for (bool a830_queue : {false, true}) {
        reset(); a830 = a830_queue; auto c = client(); allocate(c);
        msm_gem_submit_bo bo{0, 1, 0}; msm_gem_submit_cmd cmd{};
        cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
        msm_gem_submit request{}; request.nr_cmds = request.nr_bos = 1; request.flags = MSM_PIPE_3D0;
        request.bos = reinterpret_cast<uint64_t>(&bo); request.cmds = reinterpret_cast<uint64_t>(&cmd);
        busy_for = 3; uint64_t before = now; struct gpu_io_stat io{};
        assert(c.submit(&request, &io) == kIOReturnSuccess && submit_calls == 1);
        assert(a830_queue ? done_calls >= 4 && now > before && gGPUStat.waits == 1 : done_calls == 0 && now == before);
        c.free();
    }
    reset(); a830 = true; context_depth = 8; auto c = client(); allocate(c);   /* last 7 < depth 8: room, no wait */
    msm_gem_submit_bo bo{0, 1, 0}; msm_gem_submit_cmd cmd{};
    cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
    msm_gem_submit request{}; request.nr_cmds = request.nr_bos = 1; request.flags = MSM_PIPE_3D0;
    request.bos = reinterpret_cast<uint64_t>(&bo); request.cmds = reinterpret_cast<uint64_t>(&cmd);
    busy_for = 3; struct gpu_io_stat io{}; assert(c.submit(&request, &io) == kIOReturnSuccess && done_calls == 0); c.free();
}
static void display() {
    reset(); MiniIOSurface s{}; s.drawn = 7; ready = false;
    assert(!MiniIOSurfaceDrawn(&s, 0) && done_calls == 0 && MiniIOSurfaceGPUStopped());
    ready = true; assert(MiniIOSurfaceDrawn(&s, 0) && !MiniIOSurfaceGPUStopped());
    gGPUReported = true; assert(!MiniIOSurfaceDrawn(&s, 0) && MiniIOSurfaceGPUStopped());

    reset();
    auto *m = new IOMemoryDescriptor(2 * PAGE_SIZE);
    MiniIOSurface s2{}; s2.memory = m; s2.kbase = m->bytes; s2.kpixels = m->bytes + PAGE_SIZE;
    s2.info.allocSize = PAGE_SIZE; s2.drawn = 7;
    assert(MiniIOSurfaceDrawn(&s2, 0) && flush_calls == 1);
    assert(last_flush_ptr == m->bytes + PAGE_SIZE && last_flush_size == PAGE_SIZE);
    assert(s2.cpuSyncedFence == 7);
    assert(MiniIOSurfaceDrawn(&s2, 0) && flush_calls == 1);

    gGPUCoherent = true; s2.drawn = 8;
    assert(MiniIOSurfaceDrawn(&s2, 0) && flush_calls == 1);
}
static void out_of_lock_teardown() {
    reset(); auto c = client(); gGPUKeep = 0;
    std::vector<IOMemoryDescriptor *> deferred;
    fence_done = false;
    for (unsigned i = 0; i < 40; ++i) {
        auto *b = allocate(c, PAGE_SIZE);
        deferred.push_back(b->memory);
        uint32_t handle = (uint32_t)(b - c.fBuffers) + 1;
        assert(c.gemClose(handle) == kIOReturnSuccess);
    }
    assert(c.fLeftCount == 40 && releases_in_lock == 0);
    auto *live = allocate(c, PAGE_SIZE);
    uint32_t live_handle = (uint32_t)(live - c.fBuffers) + 1;
    msm_gem_submit_bo bo{0, live_handle, 0}; msm_gem_submit_cmd cmd{};
    cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
    msm_gem_submit req{}; req.nr_cmds = req.nr_bos = 1; req.flags = MSM_PIPE_3D0;
    req.bos = reinterpret_cast<uint64_t>(&bo); req.cmds = reinterpret_cast<uint64_t>(&cmd);
    fence_done = true;
    struct gpu_io_stat io{};
    assert(c.submit(&req, &io) == kIOReturnSuccess);
    assert(c.fLeftCount == 40 - GPU_REAP_SUBMIT_BUDGET);
    assert(releases_in_lock == 0);
    while (c.fLeftCount != 0) {
        assert(c.submit(&req, &io) == kIOReturnSuccess);
    }
    assert(releases_in_lock == 0);
    for (auto *m : deferred) assert(m->freed);
    auto *root = new IOBufferMemoryDescriptor(2 * PAGE_SIZE);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.info.allocSize = PAGE_SIZE;
    surface_lookup = &s; annibale_surface sreq{};
    assert(c.surfaceBuffer(&sreq, &io) == kIOReturnSuccess);
    fence_done = false;
    assert(c.gemClose(sreq.handle) == kIOReturnSuccess);
    assert(c.fLeftCount == 1);
    fence_done = true;
    assert(c.submit(&req, &io) == kIOReturnSuccess);
    assert(c.fLeftCount == 0 && releases_in_lock == 0 && drops_in_lock == 0 && s.held == 1);
    MiniIOSurfaceDrop(&s);
    assert(root->freed);
    gGPUKeep = 1;
    std::vector<uint32_t> keep_handles;
    for (unsigned i = 0; i < 20; ++i) {
        auto *b = allocate(c, PAGE_SIZE);
        keep_handles.push_back((uint32_t)(b - c.fBuffers) + 1);
    }
    for (uint32_t h : keep_handles) {
        assert(c.gemClose(h) == kIOReturnSuccess);
    }
    now = (GPU_KEPT_SECONDS + 1ull) * NSEC_PER_SEC;
    msm_gem_new nreq{2 * PAGE_SIZE, 0, 0};
    assert(c.gemNew(&nreq, nullptr, &io) == kIOReturnSuccess);
    assert(gGPUStat.expire_drop == GPU_EXPIRE_BUDGET && releases_in_lock == 0);
    assert(c.clientClose() == kIOReturnSuccess);
    assert(releases_in_lock == 0 && drops_in_lock == 0);
    c.free();
}
static void keep_evict_bounded() {
    reset(); auto c = client(); gGPUKeep = 1;
    for (unsigned i = 0; i < 32; ++i) {
        auto *m = new IOBufferMemoryDescriptor(GPU_KEPT_BYTES / 32);
        assert(c.keep(m, 0x50000000ull + i * (GPU_KEPT_BYTES / 32), GPU_KEPT_BYTES / 32, 0));
    }
    assert(c.fKeptBytes == GPU_KEPT_BYTES);
    struct gpu_garbage garbage{};
    auto *big = new IOBufferMemoryDescriptor(GPU_KEPT_BYTES / 4);
    /* Replacing 8 entries needs <= 16 evictions -> succeeds and defers releases to garbage. */
    assert(c.keep(big, 0x90000000ull, GPU_KEPT_BYTES / 4, 0, &garbage));
    assert(garbage.memory_count == 8 && releases_in_lock == 0);
    gpuGarbageFlush(&garbage);
    /* Fill pool with many tiny entries plus large entries so > GPU_KEEP_EVICT_MAX evictions would be required. */
    reset(); c = client(); gGPUKeep = 1;
    for (unsigned i = 0; i < 200; ++i) {
        auto *m = new IOBufferMemoryDescriptor(PAGE_SIZE);
        assert(c.keep(m, 0x60000000ull + i * PAGE_SIZE, PAGE_SIZE, 0));
    }
    for (unsigned i = 0; i < 3; ++i) {
        auto *m = new IOBufferMemoryDescriptor(GPU_KEPT_BYTES / 4);
        assert(c.keep(m, 0x70000000ull + i * (GPU_KEPT_BYTES / 4), GPU_KEPT_BYTES / 4, 0));
    }
    auto *giant = new IOBufferMemoryDescriptor(GPU_KEPT_BYTES / 4);
    assert(!c.keep(giant, 0x80000000ull, GPU_KEPT_BYTES / 4, 0, &garbage));
    assert(garbage.memory_count == GPU_KEEP_EVICT_MAX && releases_in_lock == 0);
    gpuGarbageFlush(&garbage); giant->release();
    c.clientClose(); c.free();
}
static void surface_fail_retain_not_pooled() {
    reset(); auto c = client();
    auto *root = new IOBufferMemoryDescriptor(3 * PAGE_SIZE);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.info.allocSize = 2 * PAGE_SIZE;
    surface_lookup = &s; map_fail_at = 2; unmap_ok = false;
    annibale_surface request{}; struct gpu_io_stat io{};
    assert(c.surfaceBuffer(&request, &io) == kIOReturnNotReady);
    assert(c.fBufferCount == 1 && !c.fBuffers[request.handle - 1].pooled);
    /* Even if recovery clears gGPUReported later, retained surface backing must never enter fKept. */
    ready = true; gGPUReported = false; fence_done = true; unmap_ok = true; gGPUKeep = 1;
    assert(c.gemClose(request.handle) == kIOReturnSuccess);
    assert(c.fKeptBytes == 0 && c.fKept[0].memory == nullptr);
    assert(c.clientClose() == kIOReturnSuccess);
    MiniIOSurfaceDrop(&s);
    assert(root->freed); c.free();
}
static void full_fleft_reap_before_wait() {
    reset(); auto c = client();
    for (unsigned i = 0; i <= GPU_LEFT; ++i) {
        auto *b = allocate(c); b->fence = 7;
    }
    fence_done = false;
    for (unsigned i = 0; i < GPU_LEFT; ++i) {
        assert(c.gemClose(i + 1) == kIOReturnSuccess);
    }
    assert(c.fLeftCount == GPU_LEFT);
    fence_done = true;
    uint64_t before = now;
    assert(c.gemClose(GPU_LEFT + 1) == kIOReturnSuccess);
    assert(now == before && c.fLeftCount < GPU_LEFT && releases_in_lock == 0);
    c.clientClose(); c.free();
}
static void cross_slot_last_use_and_stall() {
    static uint32_t s0_done, s1_done;
    auto check_done = [](uint32_t f) -> bool {
        return (f & 0xf8000000u) ? ((f & 0x07ffffffu) <= s1_done) : (f <= s0_done);
    };
    reset();
    auto c = client();
    auto *root = new IOBufferMemoryDescriptor(2 * PAGE_SIZE);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.info.allocSize = PAGE_SIZE;
    surface_lookup = &s;
    annibale_surface req{}; struct gpu_io_stat io{};
    assert(c.surfaceBuffer(&req, &io) == kIOReturnSuccess);
    auto *b = &c.fBuffers[req.handle - 1];
    done_hook = check_done;

    /* Slot 0 pending (16) vs slot 1 retired ((1<<27)|5) must not pick retired slot 1 fence. */
    s0_done = 10; s1_done = 10;
    b->fence = 16u; s.drawn = (1u << 27) | 5u;
    assert(c.lastUse(req.handle) == 16u);

    /* Slot 1 retired ((1<<27)|5) vs slot 0 pending (16) must pick pending slot 0 drawn. */
    b->fence = (1u << 27) | 5u; s.drawn = 16u;
    assert(c.lastUse(req.handle) == 16u);

    /* Slot 1 pending ((1<<27)|0x12) vs slot 0 retired (10) must pick pending slot 1 fence. */
    b->fence = (1u << 27) | 0x12u; s.drawn = 10u;
    assert(c.lastUse(req.handle) == ((1u << 27) | 0x12u));

    /* Cross-slot between dynamic slots 2 and 3 must not wrap-compare across different slots. */
    s1_done = 20;
    b->fence = (2u << 27) | 30u; s.drawn = (3u << 27) | 5u;
    assert(c.lastUse(req.handle) == ((2u << 27) | 30u));

    /* Same-slot 27-bit wraparound still picks newer drawn timestamp. */
    s1_done = 0;
    b->fence = (1u << 27) | 0x07ffffffu; s.drawn = (1u << 27) | 2u;
    assert(c.lastUse(req.handle) == ((1u << 27) | 2u));

    /* Per-slot stall detection: slot 1 advancing prevents false stall even when slot 0 retired_now is frozen. */
    done_hook = nullptr;
    fence_done = false;
    retired_now = 99u; retired_slot1 = (1u << 27) | 1u;
    IOLockLock(gGPULock);
    assert(!gpuWait((1u << 27) | 5u, 1000));
    assert(!gGPUReported);
    now += (uint64_t)(GPU_STALL_MS + 100) * NSEC_PER_MSEC;
    retired_slot1 = (1u << 27) | 2u; /* slot 1 made progress -> resets stall timer */
    assert(!gpuWait((1u << 27) | 5u, 1000));
    assert(!gGPUReported);
    /* Slot 0 advancing must NOT mask a stalled slot 1 past GPU_STALL_MS. */
    now += (uint64_t)(GPU_STALL_MS + 100) * NSEC_PER_MSEC;
    retired_now = 105u;
    assert(!gpuWait((1u << 27) | 5u, 1000));
    assert(gGPUReported);
    IOLockUnlock(gGPULock);

    /* Multi-context per-slot stall independence (slot 2 vs slot 3) & isolated non-zero slot skip gGPUReported. */
    gGPUReported = false; a830 = true;
    retired_slots[2] = (2u << 27) | 1u; retired_slots[3] = (3u << 27) | 1u;
    IOLockLock(gGPULock);
    assert(!gpuWait((2u << 27) | 5u, 1000));
    assert(!gpuWait((3u << 27) | 5u, 1000));
    unhealthy_slots = (1u << 2);
    assert(!gpuWait((2u << 27) | 5u, 1000));
    assert(!gGPUReported);
    now += (uint64_t)(GPU_STALL_MS + 100) * NSEC_PER_MSEC;
    retired_slots[3] = (3u << 27) | 2u; /* slot 3 advanced independently */
    assert(!gpuWait((3u << 27) | 5u, 1000));
    assert(!gGPUReported);
    IOLockUnlock(gGPULock);

    /* Per-queue submit routing & isolated slot refusal + multi-queue clientClose release. */
    auto c2 = client(); auto *qb = allocate(c2);
    c2.fQueues[0] = {1u, 1u, 2}; c2.fQueues[1] = {2u, 1u, 3};
    msm_gem_submit_bo sbo{0, 1, 0}; msm_gem_submit_cmd scmd{MSM_SUBMIT_CMD_BUF, 0, 0, 4, 0, 0, 0};
    msm_gem_submit sub{}; sub.flags = MSM_PIPE_3D0; sub.nr_bos = 1; sub.nr_cmds = 1;
    sub.bos = reinterpret_cast<uint64_t>(&sbo); sub.cmds = reinterpret_cast<uint64_t>(&scmd);
    sub.queueid = 1u;
    assert(c2.submit(&sub, &io) == kIOReturnNotReady && !gGPUReported);
    sub.queueid = 2u; submit_answer = (3u << 27) | 1u;
    assert(c2.submit(&sub, &io) == kIOReturnSuccess && last_submit_slot == 3 && !gGPUReported);
    fence_done = true; unhealthy_slots = 0; slot_last[3] = (3u << 27) | 1u;
    assert(c2.clientClose() == kIOReturnSuccess && slot_releases == 2u);
    c2.free(); (void)qb;

    gGPUReported = false; s.drawn = 0; b->fence = 0; fence_done = true;
    assert(c.gemClose(req.handle) == kIOReturnSuccess);
    MiniIOSurfaceDrop(&s);
    assert(root->freed); c.clientClose(); c.free();
}
static uint64_t g11_advancing_cp(bool *ok) {
    *ok = true;
    return 0x1000u + (now / (5000ULL * NSEC_PER_MSEC));
}
static void g11_long_submission_progress() {
    reset(); fence_done = false; retired_now = 200u;
    cp_progress_hook = g11_advancing_cp;
    IOLockLock(gGPULock);
    /* Single 35 s wait (> GPU_STALL_MS) with advancing IB1/IB2 rem must NOT report a stall. */
    assert(!gpuWait(205u, 35000));
    assert(!gGPUReported);
    /* Once CP freezes at a fixed signature, GPU_STALL_MS reports "no answer" after 30 s frozen. */
    cp_progress_hook = nullptr; cp_progress_ok = true; cp_progress_sig = 0xdeadbeefULL;
    for (int i = 0; i < 8; i++) {
        (void)gpuWait(205u, 5000);
        if (gGPUReported) { assert(i == 6); break; }
    }
    assert(gGPUReported);
    IOLockUnlock(gGPULock);
}
static void protect_huge_from_bytecap_evict() {
    static_assert(GPU_KEPT_BYTES == (256ull << 20), "GPU_KEPT_BYTES expected 256 MiB");
    reset(); auto c = client(); gGPUKeep = 1;
    std::vector<IOMemoryDescriptor *> huge;
    /* Keep 8 older 28 MiB (class 3, within GPU_KEPT_HUGE_TARGET=16) and 6 newer 4 MiB (class 2). */
    for (unsigned i = 0; i < 8; ++i) {
        now = 10 + i;
        auto *m = new IOBufferMemoryDescriptor(28ull << 20);
        huge.push_back(m);
        assert(c.keep(m, 0x10000000ull + i * (28ull << 20), 28ull << 20, 0));
    }
    for (unsigned i = 0; i < 6; ++i) {
        now = 100 + i;
        auto *m = new IOBufferMemoryDescriptor(4ull << 20);
        assert(c.keep(m, 0x30000000ull + i * (4ull << 20), 4ull << 20, 0));
    }
    assert(c.fKeptBytes == (248ull << 20));
    gGPUStat.evict_bytecap = gGPUStat.evict_entrycap = 0;
    struct gpu_garbage garbage{};
    for (unsigned i = 0; i < 4; ++i) {
        now = 200 + i;
        auto *m = new IOBufferMemoryDescriptor(4ull << 20);
        assert(c.keep(m, 0x40000000ull + i * (4ull << 20), 4ull << 20, 0, &garbage));
    }
    gpuGarbageFlush(&garbage);
    assert(gGPUStat.evict_bytecap >= 2 && gGPUStat.evict_entrycap == 0);
    for (auto *m : huge) {
        assert(!m->freed);
    }
    c.clientClose(); c.free();

    /* Over-target class 3 (17 > 16) is trimmed first under byte-cap pressure. */
    reset(); c = client(); gGPUKeep = 1;
    IOMemoryDescriptor *first_huge = nullptr;
    for (unsigned i = 0; i < 17; ++i) {
        now = 10 + i;
        auto *m = new IOBufferMemoryDescriptor(12ull << 20);
        if (i == 0) first_huge = m;
        assert(c.keep(m, 0x50000000ull + i * (12ull << 20), 12ull << 20, 0));
    }
    for (unsigned i = 0; i < 12; ++i) {
        now = 50 + i;
        auto *m = new IOBufferMemoryDescriptor(4ull << 20);
        assert(c.keep(m, 0x70000000ull + i * (4ull << 20), 4ull << 20, 0));
    }
    now = 100;
    auto *push = new IOBufferMemoryDescriptor(6ull << 20);
    assert(c.keep(push, 0x90000000ull, 6ull << 20, 0, &garbage));
    gpuGarbageFlush(&garbage);
    assert(first_huge->freed && gGPUStat.evict_bytecap == 1 && gGPUStat.evict_entrycap == 0);
    c.clientClose(); c.free();

    /* When only class 3 exists, byte-cap pressure for < 8 MiB falls back to global oldest. */
    reset(); c = client(); gGPUKeep = 1;
    IOMemoryDescriptor *only_oldest = nullptr;
    for (unsigned i = 0; i < 8; ++i) {
        now = 10 + i;
        auto *m = new IOBufferMemoryDescriptor(32ull << 20);
        if (i == 0) only_oldest = m;
        assert(c.keep(m, 0xa0000000ull + i * (32ull << 20), 32ull << 20, 0));
    }
    now = 100;
    auto *small = new IOBufferMemoryDescriptor(4ull << 20);
    assert(c.keep(small, 0xe0000000ull, 4ull << 20, 0, &garbage));
    gpuGarbageFlush(&garbage);
    assert(only_oldest->freed && c.fKeptBytes == (228ull << 20) && gGPUStat.evict_bytecap == 1);
    c.clientClose(); c.free();
}
static bool listed(const AnnibaleGPUUserClient *c) {
    return std::find(std::begin(gGPUClients), std::end(gGPUClients), c) != std::end(gGPUClients);
}
static void enlisted(AnnibaleGPUUserClient &c) { IOLockLock(gGPULock); c.enlist(true); IOLockUnlock(gGPULock); }
static void reclaim_space() {
    /* another client's kept buffer is what the space lacks: it goes back and the reservation is made */
    reset(); gGPUKeep = 1; auto a = client(), b = client(); enlisted(a); enlisted(b);
    auto *kb = allocate(b, GPU_KEEP_FROM); auto *km = kb->memory;
    b.freeBuffer(kb); assert(b.fKeptBytes == GPU_KEEP_FROM && !km->freed);
    space_limit = space_used + GPU_KEEP_FROM;
    msm_gem_new request{2 * GPU_KEEP_FROM, 0, 0}; struct gpu_io_stat io{};
    assert(a.gemNew(&request, nullptr, &io) == kIOReturnSuccess);
    assert(b.fKeptBytes == 0 && km->freed && releases_in_lock == 0 && a.fBufferBytes == 2 * GPU_KEEP_FROM);
    a.clientClose(); assert(!listed(&a) && listed(&b)); a.free(); b.clientClose(); b.free(); assert(!listed(&b));

    /* a buffer given back while the GPU was busy: waited for, then the reservation is made */
    reset(); auto c = client(), d = client(); enlisted(c); enlisted(d);
    auto *pb = allocate(d, GPU_KEEP_FROM); auto *pm = pb->memory;
    fence_done = false; d.freeBuffer(pb); assert(d.fLeftCount == 1);
    space_limit = space_used + PAGE_SIZE; fence_done = true; busy_for = done_calls + 3;
    request = {GPU_KEEP_FROM, 0, 0};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnSuccess);
    assert(d.fLeftCount == 0 && pm->freed && now > 0 && now < GPU_RECLAIM_WAIT_MS * NSEC_PER_MSEC && !gGPUReported);
    c.clientClose(); c.free(); d.clientClose(); d.free();

    /* the GPU does not finish in time: refused for want of room, not reported, nothing let go */
    reset(); c = client(); d = client(); enlisted(c); enlisted(d);
    pb = allocate(d, GPU_KEEP_FROM); pm = pb->memory;
    fence_done = false; d.freeBuffer(pb); space_limit = space_used + PAGE_SIZE;
    request = {GPU_KEEP_FROM, 0, 0};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNoSpace);
    assert(now >= GPU_RECLAIM_WAIT_MS * NSEC_PER_MSEC && !gGPUReported && d.fLeftCount == 1 && !pm->freed);
    assert(c.fBufferCount == 0 && freed_addresses == 0);
    assert(final_no_range_size == GPU_KEEP_FROM && final_pending_fence == d.fLeft[0].fence);
    fence_done = true; c.clientClose(); c.free(); d.clientClose(); d.free();

    /* A long fence is first in the client list; the earlier fence becomes reclaimable
     * during that wait and can make space for a 40 MiB request. */
    reset(); auto requester = client(), slow = client(), fast = client();
    enlisted(requester); enlisted(slow); enlisted(fast);
    constexpr uint64_t large = 40ull << 20;
    auto *slow_b = allocate(slow, PAGE_SIZE), *fast_b = allocate(fast, large);
    auto *slow_m = slow_b->memory, *fast_m = fast_b->memory;
    fence_done = false;
    fast.freeBuffer(fast_b); slow.freeBuffer(slow_b);
    assert(slow.fLeftCount == 1 && fast.fLeftCount == 1);
    slow.fLeft[0].fence = 9;  /* later submission on the same queue */
    done_hook = [](uint32_t fence) { return fence == 7 && now >= 2 * NSEC_PER_MSEC; };
    space_limit = space_used; request = {large, 0, 0};
    assert(requester.gemNew(&request, nullptr, &io) == kIOReturnSuccess && "retry after waiting must reap a retired fence");
    assert(fast.fLeftCount == 0 && fast_m->freed && slow.fLeftCount == 1 && !slow_m->freed && !gGPUReported);
    done_hook = nullptr; fence_done = true;
    requester.clientClose(); requester.free(); fast.clientClose(); fast.free(); slow.clientClose(); slow.free();

    /* The wait can lose device-wide admission even if the backend still reports ready.
     * Make room while waiting to show that a stopped client cannot reserve it. */
    reset(); c = client(); d = client(); enlisted(c); enlisted(d);
    pb = allocate(d, GPU_KEEP_FROM); pm = pb->memory;
    fence_done = false; d.freeBuffer(pb); space_limit = space_used;
    done_hook = [](uint32_t) {
        if (now != 0) { gGPUReported = true; space_limit = UINT64_MAX; }
        return false;
    };
    request = {GPU_KEEP_FROM, 0, 0};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNotReady);
    assert(ready && gGPUReported && !c.fBufferCount && d.fLeftCount == 1 && !pm->freed && !freed_addresses);
    done_hook = nullptr; fence_done = true; gGPUReported = false;
    c.clientClose(); c.free(); d.clientClose(); d.free();

    /* The locked scan itself can use the wait budget. The current scan's retry still runs,
     * but an unresolved fence must not start a wait after the budget is exhausted. */
    reset(); c = client(); d = client(); enlisted(c); enlisted(d);
    pb = allocate(d, GPU_KEEP_FROM); pm = pb->memory;
    fence_done = false; d.freeBuffer(pb); space_limit = space_used;
    const auto budget = GPU_RECLAIM_WAIT_MS * NSEC_PER_MSEC;
    const auto before = now; const auto calls = done_calls;
    done_hook = [](uint32_t) { now += GPU_RECLAIM_WAIT_MS * NSEC_PER_MSEC; return false; };
    request = {GPU_KEEP_FROM, 0, 0};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNoSpace);
    assert(now == before + budget && done_calls == calls + 1 && !freed_addresses && !pm->freed);
    done_hook = nullptr; fence_done = true;
    c.clientClose(); c.free(); d.clientClose(); d.free();

    /* a client the list has no place for still reclaims its own */
    reset(); gGPUKeep = 1; std::vector<AnnibaleGPUUserClient> many; many.reserve(GPU_CLIENTS);
    for (unsigned i = 0; i < GPU_CLIENTS; ++i) { many.push_back(client()); enlisted(many.back()); }
    auto e = client(); enlisted(e); assert(!listed(&e));
    auto *eb = allocate(e, GPU_KEEP_FROM); auto *em = eb->memory; e.freeBuffer(eb);
    space_limit = space_used + GPU_KEEP_FROM; request = {2 * GPU_KEEP_FROM, 0, 0};
    assert(e.gemNew(&request, nullptr, &io) == kIOReturnSuccess && em->freed);
    e.clientClose(); e.free();
    for (auto &m : many) { m.clientClose(); m.free(); }
    assert(std::count(std::begin(gGPUClients), std::end(gGPUClients), nullptr) == GPU_CLIENTS);
}
static task_t const program = reinterpret_cast<task_t>(0x7a5c);
static IOBufferMemoryDescriptor *made(gpu_buffer *b) { return dynamic_cast<IOBufferMemoryDescriptor *>(b->memory); }
static void unmapped_buffers() {
    /* A 5400 x 6000 RGBA8 texture: memory no task maps, owned by the program as graphics before it is
       wired, every page in the GPU's space, and the VM's zeroes out of the caches unless the GPU snoops. */
    constexpr uint64_t terrain = 5400ull * 6000 * 4;
    for (bool cached : {false, true}) for (bool coherent : {false, true}) {
        reset(); auto c = client(); c.fTask = program; gGPUCoherent = coherent; gGPUCached = cached || coherent;
        msm_gem_new request{terrain, 0, 0}; struct gpu_io_stat io{};
        assert(c.gemNew(&request, nullptr, &io) == kIOReturnSuccess);
        auto *b = &c.fBuffers[request.handle - 1]; auto *m = made(b);
        assert(m && last_task == TASK_NULL && m->unmapped && b->size == round_page_64(terrain));
        assert((last_options & (kIOMemoryPageable | kIOMemoryPurgeable)) == (kIOMemoryPageable | kIOMemoryPurgeable));
        assert(((last_options & kIOMapWriteCombineCache) != 0) == !gGPUCached);
        assert(m->owner == program && m->ledger_tag == kIOMemoryLedgerTagGraphics);
        assert(m->ledger_flags == VM_LEDGER_FLAG_FROM_KERNEL && m->owned_unwired && m->wired && m->prepares == 1);
        assert(map_calls == b->size / 4096 && wrong_pages == 0);
        assert(flushed_bytes == (coherent ? 0 : b->size) && zeroed_bytes == 0);
        auto *other = allocate(c, PAGE_SIZE)->memory;
        assert(c.clientClose() == kIOReturnSuccess && m->freed && other->freed && c.fBufferCount == 0);
        c.free();
    }
    /* no memory and a refused wiring are "no memory", with nothing entered; a refused owner is not fatal */
    reset(); auto c = client(); c.fTask = program; fail_allocation = true;
    msm_gem_new request{PAGE_SIZE, 0, 0}; struct gpu_io_stat io{};
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNoMemory && c.fBufferCount == 0);
    fail_allocation = false; prepare_answer = kIOReturnNoResources;
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnNoMemory && IOMemoryDescriptor::allocated.back()->freed);
    assert(c.fBufferCount == 0 && map_calls == 0 && flushed_bytes == 0 && space_used == 0);
    prepare_answer = kIOReturnSuccess; ownership_answer = kIOReturnUnsupported;
    assert(c.gemNew(&request, nullptr, &io) == kIOReturnSuccess && c.fBufferCount == 1);
    c.clientClose(); c.free();
}
static void user_mapping() {
    /* a buffer made here is handed to IOKit to map as it is; a program's own memory is mapped again with guard pages */
    reset(); auto c = client(); auto *b = allocate(c, 3 * PAGE_SIZE);
    IOOptionBits options = ~0u; IOMemoryDescriptor *m = nullptr;
    assert(c.clientMemoryForType(1, &options, &m) == kIOReturnSuccess);
    assert(m == b->memory && options == 0 && b->seen && m->refs == 2);
    m->release();
    assert(c.clientMemoryForType(2, &options, &m) == kIOReturnBadArgument);
    auto *own = new IOMemoryDescriptor(PAGE_SIZE); auto *o = &c.fBuffers[1];
    o->memory = own; o->size = PAGE_SIZE; o->flags = MSM_BO_GPU_READONLY;
    assert(c.clientMemoryForType(2, &options, &m) == kIOReturnSuccess && m == own);
    assert(options == (kIOMapGuardedSmall | kIOMapReadOnly));
    m->release(); o->memory = nullptr; own->release();
    auto *root = new IOBufferMemoryDescriptor(2 * PAGE_SIZE);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.kpixels = root->bytes + PAGE_SIZE;
    s.info.allocSize = PAGE_SIZE; surface_lookup = &s; annibale_surface sreq{}; struct gpu_io_stat io{};
    assert(c.surfaceBuffer(&sreq, &io) == kIOReturnSuccess);
    assert(c.clientMemoryForType(sreq.handle, &options, &m) == kIOReturnSuccess && options == 0);
    m->release(); c.clientClose(); MiniIOSurfaceDrop(&s); assert(root->freed); c.free();
}
static void reuse_zeroed() {
    /* gpu_keep=2 clears a kept buffer through the physical aperture before it is given again; gpu_keep=1 does not */
    for (unsigned mode : {1u, 2u}) {
        reset(); auto c = client(); gGPUKeep = mode; auto *b = allocate(c, GPU_KEEP_FROM); auto *m = b->memory;
        memset(m->bytes, 0x5a, m->size);
        c.freeBuffer(b); assert(c.fKeptBytes == GPU_KEEP_FROM && !m->freed);
        flushed_bytes = 0; unsigned mapped = map_calls;
        b = allocate(c, GPU_KEEP_FROM); assert(b->memory == m && map_calls == mapped);
        bool zero = std::all_of(m->bytes, m->bytes + m->size, [](uint8_t x) { return x == 0; });
        assert(zero == (mode == 2) && zeroed_bytes == (mode == 2 ? GPU_KEEP_FROM : 0));
        assert(flushed_bytes == (mode == 2 ? GPU_KEEP_FROM : 0));
        c.freeBuffer(b); assert(c.dropKept(&c.fKept[0]) && m->freed); c.free();
    }
}
static void cache_maintenance() {
    /* gpu_cached=1 without snooping: a surface goes out by its kernel pixels when changed, a buffer the
       program has mapped through the physical aperture, a buffer it has not mapped not at all */
    for (bool coherent : {false, true}) {
        reset(); auto c = client(); gGPUCached = true; gGPUCoherent = coherent;
        auto *b = allocate(c, 2 * PAGE_SIZE); uint32_t bh = (uint32_t) (b - c.fBuffers) + 1;
        auto *root = new IOBufferMemoryDescriptor(3 * PAGE_SIZE);
        MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.kpixels = root->bytes + PAGE_SIZE;
        s.info.allocSize = 2 * PAGE_SIZE; s.state.seed = 1; surface_lookup = &s;
        annibale_surface sreq{}; struct gpu_io_stat io{};
        assert(c.surfaceBuffer(&sreq, &io) == kIOReturnSuccess);
        msm_gem_submit_bo bos[2] = {{0, bh, 0}, {0, sreq.handle, 0}}; msm_gem_submit_cmd cmd{};
        cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
        msm_gem_submit req{}; req.nr_cmds = 1; req.nr_bos = 2;
        req.bos = reinterpret_cast<uint64_t>(bos); req.cmds = reinterpret_cast<uint64_t>(&cmd);
        flushed_bytes = 0;
        assert(c.submit(&req, &io) == kIOReturnSuccess);
        assert(flushed_bytes == (coherent ? 0 : 2 * PAGE_SIZE) && (coherent || last_flush_ptr == s.kpixels));
        b->seen = true; flushed_bytes = 0;
        assert(c.submit(&req, &io) == kIOReturnSuccess);
        assert(flushed_bytes == (coherent ? 0 : 2 * PAGE_SIZE) && (coherent || last_flush_ptr == b->memory->bytes));
        fence_done = true; c.clientClose(); MiniIOSurfaceDrop(&s); assert(root->freed); c.free();
    }
}
int main() {
    healthy(); stopped(); failed_reap(); completed_reap(); failed_free(); partial_map(); segments(); kept();
    failed_surface(); surface_ownership(); full_pending(); long_pass(); failed_submit(); queue_room(); display();
    out_of_lock_teardown(); keep_evict_bounded(); surface_fail_retain_not_pooled(); full_fleft_reap_before_wait();
    cross_slot_last_use_and_stall(); g11_long_submission_progress(); protect_huge_from_bytecap_evict(); reclaim_space();
    unmapped_buffers(); user_mapping(); reuse_zeroed(); cache_maintenance();
    host_memory_import(); surface_mapped_and_track();
    reset();
    printf("AnnibaleGPU production lifecycle: 48 scenarios at %llu-byte pages passed\n", (unsigned long long)PAGE_SIZE);
}
'''


CASES = CASES.replace("\nint main() {",
    "\n" + (ROOT / "tools/tests/annibale-gpu-nx-cases.inc").read_text() + "\nint main() {")


def unit(source, memory):
    uapi = source[source.index("/* Linux's include/uapi") : source.index("static IOLock * gGPULock;")]
    stats = re.search(r"static struct \{.*?\} gGPUStat;", source, re.S).group()
    records = source[source.index("struct gpu_buffer {") : source.index("class AnnibaleGPUUserClient :")]
    fields = source[source.index("\ttask_t                  fTask;") : source.index("\npublic:\n\tvirtual bool initWithTask")]
    return (PRELUDE + uapi + "\n"
            "static bool gGPUReported, gGPUCached, gGPUCoherent;\n" + stats + "\nstatic uint32_t gGPUIrqsSeen;\n" + records
            + "\nstruct AnnibaleGPUUserClient : IOUserClient {\n" + fields
            + "\nIOReturn clientClose(); void free();\n"
            + "IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory);\n};\n"
            + function(source, "gpuProgressSample") + function(source, "gpuWait") + function(source, "MiniIOSurfaceDrawn")
            + function(source, "MiniIOSurfaceGPUStopped")
            + memory + function(source, "AnnibaleGPUUserClient::submitQueueSlot")
            + function(source, "AnnibaleGPUUserClient::submit")
            + function(source, "AnnibaleGPUUserClient::clientMemoryForType") + CASES)


LEGACY_MODEL = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
struct { unsigned context = 3; } core_space;
struct { uint64_t base = 0x100000; } smmu;
enum { SMMU_CB_TLBIASID = 1, SMMU_CB_TLBSYNC = 2, SMMU_CB_TLBSTATUS = 3 };
static bool pte_ok = true, tlb_busy;
static unsigned commits, maps, status_reads;
static uint32_t smmu_context(void *) { return 0x1000; }
static void space_commit(void *) { ++commits; }
static bool space_map(void *, uint64_t, uint64_t phys, unsigned prot) {
    assert(phys == 0 && prot == 0); ++maps; return pte_ok;
}
static void settle() {}
static void wr(uint64_t, uint64_t) {}
static unsigned rd(uint64_t address) {
    assert(address == smmu.base + 0x1000 + SMMU_CB_TLBSTATUS);
    ++status_reads; return tlb_busy;
}
'''
LEGACY_CASES = r'''
int main() {
    assert(annibale_gpu_mapped() && commits == 1);
    assert(annibale_gpu_unmap(0x20000000, 8192) && maps == 2 && commits == 2);
    pte_ok = false; assert(!annibale_gpu_unmap(0x20000000, 8192));
    pte_ok = true; tlb_busy = true; status_reads = 0;
    assert(!annibale_gpu_unmap(0x20000000, 8192) && status_reads == 1001);
    status_reads = 0;
    assert(!annibale_gpu_mapped() && status_reads == 1001);
    puts("legacy production unmap: PTE and TLB failure checks passed");
}
'''


def execute(text, folder, label, expect_success=True, page_size=16384):
    source = folder / (label + ".cpp")
    binary = folder / label
    source.write_text(text)
    compile_result = subprocess.run(["c++", "-std=c++17", "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-DHOST_PAGE_SIZE=" + str(page_size),
                                     "-Werror=return-type", str(source), "-o", str(binary)], capture_output=True, text=True)
    if compile_result.returncode:
        raise RuntimeError(label + " compilation failed:\n" + compile_result.stderr)
    run = subprocess.run([str(binary)], capture_output=True, text=True)
    if expect_success:
        if run.returncode:
            raise RuntimeError(label + " failed:\n" + run.stdout + run.stderr)
        print(run.stdout, end="")
    elif run.returncode == 0:
        raise RuntimeError("mutation survived: " + label)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutations", action="store_true")
    args = parser.parse_args()
    source = (SOURCE.read_text()
              .replace('#include "AnnibaleGPUSubmit.inc"', SUBMIT.read_text())
              .replace('#include "AnnibaleGPUWait.inc"', WAIT.read_text()))
    memory = MEMORY.read_text()
    with tempfile.TemporaryDirectory(prefix="annibale-gpu-lifetime-") as temporary:
        folder = Path(temporary)
        execute(unit(source, memory), folder, "lifecycle_4k", page_size=4096)
        execute(unit(source, memory), folder, "lifecycle_16k")
        if args.mutations:
            changes = [
                ("release_stopped", memory, "busy = gGPUReported || !annibale_gpu_ready() || (last", "busy = gGPUReported || (last", False),
                ("ignore_unmap", memory, "!annibale_gpu_unmap(address, size)", "(annibale_gpu_unmap(address, size), false)", False),
                ("partial_release", memory, "\n\t\t\tmemory->retain();", "\n\t\t\t/* removed retain */", False),
                ("reuse_failed_kept", memory, "if (!gpuReleaseMapping(k->address, k->size))", "if ((gpuReleaseMapping(k->address, k->size), false))", False),
                ("short_segment", memory, " && length >= 4096;", ";", False),
                ("one_lookup", memory, "phys += 4096, length -= 4096", "length -= 4096", False),
                ("queue_wait_held", source, "if (!gpuWait(target, GPU_PATIENCE_MS)) {", "if (true) {", True),
                ("submit_zero", source, "gGPUReported = true;\n\t}\n\tseg_sub = mach_absolute_time();\n\tif (gpu_log", "gGPUReported = false;\n\t}\n\tseg_sub = mach_absolute_time();\n\tif (gpu_log", True),
                ("one_free_wait", memory, "} while (busy && fLeftCount == GPU_LEFT && !gGPUReported && annibale_gpu_ready());", "} while (false);", False),
                ("stopped_ignores_reported", source, "stopped = stopped || gGPUReported;", "stopped = stopped;", True),
                ("display_stopped", source, "(annibale_gpu_ready() && gpuWait(fence, milliseconds))", "(!annibale_gpu_ready() || gpuWait(fence, milliseconds))", True),
                ("surface_pooled_leak", memory, "b->surface == NULL && b->pooled &&", "b->surface == NULL &&", False),
                ("reap_release_in_lock", source, "gpuGarbageFlush(&garbage);", "/* leaked or in-lock */", True),
                ("reclaim_own_only", memory, "gGPUClients[i] : (enlisted ? NULL : this);", "NULL : this;", False),
                ("reclaim_not_asked_again", memory, "address = reclaimSpace(size, &refusal, garbage);",
                 "(void)reclaimSpace(size, &refusal, garbage);", False),
                ("reclaim_no_wait", memory, "finalRecheck = !gpuWait(pending, GPU_RECLAIM_WAIT_MS - elapsed / NSEC_PER_MSEC);",
                 "break;", False),
                ("reclaim_no_final_recheck", memory, "finalRecheck = !gpuWait(pending, GPU_RECLAIM_WAIT_MS - elapsed / NSEC_PER_MSEC);",
                 "if (!gpuWait(pending, GPU_RECLAIM_WAIT_MS - elapsed / NSEC_PER_MSEC)) break;", False),
                ("reclaim_wait_after_budget", memory,
                 "elapsed >= GPU_RECLAIM_WAIT_MS * NSEC_PER_MSEC) {", "false) {", False),
                ("closed_stays_listed", memory, "IOLockLock(gGPULock);\n\t\tenlist(false);\n\t\t/* what", "IOLockLock(gGPULock);\n\t\t/* what", False),
                ("kernel_mapped", memory, "inTaskWithOptions(TASK_NULL,", "inTaskWithOptions(kernel_task,", False),
                ("unowned", memory, "owned = memory->setOwnership(fTask, kIOMemoryLedgerTagGraphics, VM_LEDGER_FLAG_FROM_KERNEL);",
                 "(void)0;", False),
                ("unwired", memory, "wired = memory->prepare();", "(void)0;", False),
                ("zeroes_left_in_cache", memory, "\tif (!gGPUCoherent) {\n\t\tgpuPagesToMemory(memory, size, false);\n\t}\n", "", False),
                ("reuse_not_zeroed", memory, "gpuPagesToMemory(given, givenSize, true);", "gpuPagesToMemory(given, givenSize, false);", False),
                ("cached_unflushed", source, "gpuPagesToMemory(b->memory, b->size, false);\n\t\t} else {", "(void)0;\n\t\t} else {", True),
                ("own_memory_unguarded", source, "if (OSDynamicCast(IOBufferMemoryDescriptor, b->memory) == NULL && b->surface == NULL) {",
                 "if (false) {", True),
                ("garbage_not_flushed", memory, "ioUnlock(io, acq);\n\tgpuGarbageFlush(&garbage);\n\tif (b == NULL) {\n\t\tmemory->release();\n\t\treturn error;",
                 "ioUnlock(io, acq);\n\tif (b == NULL) {\n\t\tmemory->release();\n\t\treturn error;", False),
            ]
            for name, original, old, new, in_source in changes:
                assert old in original, name
                changed = original.replace(old, new, 1)
                execute(unit(changed if in_source else source, memory if in_source else changed), folder, name, False)
            print(f"{len(changes)} lifecycle mutations detected")


if __name__ == "__main__":
    main()
