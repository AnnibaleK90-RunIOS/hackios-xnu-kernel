#!/usr/bin/env python3
"""Exercise fixed-platform C ABI, service publication and A830 submission admission."""
from pathlib import Path
import re
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

STUB = r'''
#ifndef HOST_ADRENO8_PRIVATE
#define HOST_ADRENO8_PRIVATE
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uintptr_t vm_offset_t;
static bool annibale, adreno8_gpu8_keep, adreno8_gpu8_ifpc, adreno8_gpu8_preempt, adreno8_gpu8_return, adreno8_gpu_recover_enabled, adreno8_gpu_coherent, adreno8_gpu_stall, bo_open, self_test, publish_ok;
struct adreno8_block { const char *name; uint32_t phys, size; vm_offset_t base; };
struct adreno8_gpu_space { bool is_on; };
#define SCTLR_ON (1u | 2u | 4u | 32u)
#define SCTLR_CFCFG (1u << 7)
#define SECURE_CONTEXT 3
static struct adreno8_gpu_space adreno8_gpu_space, adreno8_gmu_space, adreno8_secure_space;
void adreno8_gmu_reset_for_recovery(void);
bool adreno8_step_firmware(void);
bool adreno8_step_gmu_start(void);
bool adreno8_step_queues(void);
bool adreno8_step_tables(void);
bool adreno8_step_gx_power(void);
bool adreno8_cx_ready(void);
bool adreno8_secure_lost(void);
bool adreno8_space_faulted(struct adreno8_gpu_space *s);
bool adreno8_space_clear_fault(struct adreno8_gpu_space *s);
bool adreno8_space_sync(struct adreno8_gpu_space *s);
static uint32_t adreno8_gx_hz[17] = {0, 160000000, 222000000, 342000000};
static unsigned adreno8_gx_count = 4;
static unsigned legacy_calls, enable_calls, close_calls, stop_calls, cache_calls, submit_calls, publish_calls, ready_checks, speed_ticks, oob_release_calls, acquire_calls, release_calls;
static uint32_t unhealthy_mask, slot_faults[16];
static int32_t acquired_slot = 2;
static uint32_t last_by_slot[16];
static bool annibale_platform_is_annibale(void) { return annibale; }
static int adreno8_say(const char *format, ...) { (void)format; return 0; }
static bool PE_parse_boot_argn(const char *key, void *value, unsigned size) {
    assert(!strcmp(key, "gpu_log") && size == 4); *(uint32_t *)value = 1; return true;
}
void adreno8_speed_tick(void);
void adreno8_speed_idle_tick(void);
extern uint64_t adreno8_retired_total;
void adreno8_speed_state(uint32_t *mhz, uint32_t *changes);
static void adreno8_to_memory(vm_offset_t address, uint64_t size) {
    assert((address == 0x1000 && size == 4096) || (!address && !size)); cache_calls++;
}
#define NSEC_PER_USEC 1000ull
static void delay_for_interval(uint32_t interval, uint64_t unit) { (void)interval; (void)unit; }
static void proc_selfname(char *buf, int size) { snprintf(buf, (size_t)size, "testapp"); }
static int proc_selfpid(void) { return 42; }
static void adreno8_sleep_us(uint32_t us) { (void)us; }
#endif
'''

BACKENDS = r'''
bool adreno8_bo_enable(void) { enable_calls++; bo_open = self_test; return bo_open; }
bool adreno8_bo_ready(void) { ready_checks++; return bo_open; }
bool adreno8_bo_enabled(void) { return bo_open; }
void adreno8_bo_stop(void) { stop_calls++; bo_open = false; }
uint64_t adreno8_bo_reserve(uint64_t size, uint32_t *refusal) {
    assert(size == 4096 && refusal);
    if (!bo_open) *refusal = ADRENO8_BO_REFUSE_NOT_READY;
    return bo_open ? 0x10001000 : 0;
}
bool adreno8_bo_map(uint64_t address, uint64_t pa, bool ro) {
    assert(address == 0x10001000 && pa == 0x50000000 && ro); return bo_open;
}
bool adreno8_bo_commit(void) { return bo_open; }
bool adreno8_bo_unmap(uint64_t address, uint64_t size) { assert(address == 0x10001000 && size == 4096); return bo_open; }
bool adreno8_bo_release(uint64_t address, uint64_t size) { assert(address == 0x10001000 && size == 4096); return bo_open; }
int32_t adreno8_context_acquire(uint32_t prio, bool allow_high, int pid) {
    (void)prio; (void)pid; assert(bo_open); acquire_calls++;
    return allow_high ? 0 : acquired_slot;
}
void adreno8_context_release(uint32_t slot) { (void)slot; release_calls++; }
bool adreno8_context_healthy(uint32_t slot) { return bo_open && slot < 16u && !(unhealthy_mask & (1u << slot)); }
uint32_t adreno8_context_faults(uint32_t slot) { return slot < 16u ? slot_faults[slot] : 0u; }
uint32_t adreno8_context_depth_target(uint32_t slot, uint32_t depth) {
    uint32_t last = slot < 16u ? last_by_slot[slot] : 0u;
    uint32_t raw = last & ADRENO8_CONTEXT_FENCE_TS_MASK;
    return (!depth || raw < depth) ? 0u : ((slot << ADRENO8_CONTEXT_FENCE_SHIFT) | (raw - depth + 1u));
}
uint32_t adreno8_context_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count) {
    assert(bo_open && count == 1 && *addresses == 0x10001000 && *words == 6); submit_calls++; return 17;
}
uint32_t adreno8_context_submit_slot(uint32_t slot, const uint64_t *addresses, const uint32_t *words, uint32_t count) {
    (void)slot; return adreno8_context_submit(addresses, words, count);
}
bool adreno8_context_done(uint32_t fence) { assert(bo_open && fence == 17); return true; }
uint32_t adreno8_context_last(void) { return 17; }
uint32_t adreno8_context_last_slot(uint32_t slot) { return slot < 16u && last_by_slot[slot] ? last_by_slot[slot] : 17u; }
uint32_t adreno8_context_retired(void) { return 17; }
uint32_t adreno8_context_retired_for(uint32_t fence) { return (fence & ADRENO8_CONTEXT_FENCE_SLOT_MASK) | 17u; }
void adreno8_gpu_hang_dump(void) {}
void adreno8_gpu_reset_for_recovery(void) {}
void adreno8_gmu_reset_for_recovery(void) {}
void adreno8_hfi_reset_for_recovery(void) {}
void adreno8_hfi_irq_resume(void) {}
void adreno8_hwsched_reset_for_recovery(void) {}
bool adreno8_hwsched_start(void) { return true; }
bool adreno8_memory_reset_for_recovery(void) { return true; }
void adreno8_memory_set_recover_armed(bool armed) { (void)armed; }
bool adreno8_gpu_memory_verify(void) { return true; }
bool adreno8_gpu_cp_init(void) { return true; }
bool adreno8_gpu_secure_exit(void) { return true; }
bool adreno8_gpu_scratch_test(void) { return true; }
bool adreno8_gpu_cp_progress(uint64_t *sig) { (void)sig; return false; }
bool adreno8_step_firmware(void) { return true; }
bool adreno8_step_gmu_start(void) { return true; }
bool adreno8_step_queues(void) { return true; }
bool adreno8_step_tables(void) { return true; }
bool adreno8_step_gx_power(void) { return true; }
bool adreno8_cx_ready(void) { return true; }
bool adreno8_secure_lost(void) { return false; }
bool adreno8_zap_ready(void) { return true; }
bool adreno8_space_faulted(struct adreno8_gpu_space *s) { (void)s; return false; }
bool adreno8_space_clear_fault(struct adreno8_gpu_space *s) { (void)s; return true; }
bool adreno8_space_sync(struct adreno8_gpu_space *s) { (void)s; return true; }
void adreno8_context_reset_for_recovery(void) {}
bool adreno8_context_rebind_for_recovery(void) { return true; }
bool adreno8_bo_reset_for_recovery(void) { bo_open = true; return true; }
void adreno8_gpu_oob_release(void) { oob_release_calls++; }
bool adreno8_gpu_oob_acquire(void) { return true; }
bool adreno8_hfi_poll(void) { return false; }
void adreno8_hfi_irq_attach(void) {}
uint32_t adreno8_hfi_irq_count(void) { return 0; }
void adreno8_hfi_irq_pause(uint32_t seen, uint32_t poll_us, uint32_t longest_us) { (void)seen; (void)poll_us; (void)longest_us; }
bool adreno8_context_close(void) { assert(bo_open); close_calls++; return true; }
bool adreno8_gpu_faulted(void) { return !bo_open; }
bool adreno8_gpu_software_failed(void) { return !bo_open; }
uint32_t adreno8_gpu_hardware_faults(void) { return 0; }
void adreno8_speed_tick(void) { assert(bo_open); speed_ticks++; }
void adreno8_speed_idle_tick(void) { assert(bo_open); }
uint64_t adreno8_retired_total = 1920;
void adreno8_speed_state(uint32_t *mhz, uint32_t *changes) { *mhz = 342; *changes = 2; }
void adreno8_hfi_worked(uint64_t *u, uint32_t *c, uint32_t by[7]) { *u = *c = 3; for (unsigned i=0;i<7;i++) by[i]=3; }
bool AnnibaleGPUStart(void) { assert(bo_open); publish_calls++; return publish_ok; }
bool legacy_gpu_ready(void) { legacy_calls++; return true; }
bool legacy_gpu_parameter(uint32_t p, uint64_t *v) { assert(p == 1); legacy_calls++; *v = 660; return true; }
uint64_t legacy_gpu_address(uint64_t size) { assert(size == 4096); legacy_calls++; return 0x20000000; }
void legacy_gpu_address_free(uint64_t a, uint64_t s) { (void)a; (void)s; legacy_calls++; }
void legacy_gpu_space(uint64_t *u, uint32_t *l, uint64_t *g, unsigned *h, unsigned *m, uint64_t *x, uint32_t *r) {
    legacy_calls++; *u = *g = *x = 7; *l = *h = *m = *r = 7;
}
bool legacy_gpu_map(uint64_t a, uint64_t p, bool r) { (void)a; (void)p; (void)r; legacy_calls++; return true; }
bool legacy_gpu_mapped(void) { legacy_calls++; return true; }
bool legacy_gpu_unmap(uint64_t a, uint64_t s) { (void)a; (void)s; legacy_calls++; return true; }
void legacy_gpu_to_memory(void *p, uint64_t s) { (void)p; (void)s; legacy_calls++; }
uint32_t legacy_gpu_submit(const uint64_t *a, const uint32_t *w, uint32_t n) { (void)a; (void)w; (void)n; legacy_calls++; return 17; }
bool legacy_gpu_done(uint32_t f) { assert(f == 17); legacy_calls++; return true; }
uint32_t legacy_gpu_last(void) { legacy_calls++; return 17; }
void legacy_gpu_worked(uint64_t *u, uint32_t *s, uint32_t by[7]) { legacy_calls++; *u = *s = 7; for (unsigned i=0;i<7;i++) by[i]=7; }
void legacy_gpu_report(const char *why) { assert(why); legacy_calls++; }
bool legacy_gpu_recover(void) { legacy_calls++; return true; }
void legacy_gpu_stop(void) { legacy_calls++; }
'''

DISPATCH_CASES = r'''
static void exercise(bool platform) {
    annibale = platform; bo_open = true; legacy_calls = close_calls = stop_calls = cache_calls = submit_calls = 0;
    uint64_t value, used=9, largest=9, lost=9, address=0x10001000;
    uint32_t live=9, refused=9, words=6, by[7], timed; unsigned holes=9, most=9;
    assert(annibale_gpu_ready() == platform);
    assert(annibale_gpu_accepting() == platform);
    if (!platform) {
        uint32_t refusal = 0;
        assert(!annibale_gpu_parameter(1, &value) && !annibale_gpu_address(4096, &refusal) && refusal == ADRENO8_BO_REFUSE_NOT_READY);
        annibale_gpu_address_free(address, 4096);
        annibale_gpu_space(&used, &live, &largest, &holes, &most, &lost, &refused);
        assert(!used && !live && !largest && !holes && !most && !lost && !refused);
        assert(!annibale_gpu_map(address, 0x50000000, true) && !annibale_gpu_mapped() && !annibale_gpu_unmap(address, 4096));
        annibale_gpu_to_memory((void *)0x1000, 4096);
        assert(!annibale_gpu_submit(&address, &words, 1) && !annibale_gpu_done(17) && !annibale_gpu_last());
        { uint32_t mhz = 9, changes = 9; annibale_gpu_speed(&mhz, &changes); assert(!mhz && !changes); }
        annibale_gpu_worked(&value, &timed, by);
        assert(!value && !timed && !by[6]);
        assert(!annibale_gpu_recover());
        annibale_gpu_report("failed execution"); annibale_gpu_stop();
        assert(!legacy_calls && !stop_calls && !close_calls && !submit_calls && !cache_calls);
        return;
    }
    assert(annibale_gpu_parameter(1, &value) && value == 830u);
    uint32_t refusal = 0;
    assert(annibale_gpu_address(4096, &refusal) == 0x10001000u && refusal == 0);
    annibale_gpu_address_free(address, 4096);
    annibale_gpu_space(&used, &live, &largest, &holes, &most, &lost, &refused);
    assert(!used && !live && !largest && !holes && !most && !lost && !refused);
    assert(annibale_gpu_map(address, 0x50000000, true) && annibale_gpu_mapped() && annibale_gpu_unmap(address, 4096));
    annibale_gpu_to_memory((void *)0x1000, 4096);
    speed_ticks = 0;
    assert(annibale_gpu_submit(&address, &words, 1) == 17 && annibale_gpu_done(17) && annibale_gpu_last() == 17);
    assert(speed_ticks == 1u);
    { uint32_t mhz = 9, changes = 9; annibale_gpu_speed(&mhz, &changes);
      assert(mhz == 342u && changes == 2u); }
    annibale_gpu_worked(&value, &timed, by);
    assert(value == 3u && timed == value && by[6] == value);
    assert(!annibale_gpu_recover());
    annibale_gpu_report("failed execution"); annibale_gpu_stop();
    assert(!legacy_calls && !bo_open && stop_calls == 2 && !close_calls && submit_calls == 1 && cache_calls == 1);
}
int main(void) {
    exercise(false); exercise(true);
    bo_open = true; annibale_gpu_stop(); assert(!bo_open && close_calls == 1 && !legacy_calls);
    uint64_t value=9, address=0x10001000; uint32_t words=6;
    uint32_t refusal = 0;
    assert(!annibale_gpu_ready() && !annibale_gpu_accepting() && !annibale_gpu_parameter(1, &value) && !annibale_gpu_address(4096, &refusal) && refusal == ADRENO8_BO_REFUSE_NOT_READY);
    assert(!annibale_gpu_map(address, 0x50000000, true) && !annibale_gpu_mapped() && !annibale_gpu_unmap(address, 4096));
    assert(!annibale_gpu_submit(&address, &words, 1) && !annibale_gpu_done(17));
    unsigned checked = ready_checks;
    annibale_gpu_to_memory(NULL, 0);
    assert(cache_calls == 2 && ready_checks == checked && !legacy_calls && !bo_open);
    bo_open = true;
    adreno8_gpu8_preempt = true;
    acquired_slot = 3; unhealthy_mask = (1u << 3); slot_faults[2] = 4u;
    last_by_slot[2] = (2u << ADRENO8_CONTEXT_FENCE_SHIFT) | 9u;
    assert(annibale_gpu_context_acquire(1u) == 3 && acquire_calls == 1u);
    assert(annibale_gpu_context_healthy(2) && !annibale_gpu_context_healthy(3));
    assert(annibale_gpu_context_faults(2) == 4u && annibale_gpu_context_faults(-1) == 0u);
    assert(annibale_gpu_depth_target(2, 4u) == ((2u << ADRENO8_CONTEXT_FENCE_SHIFT) | 6u));
    assert(annibale_gpu_last_for(2) == ((2u << ADRENO8_CONTEXT_FENCE_SHIFT) | 9u));
    annibale_gpu_context_release(2);
    assert(release_calls == 1u);
    adreno8_gpu8_preempt = false;
    assert(annibale_gpu_context_acquire(1u) == 0);
    unhealthy_mask = 0; last_by_slot[2] = 0;
    const uint32_t params[] = {1,2,3,4,6,7,8,9,10,16,17,20};
    const uint64_t expected[] = {830,0xc00000,0x44050001,342000000,0x04000000,1,0,0,0,16,0,0x1fffffffff000ULL};
    for (unsigned i=0;i<sizeof(params)/sizeof(*params);i++) assert(annibale_gpu_parameter(params[i],&value) && value == expected[i]);
    const uint32_t unsupported[] = {0,5,11,14,15,18,19,21,UINT32_MAX};
    for (unsigned i=0;i<sizeof(unsupported)/sizeof(*unsupported);i++) assert(!annibale_gpu_parameter(unsupported[i],&value));
    for (unsigned platform=0;platform<2;platform++) for (unsigned keep=0;keep<2;keep++)
    for (unsigned back=0;back<2;back++) for (unsigned tested=0;tested<2;tested++)
    for (unsigned published=0;published<2;published++) for (unsigned ifpc=0;ifpc<2;ifpc++) {
        annibale=platform; adreno8_gpu8_keep=keep; adreno8_gpu8_return=back;
        adreno8_gpu8_ifpc=ifpc; self_test=tested; publish_ok=published;
        bo_open=false; enable_calls=publish_calls=stop_calls=oob_release_calls=0; gpu_va=2;
        assert(adreno8_step_service() == (platform && keep && !back && tested && published));
        unsigned admitted=platform && keep && !back;
        assert(enable_calls == admitted && publish_calls == (admitted && tested));
        assert(stop_calls == (admitted && tested && !published));
        assert(oob_release_calls == (admitted && tested && published && ifpc));
        if (publish_calls) assert(gpu_va == 0 && gpu_log == 1);
    }
    puts("C ABI: 16 fixed-platform entries, A830 retention, parameters and stage23 admission: PASS");
}
'''

PUBLISHER = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
using IOOptionBits = unsigned;
enum { kIOServiceInactiveState=1, kIOServiceRegisteredState=2, kIOServiceSynchronous=2 };
static const char *kIOUserClientClassKey="IOUserClientClass";
static unsigned mode, allocated, released, attached, detached, registrations, lock_allocations, lock_frees, stopped;
static bool cached_arg;
struct IOLock { unsigned depth=0; };
struct IOSimpleLock { unsigned depth=0; };
static IOLock *IOLockAlloc() { if(mode==1) return nullptr; lock_allocations++; return new IOLock; }
static void IOLockFree(IOLock *p) { assert(p && !p->depth); lock_frees++; delete p; }
static void IOLockLock(IOLock *p) { assert(p && p->depth++==0); }
static void IOLockUnlock(IOLock *p) { assert(p && p->depth--==1); }
static IOSimpleLock *IOSimpleLockAlloc() { lock_allocations++; return new IOSimpleLock; }
static void IOSimpleLockFree(IOSimpleLock *p) { assert(p && !p->depth); lock_frees++; delete p; }
static IOLock *gGPULock;
static IOSimpleLock *gGPURoleLock;
static bool gGPUCached, gGPUCoherent;
static void IOLog(const char *, ...) {}
static bool PE_parse_boot_argn(const char *, void *v, unsigned) { *(uint32_t *)v=cached_arg; return true; }
struct IOService {
    unsigned state=0; bool has_parent=false;
    static IOService *getPlatform() { static IOService provider; return mode==2 ? nullptr : &provider; }
    virtual bool start(IOService *) { return mode!=6; }
    bool init() { return mode!=4; }
    bool attach(IOService *) { if(mode==5) return false; assert(!has_parent); has_parent=true; attached++; return true; }
    void detach(IOService *) { assert(has_parent); has_parent=false; detached++; }
    bool setProperty(const char *, const char *) { return mode!=7; }
    void setName(const char *) {}
    void registerService(unsigned options) { assert(options==kIOServiceSynchronous); registrations++; state=mode==8 ? 0 : mode==9 ? 3 : 2; }
    unsigned getState() const { return state; }
    void release() { released++; delete this; }
    virtual ~IOService() = default;
};
struct IOGPU : IOService {};
struct AnnibaleGPU : IOGPU { bool start(IOService *) override; };
static AnnibaleGPU *make_gpu() { if(mode==3) return nullptr; allocated++; return new AnnibaleGPU; }
#define OSTypeAlloc(type) make_gpu()
#define OSSafeReleaseNULL(p) do { if(p) { (p)->release(); (p)=nullptr; } } while(0)
static void annibale_gpu_stop() { assert(gGPULock && gGPULock->depth==1); stopped++; }
'''

PUBLISH_CASES = r'''
int main() {
    for (mode=1;mode<=9;mode++) {
        allocated=released=attached=detached=registrations=lock_allocations=lock_frees=stopped=0;
        assert(!AnnibaleGPUStart() && !gGPUService && !gGPULock && !gGPURoleLock);
        assert(allocated==released && attached==detached && lock_allocations==lock_frees);
        AnnibaleGPUStop(); assert(!stopped);
    }
    mode=0; assert(AnnibaleGPUStart() && gGPUService && gGPULock && gGPURoleLock);
    unsigned count=allocated, locks=lock_allocations, regs=registrations;
    assert(AnnibaleGPUStart() && allocated==count && locks==lock_allocations && regs==registrations);
    AnnibaleGPUStop(); assert(stopped==1 && !gGPULock->depth);
    gGPUService->state=3; assert(!AnnibaleGPUStart() && allocated==count);
    gGPUService->detach(IOService::getPlatform()); gGPUService->release(); gGPUService=nullptr;
    IOSimpleLockFree(gGPURoleLock); gGPURoleLock=nullptr;
    IOLockFree(gGPULock); gGPULock=nullptr;
    puts("IOKit publication: real registered state, sync registration, cleanup, repeat and stop lock: PASS");
}
'''

BOUNDARIES = r'''
static unsigned cache_pushes;
static void a830_boundaries() {
    for (unsigned mode=0;mode<26;mode++) {
        reset(); a830=true; auto c=client(); auto *b=allocate(c,8u<<20);
        msm_gem_submit_bo bo{0,1,0}; msm_gem_submit_cmd commands[83]{};
        for (auto &cmd:commands) { cmd.type=MSM_SUBMIT_CMD_BUF; cmd.size=4; }
        msm_gem_submit request{}; request.nr_bos=1; request.nr_cmds=1; request.flags=MSM_PIPE_3D0;
        request.bos=reinterpret_cast<uint64_t>(&bo); request.cmds=reinterpret_cast<uint64_t>(commands);
        bool valid=false;
        if(mode==0) { request.nr_cmds=82; valid=true; }
        if(mode==1) request.nr_cmds=83;
        if(mode==2) commands[0].size=0;
        if(mode==3) commands[0].size=0x400000;
        if(mode==4) b->address=GPU_ADDRESS_END;
        if(mode==5) { b->address=GPU_ADDRESS_END-4; commands[0].size=8; }
        if(mode==6) { b->address=GPU_ADDRESS_END-4; valid=true; }
        if(mode==7) { commands[0].size=0x3ffffc; valid=true; }
        if(mode==8) commands[0].size=3;
        if(mode==9) { b->address=UINT64_MAX-3; commands[0].submit_offset=4; }
        if(mode==10) commands[0].submit_idx=1;
        if(mode==11) request.flags=0;
        if(mode==12) { request.flags|=MSM_SUBMIT_NO_IMPLICIT; valid=true; }
        if(mode>=13 && mode<=18) request.flags|=0x40000000u>>(mode-13);
        if(mode==19) request.in_syncobjs=1;
        if(mode==20) request.out_syncobjs=1;
        if(mode==21) request.nr_in_syncobjs=1;
        if(mode==22) request.nr_out_syncobjs=1;
        if(mode==23) request.syncobj_stride=8;
        if(mode==24) request.flags=1;
        if(mode==25) request.flags|=0x100;
        uint64_t original_address=b->address; cache_pushes=0; struct gpu_io_stat io{};
        assert(c.submit(&request, &io)==(valid ? kIOReturnSuccess : kIOReturnBadArgument));
        assert(!gGPUReported && submit_calls==(valid?1u:0u) && cache_pushes==(valid?1u:0u));
        assert(b->address==original_address); c.clientClose(); c.free();
    }
    reset();
    puts("IOKit A830 admission: 26 count, flags, syncobj, length and address cases before cache: PASS");
}
'''


def run(source, directory, label, cpp=True, success=True):
    path=directory/(label+(".cpp" if cpp else ".c")); binary=directory/label
    path.write_text(source)
    cmd=["c++" if cpp else "cc", "-std=c++17" if cpp else "-std=c11", "-fsanitize=address,undefined",
         "-fno-omit-frame-pointer", "-Werror=return-type", "-I",str(directory),str(path),"-o",str(binary)]
    result=subprocess.run(cmd,capture_output=True,text=True)
    if result.returncode: raise RuntimeError(label+" compile:\n"+result.stderr)
    result=subprocess.run([str(binary)],capture_output=True,text=True)
    if success and result.returncode: raise RuntimeError(label+":\n"+result.stdout+result.stderr)
    if not success and not result.returncode: raise RuntimeError("mutation survived: "+label)
    if success: print(result.stdout,end="")


def boundaries(source, fixture):
    unit=fixture["unit"](source,(IOKIT/"AnnibaleGPUMemory.inc").read_text())
    hook='static void annibale_gpu_to_memory(void *start, uint64_t size) {'
    assert hook in unit
    unit=unit.replace(hook, 'static unsigned cache_pushes;\n'+hook+'\n    cache_pushes++;', 1)
    return unit.replace('int main() {',BOUNDARIES.replace('static unsigned cache_pushes;','')
                        +'\nint main() {\n    a830_boundaries();',1)


def main():
    fixture=runpy.run_path(str(ROOT/"tools/tests/test-annibale-gpu-lifetime.py"))
    function=fixture["function"]
    original=(IOKIT/"AnnibaleGPU.cpp").read_text()
    source=(original.replace('#include "AnnibaleGPUSubmit.inc"',(IOKIT/"AnnibaleGPUSubmit.inc").read_text())
            .replace('#include "AnnibaleGPUWait.inc"',(IOKIT/"AnnibaleGPUWait.inc").read_text()))
    dispatch=(DEV/"annibale/annibale_gpu_dispatch.c").read_text().replace('#include "../adreno8/','#include "')
    publisher=(function(source,"AnnibaleGPU::start")+"\nstatic AnnibaleGPU *gGPUService;\n"
               +function(source,"AnnibaleGPUStart")+function(source,"AnnibaleGPUStop"))
    with tempfile.TemporaryDirectory(prefix="annibale-gpu-dispatch-") as folder:
        target=Path(folder); (target/"sys").mkdir()
        (target/"adreno8_private.h").write_text(STUB)
        (target/"sys/annibale_input.h").write_text("")
        for name in ("adreno8_bo_private.h","adreno8_memory_private.h","adreno8_secure_private.h","adreno8_smmu_private.h","adreno8_context_private.h","adreno8_hwsched_private.h","adreno8_gpu_private.h","adreno8_zap_private.h"):
            (target/name).write_text((DEV/"adreno8"/name).read_text())
        unit='#include "adreno8_private.h"\n'+dispatch+BACKENDS+DISPATCH_CASES
        run(unit,target,"dispatch",False)
        changed=dispatch.replace('adreno8_to_memory((vm_offset_t)start, size);',
                                 'if (adreno8_bo_ready()) adreno8_to_memory((vm_offset_t)start, size);',1)
        assert changed != dispatch
        run('#include "adreno8_private.h"\n'+changed+BACKENDS+DISPATCH_CASES,
            target,"cache_polls_hfi",False,success=False)
        print("A830 cache-only ABI: no BO/HFI readiness checks after close; polling mutation rejected: PASS")
        run(PUBLISHER+publisher+PUBLISH_CASES,target,"publisher")
        run(boundaries(source,fixture),target,"boundaries")
        queue_fns=(function(source,"AnnibaleGPUUserClient::submitQueueSlot")
                   +function(source,"AnnibaleGPUUserClient::submitQueueNew")
                   +function(source,"AnnibaleGPUUserClient::submitQueueClose")
                   +function(source,"AnnibaleGPUUserClient::submitQueueQuery"))
        queue_cases=source[source.index('\tcase kMsmSubmitQueueNew:'):source.index('\tcase kDrmGemClose:')]
        queue_close=source[source.index('\tcase kMsmSubmitQueueClose:'):source.index('\tcase kMsmGemNew:')]
        worked=source[source.index('\tcase kAnnibaleGPUWorked:'):source.index('\tcase kAnnibaleSurface:')]
        set_param=source[source.index('\tcase kMsmSetParam:'):source.index('\tcase kMsmGemCpuFini:')]
        queue_unit='''#include <cassert>\n#include <cstdint>\n#include <cstring>\nstatic bool a830, gpu_ready=true, gpu_preempt; static bool annibale_platform_is_annibale(){return a830;}
        enum { kMsmSubmitQueueNew, kMsmSubmitQueueClose, kMsmSubmitQueueQuery, kAnnibaleGPUWorked, kMsmSetParam, kIOReturnSuccess, kIOReturnBadArgument, kIOReturnUnsupported, kIOReturnNotReady, kIOReturnNoMemory };
        #define MSM_PARAM_COMM 0x0c
        #define MSM_PARAM_CMDLINE 0x0d
        #define GPU_CLIENT_QUEUES 16
        using IOReturn = int; using user_addr_t = uint64_t;
        struct msm_submitqueue { uint32_t flags, prio, id; };
        struct msm_submitqueue_query { uint64_t data; uint32_t id, param, len, pad; };
        struct gpu_queue { uint32_t id, prio; int32_t slot; };
        static unsigned depth, release_calls; static int32_t mock_slot = 2; static uint32_t mock_faults[16], mock_last[16];
        static void IOLockLock(void*){depth++;} static void gpuLockIoctl(uint32_t){assert(!depth);depth++;} static void IOLockUnlock(void*){assert(depth==1);depth--;}
        static void *gGPULock; static void annibale_gpu_worked(uint64_t*,uint32_t*,uint32_t*){assert(!a830);}
        static bool annibale_gpu_ready(){return gpu_ready;}
        static int32_t annibale_gpu_context_acquire(uint32_t){return gpu_ready ? mock_slot : -1;}
        static void annibale_gpu_context_release(int32_t){release_calls++;}
        static uint32_t annibale_gpu_last_for(int32_t s){return (s >= 0 && s < 16) ? mock_last[s] : 0;}
        static uint32_t annibale_gpu_context_faults(int32_t s){return (s >= 0 && s < 16) ? mock_faults[s] : 0;}
        static bool gpuWait(uint32_t, uint64_t){return true;}
        static int copyout(const void *src, user_addr_t dst, size_t len){memcpy(reinterpret_cast<void*>(dst), src, len); return 0;}
        static bool annibale_gpu_parameter(uint32_t w,uint64_t *v){assert(depth==1);if(w==0x07&&gpu_ready){*v=gpu_preempt?2:1;return true;}return false;}
        struct AnnibaleGPUUserClient {
            uint32_t fNextQueue = 0; struct gpu_queue fQueues[GPU_CLIENT_QUEUES]{};
            int32_t submitQueueSlot(uint32_t queueId);
            IOReturn submitQueueNew(struct msm_submitqueue *request);
            IOReturn submitQueueClose(uint32_t id);
            IOReturn submitQueueQuery(struct msm_submitqueue_query *query, uint64_t *faults);
            int call(unsigned selector, unsigned flags, unsigned prio, uint32_t id = 0, uint64_t qdata = 0, uint32_t qparam = 0) {
                struct { struct msm_submitqueue queue; uint32_t queueId; struct msm_submitqueue_query query;
                         struct { uint64_t microseconds; uint32_t submissions, by[7]; } worked; struct { unsigned param; } param; } r{};
                size_t size = sizeof(uint32_t); uint64_t zero = 0;
                r.param.param = flags; r.queue.flags = flags; r.queue.prio = prio; r.queueId = id;
                r.query.id = id; r.query.param = qparam; r.query.data = qdata; r.query.len = sizeof(zero);
                int ret = kIOReturnSuccess;
                switch(selector){'''+queue_cases+queue_close+worked+set_param+'''} return ret;
            }
        };
        '''+queue_fns+'''
        int main(){for(unsigned platform=0;platform<2;platform++){a830=platform;
        for(unsigned pre=0;pre<2;pre++){gpu_preempt=pre; gpu_ready=true;
        unsigned max_prio=pre?2:1;
        for(unsigned flags=0;flags<4;flags++)for(unsigned prio=0;prio<3;prio++){
        AnnibaleGPUUserClient c;
        assert(c.call(kMsmSubmitQueueNew,flags,prio)==((a830&&(flags||prio>=max_prio))?kIOReturnBadArgument:kIOReturnSuccess));assert(!depth);}}
        AnnibaleGPUUserClient c;
        gpu_ready=false;assert(c.call(kMsmSubmitQueueNew,0,0)==(a830?kIOReturnNotReady:kIOReturnSuccess));assert(!depth);
        assert(c.call(kAnnibaleGPUWorked,0,0)==(a830?kIOReturnUnsupported:kIOReturnSuccess));assert(!depth);
        for(unsigned param=0;param<0x18;param++)
        assert(c.call(kMsmSetParam,param,0)==((param==0x0c||param==0x0d)?kIOReturnSuccess:kIOReturnBadArgument));}
        a830=true; gpu_preempt=true; gpu_ready=true; AnnibaleGPUUserClient c;
        struct msm_submitqueue q{0,1,0}; assert(c.submitQueueNew(&q)==kIOReturnSuccess && q.id==1 && c.submitQueueSlot(1)==2);
        mock_faults[2]=3; uint64_t faults=0;
        assert(c.call(kMsmSubmitQueueQuery,0,0,1,reinterpret_cast<uint64_t>(&faults),0)==kIOReturnSuccess && faults==3);
        assert(c.call(kMsmSubmitQueueQuery,0,0,1,reinterpret_cast<uint64_t>(&faults),1)==kIOReturnUnsupported);
        assert(c.call(kMsmSubmitQueueQuery,0,0,99,reinterpret_cast<uint64_t>(&faults),0)==kIOReturnBadArgument);
        mock_last[2]=(2u<<27)|5u; assert(c.call(kMsmSubmitQueueClose,0,0,1)==kIOReturnSuccess && release_calls==1 && c.submitQueueSlot(1)==-1);
        assert(c.call(kMsmSubmitQueueClose,0,0,1)==kIOReturnBadArgument);
        }
        '''
        run(queue_unit,target,"queues")
        variants=[("publication_state",publisher.replace('return (getState() & (kIOServiceRegisteredState | kIOServiceInactiveState)) == kIOServiceRegisteredState;','return true;',1)),
                  ("publication_sync",publisher.replace('registerService(kIOServiceSynchronous);','registerService(0);',1))]
        for label,changed in variants: run(PUBLISHER+changed+PUBLISH_CASES,target,label,success=False)
        variants=[("ib_count","GPU_A830_SUBMIT_CMDS    82","GPU_A830_SUBMIT_CMDS    128"),
                  ("ib_zero","cmds[i].size == 0 || ",""),
                  ("ib_words","cmds[i].size / 4 > 0xfffff || ",""),
                  ("ib_window","b->address >= GPU_ADDRESS_END ||\n\t\t    address >= GPU_ADDRESS_END || cmds[i].size > GPU_ADDRESS_END - address","false"),
                  ("submit_sync","if (a830 && ((request->flags", "if (false && ((request->flags")]
        for label,old,new in variants:
            assert old in source
            run(boundaries(source.replace(old,new,1),fixture),target,label,success=False)
        ready_block=source[source.index('\tif (selector != kAnnibaleShow &&'):source.index('\tbzero(&r, sizeof(r));')]
        param_block=source[source.index('\tcase kMsmGetParam:'):source.index('\tcase kMsmSetParam:')]
        locked=PUBLISHER+r'''
        enum { kAnnibaleShow=1,kMsmGetParam=2,kIOReturnSuccess=0,kIOReturnNotReady=3,kIOReturnBadArgument=4 };
        static bool gGPUReported, backend_ready;
        static void gpuLockIoctl(uint32_t){IOLockLock(gGPULock);}
        static bool annibale_gpu_accepting(){return backend_ready;}
        static bool annibale_gpu_ready(){assert(gGPULock && gGPULock->depth==1);return backend_ready;}
        static bool annibale_gpu_parameter(uint32_t,uint64_t *v){assert(gGPULock->depth==1);*v=830;return backend_ready;}
        struct gpu_buffer{}; struct gpu_kept{}; const unsigned GPU_BUFFERS=3, GPU_KEPT=3;
        #define IONewZero(type,n) new type[n]{}
        #define IODelete(p,type,n) delete[] (p)
        struct IOUserClient:IOService{};
        struct AnnibaleGPUUserClient:IOUserClient{uint32_t fClientType=0;gpu_buffer *fBuffers=nullptr;gpu_kept *fKept=nullptr;unsigned enlisted=0;
        void enlist(bool in){assert(in && gGPULock->depth==1);++enlisted;} bool start(IOService*) override;};
        '''+function(source,"AnnibaleGPUUserClient::start")+function(source,"AnnibaleGPU::start")+'''
        static int entry(unsigned selector){'''+ready_block+'''return kIOReturnSuccess;}
        static int parameter(){int ret=kIOReturnSuccess;struct{struct{uint32_t param;uint64_t value;}param;}r{};
        switch(kMsmGetParam){'''+param_block+'''}return ret;}
        int main(){AnnibaleGPUUserClient c;IOService provider;
        assert(!c.start(&provider) && entry(kAnnibaleShow)==kIOReturnSuccess && entry(0)==kIOReturnNotReady);
        gGPULock=IOLockAlloc();assert(!c.start(&provider) && entry(0)==kIOReturnNotReady);
        assert(c.enlisted==0);
        backend_ready=true;assert(c.start(&provider) && c.enlisted==1 && entry(0)==kIOReturnSuccess && parameter()==kIOReturnSuccess);
        assert(!gGPULock->depth);delete[] c.fBuffers;c.fBuffers=nullptr;delete[] c.fKept;c.fKept=nullptr;
        gGPUReported=true;assert(!c.start(&provider) && entry(0)==kIOReturnNotReady);
        gGPUReported=false;backend_ready=false;assert(parameter()==kIOReturnBadArgument);
        IOLockFree(gGPULock);gGPULock=nullptr;}
        '''
        run(locked,target,"locked_entries")
        print("IOKit queues/timing, complete stop chain and 7 admission/publication mutations: PASS")
    header=(DEV/"adreno8/adreno8_context_private.h").read_text()
    # the user client and the kernel context are built separately: equal limits are only visible here
    submit=re.search(r"#define\s+GPU_A830_SUBMIT_CMDS\s+(\d+)",source)[1]
    assert submit==re.search(r"#define\s+ADRENO8_CONTEXT_MAX_IBS\s+(\d+)",header)[1]


if __name__=="__main__":
    main()
