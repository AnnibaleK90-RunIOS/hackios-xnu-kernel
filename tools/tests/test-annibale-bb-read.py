#!/usr/bin/env python3
"""Compile the bridge's IOKit read paths with deterministic scheduling stubs."""
import subprocess
import sys
import tempfile
from pathlib import Path

IOKIT = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"
DEV = IOKIT.parents[1] / "bsd/dev/annibale"

STUBS = r'''
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include "annibale_bb_qmux.h"
using IOReturn = int;
using io_user_reference_t = uint64_t;
using OSAsyncReference64 = io_user_reference_t[8];
using thread_call_param_t = void *;
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnVMError, kIOReturnOverrun,
       kIOReturnAborted, kIOReturnNoResources, kIOReturnNotOpen, kIOReturnTimeout, kIOReturnIPCError };
enum { THREAD_AWAKENED, THREAD_TIMED_OUT, THREAD_INTERRUPTIBLE, kSecondScale, kIODirectionIn };
constexpr uint32_t BBB_CHANNEL_COUNT = 1;
constexpr uint32_t BBB_SAHARA = 0;
static const struct { const char *name; } bbb_channels[] = {{"test"}};
static void IOLog(const char *, ...) {}
static void bb_sahara_open(uint32_t) {}
static void bb_owner_closed(uint32_t, void *) {}
static bool held;
static void (*on_sleep)(), (*on_prepare)();
static unsigned sleep_calls, live_memory, pending_completions;
static IOReturn async_status;
static uint64_t async_length;
static unsigned scheduled;
static int *bb_lock, *bb_complete_call;
static void IOLockLock(int *) { assert(!held); held = true; }
static void IOLockUnlock(int *) { assert(held); held = false; }
static void IOLockWakeup(int *, void *, bool) { assert(held); }
static int IOLockSleepDeadline(int *lock, void *, uint64_t, int) {
    auto action = on_sleep;
    on_sleep = nullptr;
    ++sleep_calls;
    if (!action) return THREAD_TIMED_OUT;
    IOLockUnlock(lock);
    action();
    IOLockLock(lock);
    return THREAD_AWAKENED;
}
static void clock_interval_to_deadline(uint32_t seconds, int, uint64_t *out) { *out = seconds; }
static void thread_call_enter(int *) { assert(held); ++scheduled; }
static void IOFreeData(void *p, uint32_t) { free(p); }

struct IOMemoryDescriptor {
    uint8_t *buffer;
    static IOMemoryDescriptor *withAddressRange(uint64_t addr, uint32_t, int, void *) {
        assert(!held);
        ++live_memory;
        return new IOMemoryDescriptor{reinterpret_cast<uint8_t *>(addr)};
    }
    IOReturn prepare() {
        auto action = on_prepare;
        on_prepare = nullptr;
        if (action) action();
        return kIOReturnSuccess;
    }
    uint32_t writeBytes(unsigned offset, const void *data, uint32_t n) {
        memcpy(buffer + offset, data, n);
        return n;
    }
    void complete() { assert(!held); }
    void release() { assert(!held); --live_memory; delete this; }
};
#define OSSafeReleaseNULL(p) do { if (p) (p)->release(); (p) = nullptr; } while (0)
struct IOExternalMethodArguments {
    bool async;
    uint32_t scalarInputCount;
    uint64_t scalarInput[2];
    uint8_t *output;
    uint64_t wake_right{};
};
static bool outstanding_wake_rights[16];
static unsigned next_wake_right, driver_releases, mig_releases;
static bool fail_async_send;
static void (*on_async_send)();

static void release_wake_right(uint64_t right) {
    assert(right > 0 && right < 16 && outstanding_wake_rights[right]);
    outstanding_wake_rights[right] = false;
}

struct IOUserClient {
    static void releaseAsyncReference64(OSAsyncReference64 ref) {
        assert(!held);
        release_wake_right(ref[0]);
        ++driver_releases;
    }
};

struct AnnibaleBBAsync {
    static IOReturn send(OSAsyncReference64 ref, IOReturn status, io_user_reference_t *args, uint32_t count) {
        assert(!held && count == 1 && outstanding_wake_rights[ref[0]]);
        ++pending_completions;
        async_status = status;
        async_length = args[0];
        auto action = on_async_send;
        on_async_send = nullptr;
        if (action) action();
        return fail_async_send ? kIOReturnIPCError : kIOReturnSuccess;
    }
};
static bool bb_is_async(IOExternalMethodArguments *args) { return args->async; }
static void bb_copy_reference(OSAsyncReference64 ref, IOExternalMethodArguments *args) { ref[0] = args->wake_right; }
static IOReturn bb_copy_out(IOExternalMethodArguments *args, const uint8_t *data, uint32_t n) {
    assert(!held);
    memcpy(args->output, data, n);
    return kIOReturnSuccess;
}
class AppleBasebandPCIUserClient {
    uint32_t fChannel = 0;
    void *fTask = nullptr;
public:
    bool fOpen = false;
    uint64_t fReadEpoch = 0;
    void cancelReads(bool);
    IOReturn openChannel();
    IOReturn read(IOExternalMethodArguments *args);
};
'''

CASES = r'''
static AppleBasebandPCIUserClient first, second;
static bb_channel &channel = bb_ch[0];
static uint8_t output[128];
static IOExternalMethodArguments sync_read{false, 0, {}, output};
static IOExternalMethodArguments async_read{true, 2, {reinterpret_cast<uint64_t>(output), sizeof(output)}, output};
static IOReturn submit_async_read(AppleBasebandPCIUserClient &client) {
    const auto right = ++next_wake_right;
    assert(right < 16);
    outstanding_wake_rights[right] = true;
    async_read.wake_right = right;
    const auto result = client.read(&async_read);
    if (result != kIOReturnSuccess) {
        // On method failure, the MIG error path destroys the request's wake-port right.
        release_wake_right(right);
        ++mig_releases;
    }
    return result;
}
static void enqueue_frame(uint8_t value = 0x5a, int slot = -1, uint64_t generation = 0) {
    auto *data = static_cast<uint8_t *>(malloc(1));
    *data = value;
    channel.frames[(channel.head + channel.count++) % BB_QUEUE] = {1, data, slot, generation, nullptr};
}
static void abort_first() { first.cancelReads(false); }

int main() {
    enqueue_frame();
    assert(second.read(&sync_read) == kIOReturnNotOpen && channel.count == 1);
    assert(submit_async_read(second) == kIOReturnNotOpen && live_memory == 0);
    assert(first.openChannel() == kIOReturnSuccess);
    assert(second.read(&sync_read) == kIOReturnSuccess && channel.count == 0 && output[0] == 0x5a);

    sleep_calls = 0;
    on_sleep = abort_first;
    assert(first.read(&sync_read) == kIOReturnAborted && sleep_calls == 1 && channel.openers == 1);
    assert(first.read(&sync_read) == kIOReturnTimeout);

    on_sleep = [] {
        first.cancelReads(true);
        assert(second.openChannel() == kIOReturnSuccess);
        enqueue_frame();
    };
    assert(first.read(&sync_read) == kIOReturnAborted && channel.count == 1);
    assert(second.read(&sync_read) == kIOReturnSuccess && channel.count == 0);
    second.cancelReads(true);

    assert(first.openChannel() == kIOReturnSuccess);
    assert(second.openChannel() == kIOReturnSuccess);
    on_prepare = [] {
        first.cancelReads(true);
        assert(first.openChannel() == kIOReturnSuccess);
    };
    assert(submit_async_read(first) == kIOReturnAborted);
    assert(channel.reads_waiting == 0 && live_memory == 0 && pending_completions == 0);
    assert(mig_releases == 2 && driver_releases == 0);

    on_sleep = [] {
        second.cancelReads(false);
        enqueue_frame();
    };
    assert(first.read(&sync_read) == kIOReturnSuccess);
    assert(submit_async_read(first) == kIOReturnSuccess && channel.reads_waiting == 1);
    second.cancelReads(true);
    assert(channel.reads_waiting == 1 && channel.openers == 1);
    abort_first();
    assert(pending_completions == 1 && async_status == kIOReturnAborted && async_length == 0);
    assert(channel.openers == 1 && live_memory == 0);
    assert(driver_releases == 1 && mig_releases == 2);
    enqueue_frame();
    assert(submit_async_read(first) == kIOReturnSuccess && scheduled == 1);
    bb_complete(nullptr, nullptr);
    assert(pending_completions == 2 && async_status == kIOReturnSuccess && async_length == 1 && output[0] == 0x5a);
    assert(channel.reads_waiting == 0 && channel.count == 0 && live_memory == 0);
    assert(driver_releases == 2 && mig_releases == 2);

    assert(submit_async_read(first) == kIOReturnSuccess);
    first.cancelReads(true);
    assert(channel.openers == 0 && driver_releases == 3 && async_status == kIOReturnAborted);
    assert(first.openChannel() == kIOReturnSuccess);
    enqueue_frame();
    assert(submit_async_read(first) == kIOReturnSuccess);
    fail_async_send = true;
    const auto completed_before_ipc_error = channel.reads_completed;
    bb_complete(nullptr, nullptr);
    fail_async_send = false;
    assert(driver_releases == 4 && live_memory == 0);
    assert(channel.reads_completed == completed_before_ipc_error);

    enqueue_frame();
    assert(submit_async_read(first) == kIOReturnSuccess);
    on_async_send = [] {
        assert(submit_async_read(first) == kIOReturnSuccess);
        first.cancelReads(true);
    };
    bb_complete(nullptr, nullptr);
    assert(driver_releases == 6 && mig_releases == 2 && pending_completions == 6);
    assert(channel.openers == 0 && channel.reads_waiting == 0 && live_memory == 0);
    assert(first.openChannel() == kIOReturnSuccess);
    on_prepare = [] {
        first.cancelReads(true);
        assert(first.openChannel() == kIOReturnSuccess);
    };
    assert(submit_async_read(second) == kIOReturnAborted);
    assert(channel.reads_waiting == 0 && live_memory == 0);
    for (const bool outstanding : outstanding_wake_rights) assert(!outstanding);
    assert(first.openChannel() == kIOReturnSuccess);

    enqueue_frame();
    abort_first();
    assert(channel.count == 1);
    first.cancelReads(true);
    assert(channel.count == 1 && channel.openers == 0);
    assert(second.openChannel() == kIOReturnSuccess);
    assert(second.read(&sync_read) == kIOReturnSuccess && channel.count == 0 && output[0] == 0x5a);
    second.cancelReads(true);

    bbq_init(&bb_qmux, [](void *, uint32_t, uint32_t *node, uint32_t *port) -> uint64_t {
        *node = 0;
        *port = 41;
        return 1;
    }, nullptr);
    int slot = bbq_alloc_client(&bb_qmux, 0, 3, 0, 41, 1);
    assert(slot >= 0);
    uint64_t old = bb_qmux.client[slot].generation;
    enqueue_frame(0xab, slot, old);
    bbq_release(&bb_qmux, (unsigned)slot);
    bbq_slot_free(&bb_qmux, (unsigned)slot);
    assert(bbq_alloc_client(&bb_qmux, 0, 3, 0, 41, 1) == slot);
    assert(first.openChannel() == kIOReturnSuccess);
    assert(submit_async_read(first) == kIOReturnSuccess);
    const auto completions = pending_completions;
    bb_complete(nullptr, nullptr);
    assert(channel.count == 0 && channel.reads_waiting == 1 && pending_completions == completions);
    enqueue_frame(0x5b, slot, bb_qmux.client[slot].generation);
    bb_complete(nullptr, nullptr);
    assert(channel.count == 0 && channel.reads_waiting == 0 && pending_completions == completions + 1 && output[0] == 0x5b);
    first.cancelReads(true);
}
'''


def excerpt(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


def main():
    bridge = (IOKIT / "AnnibaleBaseband.cpp").read_text()
    clients = (IOKIT / "AnnibaleBasebandClients.inc").read_text()
    code = "\n".join((STUBS,
                      excerpt(bridge, "#define BB_FRAME_MAX", "namespace {"),
                      excerpt(bridge, "struct bb_frame {", "struct bb_tx {"),
                      "static bb_channel bb_ch[BBB_CHANNEL_COUNT];\nstatic bbq_bridge bb_qmux;",
                      excerpt(bridge, "static bool\nbb_frame_current", "static uint32_t\nbb_qmux_channel"),
                      excerpt(bridge, "static bool\nbb_finish_read", "/* ------------------------------------------------------------------ user memory"),
                      excerpt(clients, "void\nAppleBasebandPCIUserClient::cancelReads", "IOReturn\nAppleBasebandPCIUserClient::clientClose"),
                      excerpt(clients, "IOReturn\nAppleBasebandPCIUserClient::read(", "/* IOABPClass::readRegister"),
                      "IOReturn AppleBasebandPCIUserClient::openChannel()\n" +
                      excerpt(clients, "case BBB_IF_OPEN: {", "case BBB_IF_CLOSE:").split(": ", 1)[1],
                      CASES))
    with tempfile.TemporaryDirectory() as tmp:
        unit = Path(tmp) / "bridge-read.cpp"
        binary = Path(tmp) / "test"

        def run(source):
            unit.write_text(source)
            subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined", "-I", str(DEV),
                            str(unit), "-o", str(binary)], check=True)
            return subprocess.run([str(binary)], capture_output=True, text=True)

        result = run(code)
        if result.returncode != 0:
            sys.exit(result.stderr)
        print("baseband read lifecycle: passed")
        if "--mutations" in sys.argv:
            for old, new in (("ch->read_epoch++;", "(void)ch->read_epoch;"),
                             ("fReadEpoch++;", "(void)fReadEpoch;")):
                assert old in code
                result = run(code.replace(old, new, 1))
                assert result.returncode != 0 and "assertion failed" in result.stderr.lower(), result.stderr
            print("baseband read lifecycle: both mutations rejected")


if __name__ == "__main__":
    main()
