#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the display's actual fence-wait (including dual-ring both_rings_fences) and cancellation methods with a fake GPU."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

source = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / 'NativeLegacyDisplay.cpp'
text = source.read_text()
methods = []
for start, end, keep in [('    bool autoDfpsEnabled()', '    // Pure-VFP', ''),
                         ('    bool getRefreshAttributes(', '    // A swap the client submitted', ''),
                         ('    void disarmFenceWatch()', '    IOTimerEventSource *fenceTimer=', ''),
                         ('    bool gpuWrote(', '    static void fenceFired(', ''),
                         ('    void fenceTick(', '    void flipStagedNow()', ''),
                         ('    void pollBootLatch()', '    void latchTick()', ''),
                         ('    bool are_timings_enabled()', '\n    }\n#endif', '\n    }')]:
    at = text.index(start)
    methods.append(text[at:text.index(end, at)].replace(' override', '') + keep)

harness = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "NativeDpuBackend.h"
#include "NativeTimedPresent.h"
#include "NativeScanReturn.h"
#include "NativeSnapshotPin.h"

struct OriginalLegacySwapRequest {};
struct OSObject {};
struct IOMemoryDescriptor { uint64_t len = 4096; uint64_t getLength() const { return len; } };
static uint64_t clockNow = 1000000;
static uint64_t mach_absolute_time() { return clockNow; }
static void absolutetime_to_nanoseconds(uint64_t time, uint64_t *out) { *out = time; }
static uint64_t nowUs() { return clockNow / 1000; }
static uint32_t native_legacy_direct[14];
static uint64_t native_legacy_e1_stats[16];
static uint64_t native_legacy_fence_hist[8];
static uint64_t native_legacy_last_display_wait;
static uint64_t native_legacy_swap_timeouts;
static const NativeDpuBackendOps *gDpuBackendOps = nullptr;

struct NativeAdrenoSurfaceFenceInfo {
    uint32_t global_submitted, global_retired;
    uint32_t ring_done[2], surf_target[2];
    uint32_t recovery_epoch, detail_state, flags;
};

static bool queryKnown, bothKnown;
static uint32_t querySubmitted, queryRetired, queryReason;
static uint32_t qR0Sub, qR0Hw, qR1Sub, qR1Hw;

static bool detail(uint32_t *submitted, uint32_t *retired, uint32_t *extra) {
    extra[2] = queryReason;
    if (queryKnown) { *submitted = querySubmitted; *retired = queryRetired; }
    return queryKnown;
}
static bool legacy(uint32_t *submitted, uint32_t *retired) {
    uint32_t extra[3] = {};
    return detail(submitted, retired, extra);
}
static bool bothRingsFn(uint32_t *r0s, uint32_t *r0h, uint32_t *r1s, uint32_t *r1h) {
    if (!bothKnown) return false;
    *r0s = qR0Sub; *r0h = qR0Hw; *r1s = qR1Sub; *r1h = qR1Hw;
    return true;
}

static bool (*querySurf)(uint64_t, uint64_t, uint64_t, NativeAdrenoSurfaceFenceInfo *) = nullptr;
static bool (*queryBoth)(uint32_t *, uint32_t *, uint32_t *, uint32_t *) = nullptr;
static bool (*queryDetail)(uint32_t *, uint32_t *, uint32_t *) = detail;
static bool (*queryLegacy)(uint32_t *, uint32_t *) = legacy;
static bool (*queryLockfree)(uint32_t[2], uint32_t *) = nullptr;
static void (*armWatch)(uint32_t, uint32_t, uint32_t, bool) = nullptr;
static unsigned arms, disarms, hints;
static void (*disarmWatch)() = [] { ++disarms; };
static void (*noteDisplayWait)(void) = nullptr;

#define native_adreno_surface_fence (*querySurf)
#define native_adreno_both_rings_fences (*queryBoth)
#define native_adreno_fences_detail (*queryDetail)
#define native_adreno_fences (*queryLegacy)
#define native_adreno_ring_done_lockfree (*queryLockfree)
#define native_adreno_arm_display_watch (*armWatch)
#define native_adreno_disarm_display_watch (*disarmWatch)
#define sheng_gpu_note_display_wait (*noteDisplayWait)

enum { GpuTraceDisplayFence = 22 };
static unsigned lastReason;
template<class... Args> static void gpuTraceEvent(unsigned, unsigned, uint64_t, unsigned reason, Args...) { lastReason = reason; }
struct Phase1Write { Phase1Write() {} ~Phase1Write() {} };
static void obsInc(unsigned) {}
struct Timer {
    unsigned delay = 0, polls = 0;
    void setTimeoutUS(unsigned us) { delay = us; ++polls; }
    void cancelTimeout() { delay = 0; }
};

static int fixedArg = -1, dfpsArg = -1;
static void PE_parse_boot_argn(const char *name, unsigned *v, size_t) {
    int value = std::strcmp(name, "vsync-fixed") == 0 ? fixedArg : dfpsArg;
    if (value >= 0) *v = unsigned(value);
}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
static void native_legacy_vsync_observed(unsigned event, unsigned hz) { assert(event == 5 && hz == 120); }
struct IOMobileFramebufferLegacy {
    unsigned cleanups = 0;
    virtual bool are_timings_enabled() const = 0;
    virtual void clear_up_swap_queue_gated() { ++cleanups; }
    bool getRefreshAttributes(uint64_t *, bool) { return true; }
};
struct Display : IOMobileFramebufferLegacy {
    int8_t autoDfpsEnabledCached = -1;
    unsigned activeRefreshHz() { return 120; }
    struct DirectSlot { OSObject *surface; IOMemoryDescriptor *memory; uint32_t iova; uint64_t used, physical, midPhysical, lastPhysical, bindingSerial; uint32_t pages; };
    uint64_t fenceBindingSerial = 0;
    struct E1Snapshot { bool valid; uint32_t globalTarget, surfTarget[2]; uint64_t startUs, surfReadyUs, globalReadyUs; uint16_t flags; uint32_t fenceWaitUs; };
    struct Taken { const OriginalLegacySwapRequest *request; uint64_t seq; };
    const OriginalLegacySwapRequest *fenceFor = nullptr, *gpuRequest = nullptr, *latchRequest = nullptr, *validated[8] = {};
    uint64_t validatedAt[8] = {}, validatedAtMach[8] = {}, traceRequestIds[8] = {};
    uint32_t fenceTarget = 0, fenceTarget1 = 0, lastFenceWaitUs = 0;
    uint64_t fenceSince = 0, vsyncPllAnchor = 0, measuredPeriod = 0, lastConfirmedLatchAbs = 0, pendingSwapTime = 0;
    int pendingSlot = -1;
    bool fenceCaptured = false, fenceSlow = false, traceGpuComplete = false, gpuRetired = false, transferred = false;
    bool gopSurfaceFence = false, gopFenceIrq = false, e1HaveSurf = false, fenceWatchArmed = false;
    bool cursorSuspended = false;
    void resetCursor() {}
    bool phase1 = false, latchCoarseWake = false, timedKickDeferred = false, hasBackendLayout = false;
    bool directOn = true, directBoot = true, backendActive = true;
    const NativeDpuBackendOps *bootLatchBackend = nullptr;
    uint64_t bootLatchStart = 0;
    uint32_t e1SurfTarget[2] = {0, 0}, e1SurfEpoch = 0;
    uint64_t e1StartUs = 0, e1SurfReadyUs = 0, e1GlobalReadyUs = 0;
    uint16_t e1Flags = 0;
    E1Snapshot pendingE1 = {};
    Taken takenSwaps[8] = {};
    native_timed_present::PeriodEstimator periodEst = {};
    native_display::ScanReturn scanReturn;
    native_display::SnapshotPin snapshotPin;
    Timer timer;
    Timer *fenceTimer = &timer, *latchTimer = &timer;
    void *fenceWakeSource = nullptr;
    unsigned waits = 0, passed = 0;
    bool fenceWatchExpired = false, stagedReady = false;
    const OriginalLegacySwapRequest *stagedRequest = nullptr;
    DirectSlot slot{};
    void advanceStagedFence() { stagedReady = gpuWrote(stagedRequest, &slot); }
    void kickSwapQueue() { assert(false); }
    void clearStaged() {}
    uint64_t traceId(const OriginalLegacySwapRequest *) { return 1; }
    void stat(unsigned) {}
    void note(unsigned event, int, const OriginalLegacySwapRequest *) { if (event == 2) ++waits; if (event == 3) ++passed; }
#include "methods.inc"
};

static void query(bool known, uint32_t submitted = 0, uint32_t retired = 0, uint32_t reason = 2) {
    queryKnown = known; querySubmitted = submitted; queryRetired = retired; queryReason = reason;
}

int main() {
    uint64_t words[4] = {};
    Display variable;
    assert(variable.autoDfpsEnabled() && variable.getRefreshAttributes(words, false));
    assert(words[0] == (1ull<<32)/120 && words[2] == (1ull<<32)/48);
    fixedArg = 1;
    Display fixed;
    assert(!fixed.autoDfpsEnabled() && fixed.getRefreshAttributes(words, false));
    assert(words[0] == (1ull<<32)/120 && words[2] == words[0] && words[3] == words[1]);
    dfpsArg = 1;
    Display overridden;
    assert(overridden.autoDfpsEnabled());
    std::puts("PASS: fixed 120 Hz, variable 48-120 Hz and idle DFPS default/override");
    OriginalLegacySwapRequest a, b;
    Display d;
    // Known pending target, then a busy query.
    query(true, 89, 88);
    assert(!d.gpuWrote(&a) && d.fenceTarget == 89 && d.timer.delay == 200);
    query(false, 0, 0, 1);
    assert(!d.gpuWrote(&a) && !d.traceGpuComplete && lastReason == 4);
    assert(d.fenceFor == &a && d.fenceTarget == 89 && d.waits == 1);
    query(true, 99, 88); assert(!d.gpuWrote(&a) && d.fenceTarget == 89);
    query(true, 99, 89); assert(d.gpuWrote(&a) && d.traceGpuComplete && d.passed == 1);

    // Dual-ring consumer (native_adreno_both_rings_fences): waits until BOTH ring 0 and ring 1 retire.
    queryBoth = bothRingsFn;
    bothKnown = true; qR0Sub = 10; qR0Hw = 9; qR1Sub = 20; qR1Hw = 19;
    assert(!d.gpuWrote(&b) && d.fenceTarget == 10 && d.fenceTarget1 == 20);
    qR0Hw = 10; qR1Hw = 19; // ring 0 done, ring 1 still pending -> not ready!
    assert(!d.gpuWrote(&b));
    qR0Hw = 10; qR1Hw = 20; // both rings done -> ready!
    assert(d.gpuWrote(&b) && d.traceGpuComplete);
    queryBoth = nullptr;

    static NativeAdrenoSurfaceFenceInfo surface{};
    surface.global_submitted = 44; surface.global_retired = 40;
    surface.surf_target[0] = 41; surface.surf_target[1] = 42;
    surface.ring_done[0] = 40; surface.ring_done[1] = 39;
    querySurf = [](uint64_t, uint64_t, uint64_t, NativeAdrenoSurfaceFenceInfo *info) {
        *info = surface; return true;
    };
    armWatch = [](uint32_t first, uint32_t second, uint32_t global, bool precise) {
        assert(first == 41 && second == 42 && global == 44 && precise);
        ++arms;
    };
    noteDisplayWait = [] { assert(arms > hints); ++hints; };
    Display pipeline;
    pipeline.gopSurfaceFence = pipeline.gopFenceIrq = true;
    pipeline.fenceWakeSource = &pipeline;
    pipeline.stagedRequest = &a;
    pipeline.advanceStagedFence();
    assert(pipeline.timer.delay == 12000 && arms == 1 && hints == 1);
    surface.global_submitted = 90; surface.ring_done[0] = 41;
    clockNow += 12000000;
    pipeline.fenceTick(false);
    assert(!pipeline.stagedReady && arms == 1 && !disarms && pipeline.waits == 1);
    assert(native_legacy_e1_stats[13] == 1 && native_legacy_e1_stats[14] == 1);
    surface.ring_done[1] = 42;
    clockNow += 4550000;
    pipeline.fenceTick(true);
    assert(pipeline.stagedReady && pipeline.lastFenceWaitUs == 16550 && !pipeline.timer.delay);
    assert(native_legacy_fence_hist[5] == 1);
    assert(native_legacy_e1_stats[12] == 1 && pipeline.passed == 1);
    pipeline.stagedReady = false; pipeline.stagedRequest = &b;
    surface.global_submitted = 44; surface.ring_done[0] = 40;
    pipeline.advanceStagedFence();
    surface.ring_done[0] = 41;
    clockNow += 12000000;
    pipeline.fenceTick(false);
    assert(pipeline.stagedReady && !pipeline.timer.delay && disarms == 1);
    assert(native_legacy_e1_stats[15] == 1 && native_legacy_e1_stats[13] == 2);
    assert(native_legacy_fence_hist[4] == 1 && native_legacy_fence_hist[5] == 1);
    pipeline.fenceTick(true);
    assert(native_legacy_e1_stats[12] == 1 && pipeline.passed == 2);
    querySurf = nullptr; noteDisplayWait = nullptr;

    // A return to the boot framebuffer has no swap request. Poll only the
    // backend that accepted it, and stop on confirmation or timeout.
    NativeDpuBackendOps backend{};
    unsigned polls = 0;
    backend.context = &polls;
    backend.pollLatched = [](void *ctx, uint64_t *) { return ++*static_cast<unsigned *>(ctx) == 2; };
    Display boot;
    boot.bootLatchBackend = gDpuBackendOps = &backend;
    boot.bootLatchStart = clockNow;
    boot.pollBootLatch();
    assert(boot.timer.delay == 500 && boot.bootLatchBackend && polls == 1);
    boot.timer.cancelTimeout();
    boot.pollBootLatch();
    boot.pollBootLatch();
    assert(!boot.bootLatchBackend && !boot.timer.delay && polls == 2);
    boot.bootLatchBackend = &backend;
    clockNow += 50000000;
    boot.pollBootLatch();
    assert(!boot.bootLatchBackend && !boot.timer.delay && polls == 3);
    boot.bootLatchBackend = &backend;
    gDpuBackendOps = nullptr;
    boot.pollBootLatch();
    assert(!boot.bootLatchBackend && !boot.timer.delay && polls == 3);

    // Repeated slot 470 queries must leave a pending swap intact until slot 471.
    query(true, 150, 149); assert(!d.gpuWrote(&b) && d.fenceTarget == 150);
    d.validated[0] = &b; d.gpuRequest = &b; d.transferred = true; d.gpuRetired = true;
    d.bootLatchBackend = &backend;
    const IOMobileFramebufferLegacy &display = d;
    d.latchRequest = &a; d.pendingSlot = 2;
    assert(!display.are_timings_enabled() && !display.are_timings_enabled());
    assert(!d.cleanups && !native_legacy_swap_timeouts && d.timer.delay && d.fenceFor == &b && d.fenceTarget == 150);
    assert(d.latchRequest == &a && d.pendingSlot == 2 && d.validated[0] == &b && d.gpuRequest == &b && d.transferred);
    d.clear_up_swap_queue_gated();
    assert(d.cleanups == 1 && native_legacy_swap_timeouts == 1 && !d.latchRequest && d.pendingSlot == -1);
    assert(!d.timer.delay && !d.fenceFor && !d.fenceCaptured && !d.fenceTarget1);
    assert(!d.bootLatchBackend);
    assert(!d.validated[0] && !d.gpuRequest && !d.transferred && !d.gpuRetired && !d.traceGpuComplete);

    // Legacy & CPU-only fallback.
    queryDetail = nullptr;
    query(true, 170, 169); assert(!d.gpuWrote(&a));
    query(true, 171, 170); assert(d.gpuWrote(&a));
    queryLegacy = nullptr; assert(d.gpuWrote(&b) && !d.traceGpuComplete && lastReason == 0);
    std::puts("PASS: actual display methods (single-ring, dual-ring both_rings_fences, timing query, queue cleanup, CPU-only fallback)");
}
'''

with tempfile.TemporaryDirectory(prefix='gop-fence-wait-') as directory:
    root = Path(directory)
    (root / 'methods.inc').write_text('\n'.join(methods))
    (root / 'test.cpp').write_text(harness)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    '-I', str(source.parent),
                    str(root / 'test.cpp'), '-o', str(root / 'test')], check=True)
    subprocess.run([str(root / 'test')], check=True)
