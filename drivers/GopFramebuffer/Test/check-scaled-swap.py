#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run NativeLegacyDisplay's actual validateSwap, tryStageNext, and scaled blit paths under ASan/UBSan."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

repo = Path(sys.argv[1]).resolve().parent if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
source = Path(sys.argv[1]) if len(sys.argv) > 1 else repo / 'NativeLegacyDisplay.cpp'
text = source.read_text()

# Verify required anchors and preserved color/scaling attributes.
for marker in (
    'uint32_t colorRemapMode=0;',
    'RGBLayer_MinScaleFraction',
    'RGBLayer_MaxScale',
    'native_legacy_blit_scaled(',
    'native_legacy_is_full_rect(',
):
    if marker not in text:
        raise SystemExit(f'FAIL: NativeLegacyDisplay.cpp missing expected anchor: {marker!r}')

def extract_method(start_marker, end_marker):
    if start_marker not in text:
        raise SystemExit(f'FAIL: missing {start_marker!r}')
    s = text.index(start_marker)
    if end_marker not in text[s:]:
        raise SystemExit(f'FAIL: missing {end_marker!r} after {start_marker!r}')
    e = text.index(end_marker, s)
    return text[s:e].replace(' override', '')

cursor_methods = extract_method('    static bool cursorLayerValid(', '    static void fenceWakeCallback(').replace(
    '__asm__ volatile("dsb sy" ::: "memory");', '')
validate_method = extract_method('    bool validateSwap(', '    // The original slot-188 caller')
stage_method = extract_method('    void tryStageNext() {', '    void armLatchTimer(')
kick_method = extract_method('    void kickSwapQueue() override', '    // The GPU client reported')
retire_en_method = extract_method('    bool retirementEnabled(', '    // Separately gated retirement')
finish_method = extract_method('    void finishTransfer(', '#if defined(NATIVE_LEGACY_CLEAR_SWAP_QUEUE)')

# Strip arm64-only inline asm (cntpct_el0 / dsb sy) for portable host execution.
kick_host = (
    kick_method
    .replace('__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));', 'copyStart = 1;')
    .replace('__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));', 'copyEnd = 2;')
    .replace('__asm__ volatile("dsb sy" ::: "memory");', '')
)

harness = r'''
#include "NativeLegacyRequest.h"
#include "NativeDpuBackend.h"
#include "NativeGOPWire.h"
#include "NativeSnapshotPin.h"
#include "NativeScanReturn.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#define NATIVE_LEGACY_MACOS 1

using IOReturn = int32_t;
using addr64_t = uint64_t;
using IOByteCount = uint64_t;
constexpr int kIOMemoryMapperNone = 0;
using vm_size_t = size_t;
static constexpr IOReturn kIOReturnSuccess = 0;
static constexpr IOReturn kIOReturnBadArgument = -536870206;
static constexpr IOReturn kIOReturnNoMemory = -536870211;
static constexpr IOReturn kIOReturnNotReady = -536870184;
static constexpr uint32_t kIOMapAnywhere = 1;
static constexpr uint32_t kIOMapReadOnly = 2;
static constexpr uint32_t kIOMapCopybackCache = 4;

static constexpr unsigned kRequestRect0 = 17, kRequestRect1 = 81;
static constexpr unsigned kRequestMasks = 1144, kRequestOptions = 1156, kRequestDims = 1168;
static constexpr unsigned kRequestSurfaces = 3336;

struct OriginalLegacySwapRequest {
    unsigned char raw[4096];
    const OriginalLegacySwapRequest *next;
};

struct PE_Video {
    uint64_t v_baseAddr;
    uint64_t v_rowBytes;
    uint64_t v_width;
    uint64_t v_height;
    uint64_t v_depth;
    uint64_t v_display;
    uint64_t v_rotate;
};

struct OSObject {
    const char *cls;
    explicit OSObject(const char *c) : cls(c) {}
    bool metaCast(const char *name) const { return cls && std::strcmp(cls, name) == 0; }
};

struct IOMemoryMap {
    void *va;
    uint64_t pa;
    uint64_t len;
    unsigned releases = 0;
    uint64_t getVirtualAddress() const { return reinterpret_cast<uintptr_t>(va); }
    uint64_t getPhysicalAddress() const { return pa; }
    uint64_t getLength() const { return len; }
    void release() { ++releases; }
};
#define OSSafeReleaseNULL(p) do { if (p) { (p)->release(); (p) = nullptr; } } while (0)

struct IOMemoryDescriptor : OSObject {
    void *data;
    uint64_t len;
    IOMemoryMap mapped;
    uint32_t lastMapOptions = 0;
    unsigned mapCalls = 0;
    IOMemoryDescriptor(void *d, uint64_t l) : OSObject("IOMemoryDescriptor"), data(d), len(l), mapped{d, 0, l, 0} {}
    uint64_t getLength() const { return len; }
    IOMemoryMap *map(uint32_t opts) {
        lastMapOptions = opts;
        ++mapCalls;
        mapped = IOMemoryMap{data, 0, len, 0};
        return &mapped;
    }
    unsigned prepares = 0;
    bool failRead = false;
    IOReturn prepare() { ++prepares; return 0; }
    uint64_t getPhysicalSegment(uint64_t off, uint64_t *size, int) {
        assert(prepares && off < len);
        *size=len-off;return 0x20000000+off;
    }
    void complete() { assert(prepares); --prepares; }
    void *getBytesNoCopy() { return data; }
    uint64_t readBytes(uint64_t off, void *dst, uint64_t n) const {
        if (failRead || off > len || n > len - off) return 0;
        std::memcpy(dst, static_cast<const unsigned char *>(data) + off, static_cast<size_t>(n));
        return n;
    }
};
#define OSDynamicCast(Type, expr) (static_cast<Type *>(expr))

struct FakeSurface : OSObject {
    IOMemoryDescriptor *mem;
    uint64_t w, h, stride, alloc;
    uint32_t fmt, planes;
    FakeSurface(IOMemoryDescriptor *m, uint64_t ww, uint64_t hh, uint64_t st, uint64_t al, uint32_t f, uint32_t pl)
        : OSObject("IOSurface"), mem(m), w(ww), h(hh), stride(st), alloc(al), fmt(f), planes(pl) {}
};

static IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *o) { return static_cast<FakeSurface *>(o)->mem; }
static uint64_t native_legacy_surface_width(OSObject *o) { return static_cast<FakeSurface *>(o)->w; }
static uint64_t native_legacy_surface_height(OSObject *o) { return static_cast<FakeSurface *>(o)->h; }
static uint64_t native_legacy_surface_stride(OSObject *o) { return static_cast<FakeSurface *>(o)->stride; }
static uint64_t native_legacy_surface_allocation(OSObject *o) { return static_cast<FakeSurface *>(o)->alloc; }
static uint32_t native_legacy_surface_format(OSObject *o) { return static_cast<FakeSurface *>(o)->fmt; }
static uint32_t native_legacy_surface_planes(OSObject *o) { return static_cast<FakeSurface *>(o)->planes; }

static inline bool nativeBgra(uint32_t f, uint32_t p) { return (f == 0x42475241U && !p) || (f == 0x26424741U && p <= 1); }
static inline bool nativeHalf(uint32_t f, uint32_t p) { return f == 0x52476841U && !p; }
static inline bool nativeScanoutFormat(uint32_t f, uint32_t p) { return nativeBgra(f, p) || nativeHalf(f, p); }

static uint32_t native_legacy_formats[10];
static uint32_t native_legacy_swapstat[16];
static uint32_t native_legacy_direct[14];
static uint32_t native_legacy_panel_off;
static uint64_t native_legacy_center_half[2];
static uint64_t native_legacy_early_retires;
static bool gPanelBlanked = false;
enum { NATIVE_ADRENO_DISP_WAKE_ACTIVE, NATIVE_ADRENO_DISP_WAKE_READY, NATIVE_ADRENO_DISP_WAKE_CANCEL };
static void displayTransition(unsigned) {}
static void (*notifyStandby)(bool) = [](bool) {};
static void (*waitAwake)() = [] {};
#define sheng_display_standby_notify (*notifyStandby)
#define sheng_display_standby_wait_awake (*waitAwake)
static void countFormat(unsigned idx) { ++native_legacy_formats[idx]; }

static struct Counters {
    unsigned validateCalls = 0, lastReason = 99;
    bool lastAccepted = false;
    unsigned surfRejectedCalls = 0;
    unsigned flushCalls = 0;
    unsigned gpuOfferCalls = 0;
    unsigned directSlotCalls = 0;
    unsigned directToBootCalls = 0;
    unsigned finishCalls = 0;
    unsigned kickCalls = 0;
    bool retireOk = true;
    unsigned cpuPresentArg = 1;
    unsigned transferCalls = 0;
    IOReturn lastTransferStatus = -1;
    uint64_t lastTransferBytes = 0;
    unsigned gpuWroteCalls = 0;
    bool gpuReady = true;
    uint64_t producer = 0;
} gC;

static PE_Video gVideo = {};
static int PE_current_console(PE_Video *v) { *v = gVideo; return 0; }
static bool PE_parse_boot_argn(const char *arg, void *out, int len) {
    assert(len == 4);
    unsigned v = 0;
    if (std::strcmp(arg, "offline-legacy-validate") == 0 ||
        std::strcmp(arg, "offline-legacy-transfer") == 0 ||
        std::strcmp(arg, "early-retire") == 0) v = 1;
    else if (std::strcmp(arg, "offline-legacy-cpu-present") == 0) v = gC.cpuPresentArg;
    else if (std::strcmp(arg, "fb-diff") == 0) v = 0;
    std::memcpy(out, &v, 4);
    return true;
}
static uint64_t ticks=123456;
static uint64_t mach_absolute_time() { return ticks; }
static uint64_t mach_continuous_time() { return ticks; }
namespace native_timed_present { static uint64_t continuousTime(uint64_t t,uint64_t,uint64_t){return t;} }
static void absolutetime_to_nanoseconds(uint64_t t,uint64_t *out){*out=t;}
static void IODelay(unsigned us){ticks+=us*1000;}
static void IOLog(const char *,...) {}
static bool latchReady;
static void flush_dcache64(addr64_t, unsigned, int phys) { assert(phys == 0); ++gC.flushCalls; }
static bool native_legacy_prepare_scanout() { return true; }
static void native_legacy_swap_stage(unsigned) {}
static void native_legacy_frame_observed(unsigned, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {}
static void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
static void native_legacy_copy_timing_observed(uint64_t, uint64_t) {}
static void native_legacy_swap_validation_observed(bool ok, unsigned reason, const void *, const void *) {
    ++gC.validateCalls; gC.lastAccepted = ok; gC.lastReason = reason;
}
static void native_legacy_surface_rejected(uint64_t, uint64_t, uint32_t, uint32_t, uint64_t, uint64_t, uint64_t) {
    ++gC.surfRejectedCalls;
}
static void native_legacy_transfer_observed(IOReturn st, const void *, uint64_t bytes) {
    ++gC.transferCalls; gC.lastTransferStatus = st; gC.lastTransferBytes = bytes;
}
static bool native_legacy_gpu_offer(void *, IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t, uint32_t) {
    ++gC.gpuOfferCalls; return false;
}
static void noteSurface(OSObject *, IOMemoryDescriptor *) {}
static uint8_t gHalfLut[32768];
static uint8_t *halfTable() { return gHalfLut; }
static void *IOMallocAligned(size_t, size_t) { return nullptr; }
static bool convertHalfRows(volatile void *, uint64_t, uint64_t, const void *, uint64_t, uint64_t, uint32_t, uint32_t) { return true; }
static void sampleSurfaceDigest(IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t, uint64_t *, uint32_t *, bool *, bool *) {}
struct Phase1Write { Phase1Write() {} ~Phase1Write() {} };
static uint64_t obsGet(unsigned) { return 0; }
static void obsInc(unsigned, uint64_t = 1) {}
static void obsSet(unsigned, uint64_t) {}

enum CursorCounter { CursorUpdates, CursorOnlyFlips, CursorFallbacks, CursorErrors };
static unsigned cursorCounts[4];
static void countCursor(CursorCounter c) { ++cursorCounts[c]; }
static unsigned submits, blanks, reserved, waited, submittedBg;
static bool rejectPresent;
static NativeDpuBackendOps fakeOps{};
static const NativeDpuBackendOps *gDpuBackendOps=&fakeOps;
static unsigned uke_dpu9_pair_flush(){return 0x218c3;}
static bool uke_dpu9_pair_backing(unsigned,const native_dpu::SurfaceKey *) {return true;}
#include "stats.inc"
static bool (*querySurface)()=[](){return true;};
#define native_adreno_surface_fence (*querySurface)
struct IOMobileFramebufferLegacy : OSObject {
    IOMobileFramebufferLegacy():OSObject("Display"){}
    uint64_t pendingSwapTime=0,pendingSwapAbsTime=0,lastRetiredTime=0;
    void completeCurrentSwap(){++gC.finishCalls;lastRetiredTime=pendingSwapTime;}
};
static void native_legacy_retirement_observed(OSObject *) {}
struct Display : IOMobileFramebufferLegacy {
    using NativeLegacyDisplay=Display;
    bool gated=false, kicking=false, gopSurfaceFence=true, fenceWatchExpired=false;
    Display *getWorkLoop(){return this;}
    bool inGate()const{return gated;}
    template<class F> IOReturn runAction(F f,OSObject *owner,void *arg){
        assert(!gated);gated=true;auto rc=f(owner,arg,nullptr,nullptr,nullptr);gated=false;return rc;
    }
    const OriginalLegacySwapRequest *preSubmit=nullptr,*current=nullptr,*taken=nullptr;
    const OriginalLegacySwapRequest *preSubmitRequest() const {return preSubmit;}
    const OriginalLegacySwapRequest *currentSwapRequest() const {return current;}
    const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *r) const {
        return r==pendingReq && following?following:r->next;
    }
    static uint32_t familySwapId(const OriginalLegacySwapRequest *r) {
        uint32_t id;std::memcpy(&id,r->raw+1140,4);return id;
    }
    uint64_t seqOf(const OriginalLegacySwapRequest *r) const {return r==taken?1:0;}
    void untake(const OriginalLegacySwapRequest *r) {if(r==taken)taken=nullptr;}
    void armVsync(){++gC.kickCalls;}
    void scanReturnRetired(const OriginalLegacySwapRequest *){}
    const OriginalLegacySwapRequest *following=nullptr;
    bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *r){
        ++retireCalls;
        if(!gC.retireOk || pendingReq!=r)return false;
        pendingReq=queuedAfter(r);following=nullptr;return true;
    }
    uint32_t dispW = 3048, dispH = 2032;
    IOMemoryMap *bootMapping = nullptr;
    void *shadow = nullptr; uint64_t shadowBytes = 0; bool shadowValid = false;
    bool primary = true, logicalPM = true, transferred = false, gpuBypass = false, gpuRetired = false;
    bool timedKickDeferred = false;
    bool directOn = true, directBoot = false, gopDirectPipeline = true, phase1 = false;
    int shownSlot = 0, pendingSlot = -1, stagedSlot = -1;
    uint32_t stagedStride = 0;
    const OriginalLegacySwapRequest *pendingReq = nullptr;
    const OriginalLegacySwapRequest *nextUntaken = nullptr;
    const OriginalLegacySwapRequest *latchRequest = nullptr;
    const OriginalLegacySwapRequest *stagedRequest = nullptr;
    const OriginalLegacySwapRequest *gpuRequest = nullptr;
    uint64_t gpuTraceRequest = 0, gpuLength = 0, latchStart = 0, obsValidatedUs = 0;
    uint64_t pendingContentHash = 0, pendingFlipSubmitUs = 0;
    uint32_t pendingObs5FrameId = 0, pendingFenceWaitUs = 0, lastFenceWaitUs = 0;
    uint8_t pendingDigestFlags = 0;
    bool stagedReady = false;
    struct Timer {unsigned delay=0; void setTimeoutUS(unsigned us){delay=us;}} fakeFenceTimer;
    Timer *fenceTimer = &fakeFenceTimer;
    struct DirectSlot { OSObject *surface; IOMemoryDescriptor *memory; uint32_t iova; native_dpu::UbwcInfo ubwc{};
        uint64_t physical=1,midPhysical=2,lastPhysical=3; uint32_t pages=6675; uint64_t bindingSerial=0; };
    static bool bindingCurrent(const DirectSlot &) { return true; }
    DirectSlot directSlots[8] = {};
    unsigned layerLimit=2;
    bool v2Layers=false;
    uint64_t mappingSerial[8]={1,2,3,4,5,6,7,8};
    uint64_t take(const OriginalLegacySwapRequest *){return 1;}
    bool hwCursorOn = false, rekick = false, pendingBackend = false, hasBackendLayout = false;
    bool cursorSuspended=false,backendActive=true,pairAdvertised=false,downgraded=false;
    uint32_t shownStride=0;
    const OriginalLegacySwapRequest *fenceFor=nullptr;
    native_dpu::SurfaceKey cursorKeys[2]={{1,2,3,0x20000000,256},{4,5,6,0x20100000,256}};
    int mapError=0;
    bool slotProtected(int k) const {return shownPair.owns(k) || pendingPair.owns(k);}
    void releaseSlot(unsigned k) {assert(!slotProtected(int(k)));directSlots[k]={};}
    void disarmFenceWatch() {}
    void downgradeAndHold(unsigned) {downgraded=true;hwCursorOn=false;hasBackendLayout=false;}
    static constexpr uint32_t kCursorBytes = 1<<20;
    uint32_t pendingFlushMask = 0, cursorStats[8] = {}, cursorOffset = 0;
    IOMemoryDescriptor *cursorBuffer = nullptr;
    bool cursorQuarantined=false;
    native_display::ScanReturn scanReturn;
    unsigned takenSwaps[native_display::kValidationCapacity]{};
    struct E1Snapshot {} pendingE1, stagedE1;
    native_display::SnapshotPin snapshotPin;
    static inline const char scanBlank = 0;
    unsigned handoffCalls = 0, flipCalls = 0, retireCalls = 0;

    void getDisplayDimensions(uint32_t *w, uint32_t *h) const { *w = dispW; *h = dispH; }
    void handOffConsole() { ++handoffCalls; }
    void stat(unsigned i) { ++native_legacy_swapstat[i]; }
    void note(unsigned, int, const OriginalLegacySwapRequest *) {}
    void noteFlipDelay(const OriginalLegacySwapRequest *) {}
    void obsPath(unsigned) {}
    uint64_t nowUs() const { return 1; }
    static auto halfOfferFormat() { return NGP_RGBA16F_LINEAR; }
    const OriginalLegacySwapRequest *pendingSwapRequest() const { return pendingReq; }
    const OriginalLegacySwapRequest *firstUntaken() const { return nextUntaken; }
    bool presentNotDue(const OriginalLegacySwapRequest *) const { return false; }
    void noteScanTaken(const OriginalLegacySwapRequest *, const void *) {}
    int directSlot(OSObject *s, IOMemoryDescriptor *m) {
        ++gC.directSlotCalls;
        if(mapError)return mapError;
        if(pairMode) {
            if(v2Layers)for(int k=0;k<8;++k)if(directSlots[k].surface==s)return k;
            for(int k=0;k<(v2Layers?8:4);++k)if(!slotProtected(k)) {
                directSlots[k]={s,m,0x10000000U+unsigned(k)*0x02000000U};return k;
            }
            return -1;
        }
        directSlots[1] = {s, m, 0x10000000U};
        return 1;
    }
    bool gpuWrote(const OriginalLegacySwapRequest *, const DirectSlot *slot, E1Snapshot *,const native_dpu::SurfaceKey *keys = nullptr,unsigned count = 0) {
        if(v2Layers) {
            assert(reserved==count && keys);waited=count;
            for(unsigned i=0;i<count;++i)assert(keys[i].mappingSerial);
            fenceFor=gC.gpuReady?nullptr:pendingReq;
        }
        ++gC.gpuWroteCalls;
        gC.producer=slot?slot->physical:0;
        if(slot && slot->physical==0x20000000)assert(slot->midPhysical==0x20002000 && slot->lastPhysical==0x20003000);
        return gC.gpuReady;
    }
    const NativeDpuBackendOps *flip(uint32_t iova, uint32_t, const DirectSlot *slot, uint32_t extraFlush) {
        assert(slot == &directSlots[1] && iova == slot->iova && extraFlush == 0);
        ++flipCalls;
        return nullptr;
    }
    void armLatchTimer(bool) {}
    void advanceStagedFence() {}
    void directToBoot() { ++gC.directToBootCalls; directBoot = true; shownSlot = -1; }
#include "methods.inc"
};

static OriginalLegacySwapRequest makeReq(OSObject *s0, uint32_t sw, uint32_t sh,
    const uint32_t src[4], const uint32_t dst[4],
    uint32_t upd = 0x80000001U, uint32_t dis = 0x80000000U, uint32_t bg = 0xff000000U,
    uint32_t opt0 = 0, uint32_t opt1 = 0, uint32_t opt2 = 0,
    OSObject *s1 = nullptr) {
    OriginalLegacySwapRequest r = {};
    static uint32_t id=0; ++id;std::memcpy(r.raw+1140,&id,4);
    OSObject *surfaces[4] = {s0, s1, nullptr, nullptr};
    std::memcpy(r.raw + kRequestSurfaces, surfaces, sizeof(surfaces));
    std::memcpy(r.raw + kRequestRect0, src, 16);
    std::memcpy(r.raw + kRequestRect1, dst, 16);
    uint32_t masks[3] = {upd, dis, bg};
    std::memcpy(r.raw + kRequestMasks, masks, 12);
    uint32_t opts[3] = {opt0, opt1, opt2};
    std::memcpy(r.raw + kRequestOptions, opts, 12);
    uint32_t dims[2] = {sw, sh};
    std::memcpy(r.raw + kRequestDims, dims, 8);
    return r;
}

int main() {
    /* Initialize half LUT for RGhA test. */
    std::memset(gHalfLut, 0, sizeof(gHalfLut));
    gHalfLut[0x3c00] = 255; /* 1.0 */
    gHalfLut[0x3800] = 128; /* 0.5 */
    gHalfLut[0x3400] = 64;  /* 0.25 */

    const uint32_t dispW = 3048, dispH = 2032;
    const uint64_t dstStride = uint64_t(dispW) * 4 + 64; /* padded device rowBytes */
    std::vector<unsigned char> bootFb(size_t(dstStride * dispH), 0xcc);
    IOMemoryMap bootMap{bootFb.data(), 0xb8000000ULL, bootFb.size(), 0};
    gVideo = PE_Video{0xb8000000ULL, dstStride, dispW, dispH, 32, 1, 0};

    Display d;
    d.bootMapping = &bootMap;

    fakeOps.abiVersion=1;fakeOps.structSize=sizeof(fakeOps);
    fakeOps.canScanout=[](void *,const native_dpu::LayerDesc *l,uint32_t n) {
        return n==2 && l[0].active && !l[0].cursorMask && !l[0].cursorFlush;
    };
    fakeOps.present=[](void *,const native_dpu::LayerDesc *,uint32_t,bool,uint64_t *) {
        if(rejectPresent)return false;
        ++submits;return true;
    };
    fakeOps.pollLatched=[](void *,uint64_t *){return latchReady;};
    fakeOps.blank=[](void *,bool b){assert(b);++blanks;return true;};
    for(int failure=0;failure<5;++failure) {
        blanks=0;
        gC={};
        Display c;
        c.dispW=3200;c.dispH=2136;c.bootMapping=&bootMap;c.directBoot=true;
        std::vector<uint8_t> images(2*c.kCursorBytes), pixels(64*256,0x45);
        IOMemoryDescriptor dma(images.data(),images.size()),src(pixels.data(),pixels.size());
        IOMemoryDescriptor base(nullptr,3200*2136*4),large(nullptr,800*600*4);
        FakeSurface desktop(&base,3200,2136,12800,base.len,0x42475241U,0);
        FakeSurface overlay(&large,800,600,3200,large.len,0x42475241U,0);
        FakeSurface cur(&src,64,64,256,pixels.size(),0x42475241U,0);
        c.cursorBuffer=&dma;c.hwCursorOn=c.pairMode=c.pairAdvertised=true;
        const uint32_t full[4]={0,0,3200,2136},crop[4]={4,8,40,40};
        auto first=makeReq(&desktop,3200,2136,full,full);
        auto req=makeReq(nullptr,3200,2136,full,full,2,0,0,0,0,0,&cur);
        std::memcpy(req.raw+kRequestRect0+16,crop,16);
        auto move=[&](int x,int y){
            int32_t dst[4]={x,y,40,40};std::memcpy(req.raw+kRequestRect1+16,dst,16);
            return c.validateSwap(&req);
        };
        auto kick=[&](OriginalLegacySwapRequest &r){
            c.pendingReq=&r;c.kickOnce();assert(!src.prepares && !c.flipCalls && !gC.directToBootCalls);
        };
        auto ack=[&](){
            assert(c.pairArmed && c.pendingBackend && c.latchRequest);
            c.confirmPair();c.removeValidated(c.latchRequest);c.latchRequest=nullptr;c.transferred=false;
        };
        assert(!move(0,0) && !c.downgraded);
        assert(c.validateSwap(&first));kick(first);assert(c.directBoot);ack();assert(!c.directBoot);
        if(failure==0) {
            Display q{};q.bootMapping=&bootMap;q.pairMode=q.hwCursorOn=true;q.shownPair=c.shownPair;
            // 16 desktop updates interleaved with 16 visible cursor-only moves.
            std::vector<OriginalLegacySwapRequest> burst(32,first);
            int32_t dst[4]={20,40,40,40};
            for(unsigned i=0;i<burst.size();++i) {
                if(i&1) {
                    burst[i]=req;
                    std::memcpy(burst[i].raw+kRequestRect1+16,dst,16);
                }
                burst[i].raw[1140]=uint8_t(i+1);
                burst[i].next=q.preSubmit;q.preSubmit=&burst[i];
                assert(q.validateSwap(&burst[i]) && q.validatedCount()==i+1);
            }
            assert(native_legacy_planes[Reject]!=11 && native_legacy_swapstat[15]==32);
            const auto trace=q.traceId(&burst[31]);
            assert(trace && q.validatedMachAt(&burst[31])==ticks);
            auto extra=burst[31];extra.next=nullptr;extra.raw[1140]=33;
            // Two live queues. Defer slot 31 behind a priority head.
            q.pendingReq=&burst[30];burst[30].next=&burst[31];burst[31].next=nullptr;
            q.preSubmit=&burst[29];q.transferred=true;q.kicking=true;
            q.finishTransfer(&burst[31],true,98765);q.kicking=false;
            assert(q.pairRetireTime[31]==98765 && !q.transferred);
            assert(!q.validateSwap(&extra) && native_legacy_planes[Reject]==11);
            assert(q.validatedCount()==32 && !q.isValidated(&extra));
            for(auto &r:burst)assert(q.isValidated(&r));
            // Simulate a post-validation submit error unlinking one request.
            burst[15].next=&burst[13];
            assert(q.validateSwap(&extra) && q.validatedCount()==32);
            assert(!q.isValidated(&burst[14]) && q.isValidated(&extra));
            assert(q.traceId(&burst[31])==trace && q.pairRetireTime[31]==98765);
            assert(native_legacy_planes[ValidationPruned]==1);
            // Retire the priority head and resume the displaced swap once.
            q.gated=true;q.transferred=true;q.finishTransfer(&burst[30],true,87654);
            assert(!q.pendingReq && !q.transferred && q.lastRetiredTime==98765);
            assert(!q.isValidated(&extra) && q.validatedCount()==29);
            for(unsigned i=0;i<30;++i)assert(q.isValidated(&burst[i])==(i!=14));
            // An empty pending queue must preserve each independent owner.
            q.preSubmit=nullptr;q.current=&burst[0];q.gpuRequest=&burst[1];
            q.latchRequest=&burst[2];q.stagedRequest=&burst[3];q.fenceFor=&burst[4];
            q.snapshotPin.deferredRequest=&burst[5];q.taken=&burst[6];q.pairRetireTime[7]=456;
            q.pruneValidations();assert(q.validatedCount()==8);
            for(unsigned i=0;i<8;++i)assert(q.isValidated(&burst[i]));
            q.current=q.gpuRequest=q.latchRequest=q.stagedRequest=q.fenceFor=q.taken=nullptr;
            q.snapshotPin.cancelPendingWork();q.pairRetireTime[7]=0;
            q.kickSwapQueue();assert(!q.validatedCount());
            // Same address, new swap ID must start with fresh timing and trace.
            assert(q.validateSwap(&extra));const auto oldTrace=q.traceId(&extra);
            assert(q.validateSwap(&extra) && q.traceId(&extra)==oldTrace);
            q.pairRetireTime[q.validationSlot(&extra)]=1234;
            ++ticks;++extra.raw[1140];assert(q.validateSwap(&extra));
            assert(q.validatedMachAt(&extra)==ticks && q.traceId(&extra)!=oldTrace);
            assert(!q.pairRetireTime[q.validationSlot(&extra)]);
            q.kickSwapQueue();assert(!q.validatedCount());
            assert(native_legacy_planes[ValidationPruned]==33);
            // No dereference of stale pointers, including on head adoption.
            auto *abandoned=new OriginalLegacySwapRequest[32];
            for(unsigned i=0;i<32;++i) {
                abandoned[i]=first;assert(q.validateSwap(&abandoned[i]));
            }
            delete[] abandoned;
            auto empty=makeReq(nullptr,3200,2136,full,full,0,0,0);
            q.pendingReq=&empty;q.kickSwapQueue();
            assert(!q.pendingReq && !q.validatedCount() && native_legacy_planes[ValidationPruned]==65);
            assert(native_legacy_planes[Adopted]==1 && native_legacy_planes[Resumed]==1);
            std::puts("PASS 32 live swaps, capacity, both queues, deferred resume, drain and address reuse");
            gC={};native_legacy_planes[Deferred]=native_legacy_planes[Resumed]=native_legacy_planes[Adopted]=0;
        }
        assert(move(1580,-2));gC.gpuReady=false;kick(req);assert(!c.pairArmed && !gC.flushCalls);
        assert(gC.producer==0x20000000);
        gC.gpuReady=true;c.transferred=false;kick(req);
        assert(c.pendingPair.mask()==3 && c.shownPair.mask()==1 && !c.cursorOffset);
        assert((c.pendingPair.layers[1].geom==native_dpu::Geometry{4,10,40,38,1580,0,40,38}));
        assert(c.pendingFlushMask==0x1803 && images[c.kCursorBytes]==0x45);ack();
        pixels[0]=0x92;req.raw[kRequestMasks+4]=2;
        assert(move(1600,2126));kick(req);assert(c.pendingPair.layers[1].geom.sh==10);
        assert(images[c.kCursorBytes]==0x45 && images[0]==0x92 && gC.flushCalls==2);ack();
        assert(move(-10,0));kick(req);assert(c.pendingPair.layers[1].geom.sx==14);ack();
        auto retained=c.shownPair.layers[1].iova;
        assert(c.validateSwap(&first));kick(first);assert(c.pendingPair.layers[1].iova==retained);ack();
        auto hide=makeReq(nullptr,3200,2136,full,full,2,2,0);
        const auto waits=gC.gpuWroteCalls;
        assert(c.validateSwap(&hide));kick(hide);ack();assert(c.shownPair.mask()==1 && !blanks);
        assert(gC.gpuWroteCalls==waits);
        unsigned before=submits;
        hide.raw[kRequestMasks+4]=0;assert(c.validateSwap(&hide));kick(hide);
        assert(!c.latchRequest && c.retireCalls==1 && submits==before);
        assert(move(INT32_MAX,INT32_MIN));kick(req);assert(c.retireCalls==2 && submits==before);
        auto combined=makeReq(&desktop,3200,2136,full,full,3,2,0,0,0,0,&overlay);
        uint32_t wide[4]={0,0,800,600};
        std::memcpy(combined.raw+kRequestRect0+16,wide,16);
        std::memcpy(combined.raw+kRequestRect1+16,wide,16);
        assert(c.validateSwap(&combined));kick(combined);ack();
        assert(!gC.producer); // dual-ring coverage for two changed surfaces
        assert(c.shownPair.slots[0]>=0 && c.shownPair.slots[1]>=0 && c.shownPair.slots[0]!=c.shownPair.slots[1]);
        // Cancellation severs the request but preserves both generations.
        auto previous=c.shownPair;
        assert(c.validateSwap(&combined));kick(combined);
        assert(c.pendingPair.slots[0]!=previous.slots[0] && c.pendingPair.slots[1]!=previous.slots[1]);
        unsigned slow=native_legacy_direct[3];
        c.cancelPair(false);c.removeValidated(&combined);c.transferred=false;
        ticks+=51000000;latchReady=false;
        assert(!c.pollPair() && !c.pollPair() && native_legacy_direct[3]==slow+1);
        assert(c.pairArmed && !c.latchRequest && c.shownPair.generation==previous.generation);
        latchReady=true;assert(c.pollPair());c.confirmPair();
        assert(!c.latchRequest && c.retireCalls==2);
        auto held=c.shownPair;
        if(failure==4) {
            auto tiny=makeReq(&cur,3200,2136,crop,crop);
            assert(!c.validateSwap(&tiny) && c.retireCalls==2);
        } else {
            src.failRead=failure==0;rejectPresent=failure==1;
            if(failure>=2){c.mapError=failure==2?-1:-2;assert(c.validateSwap(&combined));kick(combined);}
            else {assert(move(5,5));kick(req);}
            assert(c.retireCalls==3);rejectPresent=false;c.mapError=0;
        }
        assert(c.downgraded && !c.hwCursorOn && c.shownPair.generation==held.generation);
        assert(!c.validateSwap(&hide) && !gPanelBlanked && !native_legacy_panel_off && !blanks);
        assert(c.validateSwap(&first));kick(first);
        assert(c.shownPair.mask()==3 && c.pendingPair.mask()==1);ack();assert(c.shownPair.mask()==1);
        auto off=makeReq(nullptr,3200,2136,full,full,3,3,0);
        assert(c.validateSwap(&off) && gC.lastReason==5);kick(off);ack();
        assert(blanks==1 && !c.shownPair.mask() && native_legacy_panel_off);
        assert(c.validateSwap(&first));kick(first);ack();assert(!native_legacy_panel_off);
    }
    std::puts("PASS: pair merge, crop, producer wait, both completion masks, hide, copy/map/present failure and retry");

    // A real reject happens before enqueue. A different request then latches
    // behind a priority cursor hide. The family can only retire the head.
    {
        gC={};Display c;c.bootMapping=&bootMap;c.pairMode=c.hwCursorOn=true;
        IOMemoryDescriptor base(nullptr,3200*2136*4);
        FakeSurface desktop(&base,3200,2136,12800,base.len,0x42475241U,0);
        const uint32_t full[4]={0,0,3200,2136};
        auto bad=makeReq(nullptr,3200,2136,full,full,2,2,0,1);
        assert(!c.validateSwap(&bad) && !c.downgraded && gC.lastReason==6);
        assert(native_legacy_planes[Reject]==10 && native_legacy_planes[RejectOptions]==1);
        assert(native_legacy_planes[RejectDetail]==Display::PairInput::Options);
        assert(!gC.finishCalls && !c.isValidated(&bad));
        auto a=makeReq(&desktop,3200,2136,full,full);
        auto b=makeReq(nullptr,3200,2136,full,full,2,2,0);
        auto empty=makeReq(nullptr,3200,2136,full,full,0,0,0);
        assert(c.validateSwap(&a));c.pendingReq=&a;c.kickSwapQueue();
        assert(c.pairArmed && c.latchRequest==&a);
        // The first confirmed desktop allows cursor deltas to validate.
        c.confirmPair();c.latchRequest=nullptr;c.finishTransfer(&a,true,1111);
        gC={};assert(c.validateSwap(&a));c.pendingReq=&a;c.kickSwapQueue();
        assert(c.validateSwap(&b) && c.validateSwap(&empty) && c.validatedCount()==3);
        c.pendingReq=&b;c.following=&a;
        c.kickSwapQueue();assert(c.latchRequest==&a && !gC.finishCalls);
        unsigned before=submits;
        c.confirmPair();c.latchRequest=nullptr;c.finishTransfer(&a,true,12345);
        assert(!c.pendingReq && !c.transferred && !c.latchRequest && !c.isValidated(&a));
        assert(gC.finishCalls==2 && c.lastRetiredTime==12345 && submits==before);
        assert(native_legacy_planes[Deferred]==1 && native_legacy_planes[Resumed]==1);
        assert(native_legacy_planes[Reject]==10 && native_legacy_planes[RejectOptions]==1);
        c.pendingReq=&empty;c.kickSwapQueue();
        assert(gC.finishCalls==3 && !c.validatedCount() && !gPanelBlanked && !c.downgraded);
        // An internal head with no validation slot used to stop every kick.
        c.pendingReq=&b;c.following=&a;c.kickSwapQueue();
        assert(gC.finishCalls==4 && c.pairArmed && c.latchRequest==&a && submits==before+1);
        assert(native_legacy_planes[Adopted]==2);
        c.confirmPair();c.latchRequest=nullptr;
        gC.retireOk=false;c.finishTransfer(&a,true,23456);
        assert(c.transferred && c.fakeFenceTimer.delay && c.isValidated(&a));
        gC.retireOk=true;c.transferred=false;c.kickSwapQueue();
        assert(gC.finishCalls==5 && c.lastRetiredTime==23456 && !c.validatedCount() && submits==before+1);
        assert(c.validateSwap(&empty));c.pendingReq=&empty;
        gC.retireOk=false;c.kickSwapQueue();assert(c.transferred && c.isValidated(&empty));
        gC.retireOk=true;c.transferred=false;c.kickSwapQueue();
        assert(gC.finishCalls==6 && !c.lastRetiredTime && !c.validatedCount() && submits==before+1);
    }
    std::puts("PASS: reject=10, priority displacement, deferred completion, internal head and retry");

    /* === 1. Native 1:1 full-frame Mode 18 (3048x2032 BGRA) fast path === */
    {
        const uint64_t st = uint64_t(dispW) * 4 + 128;
        std::vector<unsigned char> buf(size_t(st * dispH), 0x11);
        IOMemoryDescriptor mem(buf.data(), buf.size());
        FakeSurface surf(&mem, dispW, dispH, st, buf.size(), 0x42475241U, 0);
        const uint32_t full[4] = {0, 0, dispW, dispH};
        auto req = makeReq(&surf, dispW, dispH, full, full, 1, 0, 0);
        gC = {};
        assert(d.validateSwap(&req) && gC.lastAccepted && gC.lastReason == 0);
        d.pendingReq = &req;
        d.kickOnce();
        assert(gC.directSlotCalls == 1 && d.flipCalls == 1 && !d.directBoot && d.latchRequest == &req);
        assert(gC.directToBootCalls == 0 && gC.gpuOfferCalls == 0 && gC.flushCalls == 0);
        /* Clean latch state for next test. */
        d.latchRequest = nullptr; d.transferred = false; d.removeValidated(&req);
    }

    /* === 2. Exact AirPlay Mode 37 letterbox: 1920x1080 -> (0, 159, 3048, 1714) on 3048x2032 === */
    {
        const uint32_t sw = 1920, sh = 1080;
        const uint64_t st = uint64_t(sw) * 4 + 128;
        std::vector<unsigned char> srcBuf(size_t(st * sh), 0);
        for (uint32_t y = 0; y < sh; ++y) {
            for (uint32_t x = 0; x < sw; ++x) {
                uint32_t px = 0xff000000U | ((y & 0xffU) << 16) | ((x & 0xffU) << 8) | (((x >> 8) ^ (y >> 8)) & 0xffU);
                std::memcpy(srcBuf.data() + uint64_t(y) * st + uint64_t(x) * 4, &px, 4);
            }
        }
        IOMemoryDescriptor mem(srcBuf.data(), srcBuf.size());
        FakeSurface surf(&mem, sw, sh, st, srcBuf.size(), 0x26424741U, 1); /* '&BGA' 1-plane */
        const uint32_t srcR[4] = {0, 0, sw, sh};
        const uint32_t dstR[4] = {0, 159, 3048, 1714};
        auto req = makeReq(&surf, dispW, dispH, srcR, dstR);
        gC = {};
        assert(d.validateSwap(&req) && gC.lastAccepted && gC.lastReason == 0);

        /* tryStageNext MUST NOT stage scaled swaps into DPU direct pipeline! */
        d.latchRequest = &req; d.nextUntaken = &req;
        d.tryStageNext();
        assert(d.stagedRequest == nullptr && gC.directSlotCalls == 0);
        d.latchRequest = nullptr; d.nextUntaken = nullptr;

        /* First kick while GPU is busy: must defer via gpuWrote without flipping to boot or mapping. */
        gC.gpuReady = false;
        d.pendingReq = &req;
        d.kickOnce();
        assert(d.transferred && gC.gpuWroteCalls == 1 && gC.directToBootCalls == 0 && gC.flushCalls == 0 && gC.finishCalls == 0);

        /* Second kick once GPU fence completes: must bypass directSlot & gpuOffer, flush cache, blit & retire! */
        gC.gpuReady = true;
        d.transferred = false;
        std::fill(bootFb.begin(), bootFb.end(), 0xcc);
        d.kickOnce();
        assert(gC.directSlotCalls == 0 && gC.gpuOfferCalls == 0);
        assert(gC.directToBootCalls == 1 && d.directBoot && d.shownSlot == -1);
        assert(mem.mapCalls == 1 && mem.lastMapOptions == (kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache));
        assert(gC.flushCalls == 1 && gC.finishCalls == 1 && gC.lastTransferStatus == kIOReturnSuccess);
        assert(!d.transferred);

        /* Verify EVERY pixel in the 3048x2032 framebuffer and untouched row padding! */
        const uint64_t stepX = (uint64_t(sw) << 32) / 3048;
        const uint64_t stepY = (uint64_t(sh) << 32) / 1714;
        for (uint32_t y = 0; y < dispH; ++y) {
            if (y < 159 || y >= 159 + 1714) {
                for (uint32_t x = 0; x < dispW; ++x) {
                    uint32_t got = 0;
                    std::memcpy(&got, bootFb.data() + uint64_t(y) * dstStride + uint64_t(x) * 4, 4);
                    assert(got == 0xff000000U);
                }
            } else {
                const uint32_t dy = y - 159;
                const uint32_t sy = uint32_t(((uint64_t(dy) * stepY) + (stepY >> 1)) >> 32);
                assert(sy < sh);
                /* Check edges + stride sample across the row */
                for (uint32_t x = 0; x < dispW; x += (x < 8 || x > dispW - 9 ? 1 : 37)) {
                    const uint32_t sx = uint32_t(((uint64_t(x) * stepX) + (stepX >> 1)) >> 32);
                    assert(sx < sw);
                    uint32_t got = 0, want = 0;
                    std::memcpy(&got, bootFb.data() + uint64_t(y) * dstStride + uint64_t(x) * 4, 4);
                    std::memcpy(&want, srcBuf.data() + uint64_t(sy) * st + uint64_t(sx) * 4, 4);
                    assert(got == want);
                }
            }
            for (uint64_t b = uint64_t(dispW) * 4; b < dstStride; ++b)
                assert(bootFb[size_t(uint64_t(y) * dstStride + b)] == 0xcc);
        }
    }

    /* === 3. RGhA scaled letterbox + truncated RGhA rejection === */
    {
        const uint32_t sw = 160, sh = 90;
        const uint64_t st8 = uint64_t(sw) * 8 + 64;
        std::vector<unsigned char> hBuf(size_t(st8 * sh), 0);
        uint16_t px[4] = {0x3c00, 0x3800, 0x3400, 0x3c00}; /* R=255, G=128, B=64 */
        for (uint32_t y = 0; y < sh; ++y)
            for (uint32_t x = 0; x < sw; ++x)
                std::memcpy(hBuf.data() + uint64_t(y) * st8 + uint64_t(x) * 8, px, 8);
        IOMemoryDescriptor mem8(hBuf.data(), hBuf.size());
        FakeSurface surf8(&mem8, sw, sh, st8, hBuf.size(), 0x52476841U, 0);
        const uint32_t srcR[4] = {0, 0, sw, sh}, dstR[4] = {100, 200, 2848, 1632};
        auto req = makeReq(&surf8, dispW, dispH, srcR, dstR);
        gC = {};
        assert(d.validateSwap(&req) && gC.lastAccepted && gC.lastReason == 0);
        d.pendingReq = &req;
        d.kickOnce();
        assert(gC.finishCalls == 1 && gC.lastTransferStatus == kIOReturnSuccess);
        uint32_t marginPx = 0, activePx = 0;
        std::memcpy(&marginPx, bootFb.data() + uint64_t(200) * dstStride + uint64_t(99) * 4, 4);
        std::memcpy(&activePx, bootFb.data() + uint64_t(200) * dstStride + uint64_t(100) * 4, 4);
        assert(marginPx == 0xff000000U && activePx == 0xffff8040U);

        /* Truncated RGhA (4 bytes/pixel stride instead of 8): MUST reject! */
        const uint64_t st4 = uint64_t(sw) * 4;
        std::vector<unsigned char> shortBuf(size_t(st4 * sh), 0);
        IOMemoryDescriptor memShort(shortBuf.data(), shortBuf.size());
        FakeSurface surfBad(&memShort, sw, sh, st4, shortBuf.size(), 0x52476841U, 0);
        auto badReq = makeReq(&surfBad, dispW, dispH, srcR, dstR);
        gC = {};
        assert(!d.validateSwap(&badReq) && !gC.lastAccepted && gC.lastReason == 4 && gC.surfRejectedCalls == 1);
    }

    /* === 4. Validation rejections: OOB/overflow/zero/options/dims/multi-layer/non-black/format === */
    {
        const uint32_t sw = 1920, sh = 1080;
        const uint64_t st = uint64_t(sw) * 4 + 128; /* padded stride proves srcRect is bounded by surfW, not stride */
        std::vector<unsigned char> buf(size_t(st * sh), 0);
        IOMemoryDescriptor mem(buf.data(), buf.size());
        FakeSurface surf(&mem, sw, sh, st, buf.size(), 0x42475241U, 0);
        const uint32_t okS[4] = {0, 0, sw, sh}, okD[4] = {0, 159, 3048, 1714};

        auto checkRej = [&](const OriginalLegacySwapRequest &r, unsigned expectReason) {
            gC = {};
            assert(!d.validateSwap(&r) && !gC.lastAccepted && gC.lastReason == expectReason);
        };
        /* OOB dstRect */
        const uint32_t dOobY[4] = {0, 159, 3048, 1874};
        checkRej(makeReq(&surf, dispW, dispH, okS, dOobY), 3);
        const uint32_t dWrap[4] = {UINT32_MAX, 0, 2, 10};
        checkRej(makeReq(&surf, dispW, dispH, okS, dWrap), 3);
        const uint32_t dZero[4] = {0, 0, 0, 100};
        checkRej(makeReq(&surf, dispW, dispH, okS, dZero), 3);
        /* OOB / zero / overflow srcRect */
        const uint32_t sZero[4] = {0, 0, 100, 0};
        checkRej(makeReq(&surf, dispW, dispH, sZero, okD), 3);
        const uint32_t sWrap[4] = {0, UINT32_MAX, 10, 2};
        checkRej(makeReq(&surf, dispW, dispH, sWrap, okD), 3);
        const uint32_t sOob[4] = {10, 0, 1911, 1080};
        checkRej(makeReq(&surf, dispW, dispH, sOob, okD), 4);
        /* Non-zero options[0..2] */
        checkRej(makeReq(&surf, dispW, dispH, okS, okD, 0x80000001U, 0x80000000U, 0xff000000U, 1, 0, 0), 3);
        checkRej(makeReq(&surf, dispW, dispH, okS, okD, 0x80000001U, 0x80000000U, 0xff000000U, 0, 1, 0), 3);
        checkRej(makeReq(&surf, dispW, dispH, okS, okD, 0x80000001U, 0x80000000U, 0xff000000U, 0, 0, 1), 3);
        /* Mismatched dims */
        checkRej(makeReq(&surf, 1920, 1080, okS, okD), 3);
        /* Two layers / non-black bg */
        checkRej(makeReq(&surf, dispW, dispH, okS, okD, 3, 0, 0, 0, 0, 0, &surf), 2);
        checkRej(makeReq(&surf, dispW, dispH, okS, okD, 0x80000001U, 0x80000000U, 0xffff0000U), 2);
        /* Truncated descriptor */
        IOMemoryDescriptor memSmall(buf.data(), buf.size() - 1);
        FakeSurface surfSmall(&memSmall, sw, sh, st, buf.size(), 0x42475241U, 0);
        checkRej(makeReq(&surfSmall, dispW, dispH, okS, okD), 4);
        /* Unsupported pixel format */
        FakeSurface surfYuv(&mem, sw, sh, st, buf.size(), 0x34323076U, 2);
        checkRej(makeReq(&surfYuv, dispW, dispH, okS, okD), 4);
        assert(native_legacy_formats[4] == 0x34323076U);
        /* Blank swap still accepted with reason=5 */
        const uint32_t z[4] = {0, 0, 0, 0};
        auto blankReq = makeReq(nullptr, dispW, dispH, z, z, 0x8000000fU, 0x8000000fU, 0xff000000U);
        gC = {};
        assert(d.validateSwap(&blankReq) && gC.lastAccepted && gC.lastReason == 5);
    }

    /* === 5. finishTransfer never wedges transferred=true when retirement is enabled and retireSwap fails === */
    {
        const uint32_t z[4] = {0, 0, 0, 0};
        auto r1 = makeReq(nullptr, dispW, dispH, z, z, 0x8000000fU, 0x8000000fU, 0xff000000U);
        auto r2 = makeReq(nullptr, dispW, dispH, z, z, 0x8000000fU, 0x8000000fU, 0xff000000U);

        /* Retirement enabled, queue head already moved to r2 -> clears transferred and kicks r2. */
        gC = {};
        gC.cpuPresentArg = 1;
        gC.retireOk = false;
        d.addValidated(&r1);
        d.transferred = true;
        d.timedKickDeferred = true;
        d.pendingReq = &r2;
        d.finishTransfer(&r1, false, 100);
        assert(!d.transferred && !d.timedKickDeferred && !d.isValidated(&r1) && gC.kickCalls == 1);

        /* Retirement enabled, queue head still r1 -> clears transferred without self-recursing kickSwapQueue. */
        gC = {};
        gC.cpuPresentArg = 1;
        gC.retireOk = false;
        d.addValidated(&r1);
        d.transferred = true;
        d.pendingReq = &r1;
        d.finishTransfer(&r1, false, 100);
        assert(!d.transferred && !d.isValidated(&r1) && gC.kickCalls == 0);

        /* Retirement explicitly disabled by boot-args (cpuPresentArg=0, force=false) -> preserves bring-up latch. */
        gC = {};
        gC.cpuPresentArg = 0;
        gC.retireOk = false;
        d.addValidated(&r1);
        d.transferred = true;
        d.pendingReq = &r2;
        d.finishTransfer(&r1, false, 100);
        assert(d.transferred && gC.kickCalls == 0);
        d.transferred = false;
        d.removeValidated(&r1);
        d.pendingReq = nullptr;
    }

    fakeOps.abiVersion=2;
    fakeOps.canScanout=[](void *,const native_dpu::LayerDesc *layers,unsigned n){
        unsigned pipes=0;
        for(unsigned i=0;i<n;++i)if(layers[i].active){
            const auto &g=layers[i].geom;
            pipes+=1+(g.dx<1600 && g.dx+g.dw>1600);
        }
        return pipes<=7;
    };
    fakeOps.reserveScanout=[](void *,const native_dpu::SurfaceKey *,unsigned n){reserved=n;};
    fakeOps.presentWithBackground=[](void *,const native_dpu::LayerDesc *l,unsigned n,unsigned bg,bool,uint64_t *) {
        assert(n>=2 && n<=4);
        for(unsigned i=0;i<n;++i)if(l[i].active)assert(l[i].iova && l[i].surface.mappingSerial);
        ++submits;submittedBg=bg;return true;
    };
    for(unsigned n=2;n<=4;++n) {
        gC={};gC.gpuReady=true;blanks=0;
        Display q{};q.bootMapping=&bootMap;q.pairMode=q.hwCursorOn=q.v2Layers=true;q.layerLimit=n;
        Display::LayerDelta plans[32]{};q.deltas=plans;
        std::vector<IOMemoryDescriptor> memory(9,IOMemoryDescriptor(nullptr,3200*2136*4));
        std::vector<FakeSurface> surfaces;
        for(auto &mem:memory)surfaces.emplace_back(&mem,3200,2136,12800,mem.len,0x42475241U,0);
        const unsigned mask=(1u<<n)-1;
        const uint32_t full[4]={0,0,3200,2136};
        auto frame=[&](unsigned offset,unsigned update,bool crossing=false) {
            auto r=makeReq(update&1?&surfaces[offset]:nullptr,3200,2136,full,full,update,update,0);
            for(unsigned i=1;i<n;++i)if(update&(1u<<i)) {
                OSObject *surface=&surfaces[offset+i];
                const uint32_t src[4]={0,0,64,64},dst[4]={crossing?1580u:100*i,20,64,64};
                memcpy(r.raw+kRequestSurfaces+i*8,&surface,8);
                memcpy(r.raw+kRequestRect0+i*16,src,16);memcpy(r.raw+kRequestRect1+i*16,dst,16);
            }
            return r;
        };
        auto kick=[&](OriginalLegacySwapRequest &r){q.pendingReq=&r;q.transferred=false;q.kickOnce();};
        auto confirm=[&](){
            assert(q.pairArmed && q.latchRequest==q.pendingReq);
            const auto *r=q.latchRequest;q.confirmPair();q.latchRequest=nullptr;q.pendingSlot=-1;
            const unsigned before=gC.finishCalls;q.finishTransfer(r,true,111);
            assert(gC.finishCalls==before+1 && !q.isValidated(r));
        };
        auto fill=makeReq(nullptr,3200,2136,full,full,0x80000000,0x80000000,0xff012345);
        assert(q.validateSwap(&fill));kick(fill);confirm();
        assert(!q.shownPair.mask() && submittedBg==0xff012345 && !blanks && !gPanelBlanked);
        auto base=frame(0,1),upper=frame(0,mask&~1u);
        assert(q.validateSwap(&base));q.pendingReq=&base;
        assert(q.validateSwap(&upper) && native_legacy_planes[ValidatedMask]==mask);
        kick(base);confirm();kick(upper);confirm();assert(q.shownPair.mask()==mask);
        auto next=frame(4,mask);assert(q.validateSwap(&next));
        gC.gpuReady=false;kick(next);
        assert(!q.pairArmed && reserved==n && waited==n);
        if(n==4) {
            for(int i=0;i<8;++i)assert(q.slotProtected(i));
            assert(q.directSlot(&surfaces[8],&memory[8])<0);
        }
        gC.gpuReady=true;kick(next);assert(q.pairArmed && q.pendingPair.mask()==mask);
        for(unsigned i=0;i<n;++i)assert(q.shownPair.slots[i]!=q.pendingPair.slots[i]);
        confirm();
        auto hide=makeReq(nullptr,3200,2136,full,full,2,2,0);
        assert(q.validateSwap(&hide));kick(hide);confirm();assert(q.shownPair.mask()==(mask&~2u));
        auto bg=makeReq(nullptr,3200,2136,full,full,0x80000000,0x80000000,0xffaabbcc);
        assert(q.validateSwap(&bg));kick(bg);confirm();assert(submittedBg==0xffaabbcc && !blanks);
        auto restore=frame(4,2);assert(q.validateSwap(&restore));kick(restore);confirm();
        assert(q.shownPair.mask()==mask && submittedBg==0xffaabbcc);
        auto bad=frame(0,mask,true);
        if(n<4)surfaces[1].fmt=0x34323076;
        assert(!q.validateSwap(&bad) && q.downgraded && q.shownPair.mask()==mask && !blanks);
        auto retry=frame(0,1);assert(q.validateSwap(&retry));kick(retry);
        assert(q.pendingPair.mask()==1 && q.shownPair.mask()==mask);confirm();
        assert(q.shownPair.mask()==1 && !blanks && !gC.directToBootCalls);
        latchReady=false;q.cancelPair(true);
        assert(q.pairArmed && q.shownPair.mask()==1 && blanks==1);
        latchReady=true;q.cancelPair(true);
        assert(!q.pairArmed && !q.shownPair.mask() && blanks==1 && !reserved);
    }
    std::puts("PASS: explicit 2/3/4, queued deltas, four shown + four pending, retry, holes, background and held downgrade");
    std::puts("PASS: NativeLegacyDisplay validateSwap/tryStageNext/kickOnce/finishTransfer verification");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='gop-scaled-swap-') as directory:
    root = Path(directory)
    (root / 'stats.inc').write_text(extract_method('extern "C" {uint32_t native_legacy_planes', 'enum CursorCounter'))
    tracking = (extract_method('    static constexpr unsigned kValidationCapacity=', '    static uint64_t nowUs()') +
                extract_method('    unsigned validatedCount()', '    void stat(') +
                extract_method('    bool validationInFlight(', '    const OriginalLegacySwapRequest *gpuRequest='))
    (root / 'methods.inc').write_text('\n'.join([tracking, cursor_methods, extract_method('    bool pollPair()', '    void latchTick()'), stage_method, kick_host, retire_en_method, finish_method, validate_method]))
    (root / 'test.cpp').write_text(harness)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    '-I', str(repo),
                    str(root / 'test.cpp'), '-o', str(root / 'test')], check=True)
    subprocess.run([str(root / 'test')], check=True)
