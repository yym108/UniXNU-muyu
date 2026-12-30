// SPDX-License-Identifier: BSD-2-Clause-Patent
// DPU9 display backend for Xiaomi Pad 7 Pro (muyu, SM8635).
//
// Registers with GopFramebuffer's NativeDpuBackend.h interface and uses the shared
// SM8550 DPU 9.0 kit (Sm8550Dpu9Catalog/Planes/Color/Sync.h) to provide:
//   - 2-LM / 7-pipe (3200x2136, 1600 px/LM)
//   - Linear composition with solo VIG0/1 and DMA0..4
//   - QSEED4 v3.2 scaling, NV12/P010 CSC10, 10-bit l10r, FP16 RGhA
//   - UBWC 4.0 (MDSS+0x58 readback + FDT highest_bank_bit) and per-pipe error counters
//   - Same-layout FetchLayout fast-flip (address + CTL_FLUSH only)
//   - DSPP PCC/GC/IGC/Dither helpers and GPU<->DPU scanout sync (RecoveryDrain,
//     ProofCache, ScanoutWaitCoordinator, DeferredFenceQuery)
//   - VFP-scheduled DSI DCS (DSI_DMA_SCHEDULE_CTRL @ DSI + 0x100)
//
// All MMIO mappings align down to PAGE_SIZE so this driver works identically on
// 16 KiB CPU + 4 KiB GPU hybrid kernels and 4 KiB CPU kernels.

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "NativeDpuBackend.h"
#include "dpu/Sm8550Dpu9Catalog.h"
#include "dpu/Sm8550Dpu9Planes.h"
#include "dpu/Sm8550Dpu9Color.h"
#include "dpu/Sm8550Dpu9Sync.h"

#ifndef SHENG_DPU9_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSharedPtr.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#else
#include "../drivers/Adreno740/tests/XnuMemoryFixture.h"
#endif

namespace {

constexpr uint32_t kShengPanelWidth  = 3200u;
constexpr uint32_t kShengPanelHeight = 2136u;
constexpr uint8_t  kShengPanelMixers = 2u;
constexpr uint32_t kShengDscSliceW   = 800u;
constexpr uint32_t kShengDscSliceH   = 16u;
constexpr uint64_t kShengSplashBase  = 0xe3940000ull;
constexpr uint32_t kShengDefaultHz   = 120u;
constexpr uint32_t kDsiDmaSchedCtrl  = 0x0100u;

// NT36532E video-mode vertical timing constants (vertical sync + back porch).
constexpr uint32_t kNt36532eVpw = 2u;
constexpr uint32_t kNt36532eVbp = 14u;

// SM8550 DPU 9.0 / MDSS UBWC 4.0 register offsets & bitfields (aligned with
// ianchb/sm8550-mainline: drivers/gpu/drm/msm/registers/display/mdss.xml,
// drivers/gpu/drm/msm/msm_mdss.c, include/linux/soc/qcom/ubwc.h,
// drivers/soc/qcom/ubwc_config.c, drivers/gpu/drm/msm/disp/dpu1/dpu_hw_sspp.c).
constexpr uint32_t kMdssUbwcDecHwVer     = 0x0058u;
constexpr uint32_t kMdssUbwcStaticReg    = 0x0144u;
constexpr uint32_t kMdssUbwcCtrl2Reg     = 0x0150u;
constexpr uint32_t kMdssUbwcPredModeReg  = 0x0154u;
constexpr uint32_t kSsppSwPixExtC0Lr     = 0x0100u;
constexpr uint32_t kSsppSwPixExtC0Tb     = 0x0104u;
constexpr uint32_t kSsppSwPixExtC0Req    = 0x0108u;
constexpr uint32_t kSsppSwPixExtC1Lr     = 0x0110u;
constexpr uint32_t kSsppSwPixExtC1Tb     = 0x0114u;
constexpr uint32_t kSsppSwPixExtC1Req    = 0x0118u;
constexpr uint32_t kSsppSwPixExtC3Lr     = 0x0120u;
constexpr uint32_t kSsppSwPixExtC3Tb     = 0x0124u;
constexpr uint32_t kSsppSwPixExtC3Req    = 0x0128u;
constexpr uint32_t kDpuFetchCfgReset     = 0x00000087u;
constexpr uint32_t kMdpOpBwcEn           = 1u << 0;
constexpr uint32_t kMdpOpPeOverride      = 1u << 31;
constexpr uint32_t kUbwcFetchMode        = 2u << 30;
constexpr uint32_t kUbwcBgraUnpackWzyx   = 0x03010002u;
constexpr uint32_t kUbwcStaticCtrlRgb40  = 1u << 30;
constexpr uint32_t kUbwcErrClearBit      = 1u << 31;

// Mainline msm_mdss_6x_setup_ubwc() encoding for MDSS_UBWC_STATIC (0x144).
constexpr uint32_t encodeMainlineMdssUbwcStatic(uint32_t swizzle, uint32_t hbb,
                                                bool bankSpread, bool macrotile) {
    const uint32_t hbbEnc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return (swizzle & 0x7u) |
           (bankSpread ? (1u << 3) : 0u) |
           ((hbbEnc & 0x7u) << 4) |
           (macrotile ? (1u << 12) : 0u);
}

// Mainline qcom_ubwc_version_tag() encoding for MDSS_UBWC_CTRL_2 (0x150).
// SM8550 uses UBWC 4.0 encoding (ubwc_config.c: ubwc_4_0_hbb16 -> tag 2),
// even though MDSS_UBWC_DEC_HW_VERSION reports a 4.3-capable decoder (0x40030001).
constexpr uint32_t mainlineUbwcCtrl2Tag(uint32_t decHwVer) {
    (void)decHwVer;
    return 2u; // UBWC 4.0
}

// Mainline dpu_hw_sspp.c SSPP_FETCH_CONFIG (0x48) encoding for UBWC fetch.
constexpr uint32_t encodeMainlineFetchConfig(uint32_t hbb) {
    const uint32_t hbbEnc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return kDpuFetchCfgReset | (hbbEnc << 18);
}

extern "C" void syncUbwcDiag(void);
extern "C" unsigned native_adreno_dpu_ubwc_mode(void);
extern "C" uint32_t uke_dpu9_planes[3];
constexpr uint32_t kSsppMultirectOp   = 0x0170u; // solo only
constexpr uint32_t kCtlFlushCtl       = 1u << 17;

// CTL flush bits for Layer Mixers 0..1.
// Note: BIT(31) in CTL_FLUSH is the CTL_INTF_FLUSH summary bit in DPU 9.0
// (dpu_hw_ctl.c); it only clears once CTL_INTF_FLUSH is also written and cleared.
// Setting it without programming CTL_INTF_FLUSH keeps CTL_FLUSH & pendingFlushMask
// permanently non-zero, forcing every direct flip into the 50 ms latch timeout (20 FPS).
constexpr uint32_t kCtlFlushLm0       = 1u << 6;
constexpr uint32_t kCtlFlushLm1       = 1u << 7;

// MMIO abstraction (real IODeviceMemory in kernel, mock register bank in host tests).
struct MmioOps {
    void *cookie;
    uint32_t (*rdMdss)(void *cookie, uint32_t off);
    void     (*wrMdss)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdMdp)(void *cookie, uint32_t off);
    void     (*wrMdp)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdDsi)(void *cookie, unsigned dsiIdx, uint32_t off);
    void     (*wrDsi)(void *cookie, unsigned dsiIdx, uint32_t off, uint32_t val);
    uint64_t (*nowAbs)(void *cookie);
    uint32_t (*fdtHbb)(void *cookie);
    void     (*barrier)(void *cookie);
};

#ifndef SHENG_DPU9_HOST_TEST
struct MmioRegion {
    OSSharedPtr<IOMemoryMap> map;
    volatile uint8_t *va = nullptr;

    bool mapPhys(uint64_t phys, uint64_t bytes) {
        const uint64_t pageMask = uint64_t(PAGE_SIZE) - 1u;
        const uint64_t offset = phys & pageMask;
        const uint64_t span = (bytes + offset + pageMask) & ~pageMask;
        IODeviceMemory *mem = IODeviceMemory::withRange(phys - offset, span);
        if (!mem) return false;
        map = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
        mem->release();
        va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress() + offset) : nullptr;
        return va != nullptr;
    }

    void unmap() {
        map.reset();
        va = nullptr;
    }

    uint32_t rd32(uint32_t off) const {
        return va ? *reinterpret_cast<const volatile uint32_t *>(va + off) : 0u;
    }

    void wr32(uint32_t off, uint32_t val) const {
        if (va) *reinterpret_cast<volatile uint32_t *>(va + off) = val;
    }
};

struct KernelMmio {
    MmioRegion mdss;
    MmioRegion mdp;
    MmioRegion dsi[2];

    bool mapAll() {
        return mdss.mapPhys(sm8550_dpu9::kMdssPhysBase, sm8550_dpu9::kMdssRegionSize) &&
               mdp.mapPhys(sm8550_dpu9::kMdpPhysBase, sm8550_dpu9::kMdpRegionSize) &&
               dsi[0].mapPhys(sm8550_dpu9::kDsi0PhysBase, 0x1000u) &&
               dsi[1].mapPhys(sm8550_dpu9::kDsi1PhysBase, 0x1000u);
    }

    void unmapAll() {
        dsi[1].unmap();
        dsi[0].unmap();
        mdp.unmap();
        mdss.unmap();
    }
};

KernelMmio gKernelMmio;

uint32_t kRdMdss(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdss.rd32(off); }
void     kWrMdss(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdss.wr32(off, v); }
uint32_t kRdMdp(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdp.rd32(off); }
void     kWrMdp(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdp.wr32(off, v); }
uint32_t kRdDsi(void *c, unsigned i, uint32_t off) { return i < 2u ? static_cast<KernelMmio *>(c)->dsi[i].rd32(off) : 0u; }
void     kWrDsi(void *c, unsigned i, uint32_t off, uint32_t v) { if (i < 2u) static_cast<KernelMmio *>(c)->dsi[i].wr32(off, v); }
uint64_t kNowAbs(void *) { return mach_absolute_time(); }
void     kBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); }

uint32_t kFdtHbb(void *) {
    static const char *const kPaths[] = {
        "/soc@0/display-subsystem@ae00000",
        "/soc/display-subsystem@ae00000",
        "/chosen",
    };
    for (const char *path : kPaths) {
        IORegistryEntry *entry = IORegistryEntry::fromPath(path, gIODTPlane);
        if (!entry) continue;
        OSData *prop = OSDynamicCast(OSData, entry->getProperty("qcom,highest-bank-bit"));
        if (!prop) prop = OSDynamicCast(OSData, entry->getProperty("highest-bank-bit"));
        uint32_t hbb = 0u;
        if (prop && prop->getLength() == 4u) {
            memcpy(&hbb, prop->getBytesNoCopy(), 4u);
            // FDT cells are big-endian if raw; handle both little and big endian values in 14..16.
            if (hbb < 14u || hbb > 16u) {
                const uint32_t swapped = __builtin_bswap32(hbb);
                if (swapped >= 14u && swapped <= 16u) hbb = swapped;
            }
        }
        entry->release();
        if (prop) return hbb ? hbb : UINT32_MAX;
    }
    return 0u;
}
#endif

struct Dpu9State {
    MmioOps io{};
    sm8550_dpu9::PanelTopology topo{kShengPanelWidth, kShengPanelHeight, kShengPanelMixers};
    sm8550_dpu9::UbwcConfig ubwc{};
    sm8550_dpu9::UbwcErrorCounters ubwcErrors{};
    sm8550_dpu9::RecoveryDrain recoveryDrain{};
    sm8550_dpu9::ProofCache proofCache{};
    // The engine can still be reading the last confirmed frame during a flush.
    sm8550_dpu9::ScanoutWaitCoordinator waitCoord{}, latchedCoord{};
    sm8550_dpu9::DeferredFenceQuery deferredFence{};

    // Serialized by the display gate. Eight panel mappings and two prepared
    // halves of external slot 6. These are independent of the UBWC registry.
    native_dpu::SurfaceKey backing[10]{};
    native_dpu::SurfaceKey preparing[4]{};
    uint32_t preparingCount = 0;
    uint32_t frameStart[2]{};
    bool checkFrames = false, frameReset = false, explicitLayers = false;
    native_dpu::SurfaceKey lastByLayer[4]{};
    bool splitKnown = false, sourceSplit = false, pairLayout = false, linearOnly = false;
    uint32_t fetchConfig = 0, qosCtrl = 0;
    bool started = false;
    bool blanked = false;
    bool hasLayout = false;
    bool ubwcReady = false;
    uint32_t ubwcPipeMask = 0u;
    uint32_t ubwcDecVer = 0u;
    uint32_t ubwcMdss144 = 0u;
    uint32_t ubwcCtrl2 = 0u;
    uint32_t ubwcPred = 0u;
    uint32_t refreshHz = kShengDefaultHz;
    uint32_t defaultBgraFmt = 0x237ffu;
    uint32_t defaultBgraPat = 0x03020001u;
    uint32_t pendingFlushMask = 0u, lastFlushMask = 0u;
    uint64_t splashBase = kShengSplashBase;
    uint32_t dscSliceW = kShengDscSliceW;
    uint32_t dscSliceH = kShengDscSliceH;

    native_dpu::FetchLayout lastLayout{};
    sm8550_dpu9::rm::Plan lastPlan{};
    native_dpu::SurfaceKey liveKeys[native_dpu::kMaxLayers]{};
    uint32_t liveKeyCount = 0u;
    native_dpu::SurfaceKey stagedKeys[native_dpu::kMaxLayers]{};
    uint32_t stagedKeyCount = 0u;

    // Telemetry counters for diagnostics.
    uint32_t presents = 0u;
    uint32_t fastFlips = 0u;
    uint32_t fullPrograms = 0u;
    uint32_t latches = 0u;
    uint32_t ubwcFlips = 0u;
    uint32_t vfpDcsCount = 0u;
    uint32_t lastDsiSched = 0u;
};

Dpu9State gDpu9;
#ifdef SHENG_DPU9_HOST_TEST
IOLock hostKeyLock;
IOLock *keyLock = &hostKeyLock;
#else
IOLock *keyLock = nullptr;
#endif

// Lock order is registry -> keys. Never call back into Adreno while locked.
static void dpu9ReserveScanout(void *ctx, const native_dpu::SurfaceKey *keys, uint32_t count) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !keyLock || count > 4 || (count && !keys)) return;
    IOLockLock(keyLock);
    const bool dropped = st->preparingCount && !count;
    for (unsigned i = 0; i < count; ++i) st->preparing[i] = keys[i];
    st->preparingCount = count;
    IOLockUnlock(keyLock);
#ifndef SHENG_DPU9_HOST_TEST
    if (!&native_dpu_scanout_released) return;
#endif
    if (dropped) native_dpu_scanout_released();
}

static bool readFrames(const Dpu9State &st, uint32_t pair[2]) {
    if (!st.started || !st.io.rdMdp) return false;
    for (unsigned i = 0; i < 2; ++i) {
        const auto base = i ? sm8550_dpu9::kIntf2Base : sm8550_dpu9::kIntf1Base;
        if (!(st.io.rdMdp(st.io.cookie,base) & 1u)) return false;
        pair[i] = st.io.rdMdp(st.io.cookie,base+0xac);
    }
    return true;
}

static uint32_t dpu9FrameCounter(void *ctx) {
    uint32_t pair[2];
    if (!ctx || !readFrames(*static_cast<Dpu9State *>(ctx),pair)) return 0;
    return int32_t(pair[1]-pair[0]) >= 0 ? pair[0] : pair[1];
}

static void convertLayers(const native_dpu::LayerDesc *layers, uint32_t count,
                          bool active[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::Geometry geom[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::Video video[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::UbwcSurface ubwc[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::rm::LayerCaps caps[sm8550_dpu9::kMaxLayers]) {
    const uint32_t n = count < sm8550_dpu9::kMaxLayers ? count : sm8550_dpu9::kMaxLayers;
    for (uint32_t i = 0; i < sm8550_dpu9::kMaxLayers; ++i) {
        active[i] = false;
        geom[i] = {};
        video[i] = {};
        ubwc[i] = {};
        caps[i] = {false};
    }
    for (uint32_t i = 0; i < n; ++i) {
        const auto &L = layers[i];
        active[i] = L.active;
        if (!L.active) continue;
        geom[i] = {L.geom.sx, L.geom.sy, L.geom.sw, L.geom.sh,
                   L.geom.dx, L.geom.dy, L.geom.dw, L.geom.dh};
        video[i] = {L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                    L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
        ubwc[i] = {L.ubwc.active, L.ubwc.pixelOffset, L.ubwc.pixelPitch, L.ubwc.flagPitch, L.ubwc.totalBytes};
        caps[i] = {false};
    }
}

// A descriptor may only reference the exact mapping installed by GOP. In
// particular, an address somewhere in the external window is insufficient.
static bool validBacking(const Dpu9State &st, const native_dpu::LayerDesc &l, unsigned layer) {
    const auto &k = l.surface;
    if (st.explicitLayers && !k.mappingSerial) return false;
    if (!k.first || !k.middle || !k.last || !k.pages || k.pages > 8192 || k.iova != l.iova) return false;
    for (unsigned i = 0; i < (layer == 1 && !st.explicitLayers ? 10u : 8u); ++i) {
        const auto &b = st.backing[i];
        if (b.iova == k.iova && b.pages == k.pages && b.first == k.first && b.middle == k.middle &&
            b.last == k.last && b.mappingSerial == k.mappingSerial) return true;
    }
    return false;
}

static bool planPair(const Dpu9State &st, const native_dpu::LayerDesc *layers, unsigned count,
                     sm8550_dpu9::rm::Plan &plan, bool query) {
    if (!st.splitKnown || (!layers[0].active && !st.explicitLayers) ||
        (layers[0].active && !(layers[0].geom == native_dpu::Geometry{0,0,3200,2136,0,0,3200,2136}))) return false;
    bool active[4]{};
    sm8550_dpu9::Geometry geom[4]{};
    for (unsigned i = 0; i < count; ++i) {
        const auto &l = layers[i];
        if (l.cursorMask || l.cursorFlush || l.ubwc.active || l.video.enabled()) return false;
        if (!l.active) continue;
        const auto &g = l.geom;
        if (l.format != native_dpu::kFmtBgra8 || g.scaled() || !g.dw || !g.dh ||
            uint64_t(g.sy)+g.sh > 16384 || uint64_t(g.dx)+g.dw > 3200 || uint64_t(g.dy)+g.dh > 2136 ||
            (l.stride & 3) || l.stride > 65535 || (uint64_t(g.sx)+g.sw)*4 > l.stride ||
            (uint64_t(g.sy)+g.sh)*l.stride > uint64_t(l.surface.pages)*4096 ||
            !l.surface.pages || l.surface.pages > native_dpu::kMaxSlotPages) return false;
        // Unmapped requests carry only a page budget during validateSwap.
        const bool estimate = query && st.explicitLayers && !l.iova && !l.surface.iova &&
                              !l.surface.first && !l.surface.mappingSerial;
        if (!estimate && !validBacking(st,l,i)) return false;
        if (i && !layers[0].active) return false;
        active[i] = true;
        geom[i] = {g.sx,g.sy,g.sw,g.sh,g.dx,g.dy,g.dw,g.dh};
    }
    return sm8550_dpu9::rm::allocateMuyu(active,geom,plan);
}

static bool validateAndPlan(const Dpu9State &st, const native_dpu::LayerDesc *layers, uint32_t count,
                            sm8550_dpu9::rm::Plan &plan, bool query = false) {
    if (!layers || !count || count > (st.explicitLayers ? 4u : 2u)) return false;
    if (count >= 2) return planPair(st,layers,count,plan,query);
    if (!layers[0].active || (st.explicitLayers && layers[0].video.enabled())) return false;
    bool active[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::Geometry geom[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::Video video[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::UbwcSurface ubwc[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::rm::LayerCaps caps[sm8550_dpu9::kMaxLayers];
    convertLayers(layers, count, active, geom, video, ubwc, caps);

    for (uint32_t i = 0; i < count; ++i) {
        if (!layers[i].active) continue;
        const auto &L = layers[i];
        if (!L.iova) return false;
        if (L.video.enabled()) {
            if (!sm8550_dpu9::isVideoFourcc(L.format)) return false;
            sm8550_dpu9::Qseed4Config qcfg{};
            if (!sm8550_dpu9::computeQseed4Config(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh, true, qcfg))
                return false;
        } else {
            sm8550_dpu9::PixelFormat pf{};
            if (!sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf))
                return false;
            if (L.ubwc.active) {
                if (!st.ubwcReady || !native_adreno_dpu_ubwc_mode() || L.format != native_dpu::kFmtBgra8 ||
                    !sm8550_dpu9::ubwcCovers(L.ubwc.totalBytes, L.ubwc.pixelOffset, L.ubwc.pixelPitch,
                                             L.ubwc.flagPitch, uint64_t(L.geom.sx) + L.geom.sw,
                                             uint64_t(L.geom.sy) + L.geom.sh))
                    return false;
            } else if (!L.stride || L.stride < L.geom.sw * pf.bpp) {
                return false;
            }
            if (geom[i].scaled()) {
                sm8550_dpu9::Qseed4Config qcfg{};
                if (!sm8550_dpu9::computeQseed4Config(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh, false, qcfg))
                    return false;
            }
        }
    }
    return sm8550_dpu9::rm::allocate(st.topo, active, geom, video, caps, false, false, plan) &&
           !(plan.pipeMask & ~0x1f3u) && !plan.usesMr;
}

static void programPipeAddresses(Dpu9State &st, const sm8550_dpu9::rm::Assign &a,
                                 const native_dpu::LayerDesc &L) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    if (L.video.enabled()) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.video.yBase);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova + L.video.uvBase);
    } else if (L.ubwc.active) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    } else {
        const uint32_t addrReg = (a.rect == 0u) ? sm8550_dpu9::kSsppSrc0Addr : sm8550_dpu9::kSsppSrc1Addr;
        st.io.wrMdp(st.io.cookie, base + addrReg, L.iova);
    }
}

static void programPipeFull(Dpu9State &st, const sm8550_dpu9::rm::Assign &a,
                            const native_dpu::LayerDesc &L) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    const uint32_t sliceW = st.topo.sliceWidth();
    const uint32_t outW = uint32_t(a.ox1 - a.ox0);
    const uint32_t outH = uint32_t(a.oy1 - a.oy0);
    const uint32_t lmX = st.pairLayout && st.sourceSplit ? a.ox0 : a.ox0 - uint32_t(a.slice) * sliceW;
    const uint32_t lmY = a.oy0;

    // Proportional source crop for multi-LM horizontal split.
    const uint32_t srcRelX = L.geom.dw ? uint32_t((uint64_t(a.ox0 - L.geom.dx) * L.geom.sw) / L.geom.dw) : 0u;
    const uint32_t srcW = L.geom.dw ? uint32_t((uint64_t(outW) * L.geom.sw) / L.geom.dw) : outW;
    const uint32_t srcH = L.geom.sh;
    const uint32_t srcX = L.geom.sx + srcRelX;
    const uint32_t srcY = L.geom.sy;

    if (a.rect == 0u) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcSize,    (srcH << 16) | srcW);
        if (!st.pairLayout) st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcImgSize, (L.geom.sh << 16) | L.geom.sw);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcXy,      (srcY << 16) | srcX);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutSize,    (outH << 16) | outW);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutXy,      (lmY << 16) | lmX);

        uint32_t opMode = 0u;
        if (L.video.enabled()) {
            const sm8550_dpu9::Video v{L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                                       L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, (v.uvPitch << 16) | v.yPitch);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, sm8550_dpu9::encodeVideoSrcFormat(v));
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, 0x03020001u);

            const auto csc = sm8550_dpu9::encodeCsc10Regs(v);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, csc.opMode);
            for (unsigned j = 0; j < 5u; ++j)
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10CoeffBase + j * 4u, csc.coeff[j]);
        } else {
            sm8550_dpu9::PixelFormat pf{};
            (void)sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf);
            const uint32_t pBit = 1u << a.pipe;
            if (L.ubwc.active) {
                // Mainline dpu_hw_sspp.c (UBWC 4.0 RGB + WZYX unpack).
                const uint32_t reqSize = (srcH << 16) | srcW;
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.ubwc.pixelPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.ubwc.flagPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat | kUbwcFetchMode);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, kUbwcBgraUnpackWzyx);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, kUbwcStaticCtrlRgb40);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig,
                            encodeMainlineFetchConfig(st.ubwc.highestBankBit));
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Req, reqSize);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Req, reqSize);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Req, reqSize);
                opMode |= kMdpOpBwcEn | kMdpOpPeOverride;
                st.ubwcPipeMask |= pBit;
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
            } else {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, pf.unpackPattern);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.stride);
                if (st.pairLayout) {
                    opMode = kMdpOpPeOverride;
                    for (uint32_t ext = 0x100; ext <= 0x120; ext += 0x10) {
                        st.io.wrMdp(st.io.cookie, base + ext, 0);
                        st.io.wrMdp(st.io.cookie, base + ext + 4, 0);
                        st.io.wrMdp(st.io.cookie, base + ext + 8, (srcH << 16) | srcW);
                    }
                    if (sm8550_dpu9::rm::isVig(a.pipe))
                        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, 0);
                    else st.io.wrMdp(st.io.cookie, base + 0x6c, st.qosCtrl);
                }
                if (st.pairLayout || (st.ubwcPipeMask & pBit)) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig, st.pairLayout ? st.fetchConfig : kDpuFetchCfgReset);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
                    st.ubwcPipeMask &= ~pBit;
                }
            }
            if (pf.isFp16) {
                const auto srcTr = static_cast<sm8550_dpu9::Transfer>(L.transfer);
                const uint32_t fpOp = sm8550_dpu9::fp16OpMode(srcTr, sm8550_dpu9::Transfer::Sdr);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, fpOp);
            }
        }
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcOpMode, opMode);

        // QSEED4 v3.2 programming on VIG pipes.
        if (sm8550_dpu9::rm::isVig(a.pipe)) {
            sm8550_dpu9::Qseed4Config qcfg{};
            if (sm8550_dpu9::computeQseed4Config(srcW, srcH, outW, outH, L.video.enabled(), qcfg)) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, qcfg.opMode);
                if (qcfg.enabled) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x10u, qcfg.phaseStepX);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x14u, qcfg.phaseStepY);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x20u, (qcfg.preloadY << 16) | qcfg.preloadX);
                }
            }
        }
        st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, 0u);
    }
    programPipeAddresses(st, a, L);
}

static void programCtl0Mixers(Dpu9State &st, const sm8550_dpu9::rm::Plan &plan, bool blank,
                              uint32_t cursorMask = 0, uint32_t cursorFlush = 0, uint32_t argb = 0xff000000u) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    uint32_t fetchActive = 0u;
    uint32_t flushMask = kCtlFlushLm0 | kCtlFlushLm1 | cursorFlush;
    if (st.pairLayout || blank || cursorMask || cursorFlush) flushMask |= kCtlFlushCtl;
    if (st.pairLayout && st.hasLayout) {
        // Include pipes detached by hide, seam exit, or blank.
        for (unsigned i = 0; i < st.lastPlan.count; ++i) {
            const unsigned pipe = st.lastPlan.items[i].pipe;
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(pipe);
            if (st.explicitLayers && (blank || !(plan.pipeMask & (1u << pipe)))) {
                const auto base = sm8550_dpu9::ssppBase(pipe);
                st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, 0);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, 0);
            }
        }
    }

    for (unsigned s = 0; s < st.topo.mixers; ++s) {
        uint32_t ext[5] = {};
        if (st.pairLayout || cursorMask || cursorFlush || blank) ext[0] = 1u << 24;
        const uint32_t lm = sm8550_dpu9::lmBase(s);
        auto expand = [](uint32_t c) { c &= 255; return (c << 4) | (c >> 4); };
        const bool color = !blank && (argb & 0xffffffu);
        st.io.wrMdp(st.io.cookie, lm + sm8550_dpu9::kLmBorderColor0,
                     color ? expand(argb >> 8) | (expand(argb) << 16) : 0);
        st.io.wrMdp(st.io.cookie, lm + sm8550_dpu9::kLmBorderColor1,
                     color ? expand(argb >> 16) | (expand(argb >> 24) << 16) : 0);
        if (st.pairLayout && !blank) {
            for (unsigned j = 0; j <= 10; ++j) {
                const uint32_t op = lm + 0x20 + 0x18*j;
                st.io.wrMdp(st.io.cookie, op, j < 4 ? 0x400u : 0x600u);
                st.io.wrMdp(st.io.cookie, op+4, 0x00ff0000u);
            }
        }
        if (!blank) {
            for (unsigned i = 0; i < plan.count; ++i) {
                const auto &a = plan.items[i];
                if (a.slice != s && !(st.pairLayout && st.sourceSplit)) continue;
                sm8550_dpu9::rm::encodeStage(a.pipe, a.rect, a.stage, ext);
                fetchActive |= sm8550_dpu9::rm::fetchActiveBit(a.pipe);
                flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
            }
        }
        // Rebuilding the desktop layout (including linear/UBWC transitions)
        // must preserve the cursor even if this swap only updates the desktop.
        if (cursorMask & (1u << s)) {
            const unsigned pipe = sm8550_dpu9::kVigCount + s;
            sm8550_dpu9::rm::encodeStage(pipe, 0, 6, ext);
            fetchActive |= sm8550_dpu9::rm::fetchActiveBit(pipe);
        }
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayer0 + s * 4u,    ext[0]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt0 + s * 4u, ext[1]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt1 + s * 4u, ext[2]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt2 + s * 4u, ext[3]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt4 + s * 4u, ext[4]);
    }

    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFetchPipeActive, fetchActive);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFlush, flushMask);
    st.io.barrier(st.io.cookie);
    st.lastFlushMask = st.pendingFlushMask = flushMask;
}

static bool dpu9Start(void *ctx, uint32_t width, uint32_t height, uint32_t hz) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || st->pendingFlushMask || st->preparingCount || st->liveKeyCount) return false;
    if (!width) width = kShengPanelWidth;
    if (!height) height = kShengPanelHeight;
    const uint8_t mixers = (width >= 2048u && (width % 2u) == 0u) ? 2u : 1u;
    const sm8550_dpu9::PanelTopology topo{width, height, mixers};
    if (!topo.valid()) return false;

#ifndef SHENG_DPU9_HOST_TEST
    if (!st->io.rdMdp) {
        if (!gKernelMmio.mapAll()) return false;
        st->io = {&gKernelMmio, kRdMdss, kWrMdss, kRdMdp, kWrMdp, kRdDsi, kWrDsi, kNowAbs, kFdtHbb, kBarrier};
    }
#else
    if (!st->io.rdMdp) return false;
#endif

    st->topo = topo;
    st->pairLayout = st->splitKnown = false;
    for (auto &key : st->backing) key = {};
    if (width == 3200 && height == 2136) {
        auto read = [&](uint32_t off) { return st->io.rdMdp(st->io.cookie, off); };
        const unsigned rightX = read(0x6010) & 0xffffu;
        const unsigned l = read(0x15000) & 63u, r = read(0x15004) & 63u;
        st->sourceSplit = (read(0x45000) >> 31) || rightX == 1600;
        st->splitKnown = st->sourceSplit ? (l == r && (l & 7) && (l >> 3) && (rightX == 1600 || !rightX))
                                        : (!rightX && (l & 7) && !(l >> 3) && !(r & 7) && (r >> 3));
        st->fetchConfig = read(0x4048);
        st->qosCtrl = read(0x406c);
    }
    st->refreshHz = (hz == 60u || hz == 90u || hz == 120u || hz == 144u) ? hz : kShengDefaultHz;
    const uint32_t decVer = st->io.rdMdss(st->io.cookie, kMdssUbwcDecHwVer);
    const uint32_t fdtHbb = st->io.fdtHbb ? st->io.fdtHbb(st->io.cookie) : 0u;
    // Match ianchb/sm8550-mainline ubwc_config.c (sm8550 = ubwc_4_0_hbb16) and GpuPowerProbe.cpp (hbb=16).
    const uint32_t hbb = fdtHbb ? fdtHbb : sm8550_dpu9::kUbwcDefaultHbb;
    st->ubwc = {sm8550_dpu9::kUbwcVersion, hbb, sm8550_dpu9::kUbwcDefaultSwizzle, 1u, 1u, sm8550_dpu9::kUbwcMinAccLength};
    st->ubwcErrors.reset();
    __atomic_store_n(&st->ubwcReady, false, __ATOMIC_RELEASE);
    st->ubwcPipeMask = 0u;
    st->ubwcDecVer = decVer;
    st->ubwcMdss144 = st->io.rdMdss(st->io.cookie, kMdssUbwcStaticReg);
    st->ubwcCtrl2 = st->io.rdMdss(st->io.cookie, kMdssUbwcCtrl2Reg);
    st->ubwcPred = st->io.rdMdss(st->io.cookie, kMdssUbwcPredModeReg);

    // Configure global MDSS UBWC 4.0 decoder registers per mainline msm_mdss_6x_setup_ubwc()
    // with readback verification and rollback on mismatch.
    if ((decVer >> 24) == 0x40u && hbb == 16u && st->ubwc.swizzle == 6u) {
        const uint32_t bootRegs[3] = {st->ubwcMdss144, st->ubwcCtrl2, st->ubwcPred};
        const uint32_t targetRegs[3] = {
            encodeMainlineMdssUbwcStatic(st->ubwc.swizzle, hbb, true, true),
            mainlineUbwcCtrl2Tag(decVer),
            1u,
        };
        const bool alreadyOk = (bootRegs[0] == targetRegs[0] &&
                                bootRegs[1] == targetRegs[1] &&
                                bootRegs[2] == targetRegs[2]);
        if (alreadyOk) {
            __atomic_store_n(&st->ubwcReady, true, __ATOMIC_RELEASE);
        } else {
            st->io.wrMdss(st->io.cookie, kMdssUbwcStaticReg, targetRegs[0]);
            st->io.wrMdss(st->io.cookie, kMdssUbwcCtrl2Reg, targetRegs[1]);
            st->io.wrMdss(st->io.cookie, kMdssUbwcPredModeReg, targetRegs[2]);
            st->io.barrier(st->io.cookie);
            const uint32_t rb0 = st->io.rdMdss(st->io.cookie, kMdssUbwcStaticReg);
            const uint32_t rb1 = st->io.rdMdss(st->io.cookie, kMdssUbwcCtrl2Reg);
            const uint32_t rb2 = st->io.rdMdss(st->io.cookie, kMdssUbwcPredModeReg);
            if (rb0 == targetRegs[0] && rb1 == targetRegs[1] && rb2 == targetRegs[2]) {
                st->ubwcMdss144 = rb0;
                st->ubwcCtrl2 = rb1;
                st->ubwcPred = rb2;
                __atomic_store_n(&st->ubwcReady, true, __ATOMIC_RELEASE);
            } else {
                st->io.wrMdss(st->io.cookie, kMdssUbwcStaticReg, bootRegs[0]);
                st->io.wrMdss(st->io.cookie, kMdssUbwcCtrl2Reg, bootRegs[1]);
                st->io.wrMdss(st->io.cookie, kMdssUbwcPredModeReg, bootRegs[2]);
                st->io.barrier(st->io.cookie);
            }
        }
    }

    // Capture bootloader's live VIG0 BGRA format/unpack pattern if valid.
    const uint32_t liveFmt = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcFormat);
    const uint32_t livePat = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcUnpackPat);
    if (!st->linearOnly) {
        if (liveFmt) st->defaultBgraFmt = liveFmt;
        if (livePat) st->defaultBgraPat = livePat;
    } else if (liveFmt == 0x237ffu && livePat == 0x03020001u) {
        st->defaultBgraFmt = liveFmt;
        st->defaultBgraPat = livePat;
    }

    // Ensure LM border colors start pure black so first-frame UBWC/pipe transitions never flash white.
    for (unsigned s = 0; s < topo.mixers && s < 2u; ++s) {
        const uint32_t lm = sm8550_dpu9::lmBase(s);
        st->io.wrMdp(st->io.cookie, lm + sm8550_dpu9::kLmBorderColor0, 0u);
        st->io.wrMdp(st->io.cookie, lm + sm8550_dpu9::kLmBorderColor1, 0u);
    }

    // Record counters on every start/present/latch so BootLog always reflects live state.
    st->started = true;
    st->blanked = false;
    st->hasLayout = false;
    st->pendingFlushMask = 0u;
    syncUbwcDiag();
    return true;
}

static void dpu9Stop(void *ctx) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || st->pendingFlushMask || st->preparingCount || (st->pairLayout && st->liveKeyCount)) return;
    st->started = false;
    st->hasLayout = false;
    __atomic_store_n(&st->ubwcReady, false, __ATOMIC_RELEASE);
    st->ubwcPipeMask = 0u;
    st->pendingFlushMask = 0u;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
        st->waitCoord.setLiveSlot(i, 0u);
        st->latchedCoord.setLiveSlot(i, 0u);
    }
    IOLockLock(keyLock);
    st->liveKeyCount = st->stagedKeyCount = 0;
    IOLockUnlock(keyLock);
#ifndef SHENG_DPU9_HOST_TEST
    if (st->io.cookie == &gKernelMmio) {
        gKernelMmio.unmapAll();
        st->io = {};
    }
#endif
}

static bool dpu9CanScanout(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    sm8550_dpu9::rm::Plan plan{};
    return validateAndPlan(*st, layers, layerCount, plan, true);
}

static bool reserveScanout(Dpu9State &,const native_dpu::LayerDesc *,uint32_t);

static bool dpu9PresentWithBackground(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount, uint32_t argb,
                        bool fastFlip, uint64_t *outLatchHint) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;

    if (!layers || !layerCount || layerCount > native_dpu::kMaxLayers) return false;
    for (unsigned i = 0; i < layerCount; ++i)
        if (layers[i].active && layers[i].ubwc.active && !native_adreno_dpu_ubwc_mode()) return false;
    const uint32_t cursorMask = layerCount == 1 ? layers[0].cursorMask & 3u : 0u;
    const uint32_t cursorFlush = layerCount == 1 ? layers[0].cursorFlush &
        ((3u << 11) | kCtlFlushLm0 | kCtlFlushLm1 | (1u << 17)) : 0u;
    const native_dpu::FetchLayout nextLayout = native_dpu::FetchLayout::fromLayers(layers, layerCount, argb);

    sm8550_dpu9::rm::Plan plan{};
    if (st->pendingFlushMask || !validateAndPlan(*st, layers, layerCount, plan)) return false;

    const bool pair = layerCount >= 2;
    const unsigned cursor = layerCount == 4 ? 3 : 1;
    bool reusePlan = fastFlip && st->pairLayout == pair && st->hasLayout && !st->blanked;
    unsigned dirty = 0;
    if (reusePlan && pair) {
        auto comparable = nextLayout;
        comparable.geom[cursor].dx = st->lastLayout.geom[cursor].dx;
        comparable.geom[cursor].dy = st->lastLayout.geom[cursor].dy;
        reusePlan = st->lastLayout.matches(comparable) && plan.count && plan.count == st->lastPlan.count;
        for (unsigned i = 0; reusePlan && i < plan.count; ++i) {
            const auto &a = plan.items[i], &prev = st->lastPlan.items[i];
            const auto &l = layers[a.layer];
            const auto &old = st->lastByLayer[a.layer];
            const bool remap = l.iova != old.iova || l.surface.mappingSerial != old.mappingSerial;
            if (a.pipe != prev.pipe || a.slice != prev.slice || a.layer != prev.layer || a.stage != prev.stage ||
                (!st->explicitLayers && a.ox1-a.ox0 != prev.ox1-prev.ox0) ||
                (st->explicitLayers && remap && (a.layer || l.iova == old.iova))) reusePlan = false;
            if (a.ox0 != prev.ox0 || a.oy0 != prev.oy0 || a.ox1 != prev.ox1 || remap ||
                l.geom.dx != st->lastLayout.geom[a.layer].dx) dirty |= 1u << a.layer;
        }
        if (!dirty) dirty = plan.activeMask;
    } else if (reusePlan) reusePlan = st->lastLayout.matches(nextLayout);

    st->checkFrames = pair && st->explicitLayers;
    if (st->checkFrames && !readFrames(*st,st->frameStart)) return false;
    // Validate the exact committed registration and reserve its pages in one
    // critical section. An invalidate after reservation cannot unpin this slot.
    if (!reserveScanout(*st,layers,layerCount)) return false;

    st->pairLayout = pair;
    for (unsigned i = 0; i < layerCount; ++i) st->lastByLayer[i] = layers[i].surface;
    if (reusePlan) {
        uint32_t flushMask = cursorFlush;
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            if (pair && !(dirty & (1u << a.layer))) continue;
            if (pair && st->explicitLayers && a.layer == cursor) {
                // While straddling x=1600, both the left width and the right
                // source origin change even when right OUT_X stays fixed.
                const auto base = sm8550_dpu9::ssppBase(a.pipe);
                const auto &g = layers[a.layer].geom;
                const unsigned size = (g.sh << 16) | (a.ox1-a.ox0);
                st->io.wrMdp(st->io.cookie,base+sm8550_dpu9::kSsppSrcXy,(g.sy << 16) | (g.sx+a.ox0-g.dx));
                st->io.wrMdp(st->io.cookie,base+sm8550_dpu9::kSsppSrcSize,size);
                st->io.wrMdp(st->io.cookie,base+sm8550_dpu9::kSsppOutSize,size);
                for (unsigned ext=0x108; ext<=0x128; ext+=0x10) st->io.wrMdp(st->io.cookie,base+ext,size);
            }
            if (pair && (a.ox0 != st->lastPlan.items[i].ox0 || a.oy0 != st->lastPlan.items[i].oy0)) {
                const unsigned x = st->sourceSplit ? a.ox0 : a.ox0 - a.slice*st->topo.sliceWidth();
                st->io.wrMdp(st->io.cookie, sm8550_dpu9::ssppBase(a.pipe) + sm8550_dpu9::kSsppOutXy,
                              (uint32_t(a.oy0) << 16) | x);
            }
            programPipeAddresses(*st, a, layers[a.layer]);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
        st->io.barrier(st->io.cookie);
        st->io.wrMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush, flushMask);
        st->io.barrier(st->io.cookie);
        st->lastFlushMask = st->pendingFlushMask = flushMask;
        st->lastPlan = plan;
        st->lastLayout = nextLayout;
        ++st->fastFlips;
    } else {
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            programPipeFull(*st, a, layers[a.layer]);
        }
        programCtl0Mixers(*st, plan, false, cursorMask, cursorFlush, argb);
        st->lastPlan = plan;
        st->lastLayout = nextLayout;
        st->hasLayout = true;
        st->blanked = false;
        ++st->fullPrograms;
    }

    // Observe & W1C clear per-pipe UBWC error status on active pipes.
    for (unsigned i = 0; i < st->lastPlan.count; ++i) {
        const unsigned p = st->lastPlan.items[i].pipe;
        const uint32_t err = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus);
        if (err) {
            st->ubwcErrors.observe(p, err);
            st->io.wrMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
        }
    }

    for (uint32_t i = 0; i < layerCount; ++i) {
        if (layers[i].active && layers[i].ubwc.active) {
            ++st->ubwcFlips;
            break;
        }
    }
    ++st->presents;
    if (outLatchHint && st->io.nowAbs) *outLatchHint = st->io.nowAbs(st->io.cookie);
    syncUbwcDiag();
    return true;
}

static bool dpu9Present(void *ctx, const native_dpu::LayerDesc *layers, uint32_t count,
                        bool fast, uint64_t *hint) {
    return dpu9PresentWithBackground(ctx,layers,count,0xff000000u,fast,hint);
}

static bool dpu9Blank(void *ctx, bool blankOn) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (st->pendingFlushMask) return false;
    if (blankOn) {
        st->checkFrames = st->pairLayout && st->explicitLayers;
        if (st->checkFrames && !readFrames(*st,st->frameStart)) return false;
        programCtl0Mixers(*st, st->lastPlan, true);
        st->blanked = true;
        // Keep the old frame busy until the blank flush actually latches.
        for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) st->waitCoord.setLiveSlot(i, 0u);
        IOLockLock(keyLock);
        st->stagedKeyCount = 0u;
        IOLockUnlock(keyLock);
        syncUbwcDiag();
    } else {
        st->blanked = false;
        st->hasLayout = false; // force full re-program on next present
    }
    return true;
}

static bool dpu9PollLatched(void *ctx, uint64_t *outConfirmAbs) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (!st->pendingFlushMask) return false;
    const uint32_t pending = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush);
    if ((pending & st->pendingFlushMask) != 0u) {
        __atomic_store_n(&uke_dpu9_planes[2],pending & st->pendingFlushMask,__ATOMIC_RELAXED);
        return false;
    }

    if (st->checkFrames) {
        __atomic_store_n(&uke_dpu9_planes[2],0u,__ATOMIC_RELAXED);
        uint32_t now[2];
        if (st->frameReset || !readFrames(*st,now)) return false;
        bool advanced = true;
        for (unsigned i=0; i<2; ++i) {
            const unsigned elapsed = now[i]-st->frameStart[i];
            // A reset can catch up to the old count later. Once observed,
            // quarantine both generations even if the other link was stalled.
            if (elapsed > 1024) st->frameReset = true;
            advanced &= elapsed != 0;
        }
        if (!advanced || st->frameReset) return false;
    }
    st->pendingFlushMask = 0u;
    IOLockLock(keyLock);
    for (uint32_t i = 0; i < st->stagedKeyCount; ++i) st->liveKeys[i] = st->stagedKeys[i];
    st->liveKeyCount = st->stagedKeyCount;
    // Use the same keys as present(), including its fallback to the layer IOVA.
    // A retained layer can move to a different slot during the flip.
    bool retired = false;
    for (unsigned i = 0; i < sm8550_dpu9::ScanoutWaitCoordinator::kMaxSlots; ++i) {
        const uint64_t oldKey = __atomic_load_n(&st->latchedCoord.liveKeys[i], __ATOMIC_ACQUIRE);
        if (oldKey && !st->waitCoord.scanoutBusy(oldKey)) retired = true;
        st->latchedCoord.setLiveSlot(i, __atomic_load_n(&st->waitCoord.liveKeys[i], __ATOMIC_ACQUIRE));
    }
    st->stagedKeyCount = 0;
    IOLockUnlock(keyLock);
    ++st->latches;
    if (outConfirmAbs && st->io.nowAbs) *outConfirmAbs = st->io.nowAbs(st->io.cookie);
    syncUbwcDiag();
    // Adreno tracks its own waiters. Let the bridge check the producer event
    // after publishing the new busy set, even when the backend has no waiters.
    if (retired) {
#ifndef SHENG_DPU9_HOST_TEST
        if (!&native_dpu_scanout_released) return true;
#endif
        native_dpu_scanout_released();
    }
    return true;
}

static bool dpu9ScanoutBusy(void *ctx, uint64_t surfaceKey) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    if (!st || !surfaceKey || !keyLock) return false;
    IOLockLock(keyLock);
    bool busy = st->waitCoord.scanoutBusy(surfaceKey) || st->latchedCoord.scanoutBusy(surfaceKey);
    for (unsigned i=0; i<st->preparingCount; ++i) busy |= st->preparing[i].first == surfaceKey;
    IOLockUnlock(keyLock);
    return busy;
}

static void dpu9ScanoutReleased(void *ctx) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (st) (void)st->waitCoord.scanoutReleased();
}

static uint32_t dpu9ActiveScanoutKeys(void *ctx, native_dpu::SurfaceKey *outKeys, uint32_t maxKeys) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    if (!st || !outKeys || !maxKeys) return 0u;
    uint32_t n = 0;
    auto append = [&](const native_dpu::SurfaceKey *keys, unsigned count) {
        for (unsigned i=0; i<count && n<maxKeys; ++i) {
            unsigned j=0;
            while (j<n && (outKeys[j].iova != keys[i].iova ||
                           outKeys[j].mappingSerial != keys[i].mappingSerial)) ++j;
            if (j==n) outKeys[n++] = keys[i];
        }
    };
    IOLockLock(keyLock);
    append(st->liveKeys,st->liveKeyCount);
    append(st->stagedKeys,st->stagedKeyCount);
    append(st->preparing,st->preparingCount);
    IOLockUnlock(keyLock);
    return n;
}

static bool dpu9SetRefreshRate(void *ctx, uint32_t hz) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (hz != 60u && hz != 90u && hz != 120u && hz != 144u) return false;
    st->refreshHz = hz;
    return true;
}

static uint32_t dpu9GetRefreshRate(void *ctx) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    return st ? st->refreshHz : kShengDefaultHz;
}

static bool dpu9ScheduleVfpDcs(void *ctx, const uint8_t *packet, uint32_t length, uint32_t flags) {
    (void)flags;
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started || !packet || !length || length > 256u) return false;
    const uint32_t sched = sm8550_dpu9::computeVfpDcsSchedule(kNt36532eVpw, kNt36532eVbp,
                                                              st->topo.height, !st->blanked);
    if (!sched) return false;
    for (unsigned d = 0; d < st->topo.mixers && d < 2u; ++d) {
        st->io.wrDsi(st->io.cookie, d, kDsiDmaSchedCtrl, sched);
    }
    st->io.barrier(st->io.cookie);
    st->lastDsiSched = sched;
    ++st->vfpDcsCount;
    return true;
}

NativeDpuBackendOps gShengDpu9Ops = {
    2u,
    sizeof(NativeDpuBackendOps),
    native_dpu::kCapMultiLayer |
        native_dpu::kCapOpaqueRgbBase | native_dpu::kCapDedicatedCursor |
        native_dpu::kCapWakeCounters | native_dpu::kCapCursorPosition |
        native_dpu::kCap10BitL10r |
        native_dpu::kCapFp16Rgha |
        native_dpu::kCapUbwcDirect |
        native_dpu::kCapUbwcCompanion |
        native_dpu::kCapFastFlip |
        native_dpu::kCapSmmuLeafAudit |
        native_dpu::kCapDynamicRefresh |
        native_dpu::kCapVfpDcs | native_dpu::kCapCursorFlush,
    "sm7675-dpu9-uke",
    &gDpu9,
    dpu9Start,
    dpu9Stop,
    dpu9CanScanout,
    dpu9Present,
    dpu9Blank,
    dpu9PollLatched,
    // Delegate per-surface producer fence waiting to NativeLegacyDisplay's OPT-E1
    // native_adreno_surface_fence() path (with lock-free ring-done fallback and IRQ wakes).
    nullptr,
    dpu9ScanoutBusy,
    dpu9ScanoutReleased,
    dpu9ActiveScanoutKeys,
    dpu9SetRefreshRate,
    dpu9GetRefreshRate,
    dpu9ScheduleVfpDcs,
    dpu9PresentWithBackground, dpu9FrameCounter, dpu9ReserveScanout,
    0xffu, 1u, // fixed up once at probe, before registration
};

} // namespace

// Fixed-size UBWC surface/companion registry (mirrors PadDpuUbwc.h: never evicts
// an active entry mid-stream; direct entries are refcounted; companion descriptors
// are unique and retained while registered).
namespace {
constexpr unsigned kUbwcMaxEntries = 64u;
constexpr unsigned kScanoutMaxSlots = 8u;
static_assert(kScanoutMaxSlots == 2*native_dpu::kMaxLayers);

struct UbwcRegistryEntry {
    uint64_t physical = 0u;
    IOMemoryDescriptor *compDesc = nullptr;
    uint32_t totalBytes = 0u;
    uint32_t pixelOffset = 0u;
    uint32_t pixelPitch = 0u;
    uint32_t flagPitch = 0u;
    uint32_t users = 0u;
    uint64_t owner = 0, generation = 0, compPa = 0, serial = 0;
    bool ready = false;

    bool matches(uint64_t pa, uint32_t bytes, uint32_t off, uint32_t pitch, uint32_t flags) const {
        return compPa == pa && totalBytes == bytes && pixelOffset == off &&
               pixelPitch == pitch && flagPitch == flags;
    }
};

UbwcRegistryEntry gUbwcEntries[kUbwcMaxEntries];
uint64_t gScanoutSlotPa[kScanoutMaxSlots];
uint64_t gUbwcSerial;
#ifndef SHENG_DPU9_HOST_TEST
IOLock *gUbwcLock = nullptr;
#else
IOLock gHostLock;
IOLock *gUbwcLock = &gHostLock;
#endif
extern "C" volatile uint32_t native_dpu9_ubwc_diag[16];
enum { Entries=8, Pending=10, Ready, Commits, Invalidates, Queries, Mismatches };
void countUbwc(unsigned index, int delta=1) {
    __atomic_fetch_add(native_dpu9_ubwc_diag+index, uint32_t(delta), __ATOMIC_RELAXED);
}
UbwcRegistryEntry *findUbwcLocked(uint64_t anchor) {
    if (anchor) for (auto &e : gUbwcEntries) if (e.physical == anchor) return &e;
    return nullptr;
}

static bool reserveScanout(Dpu9State &state,const native_dpu::LayerDesc *layers,uint32_t layerCount) {
    auto *st = &state;
    bool compressed = false;
    for (unsigned i=0; i<layerCount; ++i) compressed |= layers[i].active && layers[i].ubwc.active;
    if (compressed) {
        if (!gUbwcLock) return false;
        IOLockLock(gUbwcLock);
        for (unsigned i=0; i<layerCount; ++i) {
            const auto &layer = layers[i];
            const auto &u = layer.ubwc;
            if (!layer.active || !u.active) continue;
            bool valid = false;
            for (const auto &e : gUbwcEntries) {
                if (!e.physical || !e.ready || e.serial != layer.surface.mappingSerial) continue;
                valid = native_adreno_dpu_ubwc_mode() && !layer.video.enabled() &&
                    (e.compDesc ? e.compPa : e.physical) == layer.surface.first &&
                    e.matches(e.compPa,u.totalBytes,u.pixelOffset,u.pixelPitch,u.flagPitch);
                break;
            }
            if (!valid) {
                countUbwc(Mismatches);
                IOLockUnlock(gUbwcLock);
                return false;
            }
        }
    }
    IOLockLock(keyLock);
    // Track staged surface keys so pollLatched promotes them to live scanout keys.
    st->stagedKeyCount = 0u;
    for (uint32_t i = 0; i < layerCount && st->stagedKeyCount < native_dpu::kMaxLayers; ++i) {
        if (!layers[i].active) continue;
        st->stagedKeys[st->stagedKeyCount++] = layers[i].surface;
        const uint64_t key = layers[i].surface.first ? layers[i].surface.first : layers[i].iova;
        st->waitCoord.setLiveSlot(st->stagedKeyCount - 1u, key);
    }
    for (uint32_t i = st->stagedKeyCount; i < native_dpu::kMaxLayers; ++i)
        st->waitCoord.setLiveSlot(i, 0u);

    st->preparingCount = 0;
    IOLockUnlock(keyLock);
    if (compressed) IOLockUnlock(gUbwcLock);
    return true;
}

// All descriptor references are acquired before publication. Never prepare,
// complete or drop a potentially final reference with the registry lock held.
bool ubwcStoreEntry(uint64_t physical, void *desc, uint32_t totalBytes,
                    uint32_t pixelOffset, uint32_t pixelPitch, uint32_t flagPitch,
                    uint64_t owner=0, uint64_t gen=0) {
    if (!gUbwcLock || !native_adreno_dpu_ubwc_mode() || !physical || (physical & 4095u) ||
        !sm8550_dpu9::ubwcCovers(totalBytes, pixelOffset, pixelPitch, flagPitch, pixelPitch / 4u, 1u))
        return false;
    auto *comp = static_cast<IOMemoryDescriptor *>(desc);
    IOByteCount length = 0;
    const uint64_t pa = comp ? comp->getPhysicalSegment(0, &length, kIOMemoryMapperNone) : 0;
    if (comp && (!pa || pa == physical || !length || (pa & 4095u) || comp->getLength() < totalBytes)) return false;
    IOMemoryDescriptor *old = nullptr;
    IOLockLock(gUbwcLock);
    const bool ok = [&]() {
        UbwcRegistryEntry *slot = nullptr, *empty = nullptr;
        for (auto &e : gUbwcEntries) {
            if (!e.physical) { if (!empty) empty = &e; continue; }
            if (owner && owner == e.owner && gen == e.generation && comp != e.compDesc) return false;
            if (e.physical == physical) slot = &e;
            else if ((comp && (e.compDesc == comp || e.compPa == pa || e.physical == pa)) ||
                     e.compPa == physical) return false;
        }
        if (slot) {
            if (owner != slot->owner || gen < slot->generation) return false;
            if (gen == slot->generation) {
                if (slot->compDesc != comp || !slot->matches(pa,totalBytes,pixelOffset,pixelPitch,flagPitch) ||
                    slot->users == UINT32_MAX) return false;
                if (!comp) ++slot->users;
                return true; // exact replay preserves Ready
            }
            old = slot->compDesc;
            countUbwc(slot->ready ? Ready : Pending, -1);
        } else {
            if (!empty) return false;
            slot = empty;
            countUbwc(Entries);
        }
        if (comp) { comp->retain(); countUbwc(owner ? Pending : Ready); }
        if (!++gUbwcSerial) ++gUbwcSerial;
        *slot = {physical,comp,totalBytes,pixelOffset,pixelPitch,flagPitch,1u,owner,gen,pa,gUbwcSerial,!owner};
        return true;
    }();
    IOLockUnlock(gUbwcLock);
    if (old) old->release();
    if (!ok) countUbwc(Mismatches);
    return ok;
}

// Legacy by-anchor cleanup must never invalidate a foreign owned generation.
enum class Removal { Direct, Legacy, Descriptor, Owned };
bool removeUbwc(Removal kind, uint64_t anchor, void *desc, uint64_t owner=0, uint64_t gen=0) {
    if (!gUbwcLock) return false;
    IOMemoryDescriptor *old = nullptr;
    bool found = false;
    IOLockLock(gUbwcLock);
    for (auto &e : gUbwcEntries) {
        if (!e.physical || (kind != Removal::Descriptor && anchor != e.physical)) continue;
        if (kind == Removal::Descriptor && (!desc || e.compDesc != desc)) continue;
        if (kind == Removal::Direct && e.compDesc) continue;
        if (kind == Removal::Legacy && (!e.compDesc || e.owner)) continue;
        if (kind == Removal::Owned && (!owner || owner != e.owner || gen != e.generation || desc != e.compDesc)) continue;
        found = true;
        if (--e.users) break;
        old = e.compDesc;
        if (old) {
            countUbwc(e.ready ? Ready : Pending, -1);
            countUbwc(Invalidates);
        }
        countUbwc(Entries,-1);
        e = {};
        break;
    }
    IOLockUnlock(gUbwcLock);
    if (old) old->release();
    if (!found && kind == Removal::Owned) countUbwc(Mismatches);
    return found;
}

} // namespace

extern "C" {
// [0] registered (1=yes, 0=off, -1=failed), [1] presents, [2] fastFlips, [3] fullPrograms,
// [4] latches, [5] ubwcHbb, [6] ubwcErrorEvents, [7] vfpDcsCount
volatile int32_t native_dpu9_stats[8];
// [0] ready, [1] decVer, [2] mdss144, [3] ctrl2, [4] pred,
// [5] ubwcFlips, [6] uerrEvents, [7] lastErr, [8] regEntries, [9] hbb
// [10..15] pending, ready companions, commits, invalidations, queries, mismatches
volatile uint32_t native_dpu9_ubwc_diag[16];
volatile int32_t native_dpu9_ubwc_mode = 0;

uint32_t uke_dpu9_planes[3];
void syncUbwcDiag(void) {
    __atomic_store_n(&uke_dpu9_planes[0], gDpu9.splitKnown ? unsigned(gDpu9.sourceSplit) : 2u, __ATOMIC_RELAXED);
    __atomic_store_n(&uke_dpu9_planes[1], gDpu9.lastFlushMask, __ATOMIC_RELAXED);
    __atomic_store_n(&uke_dpu9_planes[2], gDpu9.pendingFlushMask, __ATOMIC_RELAXED);
    native_dpu9_stats[1] = int32_t(gDpu9.presents);
    native_dpu9_stats[2] = int32_t(gDpu9.fastFlips);
    native_dpu9_stats[3] = int32_t(gDpu9.fullPrograms);
    native_dpu9_stats[4] = int32_t(gDpu9.latches);
    native_dpu9_stats[5] = int32_t(gDpu9.ubwc.highestBankBit);
    native_dpu9_stats[6] = int32_t(gDpu9.ubwcErrors.totalEvents);
    native_dpu9_stats[7] = int32_t(gDpu9.vfpDcsCount);
    native_dpu9_ubwc_diag[0] = gDpu9.ubwcReady ? 1u : 0u;
    native_dpu9_ubwc_diag[1] = gDpu9.ubwcDecVer;
    native_dpu9_ubwc_diag[2] = gDpu9.ubwcMdss144;
    native_dpu9_ubwc_diag[3] = gDpu9.ubwcCtrl2;
    native_dpu9_ubwc_diag[4] = gDpu9.ubwcPred;
    native_dpu9_ubwc_diag[5] = gDpu9.ubwcFlips;
    native_dpu9_ubwc_diag[6] = gDpu9.ubwcErrors.totalEvents;
    native_dpu9_ubwc_diag[7] = gDpu9.ubwcErrors.lastMask;
    native_dpu9_ubwc_diag[9] = gDpu9.ubwc.highestBankBit;
}

bool native_dpu_ubwc_ready(void) {
    return !gDpu9.linearOnly && __atomic_load_n(&gDpu9.ubwcReady, __ATOMIC_ACQUIRE);
}

unsigned native_adreno_dpu_ubwc_mode(void) {
    return native_dpu_ubwc_ready() ? unsigned(__atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE)) : 0u;
}

bool native_adreno_dpu_ubwc_ready(void) {
    return native_adreno_dpu_ubwc_mode() != 0u;
}

uint64_t native_dpu_wake_counters(const NativeDpuBackendOps *ops) {
    uint32_t frames[2];
    if (ops != &gShengDpu9Ops || !gDpu9.explicitLayers || !readFrames(gDpu9,frames)) return 0;
    return (uint64_t(frames[1]) << 32) | frames[0];
}

uint32_t uke_dpu9_pair_flush(void) { return gDpu9.pendingFlushMask; }

// Display-gated board hook. Keep the v1 ops and descriptor ABI unchanged.
bool uke_dpu9_pair_backing(unsigned index, const native_dpu::SurfaceKey *key) {
    if (index >= 10 || !gDpu9.started || !gDpu9.splitKnown) return false;
    if (key) {
        if (index < 8) {
            if (key->iova != 0x10000000u + index*0x02000000u) return false;
        } else {
            const uint32_t start = key->iova - (index-8)*0x100000u;
            if (key->pages != 256 || (start != 0x20000000u && start != 0x2c000000u)) return false;
        }
    }
    gDpu9.backing[index] = key ? *key : native_dpu::SurfaceKey{};
    return true;
}

void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical) {
    if (slot < kScanoutMaxSlots) __atomic_store_n(&gScanoutSlotPa[slot], physical, __ATOMIC_RELEASE);
}

bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa) {
    if (!first_pa) return false;
    for (unsigned i = 0; i < kScanoutMaxSlots; ++i) {
        if (__atomic_load_n(&gScanoutSlotPa[i], __ATOMIC_ACQUIRE) == first_pa) return true;
    }
    return false;
}

bool native_adreno_ubwc_companion_state_ready(void) {
    return gUbwcLock != nullptr;
}

bool native_adreno_note_ubwc_surface(uint64_t pa, uint32_t bytes, uint32_t off, uint32_t pitch, uint32_t flags) {
    return ubwcStoreEntry(pa,nullptr,bytes,off,pitch,flags);
}

bool native_adreno_note_ubwc_companion(uint64_t anchor, void *desc, uint32_t bytes,
                                       uint32_t off, uint32_t pitch, uint32_t flags) {
    return desc && ubwcStoreEntry(anchor,desc,bytes,off,pitch,flags);
}

bool native_adreno_note_ubwc_companion_pending_owned(uint64_t owner, uint64_t anchor, void *desc,
        uint32_t bytes, uint32_t off, uint32_t pitch, uint32_t flags, uint64_t gen) {
    return owner && gen && desc && ubwcStoreEntry(anchor,desc,bytes,off,pitch,flags,owner,gen);
}

bool native_adreno_commit_ubwc_companion_owned(uint64_t owner, uint64_t anchor, void *desc, uint64_t gen) {
    if (!gUbwcLock || !native_adreno_dpu_ubwc_mode()) return false;
    IOLockLock(gUbwcLock);
    auto *e = findUbwcLocked(anchor);
    const bool ok = e && owner && gen && desc && e->owner == owner && e->generation == gen && e->compDesc == desc;
    if (ok && !e->ready) {
        e->ready = true;
        countUbwc(Pending,-1);
        countUbwc(Ready);
        countUbwc(Commits);
    }
    IOLockUnlock(gUbwcLock);
    if (!ok) countUbwc(Mismatches);
    return ok;
}

bool native_adreno_ubwc_companion_ready(uint64_t anchor, uint64_t compPa, uint32_t bytes,
                                        uint32_t off, uint32_t pitch, uint32_t flags) {
    if (!gUbwcLock || !native_adreno_dpu_ubwc_mode()) return false;
    countUbwc(Queries);
    IOLockLock(gUbwcLock);
    const auto *e = findUbwcLocked(anchor);
    const bool ok = e && e->ready && e->compDesc && e->matches(compPa,bytes,off,pitch,flags);
    IOLockUnlock(gUbwcLock);
    if (!ok) countUbwc(Mismatches);
    return ok;
}

bool native_adreno_invalidate_ubwc_companion_owned(uint64_t owner, uint64_t anchor, void *desc, uint64_t gen) {
    return removeUbwc(Removal::Owned,anchor,desc,owner,gen);
}
void native_adreno_clear_ubwc_surface(uint64_t pa) { removeUbwc(Removal::Direct,pa,nullptr); }
void native_adreno_clear_ubwc_by_anchor(uint64_t pa) { removeUbwc(Removal::Legacy,pa,nullptr); }
void native_adreno_clear_ubwc_by_companion(void *desc) { removeUbwc(Removal::Descriptor,0,desc); }

// Serial zero means a linear anchor. Pending entries never expose a companion.
bool native_dpu_ubwc_binding_matches(uint64_t anchor, const IOMemoryDescriptor *desc, uint64_t serial) {
    if (!gUbwcLock || !anchor) return !serial;
    IOLockLock(gUbwcLock);
    const auto *e = findUbwcLocked(anchor);
    const bool visible = e && e->ready && native_adreno_dpu_ubwc_mode();
    const bool ok = visible ? (e->serial == serial && e->compDesc == desc) :
                    (!serial && !desc && (!e || e->compDesc));
    IOLockUnlock(gUbwcLock);
    if (!ok) countUbwc(Mismatches);
    return ok;
}

// False on prepare failure or mutation during prepare. The caller must skip
// this frame, since treating an initialized compressed buffer as linear is unsafe.
bool native_dpu_acquire_ubwc_binding(uint64_t anchor, IOMemoryDescriptor **out, native_dpu::UbwcBinding *binding) {
    if (!anchor || !out || !binding) return false;
    *out = nullptr;
    *binding = {};
    if (!gUbwcLock) return true;
    IOLockLock(gUbwcLock);
    const auto *e = findUbwcLocked(anchor);
    IOMemoryDescriptor *comp = nullptr;
    if (e && e->ready && native_adreno_dpu_ubwc_mode()) {
        comp = e->compDesc;
        if (comp) comp->retain();
        *binding = {e->serial,{true,e->pixelOffset,e->pixelPitch,e->flagPitch,e->totalBytes}};
    }
    IOLockUnlock(gUbwcLock);
    if (comp && comp->prepare() != kIOReturnSuccess) {
        comp->release();
        return false;
    }
    if (!native_dpu_ubwc_binding_matches(anchor,comp,binding->serial)) {
        if (comp) { comp->complete(); comp->release(); }
        return false;
    }
    *out = comp;
    return true;
}

// Keep the original board hooks for users of the v1 display interface.
bool native_dpu_retain_ubwc_companion(uint64_t anchor, IOMemoryDescriptor **out,
        uint32_t *bytes, uint32_t *off, uint32_t *pitch, uint32_t *flags) {
    native_dpu::UbwcBinding binding{};
    if (!native_dpu_acquire_ubwc_binding(anchor,out,&binding) || !binding.layout.active) return false;
    if (bytes) *bytes = binding.layout.totalBytes;
    if (off) *off = binding.layout.pixelOffset;
    if (pitch) *pitch = binding.layout.pixelPitch;
    if (flags) *flags = binding.layout.flagPitch;
    return true;
}

bool native_dpu_ubwc_companion_matches(uint64_t anchor, const IOMemoryDescriptor *desc, bool active) {
    if (!gUbwcLock) return !active;
    IOLockLock(gUbwcLock);
    const auto *e = findUbwcLocked(anchor);
    const bool visible = e && e->ready && native_adreno_dpu_ubwc_mode();
    const bool ok = visible == active && (!visible || e->compDesc == desc);
    IOLockUnlock(gUbwcLock);
    return ok;
}

void uke_dpu9_backend_probe(void) {
#ifndef SHENG_DPU9_HOST_TEST
    extern void uke_dpu9_sysctl_anchor(void);
    uke_dpu9_sysctl_anchor();
    unsigned enabled = 1u;
    if (PE_parse_boot_argn("dpu9", &enabled, sizeof(enabled)) && enabled == 0u) return;
    unsigned scanout = 0u;
    if (!PE_parse_boot_argn("dpu-scanout", &scanout, sizeof(scanout)) || scanout < 2u) return;
    if (!keyLock) keyLock = IOLockAlloc();
    if (!keyLock) return;
    if (!gUbwcLock) gUbwcLock = IOLockAlloc();
    unsigned ubwcMode = 0u;
    unsigned optIn = 0;
    if (!PE_parse_boot_argn("dpu-ubwc", &ubwcMode, sizeof(ubwcMode)) &&
        PE_parse_boot_argn("nm735-ubwc", &optIn, sizeof(optIn)) && optIn == 1u) ubwcMode = 2u;
    unsigned hc = 0, layers = 1;
    PE_parse_boot_argn("dpu-hw-cursor", &hc, sizeof(hc));
    const bool explicitCursor = PE_parse_boot_argn("hc", &hc, sizeof(hc));
    const bool explicitLimit = PE_parse_boot_argn("dpu-layers", &layers, sizeof(layers));
    gDpu9.explicitLayers = explicitLimit && layers >= 2 && layers <= 4;
    gShengDpu9Ops.defaultMaxLayers = gDpu9.explicitLayers ? layers : (!explicitLimit && explicitCursor && hc == 1 ? 2u : 1u);
    gDpu9.linearOnly = hc == 1 || layers > 1;
    if (gDpu9.linearOnly) ubwcMode = 0;
    if (ubwcMode <= 2u) {
        __atomic_store_n(&native_dpu9_ubwc_mode, int32_t(ubwcMode), __ATOMIC_RELEASE);
    }
    if (!native_dpu_register_backend) {
        native_dpu9_stats[0] = -1;
        return;
    }
    const int rc = native_dpu_register_backend(&gShengDpu9Ops);
    native_dpu9_stats[0] = (rc == 0) ? 1 : -2;
#endif
}

const NativeDpuBackendOps *sheng_dpu9_backend_ops(void) {
    return &gShengDpu9Ops;
}
}
