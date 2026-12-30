// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan/UBSan test for package/UkeDpu9Backend.cpp against GopFramebuffer NativeDpuBackend.h
// and UniXNU-sm8550-common Sm8550Dpu9*.h.
#define SHENG_DPU9_HOST_TEST 1
#include "UkeDpu9Backend.cpp"

#include <cassert>
#include <cstdio>
#include <unordered_map>

namespace {

struct MockRegs {
    std::unordered_map<uint32_t, uint32_t> mdss;
    std::unordered_map<uint32_t, uint32_t> mdp;
    std::unordered_map<uint32_t, uint32_t> dsi[2];
    uint64_t ticks = 1000u;
    uint32_t hbb = 15u;
    uint32_t barriers = 0u, writes = 0, flushes = 0;
};

uint32_t mRdMdss(void *c, uint32_t o) { auto *m = static_cast<MockRegs *>(c); return m->mdss[o]; }
void     mWrMdss(void *c, uint32_t o, uint32_t v) { static_cast<MockRegs *>(c)->mdss[o] = v; }
uint32_t mRdMdp(void *c, uint32_t o) { auto *m = static_cast<MockRegs *>(c); return m->mdp[o]; }
void     mWrMdp(void *c, uint32_t o, uint32_t v) { auto &m = *static_cast<MockRegs *>(c);
    ++m.writes;
    if (o == 0x15018) { ++m.flushes; assert(!(v & (1u<<31))); }
    assert(o != 0x150b0 && o != 0x150b4 && o != 0x1501c);
    assert(!(o >= 0x8000 && o < 0xc000) && !(o >= 0x2e000 && o < 0x30000));
    m.mdp[o] = v; }
uint32_t mRdDsi(void *c, unsigned i, uint32_t o) { return static_cast<MockRegs *>(c)->dsi[i][o]; }
void     mWrDsi(void *c, unsigned i, uint32_t o, uint32_t v) { static_cast<MockRegs *>(c)->dsi[i][o] = v; }
uint64_t mNow(void *c) { return ++static_cast<MockRegs *>(c)->ticks; }
uint32_t mHbb(void *c) { return static_cast<MockRegs *>(c)->hbb; }
void     mBar(void *c) { ++static_cast<MockRegs *>(c)->barriers; }

} // namespace

static unsigned releaseCalls = 0;
static uint64_t retiredKey = 0, nextKey = 0;
extern "C" void native_dpu_scanout_released(void) {
    ++releaseCalls;
    if (retiredKey) {
        const auto *ops = sheng_dpu9_backend_ops();
        assert(!ops->scanoutBusy(ops->context, retiredKey));
        assert(ops->scanoutBusy(ops->context, nextKey));
    }
}

static native_dpu::SurfaceKey fixtureKey(uint64_t pa, uint32_t iova, unsigned count) {
    std::vector<uint64_t> pages(count);
    for (unsigned i = 0; i < count; ++i) pages[i] = pa + 4096ull*i;
    return {pages.front(),pages[count/2],pages.back(),iova,count,0};
}

int main() {
    MockRegs mock;
    // Live bootloader MDSS_UBWC_DEC_HW_VERSION = UBWC 4.3 (0x40030001), FDT overrides HBB to 15.
    mock.mdss[kMdssUbwcDecHwVer] = 0x40030001u;
    mock.mdss[kMdssUbwcStaticReg] = 0u;
    mock.mdss[kMdssUbwcCtrl2Reg] = 0u;
    mock.mdss[kMdssUbwcPredModeReg] = 0u;
    mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcFormat] = 0x237ffu;
    mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcUnpackPat] = 0x03020001u;

    mock.mdp[0x15000] = 5; mock.mdp[0x15004] = 40;
    gDpu9.io = {&mock, mRdMdss, mWrMdss, mRdMdp, mWrMdp, mRdDsi, mWrDsi, mNow, mHbb, mBar};
    const NativeDpuBackendOps *ops = sheng_dpu9_backend_ops();
    assert(nativeDpuBackendOpsValid(ops));
    assert(ops->start(ops->context, 3200u, 2136u, 120u));
    assert(gDpu9.topo.mixers == 2u && gDpu9.topo.sliceWidth() == 1600u);
    assert(gDpu9.ubwc.highestBankBit == 15u);
    assert(!native_dpu_ubwc_ready() && !native_adreno_dpu_ubwc_ready());
    assert(mock.mdss[kMdssUbwcStaticReg] == 0);
    ops->stop(ops->context);
    mock.hbb = 16u;
    assert(ops->start(ops->context, 3200u, 2136u, 120u));
    assert(native_dpu_ubwc_ready() && !native_adreno_dpu_ubwc_ready());
    // Mainline msm_mdss_6x_setup_ubwc(): swizzle=6 | bank_spread=1<<3 | (hbb-13)=3<<4 | macrotile=1<<12
    assert(mock.mdss[kMdssUbwcStaticReg] == (6u | (1u << 3) | (3u << 4) | (1u << 12)));
    assert(mock.mdss[kMdssUbwcCtrl2Reg] == 2u);
    assert(mock.mdss[kMdssUbwcPredModeReg] == 1u);

    // 1. Fullscreen BGRA layer + overlay SmartDMA-eligible layer.
    native_dpu::LayerDesc layers[2]{};
    layers[0].active = true;
    layers[0].mrEligible = true;
    layers[0].format = native_dpu::kFmtBgra8;
    layers[0].stride = 3200u * 4u;
    layers[0].iova = 0x10000000u;
    layers[0].geom = {0, 0, 3200, 2136, 0, 0, 3200, 2136};
    layers[0].surface = fixtureKey(0x900000000ull,layers[0].iova,6675);
    assert(uke_dpu9_pair_backing(0,&layers[0].surface));

    layers[1].active = true;
    layers[1].mrEligible = true;
    layers[1].format = native_dpu::kFmtBgra8;
    layers[1].stride = 400u * 4u;
    layers[1].iova = 0x12000000u;
    layers[1].geom = {0, 0, 400, 200, 100, 100, 400, 200};
    layers[1].surface = fixtureKey(0x902000000ull,layers[1].iova,80);
    assert(uke_dpu9_pair_backing(1,&layers[1].surface));

    assert(ops->canScanout(ops->context, layers, 2u));
    uint64_t hint = 0u;
    assert(ops->present(ops->context, layers, 2u, false, &hint));
    assert(hint > 1000u && gDpu9.fullPrograms == 1u && gDpu9.fastFlips == 0u);
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));

    // Pending flush prevents early latch; clearing CTL_FLUSH latches and updates activeScanoutKeys.
    uint64_t confirm = 0u;
    assert(!ops->pollLatched(ops->context, &confirm));
    mock.mdp[sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush] = 0u;
    assert(ops->pollLatched(ops->context, &confirm));
    assert(confirm > hint && gDpu9.latches == 1u);
    native_dpu::SurfaceKey live[4]{};
    assert(ops->activeScanoutKeys(ops->context, live, 4u) == 2u);

    // 2. Same-layout fast flip updates addresses without full program.
    const uint64_t prior = layers[0].surface.first;
    layers[0].iova = 0x14000000u;
    layers[0].surface = fixtureKey(0x930000000ull,layers[0].iova,6675);
    assert(uke_dpu9_pair_backing(2,&layers[0].surface));
    assert(ops->present(ops->context, layers, 2u, true, &hint));
    assert(gDpu9.fastFlips == 1u && gDpu9.fullPrograms == 1u);
    assert(!ops->pollLatched(ops->context, &confirm));
    assert(ops->activeScanoutKeys(ops->context, live, 4u) == 3u && live[0].first == prior);
    assert(ops->scanoutBusy(ops->context, prior));
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    assert(releaseCalls == 0u);
    retiredKey = prior;
    nextKey = layers[0].surface.first;
    mock.mdp[sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush] = 0u;
    assert(ops->pollLatched(ops->context, &confirm));
    retiredKey = nextKey = 0u;
    assert(!ops->scanoutBusy(ops->context, prior));
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    assert(ops->scanoutBusy(ops->context, layers[1].surface.first));
    assert(releaseCalls == 1u);
    assert(!ops->pollLatched(ops->context, &confirm) && releaseCalls == 1u);
    const unsigned priorWrites = mock.writes;
    layers[1].surface.last += 4096;
    assert(!ops->present(ops->context,layers,2,true,&hint) && mock.writes == priorWrites);
    layers[1].surface.last -= 4096;
    layers[1].ubwc.active = true;
    assert(!ops->canScanout(ops->context,layers,2));
    layers[1].ubwc.active = false;
    assert(ops->blank(ops->context,true));
    mock.mdp[0x15018] = 0; assert(ops->pollLatched(ops->context,&confirm));

    // 3. Scaled NV12 video layer with CSC10 + QSEED4 v3.2.
    native_dpu::LayerDesc vid{};
    vid.active = true;
    vid.format = native_dpu::kFmtNv12Video;
    vid.iova = 0x16000000u;
    vid.geom = {0, 0, 1920, 1080, 0, 0, 3200, 2136};
    vid.video = {0u, 1920u * 1088u, 1920u, 1920u, 1920u * 1088u * 3u / 2u, 709u, false, false, 0u};
    vid.surface = {0x910000000ull, 0x910100000ull, 0x910200000ull, 0x16000000u, 768u, 3u};
    assert(ops->canScanout(ops->context, &vid, 1u));
    assert(ops->present(ops->context, &vid, 1u, false, &hint));
    assert(gDpu9.fullPrograms == 2u);
    mock.mdp[0x15018] = 0; assert(ops->pollLatched(ops->context,&confirm));
    assert(mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppCsc10Offset] == 3u);
    assert((mock.mdp[sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppQseed4OpMode] & 1u) == 1u);

    // 4. Fence query delegates to GopFramebuffer OPT-E1 (native_adreno_surface_fence),
    //    refresh rate, VFP-scheduled DCS, and blank/stop.
    assert(ops->querySurfaceFences == nullptr);
    assert(ops->setRefreshRate(ops->context, 144u) && ops->getRefreshRate(ops->context) == 144u);
    assert(!ops->setRefreshRate(ops->context, 75u));

    const uint8_t dcs[2] = {0x51u, 0xffu};
    assert(ops->scheduleVfpDcs(ops->context, dcs, sizeof(dcs), 0u));
    const uint32_t wantSched = (1u << 28) | (kNt36532eVpw + kNt36532eVbp + 2136u + 1u);
    assert(mock.dsi[0][kDsiDmaSchedCtrl] == wantSched && mock.dsi[1][kDsiDmaSchedCtrl] == wantSched);

    // 5. Mainline UBWC 4.0 fullscreen BGRA scanout (3200x2136) + registry hooks + return to linear.
    native_dpu::LayerDesc ubwcLayer{};
    ubwcLayer.active = true;
    ubwcLayer.mrEligible = false;
    ubwcLayer.format = native_dpu::kFmtBgra8;
    ubwcLayer.stride = 12800u;
    ubwcLayer.iova = 0x10000000u;
    ubwcLayer.geom = {0, 0, 3200, 2136, 0, 0, 3200, 2136};
    ubwcLayer.ubwc = {true, 139264u, 12800u, 256u, 27582464u};
    ubwcLayer.surface = {0x920000000ull, 0x920800000ull, 0x921000000ull, 0x10000000u, 6734u, 4u};
    assert(!ops->canScanout(ops->context, &ubwcLayer, 1u));
    native_dpu9_ubwc_mode = 2;
    gDpu9.linearOnly = true;
    assert(!native_adreno_dpu_ubwc_mode() && !ops->canScanout(ops->context,&ubwcLayer,1));
    gDpu9.linearOnly = false;
    assert(ops->canScanout(ops->context, &ubwcLayer, 1u));
    assert(!ops->present(ops->context, &ubwcLayer, 1u, false, &hint));
    const uint64_t anchor = 0x911000000ull;
    IOMemoryDescriptor scan{};
    scan.physical_base = ubwcLayer.surface.first;
    scan.bytes = ubwcLayer.ubwc.totalBytes;
    assert(native_adreno_note_ubwc_companion_pending_owned(1,anchor,&scan,27582464,139264,12800,256,1));
    assert(!ops->present(ops->context, &ubwcLayer, 1u, false, &hint));
    assert(native_adreno_commit_ubwc_companion_owned(1,anchor,&scan,1));
    native_dpu::UbwcBinding selected{};
    IOMemoryDescriptor *pinned = nullptr;
    assert(native_dpu_acquire_ubwc_binding(anchor,&pinned,&selected) && pinned==&scan);
    ubwcLayer.surface.mappingSerial = selected.serial;
    auto wrong = ubwcLayer;
    wrong.ubwc.pixelOffset += 4096;
    assert(!ops->present(ops->context, &wrong, 1u, true, &hint));
    assert(ops->present(ops->context, &ubwcLayer, 1u, false, &hint));
    const uint32_t v0 = sm8550_dpu9::vigBase(0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc0Addr] == 0x10000000u + 139264u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc1Addr] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc2Addr] == 0x10000000u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc3Addr] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride0] == 12800u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride1] == 256u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcFormat] == 0x800237ffu);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcUnpackPat] == 0x03010002u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppUbwcStaticCtrl] == (1u << 30));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppFetchConfig] == (0x87u | (3u << 18)));
    assert((mock.mdp[v0 + sm8550_dpu9::kSsppSrcOpMode] & (kMdpOpBwcEn | kMdpOpPeOverride)) == (kMdpOpBwcEn | kMdpOpPeOverride));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcSize] == ((2136u << 16) | 1600u));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcImgSize] == ((2136u << 16) | 3200u));
    assert(mock.mdp[v0 + kSsppSwPixExtC0Req] == ((2136u << 16) | 1600u));
    assert(native_dpu9_ubwc_diag[5] == 1u);

    mock.mdp[0x15018] = 0; assert(ops->pollLatched(ops->context,&confirm));
    // UBWC fast flip updates addresses only.
    ubwcLayer.iova = ubwcLayer.surface.iova = 0x12000000u;
    assert(ops->present(ops->context, &ubwcLayer, 1u, true, &hint));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc0Addr] == 0x12000000u + 139264u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrc2Addr] == 0x12000000u);
    assert(native_dpu9_ubwc_diag[5] == 2u);

    assert(native_adreno_invalidate_ubwc_companion_owned(1,anchor,&scan,1));
    assert(!ops->present(ops->context, &ubwcLayer, 1u, true, &hint));
    assert(ops->scanoutBusy(ops->context, scan.physical_base) && scan.retains==2);
    mock.mdp[sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush] = 0u;
    assert(ops->pollLatched(ops->context, &confirm));
    // Switching back to linear clears UBWC pipe state.
    assert(ops->present(ops->context, &layers[0], 1u, false, &hint));
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppUbwcStaticCtrl] == 0u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppFetchConfig] == 0x87u);
    assert(mock.mdp[v0 + sm8550_dpu9::kSsppSrcYstride1] == 0u);
    assert((mock.mdp[v0 + sm8550_dpu9::kSsppSrcOpMode] & kMdpOpBwcEn) == 0u);

    assert(ops->scanoutBusy(ops->context, scan.physical_base));
    mock.mdp[sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush] = 0u;
    assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, scan.physical_base));
    pinned->complete(); pinned->release();
    assert(scan.retains==1);

    // Full layout rebuild must preserve both DMA stages. Fast flips submit
    // desktop and cursor with a single flush and wait for the last DMA bit.
    assert(ops->capabilities & native_dpu::kCapCursorFlush);
    const auto ctl = sm8550_dpu9::ctlBase(0);
    auto &flush = mock.mdp[ctl + sm8550_dpu9::kCtlFlush];
    layers[0].cursorMask = 3;
    layers[0].cursorFlush = (3u << 11) | (1u << 17);
    assert(ops->present(ops->context, layers, 1, false, &hint));
    assert(mock.mdp[ctl] == (0x1000005u | (6u << 18)) && mock.mdp[ctl + 4] == (0x1000028u | (6u << 21)));
    assert(mock.mdp[ctl + sm8550_dpu9::kCtlFetchPipeActive] == 0x30003);
    assert((flush & layers[0].cursorFlush) == layers[0].cursorFlush);
    flush = 0; assert(ops->pollLatched(ops->context, &confirm));
    layers[0].cursorFlush = 1u << 12;
    assert(ops->present(ops->context, layers, 1, true, &hint));
    assert(flush == (3u | (1u << 12)));
    flush &= ~3u; assert(!ops->pollLatched(ops->context, &confirm));
    flush = 0; assert(ops->pollLatched(ops->context, &confirm));
    layers[0].cursorMask = 0;
    layers[0].cursorFlush = (3u << 6) | (1u << 17);
    assert(ops->present(ops->context, layers, 1, false, &hint));
    assert(mock.mdp[ctl + sm8550_dpu9::kCtlFetchPipeActive] == 0x30000);
    assert((flush & layers[0].cursorFlush) == layers[0].cursorFlush);
    flush = 0; assert(ops->pollLatched(ops->context, &confirm));

    // Registry + DPUQ slot hooks.
    native_dpu_set_scanout_slot(0u, 0x930000000ull);
    assert(native_adreno_is_dpu_scanout_surface(0x930000000ull));
    assert(!native_adreno_is_dpu_scanout_surface(0x940000000ull));
    assert(native_adreno_note_ubwc_surface(0x930000000ull, 27582464u, 139264u, 12800u, 256u));
    IOMemoryDescriptor *compOut = nullptr;
    native_dpu::UbwcBinding binding{};
    assert(native_dpu_acquire_ubwc_binding(0x930000000ull, &compOut, &binding));
    assert(!compOut && binding.layout.totalBytes == 27582464u && binding.layout.pixelOffset == 139264u &&
           binding.layout.pixelPitch == 12800u && binding.layout.flagPitch == 256u);
    assert(native_dpu_ubwc_binding_matches(0x930000000ull, nullptr, binding.serial));
    native_adreno_clear_ubwc_surface(0x930000000ull);
    assert(native_dpu_ubwc_binding_matches(0x930000000ull, nullptr, 0));

    IOMemoryDescriptor dummyComp{};
    dummyComp.physical_base = 0x932000000ull;
    dummyComp.bytes = 27582464u;
    assert(native_adreno_note_ubwc_companion(0x931000000ull, &dummyComp, 27582464u, 139264u, 12800u, 256u));
    assert(native_dpu_acquire_ubwc_binding(0x931000000ull, &compOut, &binding));
    assert(compOut == &dummyComp && dummyComp.retains == 3);
    assert(native_dpu_ubwc_binding_matches(0x931000000ull, &dummyComp, binding.serial));
    assert(!native_dpu_ubwc_binding_matches(0x931000000ull, nullptr, binding.serial));
    native_adreno_clear_ubwc_by_companion(&dummyComp);
    assert(native_dpu_ubwc_binding_matches(0x931000000ull, nullptr, 0));
    assert(dummyComp.retains == 2);
    compOut->complete(); compOut->release();
    assert(dummyComp.retains == 1);
    native_dpu_set_scanout_slot(0u, 0u);
    assert(!native_adreno_is_dpu_scanout_surface(0x930000000ull));

    assert(ops->blank(ops->context, true));
    assert(ops->scanoutBusy(ops->context, layers[0].surface.first));
    flush = 0; assert(ops->pollLatched(ops->context, &confirm));
    assert(!ops->scanoutBusy(ops->context, layers[0].surface.first));
    ops->stop(ops->context);
    assert(!gDpu9.started && !native_dpu_ubwc_ready());

    // 6. Verify UBWC 4.0 (0x40000000) maps ctrl2=2 (not 3).
    mock.mdss[kMdssUbwcDecHwVer] = 0x40000000u;
    mock.hbb = 16u;
    assert(ops->start(ops->context, 3200u, 2136u, 120u));
    assert(native_dpu_ubwc_ready());
    assert(mock.mdss[kMdssUbwcStaticReg] == 0x103eu);
    assert(mock.mdss[kMdssUbwcCtrl2Reg] == 2u);
    assert(mock.mdss[kMdssUbwcPredModeReg] == 1u);
    ops->stop(ops->context);

    layers[0].cursorFlush = 0;
    for (bool split : {false, true}) {
        mock.mdp[0x45000] = split ? 1u<<31 : 0;
        mock.mdp[0x6010] = split ? 1600 : 0;
        mock.mdp[0x15000] = split ? 45 : 5;
        mock.mdp[0x15004] = split ? 45 : 40;
        assert(ops->start(ops->context,3200,2136,120));
        assert(gDpu9.splitKnown && gDpu9.sourceSplit == split);
        assert(uke_dpu9_pair_backing(2,&layers[0].surface));
        auto &c = layers[1];
        c.stride = 256; c.iova = 0x20100000;
        c.surface = fixtureKey(0x980000000ull,c.iova,256);
        assert(uke_dpu9_pair_backing(9,&c.surface));
        auto submit = [&](uint32_t mask) {
            unsigned before = mock.flushes;
            assert(ops->present(ops->context,layers,2,true,&hint));
            assert(mock.flushes == before+1 && flush == mask);
            before = mock.writes;
            assert(!ops->present(ops->context,layers,2,true,&hint));
            assert(!ops->blank(ops->context,true) && before == mock.writes);
            flush = 1u<<17; assert(!ops->pollLatched(ops->context,&confirm));
            flush = 0; assert(ops->pollLatched(ops->context,&confirm));
            assert(!ops->pollLatched(ops->context,&confirm));
        };
        c.active = false; submit(0x200c3);
        c.active = true;
        // GOP clips the top two pixels of (4,8,40,40) at (1580,-2).
        for (unsigned x : {1580,1560,1599,1600,1580}) {
            c.geom = {4,10,40,38,x,0,40,38};
            submit(0x218c3);
            const unsigned left = 1600-x;
            if (left) {
                assert(mock.mdp[0x24000] == (38u<<16 | left));
                assert(mock.mdp[0x24008] == (10u<<16 | 4));
                assert(mock.mdp[0x24010] == x);
            }
            if (left < 40) {
                assert(mock.mdp[0x26000] == (38u<<16 | (40-left)));
                assert(mock.mdp[0x26008] == (10u<<16 | (4+left)));
                assert(mock.mdp[0x26010] == (split ? 1600 : 0));
                assert(mock.mdp[0x26128] == mock.mdp[0x26000]);
            }
            assert(mock.mdp[0x150fc] == (0x30000u | (left ? 1 : 0) | (left<40 ? 2 : 0)));
            assert(mock.mdp[0x44068] == 0x400 && mock.mdp[0x45080] == 0x600);
            assert(mock.mdp[0x45084] == 0x00ff0000 && !mock.mdp[0x26170]);
            if (split) assert(mock.mdp[0x15000] == mock.mdp[0x15004]);
        }
        c.geom.sh = c.geom.dh = 17; submit(0x218c3);
        assert(mock.mdp[0x24000] == (17u<<16 | 20));
        c.geom.dx = 1600; submit(0x218c3);
        c.geom.dx = 1617; c.geom.dy = 3;
        const auto fast = gDpu9.fastFlips;
        assert(ops->present(ops->context,layers,2,true,&hint));
        assert(flush == (1u<<12) && gDpu9.fastFlips == fast+1);
        assert(mock.mdp[0x26010] == ((3u<<16) | (split ? 1617u : 17u)));
        flush=0; assert(ops->pollLatched(ops->context,&confirm));
        c.active = false; submit(0x210c3);
        assert(mock.mdp[0x150fc] == 0x30000);
        assert(mock.mdp[0x15000] == (0x1000000u | (split ? 45 : 5)));
        assert(mock.mdp[0x15004] == (0x1000000u | (split ? 45 : 40)));
        assert(ops->blank(ops->context,true));
        ops->stop(ops->context); assert(gDpu9.started && ops->scanoutBusy(ops->context,layers[0].surface.first));
        flush = 0; assert(ops->pollLatched(ops->context,&confirm));
        ops->stop(ops->context); assert(!gDpu9.started);
    }

    std::printf("PASS: UkeDpu9Backend host test (2-LM 3200x2136, mainline UBWC 4.0/4.3 HBB/ctrl2/pred/WZYX/PE, registry hooks, multi-layer, fast-flip, NV12+QSEED4, VFP DCS)\n");
    return 0;
}
