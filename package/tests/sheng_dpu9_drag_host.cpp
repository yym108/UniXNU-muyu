// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run the production Muyu presenter against the same MMIO fixture as v1.
#define main legacy_backend_test
#include "../uke_dpu9_backend_host.cpp"
#undef main

static void exercise(bool split) {
    MockRegs m;
    gDpu9 = {};
    gDpu9.io = {&m,mRdMdss,mWrMdss,mRdMdp,mWrMdp,mRdDsi,mWrDsi,mNow,mHbb,mBar};
    gDpu9.explicitLayers = gDpu9.linearOnly = true;
    m.mdp[0x45000]=split?1u<<31:0;
    m.mdp[0x6010]=split?1600:0;
    m.mdp[0x15000]=split?45:5;
    m.mdp[0x15004]=split?45:40;
    m.mdp[0x35000]=m.mdp[0x36000]=1;
    m.mdp[0x350ac]=m.mdp[0x360ac]=UINT32_MAX;
    const auto *ops=sheng_dpu9_backend_ops();
    auto *ctx=ops->context;
    assert(ops->defaultMaxLayers==1 && ops->internalSlotMask==0xff);
    assert(nativeDpuBackendHasV2(ops) && !(ops->capabilities & native_dpu::kCapYuvNv12P010));
    assert(ops->start(ctx,3200,2136,120) && ops->frameCounter(ctx)==UINT32_MAX);
    native_dpu::LayerDesc l[4]{};
    native_dpu::SurfaceKey all[8]{},keys[8]{};
    for(unsigned i=0;i<8;++i) {
        all[i]=fixtureKey(0x900000000ull+i*0x02000000u,0x10000000+i*0x02000000u,6675);
        all[i].mappingSerial=i+1;
        assert(uke_dpu9_pair_backing(i,&all[i]));
    }
    auto bind=[&](unsigned i,unsigned slot){l[i].surface=all[slot];l[i].iova=all[slot].iova;};
    for(unsigned i=0;i<4;++i) {
        bind(i,i);
        l[i].format=native_dpu::kFmtBgra8;l[i].active=true;l[i].stride=12800;
        l[i].geom={0,0,3200,2136,0,0,3200,2136};
    }
    auto present=[&](bool fast,unsigned n=4,unsigned color=0xff112233) {
        return ops->presentWithBackground(ctx,l,n,color,fast,nullptr);
    };
    auto ack=[&](){
        m.mdp[0x15018]=1u<<17;
        if(gDpu9.pendingFlushMask&(1u<<17))assert(!ops->pollLatched(ctx,nullptr));
        m.mdp[0x15018]=0;
        ++m.mdp[0x350ac];
        for(unsigned i=0;i<55;++i)assert(!ops->pollLatched(ctx,nullptr));
        ++m.mdp[0x360ac];
        assert(ops->pollLatched(ctx,nullptr) && !ops->pollLatched(ctx,nullptr));
    };
    unsigned writes=m.writes;
    assert(!ops->canScanout(ctx,l,4) && !present(false) && m.writes==writes);
    l[3].geom={4,8,128,128,100,200,128,128};
    assert(present(false) && gDpu9.lastPlan.pipeMask==0x1f3);
    assert(m.mdp[0x150fc]==0x3001f && m.mdp[0x15018]==0x30238c3);
    assert(m.mdp[0x150b8]==8 && m.mdp[0x150bc]==(split?8:0));
    assert(m.mdp[0x44068]==0x400 && m.mdp[0x440b0]==0x600 && m.mdp[0x45080]==0x600);
    assert(m.mdp[0x44008]==0x03330222 && m.mdp[0x45010]==0x0fff0111);
    ack();
    for(unsigned i=0;i<4;++i)bind(i,i+4);
    ops->reserveScanout(ctx,all+4,4);
    assert(ops->activeScanoutKeys(ctx,keys,8)==8);
    for(auto &k:all)assert(ops->scanoutBusy(ctx,k.first));
    assert(present(true) && !present(true));
    assert(ops->activeScanoutKeys(ctx,keys,8)==8);
    m.mdp[0x15018]=0;m.mdp[0x36000]=0;
    assert(!ops->pollLatched(ctx,nullptr));m.mdp[0x36000]=1;
    ack();
    for(unsigned i=0;i<8;++i)assert(ops->scanoutBusy(ctx,all[i].first)==(i>=4));
    // Two local overlays leave resources for the cursor to cross the seam.
    l[1].geom={0,0,256,200,50,25,256,200};
    l[2].geom={0,0,256,200,1800,25,256,200};
    bind(1,4);bind(2,5);bind(3,3);bind(0,0);
    assert(present(false));ack();
    unsigned fastCount=0;
    auto move=[&](unsigned x,unsigned step){
        bind(0,step%3);l[3].geom.dx=x;l[3].geom.dy=step%700;
        auto before=m;auto state=gDpu9;
        assert(present(true) && m.flushes==before.flushes+1);
        auto actual=m;auto next=gDpu9;
        m=before;gDpu9=state;
        assert(present(false) && m.flushes==before.flushes+1);
        if(next.fastFlips!=state.fastFlips){assert(actual.writes<m.writes);++fastCount;}
        actual.mdp[0x15018]=m.mdp[0x15018];
        assert(actual.mdp==m.mdp);
        m=actual;gDpu9=next;ack();
    };
    for(unsigned i=0;i<240;++i)move(10+i*5,i);
    move(1472,240);
    for(unsigned x=1473;x<1600;++x)move(x,x);
    move(1600,1600);
    assert(fastCount==367);
    const auto full=gDpu9.fullPrograms;
    l[3].geom.sw=l[3].geom.dw=64;
    assert(present(true));ack();bind(3,7);assert(present(true));ack();
    assert(gDpu9.fullPrograms==full+2);
    ++l[3].surface.mappingSerial;writes=m.writes;
    assert(!present(true) && m.writes==writes);bind(3,7);
    l[1].active=false;assert(present(true));ack();
    assert(gDpu9.lastPlan.activeMask==13 && gDpu9.lastPlan.items[gDpu9.lastPlan.count-1].stage==7);
    l[2].active=l[3].active=false;
    assert(present(false) && m.mdp[0x150fc]==0x30000);ack();
    for(unsigned n=2;n<=3;++n){l[n-1].active=true;assert(present(false,n));ack();}
    assert(ops->blank(ctx,true));ack();
    assert(!ops->activeScanoutKeys(ctx,keys,8));
    if(split) {
        assert(present(false));ack();
        bind(0,7);assert(present(false));
        m.mdp[0x15018]=0;
        const auto right=m.mdp[0x360ac];
        m.mdp[0x360ac]=0;
        assert(!ops->pollLatched(ctx,nullptr));
        m.mdp[0x360ac]=right+1;++m.mdp[0x350ac];
        assert(!ops->pollLatched(ctx,nullptr) && ops->scanoutBusy(ctx,all[7].first));
        assert(ops->activeScanoutKeys(ctx,keys,8)==4);
    }
    ops->stop(ctx);
}

int main(){
    exercise(false);exercise(true);
    puts("PASS dual-DSI four-plane latch, eight live keys, 240 moves and seam sweep vs full replay");
}
