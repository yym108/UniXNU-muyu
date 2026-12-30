#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run GOP's actual early negotiation and rollback against a failing registry."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'NativeLegacyDisplay.cpp').read_text()


def section(start, end):
    at = source.index(start)
    return source[at:source.index(end, at)]


hardware = section('    bool startHardware()', '    static bool putNumber(')
assert hardware.index('publishDisplayAttributes') < hardware.index('publishInitialLayerProperties') < hardware.index('native_legacy_hotplug_notify')
registration = section('    void registerService(', '    bool isMainDisplay()')
assert registration.index('publishInitialLayerProperties') < registration.index('IOService::registerService')

program = r'''
#include "NativeDpuBackend.h"
#include <cassert>
#include <cstdio>
#include <map>
#include <string>
using namespace native_dpu;
static std::map<std::string,unsigned> args;
static bool PE_parse_boot_argn(const char *key,unsigned *out,size_t) {
    if(!args.count(key))return false;
    *out=args.at(key);return true;
}
static volatile uint32_t native_ufs_dpu_state=0x80000002;
static void native_ufs_dpu_map() {}
static void native_adreno_surface_fences() {}
static void uke_ufs_dpu_map_external() {}
static void uke_dpu9_pair_backing() {}
static unsigned uke_dpu9_pair_flush() {return 3;}
static NativeDpuBackendOps ops{};
static const auto *gDpuBackendOps=&ops;
static int failAt; static uint64_t native_legacy_cursor[4];
struct OSDictionary {
    std::map<std::string,unsigned> values;
    unsigned refs=1;
    bool published=false;
    void release(){if(!--refs)delete this;}
    void removeObject(const char *key){assert(!published);values.erase(key);}
    static OSDictionary *withCapacity(int){return --failAt==0?nullptr:new OSDictionary;}
    static OSDictionary *withDictionary(OSDictionary *d){
        auto *copy=withCapacity(1);if(copy)copy->values=d->values;return copy;
    }
};
#define OSSafeReleaseNULL(o) do {if(o)(o)->release();(o)=nullptr;} while(0)
#define OSDynamicCast(type,o) (o)
#define IOLog(...) ((void)0)
constexpr bool kOSBooleanTrue=true;
''' + section('extern "C" {uint32_t native_legacy_planes', 'static inline void countFormat') + r'''
struct Display {
    bool primary=true,hwCursorOn=false,hasBackendLayout=false;
    unsigned cursorStats[6]{};
    std::map<std::string,OSDictionary *> dict;
    std::map<std::string,unsigned> flags;
    std::string failKey,last;
    void getDisplayDimensions(uint32_t *w,uint32_t *h){*w=3200;*h=2136;}
    void publishCursorStats(){}
    static bool putNumber(OSDictionary *d,const char *k,unsigned n){assert(!d->published);d->values[k]=n;return true;}
    OSDictionary *getProperty(const char *k){return dict[k];}
    void removeProperty(const char *k){OSSafeReleaseNULL(dict[k]);flags.erase(k);}
    bool allow(const char *k){last=k;if(failKey!=k)return true;failKey.clear();return false;}
    bool setProperty(const char *k,OSDictionary *d){
        if(!allow(k))return false;
        ++d->refs;removeProperty(k);dict[k]=d;d->published=true;return true;
    }
    bool setProperty(const char *k,unsigned n,int bits=32){
        assert(bits==32);if(!allow(k))return false;flags[k]=n;return true;
    }
    Display(){
        for(auto k:{"IOMFBMaxSrcPixels","IOMFBScalingLimits"})dict[k]=new OSDictionary;
        for(auto k:compressionKeys){flags[k]=1;dict["IOMFBMaxSrcPixels"]->values[k]=1;}
        dict["IOMFBScalingLimits"]->values["YUVLayer_MaxScale"]=4;
        flags["IOMFBSupportsGPLite"]=flags["IOMFBYUVSupportKey"]=1;
    }
    ~Display(){
        for(auto &e:dict)OSSafeReleaseNULL(e.second);
        OSSafeReleaseNULL(singleLayerLimit);OSSafeReleaseNULL(linearSource);OSSafeReleaseNULL(linearScaling);
    }
    unsigned limit(){return dict.at("IOMFBNumLayers")->values.at("MaxNumLayers");}
''' + section('    static bool hwCursorWanted()', '    bool startCursor()') + section(
    '    OSDictionary *singleLayerLimit=', '    bool startDisplay(') + r'''
};
int main(){
    ops.abiVersion=1;ops.structSize=sizeof(ops);ops.capabilities=kCapMultiLayer|kCapCursorFlush;
    ops.start=[](void *,unsigned,unsigned,unsigned){return true;};
    ops.pollLatched=[](void *,uint64_t *){return true;};
    ops.canScanout=[](void *,const LayerDesc *,unsigned){return true;};
    ops.present=[](void *,const LayerDesc *,unsigned,bool,uint64_t *){return true;};
    ops.blank=[](void *,bool){return true;};
    args={{"hc",1},{"dpu-scanout",2},{"offline-legacy-pm",1},{"offline-legacy-phase",4}};
    for(auto kv:std::map<std::string,unsigned>{{"hc",0},{"dpu-layers",1},{"dpu-scanout",3},
        {"offline-legacy-phase",3},{"offline-legacy-pm",0},{"uke-dp-dpu",1},{"uke-dp-desktop",1}}){
        auto saved=args;args[kv.first]=kv.second;
        Display d;d.publishInitialLayerProperties();assert(d.limit()==1 && !d.flags.count("CursorPlane"));args=saved;
    }
    native_ufs_dpu_state=0xdead0002;assert(Display().backendLayerCount()==1);native_ufs_dpu_state=0x80000002;
    ops.capabilities=kCapMultiLayer|kCapDefaultMultiLayer;assert(Display().backendLayerCount()==1);
    ops.capabilities=kCapMultiLayer|kCapCursorFlush;
    for(int n=1;n<=4;++n){
        failAt=n;Display d;d.publishInitialLayerProperties();assert(d.limit()==1 && d.downgraded);
        d.publishInitialLayerProperties();assert(d.limit()==1);
    }
    Display d;d.publishInitialLayerProperties();assert(d.limit()==2 && d.last=="IOMFBNumLayers");
    assert(d.flags.at("CursorPlane")==1 && d.flags.at("IOMFBDisableFlip"));
    assert(d.flags.at("IOMFBYUV420UnSupported") && !d.flags.count("IOMFBSupportsGPLite"));
    assert(d.linearSource->values.empty() && d.linearScaling->values.empty());
    auto *reserved=d.singleLayerLimit;assert(reserved->values.at("FullFrameRequired")==1);
    d.failKey="IOMFBNumLayers";gDpuBackendOps=nullptr;d.publishInitialLayerProperties();
    assert(d.limit()==1 && reserved==d.dict.at("IOMFBNumLayers") && !d.flags.count("CursorPlane"));
    gDpuBackendOps=&ops;d.publishInitialLayerProperties();assert(d.limit()==1 && !d.flags.count("IOMFBDisableFlip"));
    Display e;e.failKey="IOMFBScalingLimits";e.publishInitialLayerProperties();assert(e.limit()==1 && e.downgraded);
    args.erase("hc");ops.abiVersion=2;ops.internalSlotMask=255;ops.defaultMaxLayers=4;
    ops.capabilities|=kCapDedicatedCursor|kCapOpaqueRgbBase;
    ops.reserveScanout=[](void *,const SurfaceKey *,unsigned){};
    ops.frameCounter=[](void *){return 0u;};
    ops.scanoutBusy=[](void *,uint64_t){return false;};
    ops.activeScanoutKeys=[](void *,SurfaceKey *,unsigned){return 0u;};
    ops.presentWithBackground=[](void *,const LayerDesc *,unsigned,unsigned,bool,uint64_t *){return true;};
    assert(Display().backendLayerCount()==1);
    for(unsigned n=1;n<=5;++n) {
        args["dpu-layers"]=n;
        Display v;v.publishInitialLayerProperties();assert(v.limit()==(n>4?1:n));
        if(n>=2 && n<=4){
            assert(v.v2Layers && v.flags["CursorPlane"]==(n==4?3:1));
            assert(v.flags.count("IOMFBSupportsGPLite")==unsigned(n==4));
            v.downgradeAndHold(5);v.publishInitialLayerProperties();assert(v.limit()==1);
        }
    }
    args["dpu-layers"]=4;ops.internalSlotMask=127;assert(Display().backendLayerCount()==1);
    ops.internalSlotMask=255;ops.capabilities&=~kCapDedicatedCursor;assert(Display().backendLayerCount()==1);
    args["dpu-layers"]=3;ops.reserveScanout=nullptr;assert(Display().backendLayerCount()==1);
    puts("PASS early publication, preflight exclusions, immutable reservation, allocation failures and sticky rollback");
}
'''
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / 'layers'
    subprocess.run(['clang++', '-std=c++17', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                    '-Wno-pointer-bool-conversion', '-I', root, '-x', 'c++', '-', '-o', exe],
                   input=program, text=True, check=True)
    subprocess.run([exe], check=True)
