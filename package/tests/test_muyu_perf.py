"""Exercise the actual boot-argument paths for muyu cursor slots and boost tails."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
ufs = (root / 'drivers/ShengUfs/NativeUfs.cpp').read_text()
display = (root / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp').read_text()
cpu = (root / 'package/CpuFreqProbe.cpp').read_text()
gpu = (root / 'package/GpuPowerProbe.cpp').read_text()


def section(text, start, end):
    at = text.index(start)
    return text[at:text.index(end, at)]


program = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
static std::map<std::string,unsigned> args;
static bool PE_parse_boot_argn(const char *name, unsigned *out, size_t) {
    auto it=args.find(name);
    if(it==args.end())return false;
    *out=it->second;return true;
}
#include "NativeScanReturn.h"
#include "NativeDpuBackend.h"
using IOLock=int;
void IOLockLock(int *){} void IOLockUnlock(int *){}
void dpuClean(void *,size_t){} bool dpuTlbFlush(uintptr_t){return true;}
''' + section(ufs,'constexpr uint32_t kDpuWindow','// FSR fault bits') + r'''
unsigned slotCount(){
''' + section(ufs, '  unsigned allocateExternal = 0;', '  const size_t bytes = (2 + slots') + r'''
    gDpuSlots=slots;return slots;
}
''' + section(ufs, 'static uint32_t mapDpuSlot ', 'extern "C" int native_ufs_part_find') + section(
    display, '    static bool hwCursorWanted()', '    bool startCursor()') + section(
    gpu, 'unsigned bootArg(', 'volatile uint32_t gMetalStage') + r'''
void checkTails(unsigned boost,unsigned frame,unsigned idle,unsigned gpuBoost){
    unsigned gBoostMs,gFrameMs,gFramePct,gHidBoost;
    uint64_t boostAbs;
    auto nanoseconds_to_absolutetime=[](uint64_t n,uint64_t *out){*out=n;};
''' + section(cpu, '    unsigned mode = 0, capMHz', '    gFloorKHz =') + section(
    gpu, '    unsigned idleMs = bootArg(', '    unsigned maxC =') + section(
    gpu, '    nanoseconds_to_absolutetime((uint64_t)bootArg("sheng-gpu-dcvs-boost-ms"',
    '    nanoseconds_to_absolutetime(50000000ull, &wakeAbs)') + r'''
    assert(gBoostMs==boost && gFrameMs==frame && gFramePct==85 && gHidBoost==1);
    assert(idleMs==idle && boostAbs==gpuBoost*1000000ull);
}
int main(){
    checkTails(350,200,200,200);
    args={{"cpufreq-boost-ms",1200},{"cpufreq-frame-ms",400},{"gpu-dcvs-idle-ms",400},{"gpu-dcvs-boost-ms",600}};
    checkTails(1200,400,400,600);
    args["sheng-gpu-dcvs-boost-ms"]=55;args["sheng-gpu-dcvs-idle-ms"]=1;
    checkTails(1200,400,80,55);
    args.clear();
    assert(1018+sizeof(" hc=1")-1==1023);
    static uint64_t tables[1024+15*8192],pages[8192];
    gDpuTables=tables;
    for(unsigned i=0;i<8192;++i)pages[i]=0x900000000ull+i*4096ull;
    for(unsigned mode=0; mode<=3; ++mode)for(unsigned dp=0;dp<=1;++dp)for(unsigned hc=0;hc<=1;++hc){
        args={{"dpu-scanout",mode},{"uke-dp-ext-buffers",dp},{"hc",hc}};
        const bool enabled=mode==2 && hc;
        assert(slotCount()==8+6*dp+enabled && hwCursorWanted()==bool(hc));
        for(unsigned i=0;i<8;++i){
            const unsigned io=0x10000000+i*0x02000000;
            assert(native_ufs_dpu_map(i,pages,8192)==io);
            assert(native_adreno_scanout_leaves(io)==tables+1024+i*8192);
            assert(!native_adreno_scanout_leaves(io+4096));
        }
        assert(!native_ufs_dpu_map(8,pages,1) && !native_ufs_dpu_map(7,pages,8193));
        for(unsigned i=0;i<6;++i)assert(uke_ufs_dpu_map_external(i,pages,1)==(dp?0x20000000+i*0x02000000:0));
        assert(uke_ufs_dpu_map_external(6,pages,512)==(enabled?0x20000000+0xc000000*dp:0));
        assert(!uke_ufs_dpu_map_external(6,pages,513) && !uke_ufs_dpu_map_external(7,pages,1));
        assert(!native_adreno_scanout_leaves(0x20000000));
        native_dpu::SurfaceKey key{pages[0],pages[4096],pages[8191],0x1e000000,8192,1};
        assert(native_dpu::checkSurfacePages(key,native_adreno_scanout_leaves(key.iova),
            [](uint64_t){return native_dpu::PageProof::Disjoint;})==native_dpu::PageProof::Disjoint);
        assert(native_ufs_dpu_map(7,nullptr,0)==key.iova && !native_adreno_scanout_leaves(key.iova));
    }
    native_display::ScanReturn tracker;
    const void *shown[]={pages,pages+1,pages+2,pages+3};
    const void *fresh[]={pages+4,pages+5,pages+6,pages+7};
    unsigned returned=0;
    auto giveBack=[&](const void *p){assert(p==shown[returned++]);};
    tracker.takePlanes(1,shown,fresh);
    tracker.retirePlanes(2,giveBack);assert(!returned);
    tracker.retirePlanes(1,giveBack);tracker.retirePlanes(1,giveBack);assert(returned==4);
    const void *partial[]={pages+7,pages+4,pages,pages+4};
    tracker.takePlanes(2,fresh,partial);
    tracker.takePlanes(3,partial,fresh); // priority prepend reacquires both removed pages
    tracker.retirePlanes(2,giveBack);assert(returned==4);
    args={{"dpu-scanout",2}}; assert(!hwCursorWanted() && slotCount()==8);
    args["dpu-hw-cursor"]=1; assert(hwCursorWanted() && slotCount()==9);
    args["hc"]=0; assert(!hwCursorWanted() && slotCount()==8);
    args["hc"]=1;args["uke-dp-dpu"]=1;assert(!hwCursorWanted());
    puts("PASS: cursor gate, slot isolation, CPU/GPU boost defaults and overrides");
}
'''

with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'muyu-perf'
    subprocess.run(['clang++', '-I', str(root/'drivers/GopFramebuffer'), '-std=c++17', '-fsanitize=address,undefined', '-xc++', '-', '-o', str(binary)],
                   input=program, text=True, check=True)
    subprocess.run([binary], check=True)
