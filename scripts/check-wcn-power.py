#!/usr/bin/env python3
"""Exercise muyu WCN7850 ownership and rail votes with a simulated RPMh backend."""
from pathlib import Path
import hashlib
import json
import subprocess

root = Path(__file__).resolve().parents[1]
source = (root / 'package/WcnPower.cpp').read_text()
rails = source[source.index('struct WcnRail'):source.index('/* SM7675 apps RSC')]
body = source[source.index('// Protected by wcnLock'):source.index('/* Vote the PCIe NoC')]
usb = (root / 'package/UkeUsbBoard.cpp').read_text()
body += usb[usb.index('int uke_wcn_power_get'):usb.index('bool uke_bluetooth_clock_vote')]
out = root / 'drivers/QcaBluetooth/out/power-test'
out.mkdir(parents=True, exist_ok=True)

prefix = r'''
#include <cassert>
#include <cerrno>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <mutex>
#include <thread>
#include <atomic>
#include "WcnPower.h"
using IOLock = std::mutex;
static IOLock *IOLockAlloc() { return new IOLock; }
static void IOLockFree(IOLock *l) { delete l; }
static void IOLockLock(IOLock *l) { l->lock(); }
static void IOLockUnlock(IOLock *l) { l->unlock(); }
static unsigned prepare, enable, disable, l7bVotes;
static bool rail_failure, disable_failure, pmic_failure;
static bool l7b_failure, skip_radio_rails;
static int pmicPrepare() {
    prepare++;
    return pmic_failure ? -EIO : 0;
}
struct Window {};
constexpr unsigned kCmdDbSize=4, kCmdDbBase=0, kRscBase=1;
static void PE_parse_boot_argn(const char *name, unsigned *value, size_t) {
    assert(!strcmp(name, "bt-rails"));
    if (skip_radio_rails) *value = 0;
}
static void *IOMallocData(size_t n) { return malloc(n); }
static void IOFreeData(void *p, size_t) { free(p); }
static bool mapWindow(Window &, unsigned, unsigned) { return true; }
static void releaseWindow(Window &) {}
static uint32_t r32(Window &, unsigned) { return 3u << 16; }
static bool cmdDbFind(const uint8_t *, size_t, const char *name, uint32_t *addr) {
    const char *names[]={"smpe3","ldob7","ldob5","smpb3","smpb2","smpb1"};
    for (unsigned i=0; i<6; ++i) {
        if (!strcmp(names[i],name)) { *addr=(i+1)*16; return true; }
    }
    return false;
}
static bool submitTcs(Window &, unsigned tcs, const uint32_t *addr, const uint32_t *val, unsigned n) {
    const unsigned rail=addr[0]/16;
    assert(tcs<2 && rail>=1 && rail<=6);
    if (n==3) {
        const unsigned mv[]={0,940,1800,1200,976,1316,1864};
        assert(val[0]==7 && val[1]==mv[rail] && val[2]==1);
        if (rail==1) ++enable;
        if (rail==2) {
            ++l7bVotes;
            return !l7b_failure;
        }
        return !(rail_failure && rail==4);
    }
    assert(n==1 && val[0]==0 && rail!=2); // Never drop L7B, even before audio starts.
    if (rail==6) ++disable;
    return !(disable_failure && rail==4);
}
'''

tests = r'''
int main(int argc, char **argv) {
    // Separate processes model cold boots with no remembered L7B vote.
    if (argc == 2) {
        if (!strcmp(argv[1], "race")) {
            std::atomic<unsigned> ready{0};
            auto start = [&] {
                ++ready;
                while (ready.load() != 3) std::this_thread::yield();
            };
            std::thread wlan([&] { start(); assert(!sheng_wcn_power_get(SHENG_WCN_WLAN)); });
            std::thread bt([&] { start(); assert(!uke_wcn_power_get(UKE_WCN_BLUETOOTH)); });
            std::thread audio([&] { start(); assert(!muyu_audio_l7b_get()); });
            wlan.join(); bt.join(); audio.join();
            assert(prepare == 1 && enable == 1 && l7bVotes == 1);
        } else {
            skip_radio_rails = !strcmp(argv[1], "rails-off");
            if (skip_radio_rails) {
                assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
                assert(!uke_wcn_power_get(UKE_WCN_BLUETOOTH));
                assert(l7bVotes == 0);
            }
            l7b_failure = true;
            assert(muyu_audio_l7b_get() == EIO && l7bVotes == 1);
            l7b_failure = false;
            assert(!muyu_audio_l7b_get() && l7bVotes == 2);
            assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
            assert(!uke_wcn_power_get(UKE_WCN_BLUETOOTH));
            assert(l7bVotes == 2);
        }
        assert(sheng_wcn_power_owners() == 3);
        delete gWcnLock;
        return 0;
    }
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    assert(enable == 1 && prepare == 1 && sheng_wcn_power_owners() == 2);
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    assert(enable == 1 && prepare == 1);
    assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
    assert(enable == 1 && prepare == 1 && sheng_wcn_power_owners() == 3);
    // BT01: both radios active. A second L7B submission would fail on TCS 0.
    l7b_failure = true;
    assert(!muyu_audio_l7b_get() && !muyu_audio_l7b_get());
    assert(l7bVotes == 1 && sheng_wcn_power_owners() == 3);
    assert(!sheng_wcn_power_put(SHENG_WCN_BLUETOOTH));
    assert(!disable && sheng_wcn_power_owners() == 1);
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    assert(enable == 1 && prepare == 1 && sheng_wcn_power_owners() == 3);
    assert(!sheng_wcn_power_put(SHENG_WCN_WLAN));
    assert(!disable && sheng_wcn_power_owners() == 2);
    disable_failure = true;
    assert(sheng_wcn_power_put(SHENG_WCN_BLUETOOTH) == EIO);
    assert(sheng_wcn_power_owners() == 2);
    disable_failure = false;
    assert(!sheng_wcn_power_put(SHENG_WCN_BLUETOOTH));
    assert(sheng_wcn_power_owners() == 0);
    assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
    assert(enable == 2 && prepare == 2);
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    assert(enable == 2 && prepare == 2);
    unsigned before_disable = disable;
    assert(!sheng_wcn_power_put(SHENG_WCN_WLAN));
    assert(disable == before_disable);
    assert(!sheng_wcn_power_put(SHENG_WCN_BLUETOOTH));
    assert(disable == before_disable + 1);
    /* Rail failure rolls back power rails and leaves zero owners. */
    before_disable = disable;
    rail_failure = true;
    assert(sheng_wcn_power_get(SHENG_WCN_BLUETOOTH) == EIO);
    assert(disable == before_disable + 1 && !sheng_wcn_power_owners());
    /* PMIC failure does not touch rails and leaves zero owners. */
    rail_failure = false;
    pmic_failure = true;
    unsigned before_enable = enable;
    before_disable = disable;
    assert(sheng_wcn_power_get(SHENG_WCN_BLUETOOTH) == EIO);
    assert(enable == before_enable && disable == before_disable && !sheng_wcn_power_owners());
    assert(sheng_wcn_power_get(2) == EINVAL && sheng_wcn_power_put(2) == EINVAL);
    pmic_failure = false;
    assert(!muyu_audio_l7b_get() && !muyu_audio_l7b_get());
    assert(l7bVotes == 1 && !sheng_wcn_power_owners());
    rail_failure = true;
    assert(uke_wcn_power_get(UKE_WCN_BLUETOOTH) == EIO);
    assert(!uke_wcn_power_owners());
    rail_failure = false;
    assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
    before_disable = disable;
    assert(!uke_wcn_power_get(UKE_WCN_BLUETOOTH) && uke_wcn_power_owners() == 3);
    // Keep BT and the audio supply live across repeated WLAN departures.
    const unsigned before_enable_cycles = enable;
    for (unsigned cycle = 0; cycle < 32; ++cycle) {
        assert(!sheng_wcn_power_put(SHENG_WCN_WLAN) && uke_wcn_power_owners() == 2);
        assert(!muyu_audio_l7b_get() && l7bVotes == 1);
        assert(!sheng_wcn_power_get(SHENG_WCN_WLAN) && uke_wcn_power_owners() == 3);
        assert(enable == before_enable_cycles && disable == before_disable);
    }
    assert(!uke_wcn_power_put(UKE_WCN_BLUETOOTH));
    assert(sheng_wcn_power_owners() == 1 && disable == before_disable);
    assert(!sheng_wcn_power_put(SHENG_WCN_WLAN));
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    disable_failure = true;
    assert(sheng_wcn_power_put(SHENG_WCN_BLUETOOTH) == EIO);
    disable_failure = false;
    rail_failure = true;
    assert(sheng_wcn_power_get(SHENG_WCN_WLAN) == EIO && sheng_wcn_power_owners() == 2);
    rail_failure = false;
    assert(!sheng_wcn_power_get(SHENG_WCN_WLAN) && sheng_wcn_power_owners() == 3);
    assert(!sheng_wcn_power_put(SHENG_WCN_BLUETOOTH));
    assert(!sheng_wcn_power_put(SHENG_WCN_WLAN));
    assert(l7bVotes == 1);
    delete gWcnLock;
    return 0;
}
'''

(out / 'power.cpp').write_text(prefix + rails + body + tests)
subprocess.run(
    ['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
     '-I' + str(root / 'package'), str(out / 'power.cpp'), '-o', str(out / 'power')],
    check=True,
)
subprocess.run([out / 'power'], check=True)
for scenario in ('audio-first', 'rails-off', 'race'):
    subprocess.run([out / 'power', scenario], check=True)
(out / 'report.json').write_text(json.dumps(dict(
    passed=True,
    hardware_verified=False,
    source_sha256=hashlib.sha256((rails + body).encode()).hexdigest(),
), indent=2) + '\n')
print('PASS: WCN7850 concurrent WLAN/BT/audio, 940 mV S3E, shared L7B, rollback and retry')
