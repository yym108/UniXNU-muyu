# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run the button worker's power policy and sleep requests with a fake PM root."""
from pathlib import Path
import subprocess
import tempfile

PACKAGE = Path(__file__).resolve().parents[1]


def section(file, start, end):
    source = (PACKAGE / file).read_text()
    first = source.index(start)
    return source[first:source.index(end, first)]


program = r'''
#include <cassert>
#include <cstdio>
#include "UkeBacklightState.h"
#include "Wn8030.h"
static unsigned active, sleepNow, cancels, claims, blanks;
static bool lid, ready = true, rootAvailable = true;
static bool gPowerSleepRequested, gSleepActive, gPowerCancelWake;
static volatile uint32_t native_legacy_panel_off;
static bool (*uke_keyboard_lid_closed)() = [] { return lid; };
static void (*uke_backlight_power_blank)() = [] { ++blanks; };
static void (*uke_backlight_power_unblank)() = [] { ++cancels; };
static void uke_sleep_backlight(unsigned) { assert(false); }
static void IOLog(const char *, ...) {}
using IOReturn = int;
enum { kIOReturnSuccess, kIOPMSleepNow, kIOPMWakeEventSource, kIOMessageSystemWillNotSleep };
struct IOPMrootDomain {
    void requestUserActive(IOPMrootDomain *, const char *) { ++active; }
    void claimSystemWakeEvent(IOPMrootDomain *, int, const char *) { ++claims; }
    int receivePowerNotification(int msg) { assert(msg == kIOPMSleepNow); ++sleepNow; return 0; }
} rootDomain;
struct IOService {
    static IOPMrootDomain *getPMRootDomain() { return rootAvailable ? &rootDomain : nullptr; }
};
static bool uke_platform_sleep_ready() { return ready; }
static uint32_t counters[16], *native_legacy_swapstat = counters;
static uint64_t gWakeAt, now = 1;
static uint32_t gWakeFlips, gWakeLatches;
static bool gSystemAsleep, gLidClosed;
static uint64_t mach_absolute_time() { return now; }
static void absolutetime_to_nanoseconds(uint64_t ticks, uint64_t *ns) { *ns = ticks; }
struct IOTimerEventSource { void setTimeoutMS(unsigned ms) { assert(ms == 20); } } timer;
'''
program += section('KeyboardProbe.cpp', 'static bool coverActivity(', 'void handleReport(')
program += section('AppleARMBacklight.cpp', 'uint32_t gLidSavedLevel;', 'bool gRuntimeReady;')
program += section('UkeSleep.cpp', 'extern "C" bool uke_sleep_power_is_blanked', 'extern "C" void uke_sleep_probe')
program += section('ButtonProbe.cpp', 'bool gIgnorePowerUntilRelease;', 'uint64_t nowMs()')
program += r'''
static unsigned edge(uint32_t report, uint64_t ms) {
    static bool powerHeld, powerForwarded;
    static uint64_t powerDownMs;
'''
program += section('ButtonProbe.cpp', 'bool triggerPowerSleep', 'IOLockLock(gSinkLock);')
program += section('ButtonProbe.cpp', 'if (triggerPowerCancel)', 'uint64_t deadline = 0;')
program += r'''
    (void)waitMs;
    return hidReport;
}
int main() {
    native_legacy_panel_off = 1;
    counters[9] = 30;
    assert(!edge(2, 10) && active == 1 && gWakeAt && deferWakeBrightness(&timer));
    native_legacy_panel_off = 0;
    ++counters[9]; assert(deferWakeBrightness(&timer));
    ++counters[9]; assert(!deferWakeBrightness(&timer));
    assert(!edge(2, 900) && !edge(0, 920));
    assert(!sleepNow && !blanks && !claims && !cancels && !gPowerSleepRequested && !gPowerCancelWake);
    // Lit screen, including a fade or zero brightness without a PM blank.
    assert(!edge(2, 1000) && !edge(0, 1020) && sleepNow == 1 && blanks == 1);
    native_legacy_panel_off = 1;
    assert(!edge(2, 1040) && !edge(0, 1050) && gPowerCancelWake && !gPowerSleepRequested);
    assert(cancels == 1 && claims == 1 && active == 2 && sleepNow == 1);
    gSleepActive = true;
    assert(!edge(2, 1100) && !edge(0, 1120) && cancels == 2 && claims == 2);
    gSleepActive = gPowerCancelWake = false;
    gIgnorePowerUntilRelease = true; gWakeSuppressUntilMs = 1150 + kWakeSuppressMs;
    assert(!edge(2, 1200) && !edge(0, 1220) && !edge(2, 1300) && !edge(0, 1510));
    assert(edge(6, 1600) == 6 && !edge(0, 1620) && active == 3);
    native_legacy_panel_off = 0;
    assert(!edge(2, 1700) && !edge(2, 2499) && edge(2, 2500) == 2 && !edge(0, 2510));
    assert(!edge(2, 2600) && edge(10, 2610) == 10 && !edge(0, 2620) && sleepNow == 1);
    ready = false;
    native_legacy_panel_off = 1;
    lid = true;
    assert(edge(2, 2700) == 2 && !edge(0, 2710) && active == 3);
    lid = false;
    assert(!edge(2, 2800) && !edge(0, 2810) && active == 4);
    assert(sleepNow == 1 && !gPowerCancelWake && !gPowerSleepRequested);
    // Without platform sleep, an active-screen press remains HID through release,
    // even if the panel blanks partway through the press.
    native_legacy_panel_off = 0;
    assert(edge(2, 3000) == 2);
    native_legacy_panel_off = 1;
    assert(edge(2, 3050) == 2 && !edge(0, 3100) && active == 4);
    rootAvailable = false;
    assert(edge(2, 3200) == 2 && !edge(0, 3250) && active == 4);
    rootAvailable = true;
    gWakeAt = 0;
    uint8_t packet[WN8030_TOUCHPAD_REPORT]{};
    Wn8030Frame f{}; f.report = packet; f.kind = Wn8030Keyboard; f.length = WN8030_KEYBOARD_REPORT;
    auto input = [&] { if (coverActivity(f, packet)) uke_keyboard_wake_idle_display(); };
    input(); assert(active == 4);
    packet[3] = 4;
    lid = true; input(); lid = false;
    gSleepActive = true; input(); gSleepActive = false;
    gPowerSleepRequested = true; input(); gPowerSleepRequested = false;
    native_legacy_panel_off = 0; input(); native_legacy_panel_off = 1;
    assert(active == 4 && !gWakeAt);
    input(); assert(active == 5 && deferWakeBrightness(&timer));
    ++now; input(); assert(active == 5 && gWakeAt == now-1);
    counters[10] += 2; assert(!deferWakeBrightness(&timer));
    f.kind = Wn8030Touchpad; f.length = sizeof(packet);
    input(); assert(active == 5);
    packet[8] = 1; input(); assert(active == 6 && gWakeAt);
    assert(sleepNow == 1 && claims == 2 && cancels == 2 && !gPowerCancelWake);
    puts("PASS keyboard, touchpad, power button idle wake, frame gate, sleep/cancel, PON suppression, HID and lid");
}
'''
with tempfile.TemporaryDirectory() as work:
    binary = Path(work) / 'power_idle'
    subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-Wno-pointer-bool-conversion',
                    '-fsanitize=address,undefined', '-I', PACKAGE, '-x', 'c++', '-', '-o', binary],
                   input=program, text=True, check=True)
    subprocess.run([binary], check=True)
