// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sysctl interface for SM7675 DPU 9.x UBWC 4.0 direct scanout (matches UniXNU-sheng BootDiagExport.c ABI):
//   - hw.unixnu_dpu_ubwc_scanout (RW int: 0=off, 1=apps, 2=all)
//   - kern.unixnu_dpu9_ubwc_diag (RD string: live MDSS UBWC 4.0 register & flip diagnostics)
#include <sys/types.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/kauth.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <stdbool.h>

extern volatile int32_t native_dpu9_ubwc_mode;
extern volatile int32_t native_dpu9_stats[8];
extern volatile uint32_t native_dpu9_ubwc_diag[16];
extern volatile uint32_t native_adreno_scanout_cancel_returns __attribute__((weak_import));
extern volatile uint32_t native_adreno_ubwc_requests[4] __attribute__((weak_import));
extern volatile uint32_t native_legacy_direct[14];
extern uint64_t native_legacy_cursor[4];
extern uint32_t native_legacy_planes[31], uke_dpu9_planes[3];
extern volatile uint32_t native_legacy_swapstat[16], native_legacy_retirement_calls;
extern volatile uint64_t native_legacy_swap_timeouts;
extern volatile uint64_t native_legacy_e1_stats[16];
extern volatile uint64_t native_legacy_fence_hist[8];
extern int native_adreno_ring_report(char *,size_t) __attribute__((weak_import));
extern volatile uint64_t native_adreno_fence_wake[8] __attribute__((weak_import));
extern unsigned native_legacy_prepare_report(char *out, unsigned cap);
extern volatile int32_t native_gpu_dcvs_ext[8];
extern volatile uint32_t native_gpu_display_dcvs[4], native_gpu_perf_vote[2], native_gpu_dcvs[15];
extern volatile uint32_t native_adreno_cp_aperture[4] __attribute__((weak_import));
extern volatile uint32_t native_adreno_table_switches[8] __attribute__((weak_import));
extern volatile uint64_t native_adreno_vm_drain[3] __attribute__((weak_import));
extern volatile uint64_t native_gpu_vm_wait[3];
extern volatile uint64_t native_adreno_submit_us[8] __attribute__((weak_import));
extern int sheng_cpufreq_sched_text(char *out, size_t capacity);
extern bool native_dpu_ubwc_ready(void);

extern volatile uint32_t native_wifi_stats[29] __attribute__((weak_import));
extern volatile uint32_t native_wifi_ep[16] __attribute__((weak_import));
extern volatile uint32_t native_wifi_mhi[16] __attribute__((weak_import));
extern volatile uint32_t native_wifi_pon[12] __attribute__((weak_import));
extern char native_wifi_note[128][112] __attribute__((weak_import));
extern volatile uint32_t native_wifi_note_n __attribute__((weak_import));
extern volatile uint32_t native_ufs_extra_stream __attribute__((weak_import));

struct nw_wifi_stats_diag { uint32_t stage, scans, frames, beacons, bss_seen; int last_err; };
struct nw_buffer_stats_diag {
    uint64_t skb_allocations, skb_frees, dma_allocations, dma_frees;
    uint64_t live_dma, peak_dma, clones, cow, expansions, copied_bytes, allocation_failures;
    uint64_t pool_hits, pool_misses, pool_cached_bytes, pool_cached_blocks;
};
struct nw_wifi_status_diag {
    uint32_t state; int32_t result; uint8_t bssid[6]; uint8_t ssid_len; uint8_t ssid[32];
    uint32_t freq_mhz; int8_t signal_dbm; uint8_t mac[6]; uint32_t channels, tx_rate_100kbps;
};
extern struct nw_wifi_stats_diag nw_wifi_stats __attribute__((weak_import));
extern void nw_wifi_status_get(struct nw_wifi_status_diag *st) __attribute__((weak_import));
extern void nw_wifi_buffer_stats_get(struct nw_buffer_stats_diag *out) __attribute__((weak_import));
extern void nw_wifi_tx_reasons(char *text, int size) __attribute__((weak_import));

static int uke_dpu_ubwc_scanout_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const bool ready = native_dpu_ubwc_ready();
    int value = ready ? (int)__atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE) : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (kauth_cred_getuid(kauth_cred_get()) != 0) return EPERM;
    if (value < 0 || value > 2) return EINVAL;
    if (value && !ready) return ENOTSUP;
    __atomic_store_n(&native_dpu9_ubwc_mode, (int32_t)value, __ATOMIC_RELEASE);
    return 0;
}

SYSCTL_PROC(_hw, OID_AUTO, unixnu_dpu_ubwc_scanout,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            NULL, 0, uke_dpu_ubwc_scanout_sysctl, "I",
            "Enable DPU UBWC 4.0 direct scanout (0=off, 1=apps, 2=all)");

static int uke_dpu9_ubwc_diag_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[640];
    const volatile uint32_t *requests = native_adreno_ubwc_requests;
    const int n = snprintf(buf, sizeof(buf),
        "reg=%d ready=%u mode=%d dec=0x%08x mdss144=0x%08x ctrl2=0x%08x pred=0x%08x hbb=%u flips=%u errs=%u errmask=0x%x entries=%u"
        " dpuq=%u ubw4_req=%u companion_req=%u stored=%u"
        " pending=%u companion_ready=%u commits=%u invalidates=%u queries=%u cancel_returns=%u mismatches=%u",
        (int)native_dpu9_stats[0],
        native_dpu_ubwc_ready() ? 1u : 0u,
        (int)__atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE),
        native_dpu9_ubwc_diag[1],
        native_dpu9_ubwc_diag[2],
        native_dpu9_ubwc_diag[3],
        native_dpu9_ubwc_diag[4],
        native_dpu9_ubwc_diag[9],
        native_dpu9_ubwc_diag[5],
        native_dpu9_ubwc_diag[6],
        native_dpu9_ubwc_diag[7],
        native_dpu9_ubwc_diag[8], requests ? requests[0] : 0, requests ? requests[1] : 0,
        requests ? requests[2] : 0, requests ? requests[3] : 0,
        native_dpu9_ubwc_diag[10], native_dpu9_ubwc_diag[11], native_dpu9_ubwc_diag[12],
        native_dpu9_ubwc_diag[13], native_dpu9_ubwc_diag[14],
        &native_adreno_scanout_cancel_returns ? native_adreno_scanout_cancel_returns : 0,
        native_dpu9_ubwc_diag[15]);
    if (n <= 0) return ENOTSUP;
    const size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
    return SYSCTL_OUT(req, buf, len + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_dpu9_ubwc_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_dpu9_ubwc_diag_sysctl, "A",
            "SM7675 DPU 9.x UBWC 4.0 live diagnostics");

static int uke_display_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[2048];
    uint32_t p[31], b[3];
    for (unsigned i=0; i<31; ++i) p[i]=__atomic_load_n(&native_legacy_planes[i],__ATOMIC_RELAXED);
    for (unsigned i=0; i<3; ++i) b[i]=__atomic_load_n(&uke_dpu9_planes[i],__ATOMIC_RELAXED);
    const int prefix = snprintf(buf, sizeof(buf),
        "presents=%u latches=%u ubwc=%u map_fail=%u fallback=%u latch_50ms=%u fence_wait=%u fence_8ms=%u "
        "fence_irq=%llu watch_wake=%llu watch_timeout=%llu fence_us=%u fence_max_us=%u latch_us=%u latch_max_us=%u "
        "timeout_pending=%llu timeout_ready=%llu surface_fallback=%llu "
        "cursor_updates=%llu cursor_only_flips=%llu cursor_fallbacks=%llu cursor_errors=%llu "
        "initial=%u layers=%u cursor_index=%u updated=%x completed=%x active=%x formats=%x/%x reject=%u "
        "downgrades=%u submit_gen=%u confirmed_gen=%u hides=%u shapes=%u split=%u flush=%x pending=%x "
        "reject_masks=%x/%x reject_opts=%x/%x drop=%x reject_at=%u deferred=%u resumed=%u adopted=%u unchanged=%u "
        "cursor_watch_timeout=%u reject_detail=%u validation_pruned=%u validated_mask=%x submit_mask=%x four_latches=%u fence_status=%x retiring=%u retired=%u clears=%llu | ",
        (uint32_t)native_dpu9_stats[1], (uint32_t)native_dpu9_stats[4], native_dpu9_ubwc_diag[5],
        native_legacy_direct[2], native_legacy_direct[7], native_legacy_direct[3],
        native_legacy_direct[9], native_legacy_direct[13],
        (unsigned long long)(native_adreno_fence_wake ? native_adreno_fence_wake[1] : 0),
        (unsigned long long)native_legacy_e1_stats[12], (unsigned long long)native_legacy_e1_stats[13],
        native_legacy_direct[10], native_legacy_direct[11], native_legacy_direct[5], native_legacy_direct[4],
        (unsigned long long)native_legacy_e1_stats[14], (unsigned long long)native_legacy_e1_stats[15],
        (unsigned long long)native_legacy_e1_stats[5],
        (unsigned long long)__atomic_load_n(&native_legacy_cursor[0], __ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(&native_legacy_cursor[1], __ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(&native_legacy_cursor[2], __ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(&native_legacy_cursor[3], __ATOMIC_RELAXED),
        p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],p[12],p[13],b[0],b[1],b[2],
        p[14],p[15],p[16],p[17],p[18],p[19],p[20],p[21],p[22],p[23],p[24],p[25],p[26],p[27],p[28],p[29],p[30],
        native_legacy_swapstat[11],native_legacy_retirement_calls,(unsigned long long)native_legacy_swap_timeouts);
    if (prefix < 0 || (size_t)prefix >= sizeof(buf)) return EOVERFLOW;
    const unsigned room = (unsigned)sizeof(buf) - (unsigned)prefix;
    const unsigned used = native_legacy_prepare_report(buf + prefix, room);
    if (used >= room) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)prefix + used + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_display,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_display_sysctl, "A",
            "DPU9 presentation, producer waits, software vsync and scanout path counters");

static int uke_gpu_ring_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[1536];
    if (!native_adreno_ring_report) return ENOTSUP;
    const int n = native_adreno_ring_report(buf, sizeof(buf));
    if (!n) return ENOTSUP;
    if (n < 0 || (size_t)n >= sizeof(buf)) return EOVERFLOW;
    // Snapshot each bin once. Nearest rank ceil(0.95 * count), since boot.
    unsigned long long h[8], samples = 0;
    const char *const bucket[] = {"lt2", "lt4", "lt8", "lt12", "lt16", "lt32", "lt64", "ge64"};
    for (unsigned i = 0; i < 8; ++i) {
        h[i] = native_legacy_fence_hist[i];
        samples += h[i];
    }
    unsigned long long rank = samples - samples / 20;
    unsigned p = 0;
    while (p < 7 && rank > h[p]) rank -= h[p++];
    const int extra = snprintf(buf + n, sizeof(buf) - (size_t)n,
        " fence_p95_bucket=%s fence_hist_ms=%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu",
        samples ? bucket[p] : "na", h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
    if (extra < 0 || (size_t)extra >= sizeof(buf) - (size_t)n) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + (size_t)extra + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_gpu_ring,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_gpu_ring_sysctl, "A",
            "Muyu CP execution, admission and display fence waits");

static int uke_gpu_dcvs_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[768];
    const int32_t mc = native_gpu_dcvs_ext[5];
    const int n = (mc == (-2147483647 - 1))
        ? snprintf(buf, sizeof(buf),
            "lvl=%d mhz=%d busy=%d%% active_floor=%d eff_top=%d temp=na early_wakes=%d therm_caps=%d",
            native_gpu_dcvs_ext[0], native_gpu_dcvs_ext[1], native_gpu_dcvs_ext[2],
            native_gpu_dcvs_ext[3], native_gpu_dcvs_ext[4], native_gpu_dcvs_ext[6], native_gpu_dcvs_ext[7])
        : snprintf(buf, sizeof(buf),
            "lvl=%d mhz=%d busy=%d%% active_floor=%d eff_top=%d temp=%d.%dC early_wakes=%d therm_caps=%d",
            native_gpu_dcvs_ext[0], native_gpu_dcvs_ext[1], native_gpu_dcvs_ext[2],
            native_gpu_dcvs_ext[3], native_gpu_dcvs_ext[4], mc / 1000, (mc < 0 ? -mc : mc) % 1000 / 100,
            native_gpu_dcvs_ext[6], native_gpu_dcvs_ext[7]);
    if (n <= 0 || (size_t)n >= sizeof(buf)) return EOVERFLOW;
    const int extra = snprintf(buf + n, sizeof(buf) - (size_t)n,
        " bw_idx=%u vote_fail=%u wait_top=%u pending_samples=%u pending_top=%u paired_ramps=%u"
        " ttbr=%u vm_drains=%llu vm_drain_us=%llu vm_drain_8ms=%llu submits=%llu submit_us=%llu publish_us=%llu"
        " vm_blocks=%llu vm_rechecks=%llu vm_block_us=%llu"
        " cp_ap=%u/%d cp_check=0x%x cp_switches=%u",
        native_gpu_perf_vote[1], native_gpu_dcvs[3], native_gpu_display_dcvs[0], native_gpu_display_dcvs[1],
        native_gpu_display_dcvs[2], native_gpu_display_dcvs[3],
        native_adreno_cp_aperture ? native_adreno_cp_aperture[3] : 0,
        (unsigned long long)(native_adreno_vm_drain ? native_adreno_vm_drain[0] : 0),
        (unsigned long long)(native_adreno_vm_drain ? native_adreno_vm_drain[1] : 0),
        (unsigned long long)(native_adreno_vm_drain ? native_adreno_vm_drain[2] : 0),
        (unsigned long long)(native_adreno_submit_us ? native_adreno_submit_us[0] : 0),
        (unsigned long long)(native_adreno_submit_us ? native_adreno_submit_us[6] : 0),
        (unsigned long long)(native_adreno_submit_us ? native_adreno_submit_us[3] : 0),
        (unsigned long long)native_gpu_vm_wait[0], (unsigned long long)native_gpu_vm_wait[1],
        (unsigned long long)native_gpu_vm_wait[2],
        native_adreno_cp_aperture ? native_adreno_cp_aperture[0] : 0,
        native_adreno_cp_aperture ? (int32_t)native_adreno_cp_aperture[1] : INT32_MIN,
        native_adreno_cp_aperture ? native_adreno_cp_aperture[2] : UINT32_MAX,
        native_adreno_table_switches ? native_adreno_table_switches[0] : 0);
    if (extra < 0 || (size_t)extra >= sizeof(buf) - (size_t)n) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + (size_t)extra + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_gpu_dcvs,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_gpu_dcvs_sysctl, "A",
            "SM7675 Adreno 732 GPU DCVS & scheduler live diagnostics");

static int uke_cpu_sched_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[384];
    const int n = sheng_cpufreq_sched_text(buf, sizeof(buf));
    if (n <= 0) return ENOTSUP;
    if ((size_t)n >= sizeof(buf)) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_cpu_sched,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_cpu_sched_sysctl, "A",
            "CPU votes, EPSS domain state, per-CPU busy percentages and governor recommendations");

static int uke_wifi_diag_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[1024];
    int32_t st = (&native_wifi_stats[0] != NULL) ? (int32_t)native_wifi_stats[0] : -999;
    uint32_t ep = (&native_wifi_ep[0] != NULL) ? native_wifi_ep[0] : 0u;
    uint32_t id = (&native_wifi_stats[0] != NULL) ? native_wifi_stats[15] : 0u;
    uint32_t mhi = (&native_wifi_mhi[0] != NULL) ? native_wifi_mhi[0] : 0u;
    uint32_t smmu = (&native_ufs_extra_stream != NULL) ? native_ufs_extra_stream : 0u;
    uint32_t pwr = (&native_wifi_stats[0] != NULL) ? native_wifi_stats[11] : 0u;
    uint32_t phy = (&native_wifi_stats[0] != NULL) ? native_wifi_stats[12] : 0u;
    uint32_t ltssm = (&native_wifi_stats[0] != NULL) ? native_wifi_stats[13] : 0u;
    uint32_t noc = (&native_wifi_pon[0] != NULL) ? native_wifi_pon[9] : 0u;
    uint32_t notes = (&native_wifi_note_n != NULL) ? __atomic_load_n(&native_wifi_note_n, __ATOMIC_ACQUIRE) : 0u;
    int off = snprintf(buf, sizeof(buf),
        "st=%d ep=%u id=0x%x mhi=0x%x smmu=0x%x pwr=0x%x phy=0x%x ltssm=0x%x noc=0x%x notes=%u",
        st, ep, id, mhi, smmu, pwr, phy, ltssm, noc, notes);
    if (off < 0) return ENOTSUP;
    if ((size_t)off >= sizeof(buf)) off = (int)sizeof(buf) - 1;
    if (&native_wifi_note[0][0] != NULL && notes > 0) {
        uint32_t count = notes < 6u ? notes : 6u;
        uint32_t start = notes - count;
        for (uint32_t k = 0; k < count && (size_t)off + 4 < sizeof(buf); ++k) {
            const char *line = native_wifi_note[(start + k) & 127u];
            if (!line[0]) continue;
            int w = snprintf(buf + off, sizeof(buf) - (size_t)off, " | %.111s", line);
            if (w <= 0) break;
            if ((size_t)w >= sizeof(buf) - (size_t)off) { off = (int)sizeof(buf) - 1; break; }
            off += w;
        }
    }
    return SYSCTL_OUT(req, buf, (size_t)off + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_wifi_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_wifi_diag_sysctl, "A",
            "muyu WCN7850 PCIe0/SMMU/MHI/ath12k live diagnostics");

static int uke_wifi_tx_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[2048];
    int off = 0;
    struct nw_wifi_status_diag st;
    memset(&st, 0, sizeof(st));
    if (nw_wifi_status_get != NULL) nw_wifi_status_get(&st);
    uint32_t stage = 0, scans = 0, frames = 0, beacons = 0, bss = 0;
    int last_err = 0;
    if (&nw_wifi_stats != NULL) {
        stage = nw_wifi_stats.stage; scans = nw_wifi_stats.scans;
        frames = nw_wifi_stats.frames; beacons = nw_wifi_stats.beacons;
        bss = nw_wifi_stats.bss_seen; last_err = nw_wifi_stats.last_err;
    }
    int w = snprintf(buf + off, sizeof(buf) - (size_t)off,
        "sta=%u res=%d mac=%02x:%02x:%02x:%02x:%02x:%02x bssid=%02x:%02x:%02x:%02x:%02x:%02x freq=%u rssi=%d ch=%u rate=%u | stage=%u scans=%u frames=%u beacons=%u bss=%u err=%d\n",
        st.state, st.result,
        st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
        st.bssid[0], st.bssid[1], st.bssid[2], st.bssid[3], st.bssid[4], st.bssid[5],
        st.freq_mhz, (int)st.signal_dbm, st.channels, st.tx_rate_100kbps,
        stage, scans, frames, beacons, bss, last_err);
    if (w > 0) off += ((size_t)w < sizeof(buf) - (size_t)off) ? w : (int)(sizeof(buf) - (size_t)off - 1);

    if (nw_wifi_tx_reasons != NULL && (size_t)off + 8 < sizeof(buf)) {
        char tx[192];
        tx[0] = '\0';
        nw_wifi_tx_reasons(tx, (int)sizeof(tx));
        w = snprintf(buf + off, sizeof(buf) - (size_t)off, "tx: %s\n", tx);
        if (w > 0) off += ((size_t)w < sizeof(buf) - (size_t)off) ? w : (int)(sizeof(buf) - (size_t)off - 1);
    }

    if (nw_wifi_buffer_stats_get != NULL && (size_t)off + 16 < sizeof(buf)) {
        struct nw_buffer_stats_diag bs;
        memset(&bs, 0, sizeof(bs));
        nw_wifi_buffer_stats_get(&bs);
        w = snprintf(buf + off, sizeof(buf) - (size_t)off,
            "buf: skb=%llu/%llu dma=%llu/%llu live=%llu peak=%llu fail=%llu\n",
            (unsigned long long)bs.skb_allocations, (unsigned long long)bs.skb_frees,
            (unsigned long long)bs.dma_allocations, (unsigned long long)bs.dma_frees,
            (unsigned long long)bs.live_dma, (unsigned long long)bs.peak_dma,
            (unsigned long long)bs.allocation_failures);
        if (w > 0) off += ((size_t)w < sizeof(buf) - (size_t)off) ? w : (int)(sizeof(buf) - (size_t)off - 1);
    }

    uint32_t notes = (&native_wifi_note_n != NULL) ? __atomic_load_n(&native_wifi_note_n, __ATOMIC_ACQUIRE) : 0u;
    if (&native_wifi_note[0][0] != NULL && notes > 0) {
        uint32_t count = notes < 14u ? notes : 14u;
        uint32_t start = notes - count;
        for (uint32_t k = 0; k < count && (size_t)off + 4 < sizeof(buf); ++k) {
            const char *line = native_wifi_note[(start + k) & 127u];
            if (!line[0]) continue;
            w = snprintf(buf + off, sizeof(buf) - (size_t)off, "%.111s\n", line);
            if (w <= 0) break;
            if ((size_t)w >= sizeof(buf) - (size_t)off) { off = (int)sizeof(buf) - 1; break; }
            off += w;
        }
    }
    return SYSCTL_OUT(req, buf, (size_t)off + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, unixnu_wifi_tx,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_wifi_tx_sysctl, "A",
            "muyu WCN7850 TX/RX/buffer/notes live diagnostics");

void uke_dpu9_sysctl_anchor(void) {}

#include "BluetoothDiag.h"
extern BluetoothDiag native_bt_diag __attribute__((weak_import));

static int uke_bt_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const BluetoothDiag *d = &native_bt_diag;
    char buf[640];
#define BT_CACHED(field) (d ? __atomic_load_n(&d->field, __ATOMIC_ACQUIRE) : 0u)
    const int n = snprintf(buf, sizeof buf,
        "mode=%u state=%u stage=%u error=%d cleanup=%d owners=%x powered=%u baud=%u "
        "product=%x soc=%x rom=%x patch=%x pins=%x firmware_mask=%x tlv_sent=%u tlv_acks=%u "
        "tlv_status=%u tx=%llu rx=%llu timeouts=%llu line_errors=%llu dma_errors=%llu",
        BT_CACHED(mode), BT_CACHED(state), BT_CACHED(stage), (int)BT_CACHED(error),
        (int)BT_CACHED(cleanup), BT_CACHED(owners), BT_CACHED(powered), BT_CACHED(baud),
        BT_CACHED(product), BT_CACHED(soc), BT_CACHED(rom), BT_CACHED(patch), BT_CACHED(pins),
        BT_CACHED(firmware), BT_CACHED(sent), BT_CACHED(acks), BT_CACHED(status),
        BT_CACHED(tx), BT_CACHED(rx), BT_CACHED(timeouts), BT_CACHED(lineErrors), BT_CACHED(dmaErrors));
#undef BT_CACHED
    if (n < 0 || (size_t)n >= sizeof buf) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, unixnu_bt, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_bt_sysctl, "A", "Cached WCN7850 Bluetooth bring-up observations");

#include "UkeAudioDiag.h"
extern UkeAudioDiag native_audio_diag __attribute__((weak_import));
extern volatile int32_t native_adsp_stats[16] __attribute__((weak_import));
extern volatile int32_t native_audio_service[8] __attribute__((weak_import));

/* Never call into a driver from this handler, even when audio is offline. */
static int uke_audio_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[768];
    const UkeAudioDiag *d = &native_audio_diag;
#define CACHED(field) (d ? __atomic_load_n(&d->field, __ATOMIC_ACQUIRE) : 0u)
    const int n = snprintf(buf, sizeof buf,
        "adsp_stage=%d adsp_err=%d glink=%u spf=%u worker_stage=%u worker_err=%d "
        "l7b=%d ack=%x ids=%04x/%04x/%04x/%04x configured=%x calibrated=%x "
        "smmu=%x prm=%x tdm_hz=%u graph_open=%x mapped=%u pll=%x sysst_valid=%x "
        "sysst=%04x/%04x/%04x/%04x fault=%x mute=%x dma_submitted=%u dma_completed=%u "
        "dma_timeouts=%u dma_underruns=%u write_status=%x cleanup_err=%x service=%d "
        "running=%u tdm_clk_status=%d cmd_op=%x cmd_status=%x cmd_failure=%u cmd_token=%u attenuation_db=%u",
        native_adsp_stats ? __atomic_load_n(&native_adsp_stats[0], __ATOMIC_ACQUIRE) : 0,
        native_adsp_stats ? __atomic_load_n(&native_adsp_stats[1], __ATOMIC_ACQUIRE) : 0,
        CACHED(glink), CACHED(spf), CACHED(stage), (int)CACHED(error), (int)CACHED(rail), CACHED(ack),
        CACHED(id[0]), CACHED(id[1]), CACHED(id[2]), CACHED(id[3]), CACHED(configured), CACHED(calibrated),
        CACHED(smmu), CACHED(prm), CACHED(tdm), CACHED(graph), CACHED(mapped), CACHED(pll), CACHED(valid),
        CACHED(sysst[0]), CACHED(sysst[1]), CACHED(sysst[2]), CACHED(sysst[3]), CACHED(fault), CACHED(muted),
        CACHED(submitted), CACHED(completed), CACHED(timeouts), CACHED(underruns), CACHED(writeStatus),
        CACHED(cleanup), native_audio_service ? __atomic_load_n(&native_audio_service[0], __ATOMIC_ACQUIRE) : 0,
        CACHED(running), (int)CACHED(clockStatus), CACHED(cmdOp), CACHED(cmdStatus), CACHED(cmdFailure),
        CACHED(cmdToken), CACHED(attenuationDb));
#undef CACHED
    if (n < 0 || (size_t)n >= sizeof buf) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, unixnu_audio, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_audio_sysctl, "A", "Cached audio bring-up observations");

/* Read only cached observations. Weak imports also cover firmware-free CI builds. */
extern volatile int32_t native_video_stats[24] __attribute__((weak_import));
extern volatile uint32_t vt_paravirt_stage __attribute__((weak_import));
extern volatile uint32_t vt_host_sessions __attribute__((weak_import));
extern volatile uint32_t vt_host_frames_in __attribute__((weak_import));
extern volatile uint32_t vt_host_frames_out __attribute__((weak_import));
extern volatile uint32_t vt_host_errors __attribute__((weak_import));

static int uke_iris_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[384];
#define IRIS_STAT(i) (native_video_stats ? __atomic_load_n(&native_video_stats[i], __ATOMIC_ACQUIRE) : 0)
#define IRIS_VT(field) (&field ? __atomic_load_n(&field, __ATOMIC_ACQUIRE) : 0u)
    const int n = snprintf(buf, sizeof buf,
        "mode=%d stage=%d err=%d pas_status=%d hfi_ready=%d fw_booted=%d "
        "irq_count=%d worker_count=%d vt_published=%d sessions=%u frames_in=%u frames_out=%u errors=%u power_state=%d",
        IRIS_STAT(18), IRIS_STAT(0), IRIS_STAT(1), IRIS_STAT(10), IRIS_STAT(19), IRIS_STAT(20),
        IRIS_STAT(3), IRIS_STAT(4), IRIS_VT(vt_paravirt_stage) == 2, IRIS_VT(vt_host_sessions),
        IRIS_VT(vt_host_frames_in), IRIS_VT(vt_host_frames_out), IRIS_VT(vt_host_errors), IRIS_STAT(21));
#undef IRIS_STAT
#undef IRIS_VT
    if (n < 0 || (size_t)n >= sizeof buf) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, unixnu_iris, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_iris_sysctl, "A", "Cached Iris self-test and VideoToolbox counters");

/* Cached words only. No service lookup, bus access or driver callbacks.
 * Individual loads are atomic, but counters may advance during a read. */
extern volatile int32_t native_keyboard_stats[21] __attribute__((weak_import));
extern volatile int32_t native_keyboard_hid_stats[6] __attribute__((weak_import));
extern volatile int32_t native_battery_stats[16] __attribute__((weak_import));
extern volatile int32_t native_charger_stats[16] __attribute__((weak_import));
extern volatile int32_t native_charger_auth_stats[32] __attribute__((weak_import));
extern volatile int32_t native_charge_port_stats[6] __attribute__((weak_import));

#define CACHE_WORD(a, i) ((a) ? __atomic_load_n(&(a)[i], __ATOMIC_RELAXED) : 0)
static int uke_kb_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[768];
    int32_t k[21], h[6];
    for (unsigned i = 0; i < 21; ++i) k[i] = CACHE_WORD(native_keyboard_stats, i);
    for (unsigned i = 0; i < 6; ++i) h[i] = CACHE_WORD(native_keyboard_hid_stats, i);
    const int n = snprintf(buf, sizeof buf,
        "stage=%d detail=%d engine=%x rom=%x load_ms=%d irq=%u frames=%u reports=%x "
        "attach=%x hall=%x enabled=%d i2c_errors=%u geni_irq=%u bus=%x commands=%u "
        "auth_other=%x palms=%u irq_mask=%x recoveries=%u status=%d asleep=%d "
        "hid_started=%u hid_in=%u hid_errors=%u hid_out=%u hid_features=%u hid_last=%x",
        k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8], k[9], k[10], k[11],
        k[12], k[13], k[14], k[15], k[16], k[17], k[18], k[19], k[20],
        h[0], h[1], h[2], h[3], h[4], h[5]);
    if (n < 0 || (size_t)n >= sizeof buf) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, unixnu_kb, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_kb_sysctl, "A", "Cached WN8030 and cover HID counters");

static int uke_batt_sysctl SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[768];
#define BAT(i) CACHE_WORD(native_battery_stats, i)
#define CHG(i) CACHE_WORD(native_charger_stats, i)
#define AUTH(i) CACHE_WORD(native_charger_auth_stats, i)
#define PORT(i) CACHE_WORD(native_charge_port_stats, i)
    const int flags = CHG(13);
    const int n = snprintf(buf, sizeof buf,
        "stage=%d cycle=%u pct=%d mv=%d ma=%d temp=%d flags=%x online=%d ut=%d adapter=%d rt=%d "
        "lim_ma=%d max_ma=%d vbus_mv=%d vbus_ma=%d tl=%d max_w=%d apdo_w=%d suspended=%d "
        "fastchg=%d ucsi=%d otg=%d connector=%x pdv=%d ffc=%d mipps=%d/%d/%x/%x host=%d result=%d",
        BAT(0), BAT(6), BAT(1), BAT(2), BAT(3), BAT(4), BAT(5), CHG(0), CHG(1), CHG(2), CHG(3),
        CHG(4), CHG(5), CHG(6), CHG(7), CHG(10), CHG(12), PORT(5), (flags & 0x800) ? !!(flags & 8) : -1,
        PORT(0), PORT(1), PORT(2), PORT(3), (flags & 0x400) ? !!(flags & 4) : -1, PORT(4),
        AUTH(0), AUTH(5), AUTH(14), AUTH(15), AUTH(12), AUTH(2));
#undef PORT
#undef AUTH
#undef CHG
#undef BAT
    if (n < 0 || (size_t)n >= sizeof buf) return EOVERFLOW;
    return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
#undef CACHE_WORD
SYSCTL_PROC(_kern, OID_AUTO, unixnu_batt, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, uke_batt_sysctl, "A", "Cached PMIC battery, USB-C and MiPPS status");
