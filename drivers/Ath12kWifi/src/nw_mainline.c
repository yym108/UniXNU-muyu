/* Board requests/status and Ethernet ownership. Wireless state is exclusively
 * cfg80211/mac80211; password authentication is exclusively wpa_supplicant. */
#include "lx_pci.h"
#include <net/mac80211.h>
#include "cfg80211/core.h"
#include "nw_mainline.h"
#include "nw_cfg80211_control.h"
#include "nw_events.h"
#include "nw_p2p_awdl.h"
#include "nw_awdl_bridge.h"

#define UI_BSS_MAX 128
static spinlock_t boundary_lock;
#ifdef NW_PLATFORM_AHB
struct nw_wifi_stats nw_wifi_stats;
static struct ieee80211_hw *g_hw;
void nw_wifi_hw_ready(struct ieee80211_hw *hw) { g_hw = hw; }
#endif
static struct nw_wifi_status status;
static struct nw_bss_info *bsses;
static unsigned bss_count, rx_drops;
/* When each held network was last heard, in ms of the clock that counts sleep: its age is taken from this at the read.
 * cfg80211 stamps a frame with jiffies, which stand still while the system sleeps. The lead of the sleep-counting clock
 * over jiffies is kept for the last few wakes, so a frame from before a sleep is as old as that sleep and more.
 * cfg80211 keeps every network it has heard, the oldest first; one not heard for HELD_MS when a scan ends is not held,
 * so the networks in range find a place among the UI_BSS_MAX. */
#define HELD_MS 120000
#define WAKES_MAX 8
#define WAKE_LEAD_MS 1000 /* the two clocks are read one after the other; less than this is not a sleep */
static u64 bss_heard[UI_BSS_MAX];
static struct { u64 since; s64 lead; } wakes[WAKES_MAX];
static unsigned wake_count;
static s64 lead_before; /* the lead before wakes[0] */
static s64 clock_lead(u64 now) { return (s64)(lx_boottime_ns() / 1000000ULL) - (s64)now; }
static void note_wake(void) {
  u64 now = lx_now_ms(); s64 lead = clock_lead(now);
  if (lead - (wake_count ? wakes[wake_count - 1].lead : lead_before) < WAKE_LEAD_MS) return;
  if (wake_count == WAKES_MAX) { lead_before = wakes[0].lead; memmove(wakes, wakes + 1, (--wake_count) * sizeof(wakes[0])); }
  wakes[wake_count].since = now; wakes[wake_count++].lead = lead;
}
static u64 heard_at(unsigned long stamp) {
  s64 lead = lead_before;
  for (unsigned i = 0; i < wake_count && wakes[i].since <= stamp; i++) lead = wakes[i].lead;
  return (u64)((s64)stamp + lead);
}
struct ui_request { unsigned operation; u8 ssid[32], ssid_length, bssid[6], has_bssid; char password[64]; u8 password_length;
                   u32 scan_frequencies[NW_WIFI_SCAN_FREQUENCIES_MAX]; u8 scan_frequency_count; };
static struct ui_request ui;
static struct ui_request queued_scan;
static struct { bool pending, enabled, must_stop; unsigned revision, retries; u64 retry_at; } radio;
static u64 scan_deadline;
static bool scan_waiting, active_scan_unscoped;
static u64 join_deadline;
static bool join_waiting;
static struct {
  u64 generation;
  bool authorized, secured, associated;
  u32 pairwise, group, mfp;
  unsigned ptk, gtk, igtk;
  unsigned hint;
  u8 target[ETH_ALEN];
} port;
static struct nw_wifi_status last_join;
/* Only a recent observation can override the last successful channel. The
 * latter is a probe hint, never evidence that the AP is still there. */
static unsigned channel_hint_locked(const u8 *ssid, size_t length, const u8 *address,
                                    const struct cfg80211_scan_request *request) {
  u64 now = lx_boottime_ns() / 1000000ULL;
  unsigned frequency = 0;
  int best_signal = -200;
  for (unsigned i = 0; i < bss_count; i++) {
    const struct nw_bss_info *bss = &bsses[i];
    if (now < bss_heard[i] || now - bss_heard[i] >= 30000 || bss->ssid_len != length ||
        memcmp(bss->ssid, ssid, length) || (address && !ether_addr_equal(address, bss->bssid)) ||
        bss->signal_dbm <= best_signal) continue;
    if (request) {
      unsigned j = 0;
      while (j < request->n_channels && request->channels[j]->center_freq != bss->freq_mhz) ++j;
      if (j == request->n_channels) continue;
    }
    best_signal = bss->signal_dbm; frequency = bss->freq_mhz;
  }
  if (!frequency && last_join.ssid_len == length && !memcmp(last_join.ssid, ssid, length) &&
      (!address || ether_addr_equal(last_join.bssid, address))) frequency = last_join.freq_mhz;
  return frequency;
}
#define NW_TX_RING_SLOTS 2048u
#define NW_TX_RING_MASK  (NW_TX_RING_SLOTS - 1u)
#define NW_TX_MAX_BYTES  (4u * 1024u * 1024u)
struct tx_slot {
  unsigned length, epoch;
  u32 csum_flags;
  void *context;
  nw_packet_reader reader;
  void (*release)(void *);
  u8 *copy;
};
static struct tx_slot *tx_ring;
enum tx_failure { TX_STALE, TX_STOPPED, TX_ALLOC, TX_READ, TX_XMIT, TX_FAILURES };
/* Single worker, FIFO epochs. Log the first and powers of two per reason. */
static struct { unsigned epoch, count[TX_FAILURES]; } tx_errors;
static void tx_failed(unsigned failed_epoch, enum tx_failure reason) {
  static const char *const names[] = { "stale", "stopped", "alloc", "read", "xmit" };
  if (tx_errors.epoch != failed_epoch) {
    memset(&tx_errors, 0, sizeof(tx_errors)); tx_errors.epoch = failed_epoch;
  }
  unsigned count = ++tx_errors.count[reason];
  if (!(count & (count - 1))) lx_log(4, "wifi: tx epoch %u %s drops %u", failed_epoch, names[reason], count);
}
static unsigned tx_head, tx_tail, tx_count, tx_bytes, epoch;
static bool stopping;
static bool teardown_active;
static bool scan_ack_pending;
static struct nw_vdev_table p2p_vdevs;
static struct nw_sta_coex_state p2p_coex;
static struct nw_roc_engine p2p_roc;
static enum nw_roc_end_reason p2p_preempt_reason;
#define NW_STA_ACTIVITY_WINDOW_MS    250u
#define NW_STA_ACTIVITY_HOLD_MS      1000u
#define NW_STA_INTERACTIVE_THRESHOLD 2u
#define NW_STA_ACTIVITY_THRESHOLD    16u
#define NW_STA_BULK_THRESHOLD        500u
static u64 sta_tx_frames;
static u64 sta_activity_window_ms;
static u64 sta_activity_sample_frames;
static u64 sta_interactive_until_ms;
static u64 sta_high_throughput_until_ms;
static u64 sta_bulk_throughput_until_ms;
static struct work_struct transmit_work;
static void transmit(void);
static void transmit_run(struct work_struct *work) {
  (void)work; transmit(); nw_mainline_poll();
}

static void sync_p2p_coex_locked(void) {
  struct net_device *primary_dev = nw_cfg80211_primary();
  bool hw_scanning = primary_dev && primary_dev->ieee80211_ptr && primary_dev->ieee80211_ptr->wiphy &&
                     READ_ONCE(wiphy_to_rdev(primary_dev->ieee80211_ptr->wiphy)->scan_req) != NULL;
  p2p_coex.radio_enabled = radio.enabled && !radio.pending && !stopping;
  p2p_coex.sleeping = stopping || !radio.enabled || radio.pending;
  p2p_coex.scanning = scan_waiting || hw_scanning || status.state == NW_STA_SCANNING;
  p2p_coex.authenticating = join_waiting || teardown_active ||
      ui.operation == NW_CONTROL_DISCONNECT_REQUEST ||
      (status.state >= NW_STA_AUTH && status.state < NW_STA_UP);
  p2p_coex.connected = status.state == NW_STA_UP;
  p2p_coex.home_freq_mhz = status.state == NW_STA_UP ? status.freq_mhz : 0u;
  if (p2p_coex.connected) {
    u64 now_ms = lx_now_ms();
    u64 total_frames = (u64)READ_ONCE(nw_wifi_stats.frames) + sta_tx_frames;
    u64 delta = total_frames >= sta_activity_sample_frames ? (total_frames - sta_activity_sample_frames) : 0ULL;
    if (delta >= NW_STA_INTERACTIVE_THRESHOLD)
      sta_interactive_until_ms = now_ms + NW_STA_ACTIVITY_HOLD_MS;
    if (delta >= NW_STA_ACTIVITY_THRESHOLD)
      sta_high_throughput_until_ms = now_ms + NW_STA_ACTIVITY_HOLD_MS;
    if (delta >= NW_STA_BULK_THRESHOLD)
      sta_bulk_throughput_until_ms = now_ms + NW_STA_ACTIVITY_HOLD_MS;
    if (sta_activity_window_ms == 0 || now_ms < sta_activity_window_ms ||
        now_ms - sta_activity_window_ms >= NW_STA_ACTIVITY_WINDOW_MS) {
      sta_activity_window_ms = now_ms;
      sta_activity_sample_frames = total_frames;
    }
    p2p_coex.sta_active = sta_interactive_until_ms > now_ms;
    p2p_coex.high_throughput = sta_high_throughput_until_ms > now_ms;
    p2p_coex.bulk_throughput = sta_bulk_throughput_until_ms > now_ms;
  } else {
    sta_interactive_until_ms = 0;
    sta_high_throughput_until_ms = 0;
    sta_bulk_throughput_until_ms = 0;
    p2p_coex.sta_active = false;
    p2p_coex.high_throughput = false;
    p2p_coex.bulk_throughput = false;
  }
  nw_vdev_set_primary_state(&p2p_vdevs, p2p_coex.connected, p2p_coex.home_freq_mhz);
}

static void before_radio_stop(void) {
  nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_SLEEP);
}

static void before_begin_attempt(void) {
  nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_ROAM);
  if (p2p_roc.state != NW_ROC_IDLE)
    (void)nw_roc_preempt(&p2p_roc, NW_ROC_END_PREEMPT_ROAM);
}

static void before_sta_scan(void) {
  nw_awdl_bridge_preempt_roc(NW_ROC_END_PREEMPT_SCAN);
}

static void request_p2p_preempt_locked(enum nw_roc_end_reason reason) {
  if (p2p_roc.state == NW_ROC_IDLE) return;
  if (p2p_preempt_reason == NW_ROC_END_NONE || reason == NW_ROC_END_PREEMPT_SLEEP)
    p2p_preempt_reason = reason;
}

static int status_result(int result) {
  switch (result) {
  case NW_CONTROL_OK: return NW_RES_OK;
  case NW_CONTROL_AUTH_FAILED: return NW_RES_BAD_KEY;
  case NW_CONTROL_TIMED_OUT: return NW_RES_TIMEOUT;
  case NW_CONTROL_NOT_FOUND: return NW_RES_NOT_FOUND;
  case NW_CONTROL_UNSUPPORTED: return NW_RES_UNSUPPORTED;
  default: return NW_RES_FAILED;
  }
}
static void scan_snapshot(struct net_device *dev) {
  struct cfg80211_registered_device *rdev = wiphy_to_rdev(dev->ieee80211_ptr->wiphy);
  struct cfg80211_internal_bss *entry;
  rcu_read_lock(); spin_lock_bh(&rdev->bss_lock);
  cfg80211_bss_expire(rdev);
  lx_shared_spin_lock(&boundary_lock);
  bss_count = 0;
  u64 now = lx_boottime_ns() / 1000000ULL;
  list_for_each_entry(entry, &rdev->bss_list, list) {
    const struct cfg80211_bss_ies *ies = rcu_dereference(entry->pub.ies);
    if (!ies || !entry->pub.channel) continue;
    /* The joined network always has a place: the last one when the list is full. */
    bool joined = status.state >= NW_STA_AUTH && ether_addr_equal(entry->pub.bssid, status.bssid);
    u64 heard = heard_at(entry->ts);
    if (!joined && (bss_count == UI_BSS_MAX || (now > heard && now - heard > HELD_MS))) continue;
    unsigned place = bss_count == UI_BSS_MAX ? UI_BSS_MAX - 1 : bss_count++;
    struct nw_bss_info *out = &bsses[place]; memset(out, 0, sizeof(*out)); bss_heard[place] = heard;
    memcpy(out->bssid, entry->pub.bssid, ETH_ALEN);
    out->freq_mhz = entry->pub.channel->center_freq;
    out->signal_dbm = rdev->wiphy.signal_type == CFG80211_SIGNAL_TYPE_MBM ? entry->pub.signal / 100 : entry->pub.signal;
    out->caps = entry->pub.capability; out->beacon_int = entry->pub.beacon_interval;
    out->ie_len = min_t(size_t, ies->len, sizeof(out->ie)); memcpy(out->ie, ies->data, out->ie_len);
    const struct element *ssid = cfg80211_find_elem(WLAN_EID_SSID, ies->data, ies->len);
    if (ssid && ssid->datalen <= 32) { out->ssid_len = ssid->datalen; memcpy(out->ssid, ssid->data, ssid->datalen); }
  }
  nw_wifi_stats.bss_seen = bss_count;
  lx_shared_spin_unlock(&boundary_lock); spin_unlock_bh(&rdev->bss_lock); rcu_read_unlock();
}
static int packet_read(void *context, size_t offset, void *destination, size_t length) {
  struct sk_buff *packet = context;
  if (offset > packet->len || length > packet->len - offset) return -EINVAL;
  return skb_copy_bits(packet, offset, destination, length);
}
static int input(struct net_device *dev, struct sk_buff *packet) {
  (void)dev;
  if (!skb_mac_header_was_set(packet) || skb_headroom(packet) < ETH_HLEN ||
      skb_mac_header(packet) != packet->data - ETH_HLEN) { rx_drops++; kfree_skb(packet); return -EINVAL; }
  skb_push(packet, ETH_HLEN);
  const u32 csum_flags = packet->ip_summed == CHECKSUM_UNNECESSARY ? NW_CSUM_RX_VALID : 0u;
  if (nw_events.rx_packet_ex) {
    nw_wifi_stats.frames++; nw_events.rx_packet_ex(packet, packet->len, packet_read, csum_flags);
    kfree_skb(packet); return 0;
  }
  if (nw_events.rx_packet) {
    nw_wifi_stats.frames++; nw_events.rx_packet(packet, packet->len, packet_read);
    kfree_skb(packet); return 0;
  }
  if (skb_linearize(packet)) { rx_drops++; kfree_skb(packet); return -ENOMEM; }
  nw_wifi_stats.frames++;
  if (nw_events.rx) nw_events.rx(packet->data, packet->len); else rx_drops++;
  kfree_skb(packet); return 0;
}
static void input_flush(struct net_device *dev) { (void)dev; if (nw_events.rx_flush) nw_events.rx_flush(); }
static void ready(struct net_device *dev) {
  dev->input = input; dev->input_flush = input_flush;
  lx_shared_spin_lock(&boundary_lock);
  memcpy(status.mac, dev->dev_addr, ETH_ALEN); status.state = NW_STA_IDLE;
  status.channels = ieee80211_get_num_supported_channels(dev->ieee80211_ptr->wiphy);
  (void)nw_vdev_table_init(&p2p_vdevs, dev->dev_addr, 0u);
  sync_p2p_coex_locked();
  lx_shared_spin_unlock(&boundary_lock);
  nw_wifi_hw_ready(wiphy_to_ieee80211_hw(dev->ieee80211_ptr->wiphy));
  nw_wifi_stats.stage = 4;
}
static void clear_connection(unsigned state) {
  memset(&port, 0, sizeof(port));
  status.tx_rate_100kbps = 0;
  status.state = state; memset(status.bssid, 0, sizeof(status.bssid));
  status.ssid_len = 0; memset(status.ssid, 0, sizeof(status.ssid)); status.freq_mhz = 0; status.signal_dbm = 0;
  sta_interactive_until_ms = 0;
  sta_high_throughput_until_ms = 0;
  sta_bulk_throughput_until_ms = 0;
}
static bool promote_queued_scan_locked(void) {
  if (queued_scan.operation != NW_CONTROL_SCAN_REQUEST || ui.operation ||
      !radio.enabled || radio.pending || status.state >= NW_STA_AUTH) return false;
  ui = queued_scan; memzero_explicit(&queued_scan, sizeof(queued_scan));
  active_scan_unscoped = false; scan_waiting = true; scan_deadline = lx_now_ms() + 12000;
  return true;
}
/* Called only for successful cfg80211 operations. A failed install must never
 * satisfy a new association. A group rekey may overlap the previous index. */
static void key_applied(const struct nw_control_view *view) {
  u32 flags, index, cipher;
  if (nw_control_get_u32(view, NW_CONTROL_ATTR_KEY_FLAGS, &flags) ||
      nw_control_get_u32(view, NW_CONTROL_ATTR_KEY_INDEX, &index) || index > 7 ||
      nw_control_get_u32(view, NW_CONTROL_ATTR_CIPHER, &cipher)) return;
  unsigned *mask;
  if (flags & NW_CONTROL_KEY_PAIRWISE) {
    size_t len;
    const u8 *addr = nw_control_get(view, NW_CONTROL_ATTR_BSSID, &len);
    if (!addr || len != ETH_ALEN || !ether_addr_equal(addr, status.bssid)) return;
    mask = &port.ptk;
  } else mask = index >= 4 ? &port.igtk : &port.gtk;
  if (flags & NW_CONTROL_KEY_DELETE) *mask &= ~BIT(index);
  else if (cipher && (mask == &port.igtk || cipher == (mask == &port.ptk ? port.pairwise : port.group)))
    *mask |= BIT(index);
}
static bool port_ready_locked(void) {
  return join_waiting && status.state == NW_STA_KEYS && port.generation && port.authorized && port.associated &&
         (!port.secured || port.pairwise) && (!port.pairwise || port.ptk) &&
         (!port.group || port.gtk) && (!port.mfp || port.igtk) && !stopping && radio.enabled && !radio.pending;
}
/* Worker only, outside the request's wiphy lock and the native spinlock. */
static bool peer_ready(struct net_device *dev, const u8 *addr) {
  if (!dev || !dev->registered || !netif_running(dev) || !netif_carrier_ok(dev) ||
      !dev->tx || !dev->netdev_ops || !dev->netdev_ops->ndo_start_xmit || dev->input != input ||
      !(nw_events.rx || nw_events.rx_packet || nw_events.rx_packet_ex) ||
      (nw_events.interface_ready && !nw_events.interface_ready())) return false;
  struct wireless_dev *wdev = dev->ieee80211_ptr;
  if (!wdev || !wdev->connected || !ether_addr_equal(wdev->u.client.connected_addr, addr)) return false;
  struct wiphy *wiphy = wdev->wiphy;
  const struct cfg80211_ops *ops = wiphy_to_rdev(wiphy)->ops;
  struct station_info info = {0};
  u32 required = BIT(NL80211_STA_FLAG_ASSOCIATED) | BIT(NL80211_STA_FLAG_AUTHORIZED);
  wiphy_lock(wiphy);
  bool ok = ops->get_station && !ops->get_station(wiphy, dev, addr, &info) &&
            (info.filled & BIT_ULL(NL80211_STA_INFO_STA_FLAGS)) &&
            (info.sta_flags.set & info.sta_flags.mask & required) == required;
  cfg80211_sinfo_release_content(&info);
  wiphy_unlock(wiphy);
  return ok;
}
static void finish_authorization(void) {
  lx_shared_spin_lock(&boundary_lock);
  bool check = port_ready_locked();
  struct nw_wifi_status candidate = status;
  lx_shared_spin_unlock(&boundary_lock);
  if (!check || !peer_ready(nw_cfg80211_primary(), candidate.bssid)) return;
  lx_shared_spin_lock(&boundary_lock);
  bool publish = port_ready_locked() && candidate.generation == status.generation &&
                 ether_addr_equal(candidate.bssid, status.bssid) && tx_ring && lx_now_ms() < join_deadline;
  if (publish) {
    join_waiting = false;
    status.state = NW_STA_UP; status.result = NW_RES_OK;
    last_join = status;
    sync_p2p_coex_locked();
  }
  lx_shared_spin_unlock(&boundary_lock);
  if (publish && nw_events.connect_done) nw_events.connect_done(NW_RES_OK);
}
static void event(unsigned operation, int result, const struct nw_control_view *view) {
  if (stopping) return;
  struct net_device *dev = nw_cfg80211_primary();
  uint32_t value; size_t length;
  if (operation == NW_CONTROL_SCAN_DONE) {
    if (dev) scan_snapshot(dev);
    lx_shared_spin_lock(&boundary_lock);
    bool notify = scan_waiting && ui.operation != NW_CONTROL_SCAN_REQUEST;
    if (!notify) {
      lx_shared_spin_unlock(&boundary_lock);
      nw_wifi_stats.scans++;
      return;
    }
    scan_waiting = false; active_scan_unscoped = false;
    if (status.state == NW_STA_SCANNING) status.state = NW_STA_IDLE;
    bool promoted = promote_queued_scan_locked();
    sync_p2p_coex_locked();
    lx_shared_spin_unlock(&boundary_lock);
    nw_wifi_stats.scans++; if (!promoted && nw_events.scan_done) nw_events.scan_done(); return;
  }
  lx_shared_spin_lock(&boundary_lock);
  if (!radio.enabled || radio.pending || ui.operation == NW_CONTROL_JOIN_REQUEST || ui.operation == NW_CONTROL_DISCONNECT_REQUEST ||
      (port.generation && view && port.generation != view->header.generation)) {
    lx_shared_spin_unlock(&boundary_lock); return;
  }
  switch (operation) {
  case NW_CONTROL_AUTHENTICATE: {
    if (!join_waiting) break;
    port.hint = 0; /* SME reused a BSS without scanning. */
    port.authorized = port.associated = false;
    status.state = NW_STA_AUTH;
    const void *ssid = nw_control_get(view, NW_CONTROL_ATTR_SSID, &length);
    if (ssid && length <= 32) { status.ssid_len = length; memcpy(status.ssid, ssid, length); }
    break;
  }
  case NW_CONTROL_ASSOCIATE:
    if (!join_waiting || status.state != NW_STA_AUTH) break;
    port.authorized = port.associated = false;
    port.ptk = port.gtk = port.igtk = 0;
    nw_control_get_u32(view, NW_CONTROL_ATTR_PAIRWISE_CIPHER, &port.pairwise);
    nw_control_get_u32(view, NW_CONTROL_ATTR_GROUP_CIPHER, &port.group);
    nw_control_get_u32(view, NW_CONTROL_ATTR_MFP, &port.mfp);
    status.state = NW_STA_ASSOC;
    break;
  case NW_CONTROL_SET_KEY:
    if (status.state == NW_STA_KEYS) key_applied(view);
    break;
  case NW_CONTROL_ASSOC_RESULT: {
    if (!join_waiting || status.state != NW_STA_ASSOC) break;
    if (nw_control_get_u32(view, NW_CONTROL_ATTR_STATUS_CODE, &value) || value) {
      join_waiting = false;
      if (!ui.operation) { memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST; }
      clear_connection(NW_STA_IDLE); status.result = NW_RES_REJECTED;
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock); if (nw_events.connect_done) nw_events.connect_done(NW_RES_REJECTED); return;
    }
    const void *address = nw_control_get(view, NW_CONTROL_ATTR_BSSID, &length);
    if (!address || length != ETH_ALEN || !is_valid_ether_addr(address)) break;
    memcpy(status.bssid, address, ETH_ALEN);
    port.associated = true;
    status.state = NW_STA_KEYS;
    if (!nw_control_get_u32(view, NW_CONTROL_ATTR_FREQUENCY, &value)) status.freq_mhz = value;
    for (unsigned i = 0; i < bss_count; i++) if (ether_addr_equal(bsses[i].bssid, status.bssid)) { status.signal_dbm = bsses[i].signal_dbm; break; }
    if (!nw_control_get_u32(view, NW_CONTROL_ATTR_SIGNAL, &value) && (s32)value >= -127 && (s32)value < 0)
      status.signal_dbm = (s32)value;
    break;
  }
  case NW_CONTROL_SET_PORT:
    if (join_waiting && status.state == NW_STA_KEYS) port.authorized = !!result;
    if (!result && status.state == NW_STA_UP) {
      clear_connection(NW_STA_IDLE); epoch++;
      sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_ROAM);
      lx_shared_spin_unlock(&boundary_lock);
      if (nw_events.link_lost) nw_events.link_lost(WLAN_REASON_UNSPECIFIED);
      return;
    }
    break;
  case NW_CONTROL_SET_OPERSTATE:
    if (!result && status.state == NW_STA_KEYS) port.authorized = false;
    if (!result && status.state == NW_STA_UP) {
      clear_connection(NW_STA_IDLE); epoch++;
      sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_ROAM);
      lx_shared_spin_unlock(&boundary_lock);
      if (nw_events.link_lost) nw_events.link_lost(WLAN_REASON_UNSPECIFIED);
      return;
    }
    break;
  case NW_CONTROL_DISCONNECTED: {
    bool notify = status.state == NW_STA_UP;
    bool failed_join = join_waiting; join_waiting = false;
    if ((notify || failed_join || status.state >= NW_STA_AUTH) && !ui.operation) {
      memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST;
      memzero_explicit(&queued_scan, sizeof(queued_scan));
    }
    clear_connection(status.state == NW_STA_OFF ? NW_STA_OFF : NW_STA_IDLE); epoch++;
    sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_ROAM);
    lx_shared_spin_unlock(&boundary_lock);
    if (notify && nw_events.link_lost) {
      value = 0; if (view) nw_control_get_u32(view, NW_CONTROL_ATTR_REASON, &value); nw_events.link_lost(value);
    }
    if (failed_join && nw_events.connect_done) nw_events.connect_done(NW_RES_REJECTED);
    return;
  }
  case NW_CONTROL_REPORT_RESULT:
    if (!nw_control_get_u32(view, NW_CONTROL_ATTR_REASON, &value) && value == NW_CONTROL_SCAN_REQUEST) {
      scan_waiting = false; active_scan_unscoped = false;
      if (status.state == NW_STA_SCANNING) status.state = NW_STA_IDLE;
      bool promoted = promote_queued_scan_locked();
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock); if (!promoted && nw_events.scan_done) nw_events.scan_done(); return;
    }
    if (result && join_waiting) {
      join_waiting = false;
      if (!ui.operation) { memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST; }
      clear_connection(NW_STA_IDLE); status.result = status_result(result);
      int completion = status.result;
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock);
      if (nw_events.connect_done) nw_events.connect_done(completion); return;
    }
    break;
  }
  sync_p2p_coex_locked();
  lx_shared_spin_unlock(&boundary_lock);
}
static unsigned scan_hint(const struct cfg80211_scan_request *request, u8 bssid[ETH_ALEN]) {
  const struct cfg80211_ssid *name = NULL;
  for (int i = 0; i < request->n_ssids; i++) {
    if (!request->ssids[i].ssid_len) continue;
    if (name) return 0;
    name = &request->ssids[i];
  }
  if (!name) return 0;
  unsigned hint = 0;
  lx_shared_spin_lock(&boundary_lock);
  if (join_waiting && status.state == NW_STA_AUTH && name->ssid_len == status.ssid_len &&
      !memcmp(name->ssid, status.ssid, status.ssid_len)) {
    hint = port.hint; port.hint = 0; /* only the first SME scan */
    memcpy(bssid, port.target, ETH_ALEN);
  } else if (scan_waiting && status.state < NW_STA_AUTH && request->n_ssids == 1) {
    hint = channel_hint_locked(name->ssid, name->ssid_len, NULL, request);
  }
  lx_shared_spin_unlock(&boundary_lock);
  return hint;
}
static bool scan_current(void) {
  lx_shared_spin_lock(&boundary_lock);
  bool valid = !stopping && !radio.pending && radio.enabled && !ui.operation &&
               (scan_waiting || (join_waiting && status.state == NW_STA_AUTH));
  lx_shared_spin_unlock(&boundary_lock);
  return valid;
}
int nw_mainline_init(void) {
  spin_lock_init(&boundary_lock); memset(&status, 0, sizeof(status)); stopping = false; teardown_active = false;
  memzero_explicit(&ui, sizeof(ui)); memzero_explicit(&queued_scan, sizeof(queued_scan));
  bss_count = rx_drops = 0; scan_ack_pending = false;
  memset(&radio, 0, sizeof(radio)); radio.enabled = true;
  scan_waiting = false; active_scan_unscoped = false; scan_deadline = 0;
  join_waiting = false; join_deadline = 0; wake_count = 0; lead_before = clock_lead(lx_now_ms());
  memset(&port, 0, sizeof(port)); memset(&last_join, 0, sizeof(last_join));
  memset(&p2p_vdevs, 0, sizeof(p2p_vdevs));
  memset(&p2p_coex, 0, sizeof(p2p_coex)); p2p_coex.radio_enabled = true;
  nw_roc_init(&p2p_roc, NULL, NULL);
  p2p_preempt_reason = NW_ROC_END_NONE;
  sta_tx_frames = 0;
  sta_activity_window_ms = lx_now_ms();
  sta_activity_sample_frames = (u64)READ_ONCE(nw_wifi_stats.frames);
  sta_interactive_until_ms = 0;
  sta_high_throughput_until_ms = 0;
  sta_bulk_throughput_until_ms = 0;
  tx_head = tx_tail = tx_count = tx_bytes = 0;
  nw_awdl_rx_hook_unbind(NULL);
  nw_awdl_bridge_init();
  INIT_WORK(&transmit_work, transmit_run);
  /* Keep the UI snapshot and TX ring outside the kernel collection's fixed data gap. */
  bsses = kcalloc(UI_BSS_MAX, sizeof(*bsses), GFP_KERNEL);
  if (!bsses) return -ENOMEM;
  tx_ring = kcalloc(NW_TX_RING_SLOTS, sizeof(*tx_ring), GFP_KERNEL);
  if (!tx_ring) { kfree(bsses); bsses = NULL; return -ENOMEM; }
  const struct nw_cfg80211_observer callbacks = {
    .ready = ready,
    .event = event,
    .before_radio_stop = before_radio_stop,
    .before_begin_attempt = before_begin_attempt,
    .before_sta_scan = before_sta_scan,
    .scan_hint = scan_hint,
    .scan_current = scan_current,
  };
  nw_cfg80211_observe(&callbacks);
  return 0;
}
int nw_wifi_scan(const u8 *ssid, size_t length) { return nw_wifi_scan_frequencies(ssid, length, NULL, 0); }
int nw_wifi_scan_frequencies(const u8 *ssid, size_t length, const u32 *mhz, size_t count) {
  if (length > 32 || (length && !ssid) || count > NW_WIFI_SCAN_FREQUENCIES_MAX || (count && !mhz)) return -EINVAL;
  for (size_t i = 0; i < count; i++) if (mhz[i] < 2400 || mhz[i] > 7125) return -EINVAL;
  lx_shared_spin_lock(&boundary_lock);
  if (stopping || !radio.enabled) { lx_shared_spin_unlock(&boundary_lock); return -ENETDOWN; }
  if (scan_waiting) {
    if (count && active_scan_unscoped && status.state < NW_STA_AUTH &&
        (length || count == 1 || (ui.operation == NW_CONTROL_SCAN_REQUEST && !ui.scan_frequency_count))) {
      if (ui.operation == NW_CONTROL_SCAN_REQUEST) {
        ui.ssid_length = length; memset(ui.ssid, 0, sizeof(ui.ssid)); if (length) memcpy(ui.ssid, ssid, length);
        ui.scan_frequency_count = count; for (size_t i = 0; i < count; i++) ui.scan_frequencies[i] = mhz[i];
        active_scan_unscoped = false; scan_deadline = lx_now_ms() + 12000;
      } else {
        memzero_explicit(&queued_scan, sizeof(queued_scan)); queued_scan.operation = NW_CONTROL_SCAN_REQUEST;
        queued_scan.ssid_length = length; if (length) memcpy(queued_scan.ssid, ssid, length);
        queued_scan.scan_frequency_count = count; for (size_t i = 0; i < count; i++) queued_scan.scan_frequencies[i] = mhz[i];
        scan_deadline = lx_now_ms() + 12000;
      }
    }
    lx_shared_spin_unlock(&boundary_lock); return 0;
  }
  if (!ui.operation || ui.operation == NW_CONTROL_SCAN_REQUEST) {
    memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_SCAN_REQUEST;
    ui.ssid_length = length; if (length) memcpy(ui.ssid, ssid, length);
    ui.scan_frequency_count = count; for (size_t i = 0; i < count; i++) ui.scan_frequencies[i] = mhz[i];
    memzero_explicit(&queued_scan, sizeof(queued_scan));
    scan_waiting = true; active_scan_unscoped = !count || (!length && count > 1); scan_deadline = lx_now_ms() + 12000;
    sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_SCAN);
  } else scan_ack_pending = true;
  lx_shared_spin_unlock(&boundary_lock); return 0;
}
int nw_wifi_connect(const u8 *ssid, size_t length, const u8 *address, const char *password, size_t password_length) {
  if (!ssid || !length || length > 32 || password_length > 64 ||
      (password && password_length < 8) || (!password && password_length)) return -EINVAL;
  lx_shared_spin_lock(&boundary_lock);
  if (stopping || !radio.enabled) { lx_shared_spin_unlock(&boundary_lock); return -ENETDOWN; }
  if (radio.pending || teardown_active || join_waiting || status.state >= NW_STA_AUTH ||
      (ui.operation && ui.operation != NW_CONTROL_SCAN_REQUEST)) {
    lx_shared_spin_unlock(&boundary_lock); return -EBUSY;
  }
  if (scan_waiting) { scan_waiting = false; scan_ack_pending = true; }
  active_scan_unscoped = false; memzero_explicit(&queued_scan, sizeof(queued_scan));
  memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_JOIN_REQUEST;
  memcpy(ui.ssid, ssid, length); ui.ssid_length = length;
  if (address) { ui.has_bssid = 1; memcpy(ui.bssid, address, ETH_ALEN); }
  if (password) { ui.password_length = password_length; memcpy(ui.password, password, password_length); }
  clear_connection(NW_STA_AUTH); status.ssid_len = length; memcpy(status.ssid, ssid, length); epoch++;
  status.generation = epoch; port.secured = password_length != 0;
  port.hint = channel_hint_locked(ssid, length, address, NULL);
  if (address) memcpy(port.target, address, ETH_ALEN);
  join_waiting = true; join_deadline = lx_now_ms() + 30000;
  sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_ROAM);
  lx_shared_spin_unlock(&boundary_lock); return 0;
}
void nw_wifi_disconnect(void) {
  lx_shared_spin_lock(&boundary_lock); memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST;
  join_waiting = false; active_scan_unscoped = false; memzero_explicit(&queued_scan, sizeof(queued_scan));
  if (scan_waiting) { scan_waiting = false; scan_ack_pending = true; }
  clear_connection(radio.enabled ? NW_STA_IDLE : NW_STA_OFF); epoch++;
  sync_p2p_coex_locked(); request_p2p_preempt_locked(NW_ROC_END_PREEMPT_ROAM);
  lx_shared_spin_unlock(&boundary_lock);
}
int nw_wifi_teardown_pending(void) {
  lx_shared_spin_lock(&boundary_lock);
  int pending = !stopping && (radio.pending || teardown_active || ui.operation == NW_CONTROL_DISCONNECT_REQUEST);
  lx_shared_spin_unlock(&boundary_lock);
  return pending;
}
void nw_wifi_power(int enabled) {
  lx_shared_spin_lock(&boundary_lock); memzero_explicit(&ui, sizeof(ui));
  memzero_explicit(&queued_scan, sizeof(queued_scan)); active_scan_unscoped = false;
  radio.pending = true; radio.enabled = !!enabled; radio.revision++;
  radio.retries = 0; radio.retry_at = 0;
  if (!enabled) radio.must_stop = true;
  join_waiting = false;
  if (scan_waiting) { scan_waiting = false; scan_ack_pending = true; }
  clear_connection(enabled ? NW_STA_IDLE : NW_STA_OFF); epoch++;
  sync_p2p_coex_locked();
  if (!enabled) request_p2p_preempt_locked(NW_ROC_END_PREEMPT_SLEEP);
  lx_shared_spin_unlock(&boundary_lock);
  /* switching Wi-Fi off is the way out of the AWDL-only diagnostic mode */
  if (!enabled) nw_awdl_bridge_radio_off();
}
int nw_wifi_power_pending(void) {
  lx_shared_spin_lock(&boundary_lock);
  int pending = radio.pending ? 1 : 0;
  lx_shared_spin_unlock(&boundary_lock);
  return pending;
}
int nw_wifi_bss_count(void) { lx_shared_spin_lock(&boundary_lock); unsigned count = bss_count; lx_shared_spin_unlock(&boundary_lock); return count; }
int nw_wifi_bss_get(int index, struct nw_bss_info *out) {
  if (!out) return -EINVAL; lx_shared_spin_lock(&boundary_lock);
  int result = index < 0 || (unsigned)index >= bss_count ? -ENOENT : 0;
  if (!result) {
    *out = bsses[index];
    /* The joined network is heard for as long as the link is up: mac80211 ends the link when its beacons stop. */
    bool joined = status.state >= NW_STA_AUTH && ether_addr_equal(out->bssid, status.bssid);
    u64 now = lx_boottime_ns() / 1000000ULL, age = joined || now < bss_heard[index] ? 0 : now - bss_heard[index];
    out->age_ms = min_t(u64, age, U32_MAX);
  }
  lx_shared_spin_unlock(&boundary_lock); return result;
}
void nw_wifi_status_get(struct nw_wifi_status *out) { lx_shared_spin_lock(&boundary_lock); *out = status; lx_shared_spin_unlock(&boundary_lock); }
void nw_mainline_rate_update(const u8 *bssid, unsigned rate) {
  lx_shared_spin_lock(&boundary_lock);
  if (status.state == NW_STA_UP && ether_addr_equal(status.bssid, bssid)) status.tx_rate_100kbps = rate;
  lx_shared_spin_unlock(&boundary_lock);
}
void nw_mainline_signal_update(const u8 *bssid, int signal) {
  if (signal < -127 || signal >= 0) return;
  struct nw_wifi_status snapshot; bool changed = false;
  lx_shared_spin_lock(&boundary_lock);
  if (status.state == NW_STA_UP && ether_addr_equal(status.bssid, bssid) &&
      (!status.signal_dbm || signal - status.signal_dbm >= 3 || status.signal_dbm - signal >= 3)) {
    status.signal_dbm = signal; snapshot = status; changed = true;
  }
  lx_shared_spin_unlock(&boundary_lock);
  if (changed && nw_events.link_update) nw_events.link_update(&snapshot);
}
static int queue_slot(const struct tx_slot *slot, int *wake_needed) {
  _Static_assert(NW_TX_DOWN == -ENETDOWN && NW_TX_FULL == -ENOBUFS, "shim TX errno");
  lx_shared_spin_lock(&boundary_lock);
  if (stopping || status.state != NW_STA_UP || !tx_ring) {
    lx_shared_spin_unlock(&boundary_lock);
    return -ENETDOWN;
  }
  if (tx_count >= NW_TX_RING_SLOTS || tx_bytes + slot->length > NW_TX_MAX_BYTES) {
    lx_shared_spin_unlock(&boundary_lock);
    if (wake_needed) *wake_needed = 0;
    return -ENOBUFS;
  }
  struct tx_slot *dst = &tx_ring[tx_tail];
  *dst = *slot;
  dst->epoch = epoch;
  tx_tail = (tx_tail + 1u) & NW_TX_RING_MASK;
  tx_count++;
  tx_bytes += slot->length;
  sta_tx_frames++;
  if (wake_needed) *wake_needed = (tx_count == 1u) ? 1 : 0;
  lx_shared_spin_unlock(&boundary_lock);
  return 0;
}
int nw_wifi_tx(const u8 *bytes, size_t length) {
  if (!bytes || length < ETH_HLEN || length > 2000) return -EINVAL;
  u8 *copy = lx_alloc(length, 0);
  if (!copy) return -ENOMEM;
  memcpy(copy, bytes, length);
  struct tx_slot slot = { .length = (unsigned)length, .copy = copy };
  int r = queue_slot(&slot, NULL);
  if (r) lx_free(copy);
  return r;
}
int nw_wifi_tx_packet_ex(void *context, size_t length, nw_packet_reader reader, void (*release)(void *),
                         uint32_t csum_flags, int *wake_needed) {
  if (wake_needed) *wake_needed = 0;
  if (!context || !reader || !release || length < ETH_HLEN || length > 2000) return -EINVAL;
  struct tx_slot slot = {
    .length = (unsigned)length,
    .csum_flags = csum_flags,
    .context = context,
    .reader = reader,
    .release = release,
  };
  return queue_slot(&slot, wake_needed);
}
int nw_wifi_tx_packet(void *context, size_t length, nw_packet_reader reader, void (*release)(void *)) {
  return nw_wifi_tx_packet_ex(context, length, reader, release, 0u, NULL);
}
static void apply_tx_csum(struct sk_buff *packet, u32 csum_flags) {
  if (!csum_flags || packet->len < ETH_HLEN) return;
  const u8 *d = packet->data;
  const u16 eth_type = get_unaligned_be16(d + 12);
  if (eth_type == ETH_P_IP && (csum_flags & (NW_CSUM_TX_TCP4 | NW_CSUM_TX_UDP4))) {
    if (packet->len < ETH_HLEN + 20u) return;
    const u8 *ip = d + ETH_HLEN;
    const unsigned ihl = (unsigned)(ip[0] & 0x0fu) * 4u;
    const u16 frag = get_unaligned_be16(ip + 6);
    if ((ip[0] >> 4) != 4u || ihl < 20u || (frag & 0x3fffu) != 0u) return;
    const unsigned l4_off = ETH_HLEN + ihl;
    const u8 proto = ip[9];
    if (proto == 6u && (csum_flags & NW_CSUM_TX_TCP4) && packet->len >= l4_off + 20u) {
      skb_set_transport_header(packet, (int)l4_off);
      packet->ip_summed = CHECKSUM_PARTIAL;
      packet->csum_start = (u16)(skb_headroom(packet) + l4_off);
      packet->csum_offset = 16u;
    } else if (proto == 17u && (csum_flags & NW_CSUM_TX_UDP4) && packet->len >= l4_off + 8u) {
      skb_set_transport_header(packet, (int)l4_off);
      packet->ip_summed = CHECKSUM_PARTIAL;
      packet->csum_start = (u16)(skb_headroom(packet) + l4_off);
      packet->csum_offset = 6u;
    }
    return;
  }
  if (eth_type == ETH_P_IPV6 && (csum_flags & (NW_CSUM_TX_TCP6 | NW_CSUM_TX_UDP6))) {
    if (packet->len < ETH_HLEN + 40u) return;
    const u8 *ip6 = d + ETH_HLEN;
    if ((ip6[0] >> 4) != 6u) return;
    u8 nexthdr = ip6[6];
    unsigned off = ETH_HLEN + 40u;
    bool has_ext = false;
    /* Walk standard IPv6 extension headers so non-plain packets still get a valid L4 sum. */
    for (unsigned guard = 0; guard < 8 && (nexthdr == 0u || nexthdr == 43u || nexthdr == 60u); guard++) {
      if (packet->len < off + 8u) return;
      unsigned ext_len = ((unsigned)d[off + 1] + 1u) * 8u;
      if (packet->len < off + ext_len) return;
      nexthdr = d[off];
      off += ext_len;
      has_ext = true;
    }
    if (nexthdr == 6u && (csum_flags & NW_CSUM_TX_TCP6) && packet->len >= off + 20u) {
      skb_set_transport_header(packet, (int)off);
      packet->ip_summed = CHECKSUM_PARTIAL;
      packet->csum_start = (u16)(skb_headroom(packet) + off);
      packet->csum_offset = 16u;
      if (has_ext) (void)skb_csum_hwoffload_help(packet, 0);
    } else if (nexthdr == 17u && (csum_flags & NW_CSUM_TX_UDP6) && packet->len >= off + 8u) {
      skb_set_transport_header(packet, (int)off);
      packet->ip_summed = CHECKSUM_PARTIAL;
      packet->csum_start = (u16)(skb_headroom(packet) + off);
      packet->csum_offset = 6u;
      if (has_ext) (void)skb_csum_hwoffload_help(packet, 0);
    }
  }
}
static void transmit(void) {
  u64 started = lx_now_ns();
  for (unsigned budget = 0; budget < 512; budget++) {
    struct tx_slot item = { 0 };
    bool have = false, allowed = false;
    lx_shared_spin_lock(&boundary_lock);
    if (tx_count && tx_ring) {
      item = tx_ring[tx_head];
      tx_head = (tx_head + 1u) & NW_TX_RING_MASK;
      tx_count--;
      tx_bytes -= item.length;
      have = true;
      allowed = !stopping && status.state == NW_STA_UP && item.epoch == epoch;
    }
    lx_shared_spin_unlock(&boundary_lock);
    if (!have) return;
    struct net_device *dev = nw_cfg80211_primary();
    if (!allowed) tx_failed(item.epoch, TX_STALE);
    else if (!dev || !netif_running(dev) || !netif_carrier_ok(dev)) tx_failed(item.epoch, TX_STOPPED);
    else {
      unsigned reserve = dev->needed_headroom + 64;
      struct sk_buff *packet = alloc_skb(reserve + item.length + dev->needed_tailroom, GFP_KERNEL);
      if (!packet) tx_failed(item.epoch, TX_ALLOC);
      if (packet) {
        skb_reserve(packet, reserve); void *destination = skb_put(packet, item.length);
        int error = item.reader ? item.reader(item.context, 0, destination, item.length) : 0;
        if (!item.reader) memcpy(destination, item.copy, item.length);
        if (error) { tx_failed(item.epoch, TX_READ); kfree_skb(packet); packet = NULL; }
      }
      if (packet) {
        packet->dev = dev; packet->protocol = get_unaligned((__be16 *)(packet->data + 12));
        skb_reset_mac_header(packet); skb_set_network_header(packet, ETH_HLEN); packet->ip_summed = CHECKSUM_NONE;
        if (item.csum_flags) apply_tx_csum(packet, item.csum_flags);
        // A board thread may have cancelled the join during the mbuf copy.
        lx_shared_spin_lock(&boundary_lock);
        allowed = !stopping && status.state == NW_STA_UP && item.epoch == epoch;
        lx_shared_spin_unlock(&boundary_lock);
        if (!allowed) { kfree_skb(packet); tx_failed(item.epoch, TX_STALE); }
        else if (dev_queue_xmit(packet)) tx_failed(item.epoch, TX_XMIT); /* consumes even on error */
      }
    }
    if (item.release) item.release(item.context);
    if (item.copy) lx_free(item.copy);
    if (lx_now_ns() - started >= 4000000ULL) return;
  }
}
void nw_mainline_run(void) {
  bool timed_out = false;
  enum nw_roc_end_reason roc_preempt = NW_ROC_END_NONE;
  bool roc_active = false;
  /* Drain latched WMI scan completions before evaluating ROC preempt/timeout
   * so already-completed HW ROCs never trigger a redundant cancel. */
  nw_awdl_bridge_drain_scan_events();
  finish_authorization();
  lx_shared_spin_lock(&boundary_lock);
  note_wake();
  if (join_waiting && lx_now_ms() >= join_deadline) {
    join_waiting = false; timed_out = true;
    memzero_explicit(&ui, sizeof(ui)); ui.operation = NW_CONTROL_DISCONNECT_REQUEST;
    memzero_explicit(&queued_scan, sizeof(queued_scan));
    clear_connection(NW_STA_IDLE); status.result = NW_RES_TIMEOUT; epoch++;
  }
  sync_p2p_coex_locked();
  roc_preempt = p2p_preempt_reason; p2p_preempt_reason = NW_ROC_END_NONE;
  roc_active = p2p_roc.state != NW_ROC_IDLE;
  lx_shared_spin_unlock(&boundary_lock);
  if (roc_preempt != NW_ROC_END_NONE) nw_roc_preempt(&p2p_roc, roc_preempt);
  else if (roc_active) (void)nw_roc_tick(&p2p_roc, lx_now_ms());
  nw_awdl_bridge_step();
  if (timed_out && nw_events.connect_done) nw_events.connect_done(NW_RES_TIMEOUT);
  bool power_pending, power_enabled, must_stop; unsigned power_revision;
  lx_shared_spin_lock(&boundary_lock);
  power_pending = radio.pending && lx_now_ms() >= radio.retry_at;
  power_enabled = radio.enabled; power_revision = radio.revision;
  must_stop = radio.must_stop;
  lx_shared_spin_unlock(&boundary_lock);
  if (power_pending) {
    /* A cancelled sleep can request ON before the executor sees OFF. Close
     * the old station first, even when both votes arrived in one step. */
    int result = must_stop ? nw_cfg80211_set_power(0) : 0;
    if (!result && power_enabled) result = nw_cfg80211_set_power(1);
    if (!result) {
      lx_shared_spin_lock(&boundary_lock);
      bool applied = radio.revision == power_revision;
      if (applied) radio.pending = radio.must_stop = false;
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock);
      u8 bytes[64]; struct nw_control_builder b;
      if (applied && !nw_cfg80211_event_begin(&b, bytes, sizeof(bytes), NW_CONTROL_POWER_REQUEST, 0) &&
          !nw_control_put_u32(&b, NW_CONTROL_ATTR_OPERSTATE, power_enabled)) nw_cfg80211_event_send(&b);
      if (applied && nw_events.power_done) nw_events.power_done(power_enabled);
      lx_log(6, "wifi: radio %s applied", power_enabled ? "on" : "off");
    } else {
      nw_wifi_stats.last_err = result;
      /* Keep wake retries bounded and cancellable. No sleeping on the executor. */
      lx_shared_spin_lock(&boundary_lock);
      if (radio.revision == power_revision && power_enabled && radio.retries < 2) {
        radio.retries++; radio.retry_at = lx_now_ms() + 150;
      } else if (radio.revision == power_revision) {
        radio.pending = false; radio.enabled = false; clear_connection(NW_STA_OFF);
        if (scan_waiting) {
          memzero_explicit(&ui, sizeof(ui)); memzero_explicit(&queued_scan, sizeof(queued_scan));
          scan_waiting = active_scan_unscoped = false; scan_ack_pending = true;
        }
      }
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock); lx_log(4, "wifi: radio request failed: %d", result);
    }
  }
  struct net_device *scan_dev = nw_cfg80211_primary();
  bool hw_scanning = scan_dev && scan_dev->ieee80211_ptr &&
                     READ_ONCE(wiphy_to_rdev(scan_dev->ieee80211_ptr->wiphy)->scan_req) != NULL;
  struct ui_request pending;
  lx_shared_spin_lock(&boundary_lock);
  if (scan_waiting && lx_now_ms() >= scan_deadline) {
    scan_waiting = false; scan_ack_pending = true;
    if (ui.operation == NW_CONTROL_SCAN_REQUEST) memzero_explicit(&ui, sizeof(ui));
    if (status.state == NW_STA_SCANNING) status.state = NW_STA_IDLE;
    active_scan_unscoped = false;
    if (hw_scanning) memzero_explicit(&queued_scan, sizeof(queued_scan));
    else if (promote_queued_scan_locked()) scan_ack_pending = false;
  }
  bool scan_ack = scan_ack_pending; scan_ack_pending = false;
  pending = ui; bool power_changing = radio.pending; lx_shared_spin_unlock(&boundary_lock);
  if (scan_ack && nw_events.scan_done) nw_events.scan_done();
  if (power_changing) { memzero_explicit(&pending, sizeof(pending)); nw_mainline_poll(); return; }
  if (pending.operation) {
    u8 bytes[512]; struct nw_control_builder b;
    int result = nw_cfg80211_event_begin(&b, bytes, sizeof(bytes), pending.operation, 0);
    if (!result && pending.operation == NW_CONTROL_JOIN_REQUEST) {
      result = nw_cfg80211_begin_attempt();
      if (!result) {
        nw_cfg80211_event_begin(&b, bytes, sizeof(bytes), pending.operation, 0);
        result = nw_control_put(&b, NW_CONTROL_ATTR_SSID, pending.ssid, pending.ssid_length) ||
          nw_control_put(&b, NW_CONTROL_ATTR_PASSWORD, pending.password, pending.password_length) ||
          (pending.has_bssid && nw_control_put(&b, NW_CONTROL_ATTR_BSSID, pending.bssid, ETH_ALEN));
      }
    } else if (!result && pending.operation == NW_CONTROL_DISCONNECT_REQUEST) {
      lx_shared_spin_lock(&boundary_lock); teardown_active = true; lx_shared_spin_unlock(&boundary_lock);
      result = nw_cfg80211_begin_attempt();
      if (!result) nw_cfg80211_event_begin(&b, bytes, sizeof(bytes), pending.operation, 0);
    } else if (!result && pending.operation == NW_CONTROL_SCAN_REQUEST) {
      if (pending.ssid_length) result = nw_control_put(&b, NW_CONTROL_ATTR_SSID, pending.ssid, pending.ssid_length);
      if (!result && pending.scan_frequency_count) {
        /* The channels the UI asked for: a scan of every band takes about 16 s on WCN7850, longer than the UI waits for it. */
        u8 frequencies[NW_WIFI_SCAN_FREQUENCIES_MAX * 4];
        for (unsigned i = 0; i < pending.scan_frequency_count; i++) put_unaligned_le32(pending.scan_frequencies[i], frequencies + i * 4);
        result = nw_control_put(&b, NW_CONTROL_ATTR_SCAN_FREQUENCIES, frequencies, pending.scan_frequency_count * 4u);
      }
    }
    /* begin_attempt can pump firmware events while a native caller cancels. */
    lx_shared_spin_lock(&boundary_lock);
    bool current = !radio.pending && !stopping && !memcmp(&ui, &pending, sizeof(ui));
    lx_shared_spin_unlock(&boundary_lock);
    if (!result && current) result = nw_cfg80211_event_send(&b);
    else if (!current) result = -EBUSY;
    bool clear_ui = !result ||
                    (pending.operation == NW_CONTROL_DISCONNECT_REQUEST && (result == -ENOTCONN || result == -ERFKILL));
    if (clear_ui || pending.operation == NW_CONTROL_DISCONNECT_REQUEST) {
      lx_shared_spin_lock(&boundary_lock);
      if (pending.operation == NW_CONTROL_DISCONNECT_REQUEST) teardown_active = false;
      if (clear_ui && !memcmp(&ui, &pending, sizeof(ui))) {
        memzero_explicit(&ui, sizeof(ui));
        if (!result && pending.operation == NW_CONTROL_SCAN_REQUEST && status.state == NW_STA_IDLE) status.state = NW_STA_SCANNING;
        if (!result && pending.operation == NW_CONTROL_JOIN_REQUEST) {
          struct nw_control_view sent;
          if (!nw_control_decode(bytes, b.length, &sent)) port.generation = sent.header.generation;
          status.state = NW_STA_AUTH; status.result = NW_RES_OK;
        }
      }
      sync_p2p_coex_locked();
      lx_shared_spin_unlock(&boundary_lock);
    }
    memzero_explicit(bytes, sizeof(bytes));
  }
  memzero_explicit(&pending, sizeof(pending)); nw_mainline_poll();
}
static int nw_mainline_tx_pending(void) {
  lx_shared_spin_lock(&boundary_lock);
  bool pending = tx_count != 0;
  lx_shared_spin_unlock(&boundary_lock);
  return pending ? 1 : 0;
}
void nw_mainline_poll(void) {
  /* ndo_start_xmit is a nonblocking softirq entry in Linux. Let data move
   * through firmware/control waits; it never acquires the wiphy mutex.
   * Only queue transmit_work for STA Ethernet TX — AWDL bridge events are
   * drained by nw_mainline_run() and must not spin transmit_work inside lx_pump(). */
  if (nw_mainline_tx_pending() && !stopping) queue_work(system_bh_wq, &transmit_work);
}
void nw_mainline_shutdown(void) {
  lx_shared_spin_lock(&boundary_lock); stopping = true; teardown_active = false; join_waiting = false; active_scan_unscoped = false;
  memzero_explicit(&ui, sizeof(ui)); memzero_explicit(&queued_scan, sizeof(queued_scan));
  clear_connection(NW_STA_OFF); epoch++;
  sync_p2p_coex_locked(); p2p_preempt_reason = NW_ROC_END_NONE;
  lx_shared_spin_unlock(&boundary_lock);
  nw_roc_preempt(&p2p_roc, NW_ROC_END_PREEMPT_SLEEP);
  nw_awdl_bridge_shutdown();
  nw_awdl_rx_hook_unbind(NULL);
  cancel_work_sync(&transmit_work);
  while (nw_mainline_tx_pending()) transmit();
  lx_shared_spin_lock(&boundary_lock);
  struct nw_bss_info *snapshot = bsses; bsses = NULL; bss_count = 0;
  struct tx_slot *ring = tx_ring; tx_ring = NULL; tx_head = tx_tail = tx_count = tx_bytes = 0;
  lx_shared_spin_unlock(&boundary_lock);
  kfree(snapshot);
  kfree(ring);
}
/* Scan and join expire in nw_mainline_run(), outside lx's timer queues.
 * Use the same clock and take the earlier deadline if both are pending. */
static unsigned cap_request_wait_locked(unsigned maximum) {
  if (radio.pending && !stopping) {
    u64 now = lx_now_ms();
    return radio.retry_at <= now ? 0 : min_t(u64, maximum, radio.retry_at - now);
  }
  if (stopping || !radio.enabled || (!join_waiting && !scan_waiting)) return maximum;
  const u64 now = lx_now_ms();
  if (join_waiting && port.authorized && maximum > 20) maximum = 20;
  u64 due = join_waiting ? join_deadline : scan_deadline;
  if (scan_waiting && scan_deadline < due) due = scan_deadline;
  if (due <= now) return 0;
  return due - now < maximum ? (unsigned)(due - now) : maximum;
}
unsigned nw_mainline_request_wait_ms(unsigned maximum) {
  if (!maximum) return 0;
  lx_shared_spin_lock(&boundary_lock);
  maximum = cap_request_wait_locked(maximum);
  lx_shared_spin_unlock(&boundary_lock);
  return maximum;
}
unsigned nw_mainline_next_wait_ms(unsigned maximum) {
  lx_shared_spin_lock(&boundary_lock);
  if (p2p_preempt_reason != NW_ROC_END_NONE) { lx_shared_spin_unlock(&boundary_lock); return 0; }
  maximum = cap_request_wait_locked(maximum);
  uint32_t wait = p2p_roc.state != NW_ROC_IDLE ? nw_roc_next_wait_ms(&p2p_roc, lx_now_ms()) : UINT32_MAX;
  lx_shared_spin_unlock(&boundary_lock);
  unsigned best = wait < maximum ? (unsigned)wait : maximum;
  return nw_awdl_bridge_next_wait_ms(best);
}
struct nw_vdev_table *nw_mainline_p2p_vdevs(void) { return &p2p_vdevs; }
void nw_mainline_p2p_coex_get(struct nw_sta_coex_state *out) {
  if (!out) return;
  lx_shared_spin_lock(&boundary_lock); sync_p2p_coex_locked(); *out = p2p_coex; lx_shared_spin_unlock(&boundary_lock);
}
struct nw_roc_engine *nw_mainline_p2p_roc(void) { return &p2p_roc; }
int nw_mainline_pending(void) { return nw_mainline_tx_pending() || nw_awdl_bridge_pending(); }
unsigned nw_rx_backlog(void) { return 0; } /* Input is delivered at the NAPI boundary, without another RX queue. */
unsigned nw_rx_dropped(void) { return rx_drops; }
