// SPDX-License-Identifier: BSD-2-Clause-Patent
// The network side of the puck's Wi-Fi (boot argument wifi=6): the frames of the interface AxrpuckWlan.cpp makes, and the Apple80211 requests
// (ioctls on that interface) by which wifid scans, joins and reads the state. Nothing here talks to the radio: it calls the driver's station
// interface (nw_abi.h), which hands a join to the supplicant, and turns the answers into the structures IO80211.framework reads.
//
// This is UniXNU-sheng's package/WifiNet.cpp (the UniXNU contributors), its variant for an interface of the original IONetworkingFamily,
// without AWDL, the sleep and unattended-join parts and the receive measurements. The structures are those of iPadOS 27 (24A446); visionOS
// 27.2.1's framework uses the same request numbers, sizes and offsets (WIFI_BLUETOOTH.md, "Settings").
// Names of networks, hardware and IP addresses never go to the log: sheng's lines that had them are gone or count only.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSAtomic.h>
#include <sys/kern_event.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net/if_ether.h>
#include <net/kpi_interface.h>
extern "C" {
#include <net/bpf.h>
}
#include <net/if_types.h>
#include <netinet/in.h>
#include <sys/kpi_mbuf.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <sys/systm.h>
#include <stdarg.h>
#include "AxrpuckWlan.h"
#include "nw_abi.h"
#include "WifiScan.h"
#include "WifiScanResult.h"
#include "WifiScanPolicy.h"
static_assert(SHENG_WIFI_SCAN_FREQUENCIES == NW_WIFI_SCAN_FREQUENCIES_MAX, "the frequencies a scan request carries");

#define SIOCSA80211 0x802869c8UL   // _IOW('i', 200, struct apple80211req)
#define SIOCGA80211 0xc02869c9UL   // _IOWR('i', 201, struct apple80211req)

// (the header declares it without C linkage; the symbol is the C one)
extern "C" int sheng_kev_post(struct kev_msg *) __asm__("_kev_post_msg");

namespace {

struct apple80211req {
  char req_if_name[16];
  int32_t req_type;
  int32_t req_val;
  uint32_t req_len;
  uint32_t req_kernel;   // the layout's padding: nonzero when req_data is a kernel buffer (a user client's request); an ioctl clears it
  user_addr_t req_data;
};
static_assert(sizeof(apple80211req) == 40 && __builtin_offsetof(apple80211req, req_data) == 32, "request layout");

// request types
enum {
  kSsid = 1, kAuthType = 2, kCipherKey = 3, kChannel = 4, kPowerSave = 5, kTxPower = 7, kRate = 8, kBssid = 9, kScanReq = 10, kScanResult = 11,
  kCardCaps = 12, kState = 13, kPhyMode = 14, kOpMode = 15, kRssi = 16, kNoise = 17, kPower = 19, kAssociate = 20, kAssociateResult = 21,
  kDisassociate = 22, kSupportedChannels = 27, kLocale = 28, kDeauth = 29, kDriverVersion = 43, kHardwareVersion = 44, kCountryCode = 51,
  kRadioInfo = 54, kMcs = 57, kScanReqMultiple = 86, kScanCacheClear = 90, kCurrentNetwork = 103, kRssiBounds = 106, kChannelsInfo = 207, kHwSupportedChannels = 254,
  kAbortScan = 382, kVirtualIfState = 503, kDeviceTypeInDhcpAllow = 552, kProtocolCleanupComplete = 560, kConnectionId = 563,
};
// The scan request's type field (offset 0x34): 3 asks for the results already held. The framework's Apple80211Scan reads them at once, but
// its Apple80211ScanAsync waits for the scan-done event as for any other scan. wifid uses the latter for its saved networks: without the
// event it never scans or joins again.
enum { kScanTypeCached = 3 };
// events
enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10 };
// results of an association, as the framework numbers them
enum { kAssocPending = 0, kAssocOk = 1, kAssocFailed = 2, kAssocTimeout = 9, kAssocBadKey = 21 };

// 26C5035r apple80211_join_status (548 bytes): ten 52-byte AP records, retVal/ieeeStatus/reason,
// result at 0x214, has_result at 0x218, and joined candidate MAC at 0x21c..0x221 (+2 B pad).
struct assoc_event27 {
  uint8_t attempts[10][52];
  uint32_t reserved[2], reason, result, has_result;
  uint8_t join_addr[6], join_pad[2];
};
static_assert(sizeof(assoc_event27) == 548 && __builtin_offsetof(assoc_event27, result) == 0x214 &&
              __builtin_offsetof(assoc_event27, has_result) == 0x218 &&
              __builtin_offsetof(assoc_event27, join_addr) == 0x21c, "26C5035r association event");

using channel = sheng_wifi_channel;
struct channels_list { uint32_t version, count; channel list[401]; uint32_t unused; };           // 4824 bytes
using scan_result = sheng_wifi_scan_result;                                                       // 0x8e8 bytes (WifiScanResult.h)
struct assoc_parameters {
  uint32_t ssid_length; uint8_t ssid[32]; uint8_t bssid[6], unused[2];
  uint32_t key_version, key_length, key_cipher; uint16_t key_flags, key_index; uint8_t key[64];
};
struct assoc_request {                                                                            // legacy: 592 bytes
  uint32_t version; uint16_t mode, auth_lower, auth_upper, unused;
  assoc_parameters network; uint8_t rest[0x250 - 0x88];
};
// 24A446 IO80211 __performAssociation uses 32-bit authentication fields. The network
// prefix moves by four bytes; the trailing fields also grow. Both requests use version 1.
struct assoc_request27 {                                                                          // 656 bytes
  uint32_t version; uint16_t mode, unused; uint32_t auth_lower, auth_upper;
  assoc_parameters network; uint8_t rest[0x290 - 0x8c];
};
struct link_event { uint8_t down, unused0[3]; int32_t rssi; uint16_t snr, noise; uint8_t unused1[4]; uint8_t involuntary, unused2[3]; uint32_t reason, subreason; uint8_t unused3[4]; };
static_assert(sizeof(scan_result) == SHENG_WIFI_SCAN_RESULT_BYTES && __builtin_offsetof(scan_result, ssid_length) == 0x60 &&
              __builtin_offsetof(scan_result, age_ms) == 0x84 && __builtin_offsetof(scan_result, elements) == SHENG_WIFI_SCAN_ELEMENTS &&
              __builtin_offsetof(scan_result, timestamp) == SHENG_WIFI_SCAN_TIMESTAMP, "scan result layout");
static_assert(sizeof(assoc_parameters) == 0x7c && __builtin_offsetof(assoc_parameters, key) == 0x3c &&
              __builtin_offsetof(assoc_parameters, key_length) == 0x30 &&
              __builtin_offsetof(assoc_parameters, key_cipher) == 0x34, "association network prefix");
static_assert(sizeof(assoc_request) == 592 && __builtin_offsetof(assoc_request, network) == 0x0c, "legacy association layout");
static_assert(sizeof(assoc_request27) == 656 && __builtin_offsetof(assoc_request27, network) == 0x10, "24A446 association layout");
static_assert(sizeof(channels_list) == 4824, "channel list layout");
static_assert(sizeof(link_event) == 32, "link event layout");

ifnet_t gIf;
bool gPower = true;
bool gLinkSuppressed;   // hide the old station snapshot while an explicit disconnect drains
bool gKeyed;   // the last join used a passphrase
uint32_t gRxFrames, gRxErrors; int gRxLastError;   // frames handed to the stack, refused ones and the last refusal
uint32_t gRxNoBuffer, gRxChains, gRxLongest;   // frames dropped for want of a buffer, frames that took a chain, the longest frame
mbuf_t gRxHead, gRxTail;
mbuf_t gRxSpare;         // spare packets of the batch being received (WiFi thread only)
mbuf_t gRxSpareParked;   // the same list between two batches: the next batch takes it back, the traffic thread frees it once receive is quiet
uint32_t gRxBulkAllocations, gRxAllocRetries;
uint32_t gRxPendingPackets, gRxPendingBytes, gRxBatches, gRxLargestBatch;
uint32_t gRxBatchSizes[7];   // batches of 1, 2-3, 4-7, 8-15, 16-31, 32-63 and 64 frames
uint32_t gTxRefused;         // frames the module's transmit queue did not take
int gAssocResult = kAssocPending;
bool gAssocModern;
bool gJoinPending;
uint32_t gConnectionId, gLastCleanedConnectionId;
uint32_t gVirtualIfState[5];
volatile uint32_t gPowerSaveMode;   // Apple80211 kPowerSave setting (0 off, 1 fast PS, 2 max PS)
uint64_t gLastPsScanMs;
unsigned gScanCursor, gScanning;
// When the channels were last scanned on the air and since when the link is up (WifiScanPolicy.h), in ms of the clock that counts sleep.
sheng_wifi_air gAir;
uint64_t gLinkUpMs;
uint64_t continuous_ms() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_continuous_time(), &ns); return ns / 1000000; }
uint32_t gLogged[256 / 32];

void log(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void log(int level, const char *fmt, ...) {
  char line[160]; va_list ap; va_start(ap, fmt); vsnprintf(line, sizeof line, fmt, ap); va_end(ap);
  printf("axrpuck wifi-net: <%d> %s\n", level, line);
}

// ---- events to the framework: class IEEE 802.11 (6), subclass 1, data starting with the interface name ----
void post_event(uint32_t code, const void *payload, size_t length) {
  // The framework takes the events whose first 16 bytes are its interface's name. Before configd named it nobody listens.
  const ifnet_t ifp = axrpuck_wlan_ifnet();
  if (!ifp) return;
  char name[16] = {}; snprintf(name, sizeof name, "%s%u", ifnet_name(ifp), ifnet_unit(ifp));
  struct kev_msg msg; memset(&msg, 0, sizeof msg);
  msg.vendor_code = KEV_VENDOR_APPLE; msg.kev_class = 6; msg.kev_subclass = 1; msg.event_code = code;
  msg.dv[0].data_length = sizeof name; msg.dv[0].data_ptr = name;
  msg.dv[1].data_length = static_cast<uint32_t>(length); msg.dv[1].data_ptr = const_cast<void *>(payload);
  const int error = sheng_kev_post(&msg);
  if (code != kEvScanDone || error) log(6, "event %u bytes %u -> %d", code, static_cast<unsigned>(length), error);
}
// link state for the network configuration: the interface's flags and the stack's own link events
void post_link(bool up) {
  gLinkUpMs = up ? continuous_ms() : 0;
  axrpuck_wlan_link(up);   // the family posts the link events and sets the interface's flags
}

void post_link_down(bool involuntary, int reason) {
  post_link(false);
  link_event ev{}; ev.down = 1; ev.involuntary = involuntary; ev.reason = static_cast<uint32_t>(reason);
  post_event(kEvLinkChanged, &ev, sizeof ev);
  post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);
}
void post_association_result() {
  if (gAssocModern) {
    assoc_event27 event{}; event.result = gAssocResult; event.has_result = 1;
    nw_wifi_status current; nw_wifi_status_get(&current);
    memcpy(event.attempts[0], current.bssid, 6);
    memcpy(event.join_addr, current.bssid, 6);
    post_event(kEvAssocDone, &event, sizeof event);
  } else post_event(kEvAssocDone, nullptr, 0);
}
void disconnect_user() {
  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
  gLinkSuppressed = true; gAssocResult = kAssocFailed;
  nw_wifi_disconnect();
  axrpuck_wifi_wake();
  // A requested disconnect suppresses the station's link_lost callback. Notify
  // both BSD and Apple80211 here, before asynchronous firmware teardown completes.
  log(6, "explicit link down");
  post_link_down(false, 0);
  if (pending) post_association_result();
}
int drain_disconnect() {
  disconnect_user();
  axrpuck_wifi_wake();
  // Ioctls run on the requesting process, independently of the station worker.
  // Do not replace its one-slot DISCONNECT request with CONNECT before teardown drains.
  for (unsigned waited = 0; waited < 2000; waited += 10) {
    nw_wifi_status current; nw_wifi_status_get(&current);
    if (current.state < NW_STA_AUTH) { gLinkSuppressed = false; return 0; }
    IOSleep(10);
  }
  log(4, "disconnect did not drain within 2000 ms");
  return ETIMEDOUT;
}
void visible_status(nw_wifi_status &st) {
  nw_wifi_status_get(&st);
  if (gPower && gLinkSuppressed && st.state < NW_STA_AUTH) gLinkSuppressed = false;
  if (!gPower || gLinkSuppressed) {
    st.state = NW_STA_IDLE; st.ssid_len = 0; memset(st.ssid, 0, sizeof st.ssid);
    memset(st.bssid, 0, sizeof st.bssid); st.freq_mhz = 0; st.signal_dbm = 0;
  }
}

// ---- what the module tells us ----
void on_scan_done() { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); gScanCursor = 0; post_event(kEvScanDone, nullptr, 0); }
// A scan answered from the cache finishes after the time a short scan takes: answered at once, the daemon asks again straight away.
thread_call_t gCachedScan, gHeldScan;
void cached_scan_done(thread_call_param_t, thread_call_param_t) { on_scan_done(); }
// The event alone: a reader may be under way in the list, and a scan on the air keeps its own end.
void held_results_ready(thread_call_param_t, thread_call_param_t) { post_event(kEvScanDone, nullptr, 0); }
void on_connect_done(int result) {
  if (!gPower || gLinkSuppressed) {
    log(6, "ignore join completion after explicit disconnect: %d", result);
    return;
  }
  nw_wifi_status snapshot; nw_wifi_status_get(&snapshot);
  if (result == NW_RES_OK && snapshot.state != NW_STA_UP) {
    log(6, "ignore authorization without an active link"); return;
  }
  gAssocResult = result == NW_RES_OK ? kAssocOk : result == NW_RES_BAD_KEY ? kAssocBadKey : result == NW_RES_TIMEOUT ? kAssocTimeout : kAssocFailed;
  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
  log(6, "join finished: module result %d", result);
  if (result == NW_RES_OK && ++gConnectionId == 0) gConnectionId = 1;
  post_link(result == NW_RES_OK);
  if (pending) post_association_result();
  if (result == NW_RES_OK) {
    post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);
    nw_wifi_status st; nw_wifi_status_get(&st);
    link_event ev; memset(&ev, 0, sizeof ev); ev.rssi = st.signal_dbm; ev.noise = static_cast<uint16_t>(-95); ev.snr = st.signal_dbm > -95 ? st.signal_dbm + 95 : 0;
    post_event(kEvLinkChanged, &ev, sizeof ev);
  }
}
void on_link_lost(int reason) {
  log(6, "link lost: reason %d", reason);
  gAssocResult = kAssocFailed;
  post_link_down(true, reason);
}
void on_link_update(const nw_wifi_status *status) {
  if (!gPower || gLinkSuppressed || status->state != NW_STA_UP) return;
  if (status->tx_rate_100kbps) axrpuck_wlan_speed(static_cast<uint64_t>(status->tx_rate_100kbps) * 100000ULL);
  if (status->signal_dbm >= 0) return;
  link_event event{}; event.rssi = status->signal_dbm;
  event.noise = static_cast<uint16_t>(-95); event.snr = status->signal_dbm > -95 ? status->signal_dbm + 95 : 0;
  post_event(kEvLinkChanged, &event, sizeof event);
}
// What crosses the interface, by kind, for the traffic line: no addresses. dhcp[n] counts the DHCP messages of type n (1 discover, 2 offer,
// 3 request, 5 acknowledgement, 6 refusal).
struct Kinds { uint32_t arp, ip4, dhcp[8], ip6, other; } gKindsIn, gKindsOut;
void note_frame(const uint8_t *e, size_t n, bool out) {
  Kinds &k = out ? gKindsOut : gKindsIn; const unsigned type = n >= 14 ? (e[12] << 8 | e[13]) : 0;
  if (type == 0x0806) { k.arp++; return; }
  if (type == 0x86dd) { k.ip6++; return; }
  if (type != 0x0800 || n < 34) { k.other++; return; }
  k.ip4++; const uint8_t *ip = e + 14; const unsigned ihl = (ip[0] & 15) * 4;
  if (ip[9] != 17 || n < 14 + ihl + 8) return;
  const uint8_t *udp = ip + ihl; const unsigned sp = udp[0] << 8 | udp[1], dp = udp[2] << 8 | udp[3];
  if (!((sp == 67 || sp == 68) && (dp == 67 || dp == 68))) return;
  const uint8_t *b = udp + 8; const size_t bl = n - (b - e); unsigned msg = 0;
  for (size_t o = 240; bl >= 240 && o + 2 <= bl && b[o] != 255; o += b[o] ? 2 + b[o + 1] : 1) if (b[o] == 53 && o + 2 < bl) { msg = b[o + 2]; break; }
  k.dhcp[msg & 7]++;
}
void free_rx_list(mbuf_t list) {
  while (list) {
    mbuf_t packet = list; list = mbuf_nextpkt(packet);
    mbuf_setnextpkt(packet, nullptr); mbuf_freem(packet);
  }
}
// The traffic thread, once a second: spare packets that no batch took back during that second go back to the system.
void age_rx_spares() {
  static uint32_t seen;
  const uint32_t batches = gRxBatches;
  if (batches == seen) free_rx_list(__atomic_exchange_n(&gRxSpareParked, static_cast<mbuf_t>(nullptr), __ATOMIC_ACQ_REL));
  seen = batches;
}
void flush_rx() {
  if (gRxHead) {
    mbuf_t packets = gRxHead; const uint32_t count = gRxPendingPackets, bytes = gRxPendingBytes;
    gRxHead = gRxTail = nullptr; gRxPendingPackets = gRxPendingBytes = 0;
    const errno_t error = ifnet_input(gIf, packets, nullptr);
    gRxBatches++; if (count > gRxLargestBatch) gRxLargestBatch = count;
    gRxBatchSizes[count >= 64 ? 6 : count >= 32 ? 5 : count >= 16 ? 4 : count >= 8 ? 3 : count >= 4 ? 2 : count >= 2 ? 1 : 0]++;
    if (error) { gRxErrors += count; gRxLastError = error; }
    else {
      // IOEthernetInterface attaches a host-only Skywalk compat nexus (IFCAP_SKYWALK set without nx_netif_compat_receive), so
      // dlil_input_sync skips dlil_input_stats_sync and leaves ifi_ipackets at 0 unless incremented here like if_output.
      ifnet_stat_increment_in(gIf, count, bytes, 0);
      gRxFrames += count;
    }
  }
  // The spare packets of a refill (at most 15) wait for the next batch instead of being freed and allocated again around every
  // batch of a few frames. They are parked where the traffic thread finds them: it frees them when a second passes without a batch.
  if (gRxSpare) {
    free_rx_list(__atomic_exchange_n(&gRxSpareParked, gRxSpare, __ATOMIC_ACQ_REL));
    gRxSpare = nullptr;
  }
}
mbuf_t allocate_rx(size_t length) {
  if (length <= 2048) {
    if (!gRxSpare) gRxSpare = __atomic_exchange_n(&gRxSpareParked, static_cast<mbuf_t>(nullptr), __ATOMIC_ACQ_REL);
    if (!gRxSpare) {
      unsigned chunks = 1;
      if (!mbuf_allocpacket_list(64, MBUF_DONTWAIT, 2048, &chunks, &gRxSpare)) gRxBulkAllocations++;
    }
    if (gRxSpare) {
      mbuf_t packet = gRxSpare; gRxSpare = mbuf_nextpkt(packet);
      mbuf_setnextpkt(packet, nullptr); return packet;
    }
  }
  mbuf_t packet = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, length, nullptr, &packet)) return nullptr;
  return packet;
}
void note_packet(void *context, size_t length, nw_packet_reader reader, bool out) {
  uint8_t header[64]; const size_t peek = length < sizeof(header) ? length : sizeof(header);
  if (reader(context, 0, header, peek)) return;
  bool dhcp = false;
  if (peek >= 42 && header[12] == 8 && header[13] == 0 && header[23] == 17) {
    const unsigned offset = 14 + (header[14] & 15) * 4;
    if (offset + 4 <= peek) {
      const unsigned source = header[offset] << 8 | header[offset + 1], destination = header[offset + 2] << 8 | header[offset + 3];
      dhcp = (source == 67 || source == 68) && (destination == 67 || destination == 68);
    }
  }
  if (dhcp && length <= 2000) {
    uint8_t frame[2000]; if (!reader(context, 0, frame, length)) note_frame(frame, length, out);
  } else note_frame(header, peek, out);
}
void on_rx_packet(void *context, size_t length, nw_packet_reader reader) {
  if (!gIf) gIf = axrpuck_wlan_ifnet();
  if (!gIf || length < 14) return;
  // Two bytes ahead of the Ethernet header put the IP header on a 4-byte boundary. The packet may come back as a chain (a frame larger
  // than one cluster, or no large cluster free): each buffer gets only what fits in it. Setting the whole length on the first one (as
  // before) let the stack read past that buffer's end (i469: a data abort in m_copydata reading across a page).
  enum : size_t { Align = 2 };
  mbuf_t m = allocate_rx(length + Align);
  if (!m && gRxHead) {
    // Hand already received packets to the input thread before retrying once.
    flush_rx(); gRxAllocRetries++; m = allocate_rx(length + Align);
  }
  if (!m) { gRxNoBuffer++; return; }
  if (length > gRxLongest) gRxLongest = static_cast<uint32_t>(length);
  if (mbuf_next(m)) gRxChains++;
  size_t done = 0; bool first = true;
  for (mbuf_t n = m; n; n = mbuf_next(n)) {
    size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
    if (first) { if (room < Align + 14) break; mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + Align, 0); room -= Align; }
    const size_t take = length - done < room ? length - done : room;
    if (reader(context, done, mbuf_data(n), take)) { done = 0; break; }
    mbuf_setlen(n, take); done += take; first = false;
  }
  if (done != length) { gRxNoBuffer++; mbuf_freem(m); return; }
  // Classify and inspect headers from the cached mbuf copy. The first buffer holds the whole frame unless it took a chain.
  const uint8_t *frame = static_cast<const uint8_t *>(mbuf_data(m)); const size_t held = mbuf_len(m);
  note_frame(frame, held, false);
  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);
  // Deliver inbound Ethernet frames to /dev/bpf before stripping the 14-byte header: ifnet_input() does not call
  // bpf_tap_in(), and IPConfiguration's arp_client_detect() reads router ARP replies through /dev/bpf (without
  // this tap, RouterARPTimedOut stalls IPv4 publish and status-bar Wi-Fi sync for 60 s). Lock-free early return when idle.
  bpf_tap_in(gIf, DLT_EN10MB, m, nullptr, 0);
  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);   // the stack wants the Ethernet header apart from the payload
  mbuf_setnextpkt(m, nullptr);
  if (gRxTail) mbuf_setnextpkt(gRxTail, m); else gRxHead = m;
  gRxTail = m; gRxPendingPackets++; gRxPendingBytes += static_cast<uint32_t>(length);
  if (gRxPendingPackets >= 128) flush_rx();
}
int flat_read(void *context, size_t offset, void *destination, size_t length) { memcpy(destination, static_cast<uint8_t *>(context) + offset, length); return 0; }
void on_rx(const uint8_t *eth, size_t length) { on_rx_packet(const_cast<uint8_t *>(eth), length, flat_read); }
const struct nw_wifi_events gEvents = { on_scan_done, on_connect_done, on_link_lost, on_rx, flush_rx, on_rx_packet, on_link_update };

// ---- the interface ----
int mbuf_read(void *context, size_t offset, void *destination, size_t length) { return mbuf_copydata(static_cast<mbuf_t>(context), offset, length, destination); }
void mbuf_release(void *context) { mbuf_freem(static_cast<mbuf_t>(context)); }
// nw_wifi_tx_packet() returns Linux negative errnos (-ENOMEM=-12, -EINVAL=-22, -ENOBUFS=-105);
// map explicitly to Darwin errno_t so XNU never sees Linux ABI numbers (and -INT_MIN cannot overflow).
errno_t wifi_tx_errno(int result) {
  switch (result) {
    case -12: return ENOMEM;
    case -22: return EINVAL;
    case -105: return ENOBUFS;
    default: return ENOBUFS;
  }
}
errno_t if_output(ifnet_t ifp, mbuf_t m) {
  size_t length = mbuf_pkthdr_len(m);
  errno_t error = EINVAL;
  if (length >= 14 && length <= 2000) {
    // The frame's kind, read in place when its first buffer holds all of it (an acknowledgement does).
    if (mbuf_len(m) >= length) note_frame(static_cast<const uint8_t *>(mbuf_data(m)), length, true);
    else note_packet(m, length, mbuf_read, true);
    // A refused frame is counted (the traffic line shows the count); the first ones are also written out.
    int result = nw_wifi_tx_packet(m, length, mbuf_read, mbuf_release);
    if (result) {
      if (gTxRefused++ < 8) log(6, "a frame was dropped (queue full)");
      error = wifi_tx_errno(result);
    } else {
      if (ifp) ifnet_stat_increment_out(ifp, 1, static_cast<uint32_t>(length), 0);
      axrpuck_wifi_wake();
      return 0;
    }
  }
  mbuf_freem(m);
  if (ifp) ifnet_stat_increment_out(ifp, 0, 0, 1);
  return error;
}
int ethernet_output(mbuf_t m) { return if_output(gIf, m); }

// ---- Apple80211 ----
void fill_channel(channel &c, uint32_t mhz) {
  c.version = 1;
  if (mhz >= 4900) { c.channel = (mhz - 5000) / 5; c.flags = 0x2 | 0x10; } else { c.channel = mhz == 2484 ? 14 : (mhz - 2407) / 5; c.flags = 0x2 | 0x8; }
}
// The time the network was heard goes out with the record: now on the clock that counts sleep, less the age (WifiScanResult.h).
void fill_result(scan_result &r, const nw_bss_info &b, uint32_t requestBytes) {
  memset(&r, 0, sizeof r); r.version = 1; fill_channel(r.ch, b.freq_mhz); r.noise_known = 1; r.noise = -95; r.rssi = b.signal_dbm; r.snr = b.signal_dbm + 95;
  r.beacon_interval = b.beacon_int; r.capability = b.caps; memcpy(r.bssid, b.bssid, 6); r.ssid_length = b.ssid_len; memcpy(r.ssid, b.ssid, 32);
  uint64_t now = 0; absolutetime_to_nanoseconds(mach_continuous_time(), &now);
  sheng_wifi_scan_result_stamp(&r, b.ie, b.ie_len, b.age_ms, now, requestBytes);
  r.rate_count = 0;
}
int copy_out(const apple80211req &rq, const void *src, size_t size) {
  if (rq.req_len == 0 || !rq.req_data) return EINVAL;
  const size_t n = rq.req_len < size ? rq.req_len : size;
  if (rq.req_kernel) { memcpy(reinterpret_cast<void *>(rq.req_data), src, n); return 0; }
  return copyout(src, rq.req_data, n);
}
// A get that gives no buffer takes a single value in req_val; one with a buffer gets {version, value}.
int answer_value(apple80211req &rq, uint32_t value) {
  if (rq.req_len == 0 || !rq.req_data) { rq.req_val = static_cast<int32_t>(value); return 0; }
  const uint32_t w[2] = { 1, value }; return copy_out(rq, w, sizeof w);
}
// The raw bytes, their length in req_len.
int answer_bytes(apple80211req &rq, const void *src, uint32_t size) {
  if (!rq.req_data) return EINVAL;
  const uint32_t n = rq.req_len < size ? rq.req_len : size; rq.req_len = size;
  // A request the kernel made (the user client's) carries a kernel buffer: copyout refuses it with EFAULT.
  if (rq.req_kernel) { memcpy(reinterpret_cast<void *>(rq.req_data), src, n); return 0; }
  return copyout(src, rq.req_data, n);
}
int copy_in(const apple80211req &rq, void *dst, size_t size) {
  if (!rq.req_data) return EINVAL;
  memset(dst, 0, size);
  const size_t n = rq.req_len < size ? rq.req_len : size;
  if (rq.req_kernel) { memcpy(dst, reinterpret_cast<const void *>(rq.req_data), n); return 0; }
  return copyin(rq.req_data, dst, n);
}
int copy_association(const apple80211req &rq, assoc_parameters &out) {
  // Select only an observed wire layout, never infer it from credential contents.
  if (rq.req_len != sizeof(assoc_request) && rq.req_len != sizeof(assoc_request27)) {
    log(4, "unsupported association layout: %u bytes", rq.req_len);
    return EINVAL;
  }
  union { assoc_request legacy; assoc_request27 current; } wire;
  int error = copy_in(rq, &wire, sizeof wire);
  if (!error) {
    if (rq.req_len == sizeof(assoc_request27)) {
      if (wire.current.version != 1) error = EINVAL;
      else { out = wire.current.network; log(6, "join auth lower %x upper %x", wire.current.auth_lower, wire.current.auth_upper); }
    } else {
      if (wire.legacy.version != 1) error = EINVAL;
      else { out = wire.legacy.network; log(6, "join auth lower %x upper %x", wire.legacy.auth_lower, wire.legacy.auth_upper); }
    }
  }
  memset(&wire, 0, sizeof wire);
  return error;
}
unsigned gResultsShown;
// The regulatory country as the access points announce it (802.11d: the Country element, id 7, of the strongest network that has one),
// falling back to the firmware/wiphy regulatory alpha2 when set, else "XX".
void country(char cc[3]) {
  cc[0] = 'X'; cc[1] = 'X'; cc[2] = 0; int best = -200; nw_bss_info b;
  for (int i = 0, n = nw_wifi_bss_count(); i < n; ++i) {
    if (nw_wifi_bss_get(i, &b) || b.signal_dbm <= best) continue;
    for (unsigned o = 0; o + 2 <= b.ie_len && o + 2 + b.ie[o + 1] <= b.ie_len; o += 2 + b.ie[o + 1])
      if (b.ie[o] == 7 && b.ie[o + 1] >= 2 && b.ie[o + 2] >= 'A' && b.ie[o + 2] <= 'Z' && b.ie[o + 3] >= 'A' && b.ie[o + 3] <= 'Z') {
        cc[0] = static_cast<char>(b.ie[o + 2]); cc[1] = static_cast<char>(b.ie[o + 3]); best = b.signal_dbm; break; }
  }
}
uint32_t effective_power_save() {
  return __atomic_load_n(&gPowerSaveMode, __ATOMIC_ACQUIRE);
}

int map_state(unsigned s) { switch (s) { case NW_STA_SCANNING: return 1; case NW_STA_AUTH: return 2; case NW_STA_ASSOC: case NW_STA_KEYS: return 3; case NW_STA_UP: return 4; default: return 0; } }

int apple80211(bool set, apple80211req &rq) {
  nw_wifi_status st; visible_status(st);
  const int type = rq.req_type;
  // (not on the stack: the largest answer is 4824 bytes)
  union Out { uint8_t raw[5120]; channels_list chans; scan_result res; };
  Out *outp = static_cast<Out *>(IOMallocData(sizeof(Out)));
  if (!outp) return ENOMEM;
  memset(outp, 0, sizeof(Out));
  struct Free { Out *p; ~Free() { IOFreeData(p, sizeof(Out)); } } freeOut{outp};
  Out &out = *outp;
  uint32_t *w = reinterpret_cast<uint32_t *>(out.raw);
  if (set) {
    switch (type) {
    case kPower: { uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT; const bool next = in[2] != 0; nw_wifi_status raw; nw_wifi_status_get(&raw); if (next == gPower && (!next || raw.state != NW_STA_OFF)) { log(6, "power set %u (unchanged, state %u)", in[2], raw.state); post_event(kEvPowerChanged, nullptr, 0); return 0; } gPower = next; log(6, "power set %u", in[2]); if (!gPower) disconnect_user(); nw_wifi_power(gPower); axrpuck_wifi_wake(); post_event(kEvPowerChanged, nullptr, 0); return 0; }
    case kScanReq: case kScanReqMultiple: {
      if (!gPower) return ENETDOWN;
      if (gLinkSuppressed) {
        nw_wifi_status current; nw_wifi_status_get(&current);
        if (current.state >= NW_STA_AUTH) return EBUSY; // preserve pending teardown
        gLinkSuppressed = false;
      }
      // The channels asked for go with it (WifiScan.h sheng_wifi_scan_frequencies): every band took longer than the scan is waited for.
      uint32_t ssidLength = 0, scanType = 0, frequencies = 0, mhz[SHENG_WIFI_SCAN_FREQUENCIES]; const uint8_t *ssid = nullptr;
      if (type == kScanReq) {
        const uint32_t copied = SHENG_WIFI_SCAN_ONE_CHANNELS + SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
        if (copy_in(rq, out.raw, copied)) return EFAULT;
        memcpy(&ssidLength, out.raw + 16, 4); ssid = out.raw + 20; memcpy(&scanType, out.raw + 0x34, 4);
        frequencies = sheng_wifi_scan_frequencies(out.raw, rq.req_len < copied ? rq.req_len : copied, SHENG_WIFI_SCAN_ONE_CHANNEL_COUNT,
                                                  SHENG_WIFI_SCAN_ONE_CHANNELS, mhz);
      } else {
        // Names the networks (WifiScan.h): what airportd sends for a saved network it counts as hidden. The names stay in out.raw,
        // behind the channels read.
        const uint32_t copied = SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
        static_assert(0x900 >= SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY &&
                      0x900 + sizeof(sheng_wifi_scan_multiple) <= sizeof(Out), "parsed names fit behind the request");
        if (copy_in(rq, out.raw, copied)) return EFAULT;
        sheng_wifi_scan_multiple *names = reinterpret_cast<sheng_wifi_scan_multiple *>(out.raw + 0x900);
        const uint32_t held = rq.req_len < copied ? rq.req_len : copied;
        const int bad = sheng_wifi_scan_multiple_parse(out.raw, held, names);
        if (!bad) frequencies = sheng_wifi_scan_frequencies(out.raw, held, SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz);
        if (bad) return EINVAL;
        scanType = names->scan_type; sheng_wifi_scan_multiple_target(names, &ssid, &ssidLength);
      }
      { static unsigned said; if (said++ < 16) log(6, "scan request: scan type %u, ssid length %u, %d networks held", scanType, ssidLength, nw_wifi_bss_count()); }
      // The held results are asked for: the list is read from its start and no scan runs (none held yet: a scan, as for the other types).
      if (scanType == kScanTypeCached && nw_wifi_bss_count() > 0) {
        if (!gHeldScan) gHeldScan = thread_call_allocate(held_results_ready, nullptr);
        gScanCursor = 0; gResultsShown = 24;
        uint64_t at; clock_interval_to_deadline(50, kMillisecondScale, &at); thread_call_enter_delayed(gHeldScan, at);
        return 0;
      }
      // A join under way or a new link keeps the channel: off it the access point's handshake frames and the DHCP answers are missed. On
      // a settled link the scan goes on the air unless its channels were just there (WifiScanPolicy.h). Otherwise the daemon gets the
      // held results.
      const uint64_t now = continuous_ms();
      if (st.state != NW_STA_UP) gLinkUpMs = 0; else if (!gLinkUpMs) gLinkUpMs = now;
      const sheng_wifi_link link = st.state == NW_STA_UP ? ShengWifiLinkUp : st.state >= NW_STA_AUTH ? ShengWifiLinkJoining : ShengWifiLinkNone;
      const bool psThrottle = link == ShengWifiLinkUp && nw_wifi_bss_count() > 0 && effective_power_save() != 0u &&
                              gLastPsScanMs != 0u && now >= gLastPsScanMs && (now - gLastPsScanMs) < 60000u;
      if (psThrottle || !sheng_wifi_scan_on_air(&gAir, link, now - gLinkUpMs, nw_wifi_bss_count() > 0, mhz, frequencies, now)) {
        if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);
        static unsigned answered; if (++answered <= 8 || answered % 64 == 0) log(6, "scan %u while joined: answered from the cache", answered);
        gScanning = 1; gScanCursor = 0; gResultsShown = 24; uint64_t at; clock_interval_to_deadline(2000, kMillisecondScale, &at); thread_call_enter_delayed(gCachedScan, at); return 0; }
      // (a request that meets a scan under way is merged into it by the module, and its own channels may not be visited)
      const bool merged = __atomic_load_n(&gScanning, __ATOMIC_ACQUIRE) != 0;
      gScanning = 1; gScanCursor = 0; gResultsShown = link == ShengWifiLinkNone ? 0 : 24;
      int result = nw_wifi_scan_frequencies(ssid && ssidLength && ssidLength <= 32 ? ssid : nullptr, ssid && ssidLength <= 32 ? ssidLength : 0,
                                            frequencies ? mhz : nullptr, frequencies);
      if (result) { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); return ENETDOWN; }
      if (!merged) {
        sheng_wifi_air_mark(&gAir, mhz, frequencies, now);
        gLastPsScanMs = now;
      }
      axrpuck_wifi_wake(); return 0; }
    case kAssociate: {
      assoc_parameters a{};
      struct Clear { assoc_parameters &p; ~Clear() { memset(&p, 0, sizeof p); } } clear{a};
      int error = copy_association(rq, a); if (error) return error;
      if (!a.ssid_length || a.ssid_length > 32 || a.key_length > 64) return EINVAL;
      // The station accepts open networks, WPA passphrases and a 32-byte PMK.
      // Do not silently interpret an unknown cipher as a password or an open network.
      if (a.key_length && !((a.key_cipher == 6 && a.key_length == 32) ||
                            (a.key_cipher == 10 && a.key_length >= 8 && a.key_length <= 63))) return EINVAL;
      const bool hasBssid = (a.bssid[0] | a.bssid[1] | a.bssid[2] | a.bssid[3] | a.bssid[4] | a.bssid[5]) != 0;
      const bool hasKey = a.key_length != 0 && a.key_length <= 64;
      if (!gPower) return ENETDOWN;
      // Consult the physical snapshot too: a just-requested disconnect may not
      // have drained yet, even though getters already report the link as down.
      nw_wifi_status current; nw_wifi_status_get(&current);
      if (current.state >= NW_STA_AUTH) {
        // A matching name does not authenticate the supplied credential.
        // Each explicit request must obtain its own authorization result.
        log(6, "switching network: draining state %u", current.state);
        error = drain_disconnect(); if (error) return error;
        if (!gPower) return ENETDOWN;
      }
      char pass[65]; memset(pass, 0, sizeof pass); if (hasKey) memcpy(pass, a.key, a.key_length);
      // cipher 6: the daemon already derived the pairwise master key (32 bytes); the module takes it as 64 hex digits
      unsigned keyLength = a.key_length;
      if (hasKey && a.key_cipher == 6 && a.key_length == 32) { static const char hex[] = "0123456789abcdef"; for (int i = 0; i < 32; i++) { pass[2 * i] = hex[a.key[i] >> 4]; pass[2 * i + 1] = hex[a.key[i] & 15]; } keyLength = 64; }
      gAssocResult = kAssocPending; gAssocModern = rq.req_len == sizeof(assoc_request27);
      gLinkSuppressed = false;
      __atomic_store_n(&gJoinPending, true, __ATOMIC_RELEASE);
      log(6, "join: layout %u, ssid length %u, bssid given %d, key length %u cipher %u", rq.req_len, a.ssid_length, hasBssid, a.key_length, a.key_cipher);
      gKeyed = hasKey; int r = nw_wifi_connect(a.ssid, a.ssid_length, hasBssid ? a.bssid : nullptr, hasKey ? pass : nullptr, hasKey ? keyLength : 0);
      if (!r) axrpuck_wifi_wake();
      else { gAssocResult = kAssocFailed; __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE); }
      memset(pass, 0, sizeof pass); memset(&a, 0, sizeof a);
      return r ? EINVAL : 0; }
    case kDisassociate: case kDeauth: log(6, "leave"); disconnect_user(); return 0;
    case kPowerSave: {
      // Safe driver-level power-save state (throttles joined background scans & trims idle DMA pool; never powers off PCIe0/WCN).
      uint32_t mode = 0;
      if (rq.req_len >= 8 && rq.req_data) {
        uint32_t v[2] = {};
        if (copy_in(rq, v, sizeof v)) return EFAULT;
        mode = v[1];
      } else if (rq.req_len >= 4 && rq.req_data) {
        if (copy_in(rq, &mode, sizeof mode)) return EFAULT;
      } else {
        mode = static_cast<uint32_t>(rq.req_val);
      }
      if (mode > 2u) return EINVAL;
      const uint32_t prev = __atomic_exchange_n(&gPowerSaveMode, mode, __ATOMIC_ACQ_REL);
      if (mode != 0u && prev == 0u) nw_wifi_buffer_pool_trim();
      log(6, "powersave set %u", mode);
      return 0;
    }
    case kScanCacheClear: case kLocale: case kCountryCode: case kAuthType: case kCipherKey: return 0;
    case kAbortScan: return 0;   // accepted; a running scan still runs to its end (seconds) and reports it
    case kVirtualIfState: {
      // Verified 26C5035r setVIRTUAL_IF_STATE: 20-byte apple80211_virtual_if_state
      // ({isActive, type, apple80211_channel}) sent by wifip2pd on en0 when awdl0 activates.
      if (rq.req_len != sizeof gVirtualIfState || !rq.req_data) return EINVAL;
      uint32_t vif[5] = {};
      if (copy_in(rq, vif, sizeof vif)) return EFAULT;
      memcpy(gVirtualIfState, vif, sizeof gVirtualIfState);
      return 0;
    }
    case kProtocolCleanupComplete: {
      uint32_t id = 0;
      if (rq.req_len >= sizeof id && rq.req_data) {
        if (copy_in(rq, &id, sizeof id)) return EFAULT;
      } else {
        id = static_cast<uint32_t>(rq.req_val);
      }
      gLastCleanedConnectionId = id;
      return 0;
    }
    default: return EOPNOTSUPP;
    }
  }
  switch (type) {
  case kPower: w[0] = 1; w[1] = 1; w[2] = gPower && st.state != NW_STA_OFF ? 1 : 0; return copy_out(rq, w, 24);
  case kState: return answer_value(rq, static_cast<uint32_t>(gPower ? map_state(st.state) : 0));
  case kOpMode: return answer_value(rq, 1);   // station
  case kAuthType: w[0] = 1; w[1] = 1; w[2] = gKeyed ? 0x10 : 0; w[3] = 0; return copy_out(rq, w, 16);   // {version, lower: open system, upper: WPA2 personal, extension}
  case kPowerSave: return answer_value(rq, effective_power_save());
  case kCardCaps: sheng_wifi_caps_fill(out.raw); return answer_bytes(rq, out.raw, SHENG_WIFI_CAPS_BYTES);   // WifiScan.h
  case kPhyMode: w[0] = 1; w[1] = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x40; w[2] = st.state == NW_STA_UP ? 0x8 : 0; return copy_out(rq, w, 12);
  case kSsid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.ssid, st.ssid_len);
  case kBssid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.bssid, 6);
  case kChannel: if (st.state < NW_STA_AUTH) return ENOENT; w[0] = 1; fill_channel(*reinterpret_cast<channel *>(out.raw + 4), st.freq_mhz); return copy_out(rq, w, 16);
  case kRssi: case kNoise: {   // {version, radios, unit (0: dBm), per chain[4], aggregate, extension per chain[4], its aggregate}
    if (type == kRssi && st.state != NW_STA_UP) return ENOENT;
    const uint32_t v = static_cast<uint32_t>(type == kRssi ? static_cast<int32_t>(st.signal_dbm) : -95);
    w[0] = 1; w[1] = 1; w[2] = 0; for (int i = 3; i < 13; i++) w[i] = v; return copy_out(rq, w, 13 * 4); }
  // {version, weakest, strongest, the weakest that wifid joins by itself}, dBm. Without an answer its threshold is 7: no network is good enough.
  case kRssiBounds: w[0] = 1; w[1] = static_cast<uint32_t>(-90); w[2] = static_cast<uint32_t>(-40); w[3] = static_cast<uint32_t>(-75); return copy_out(rq, w, 16);
  case kRate: return answer_value(rq, st.state == NW_STA_UP ? st.tx_rate_100kbps / 10 : 0);
  case kTxPower: return answer_value(rq, 15);
  case kDriverVersion: case kHardwareVersion: { const char *v = type == kDriverVersion ? "nativewifi 1" : "WCN7850"; strlcpy(reinterpret_cast<char *>(out.raw), v, 256); return copy_out(rq, out.raw, 256); }
  case kCountryCode: { char cc[3]; country(cc); return answer_bytes(rq, cc, 3); }   // the two letters and a NUL (the daemon asks with a 3-byte buffer)
  case kAssociateResult: return answer_value(rq, static_cast<uint32_t>(gAssocResult));
  case kSupportedChannels: case kHwSupportedChannels: {
    out.chans.version = 1; unsigned n = 0;
    static const uint16_t known[] = { 2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825 };
    for (uint16_t f : known) { fill_channel(*reinterpret_cast<channel *>(&out.chans.list[n]), f); out.chans.list[n].flags |= 0x80; n++; }
    out.chans.count = n; return copy_out(rq, &out.chans, sizeof out.chans); }
  case kScanResult: {
    // A held network that has not been heard for a minute is passed over (WifiScanPolicy.h).
    nw_bss_info b; const int count = nw_wifi_bss_count();
    do {
      if (gScanCursor >= static_cast<unsigned>(count) || nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) { gScanCursor = 0; return EIO; }   // after the last record
      gScanCursor++;
    } while (sheng_wifi_held_stale(b.age_ms));
    fill_result(out.res, b, rq.req_len);
    if (gResultsShown < 24) { ++gResultsShown; log(6, "scan result %u: %u MHz, %d dBm", gScanCursor, b.freq_mhz, b.signal_dbm); }
    return copy_out(rq, &out.res, sizeof out.res); }
  case kCurrentNetwork: {
    if (st.state < NW_STA_ASSOC) return ENOENT;
    nw_bss_info b; const int count = nw_wifi_bss_count();
    for (int i = 0; i < count; i++) if (!nw_wifi_bss_get(i, &b) && !memcmp(b.bssid, st.bssid, 6)) {
      fill_result(out.res, b, rq.req_len); out.res.rssi = st.signal_dbm;
      out.res.snr = st.signal_dbm > -95 && st.signal_dbm < 0 ? st.signal_dbm + 95 : 0;
      return copy_out(rq, &out.res, sizeof out.res);
    }
    return ENOENT; }
  case kChannelsInfo: {
    // IO80211 passes a 0x2720-byte buffer and reads uint16_t channel count at offset 0xc.
    // Returning version=1, count=0 yields an empty list cleanly instead of -3903.
    const uint32_t hdr[4] = { 1, 0, 0, 0 };
    return copy_out(rq, hdr, sizeof hdr);
  }
  case kDeviceTypeInDhcpAllow: {
    // IO80211 passes req_len=0 and reads rq.req_val (0 = false, 1 = true).
    if (rq.req_len == 0 || !rq.req_data) { rq.req_val = 0; return 0; }
    const uint32_t allow = 0;
    return copy_out(rq, &allow, sizeof allow);
  }
  case kConnectionId: {
    // IO80211 passes req_len=4 and reads the raw uint32_t connection ID from req_data.
    const uint32_t id = st.state == NW_STA_UP ? gConnectionId : 0;
    if (rq.req_len == 0 || !rq.req_data) { rq.req_val = static_cast<int32_t>(id); return 0; }
    return copy_out(rq, &id, sizeof id);
  }
  default: return EOPNOTSUPP;
  }
}

// The 40 bytes of the request are the kernel's copy already; req_data is the caller's address.
errno_t if_ioctl(unsigned long cmd, void *data) {
  apple80211req *rq = static_cast<apple80211req *>(data);
  rq->req_kernel = 0;   // the layout's padding, which the caller owns
  const uint32_t len = rq->req_len; const int32_t val = rq->req_val;
  int e = apple80211(cmd == SIOCSA80211, *rq);
  // every request with its answer, for the first few hundred; then a type's first one only
  static unsigned shown; const int type = rq->req_type; const bool first = type >= 0 && type < 256 && !(gLogged[type / 32] & (1u << (type % 32)));
  if (type >= 0 && type < 256) gLogged[type / 32] |= 1u << (type % 32);
  const bool joinState = type == kAssociate || type == kAssociateResult || type == kAuthType || type == kState || type == kDisassociate;
  bool repeat = false;
  if (joinState) {
    nw_wifi_status current; visible_status(current);
    const unsigned pending = __atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE);
    // the daemon may poll the join state tens of times a second while a join hangs; an identical poll is logged at most
    // every 2 s, with the number of polls it stands for, so they cannot push everything else out of the log
    static uint64_t lastSig, lastMs; static unsigned same;
    const uint64_t sig = (uint64_t)(uint8_t)type | (uint64_t)(cmd == SIOCSA80211) << 8 | (uint64_t)(uint8_t)e << 9 |
                         (uint64_t)(uint8_t)current.state << 17 | (uint64_t)(pending & 0xff) << 25 |
                         (uint64_t)(uint8_t)gAssocResult << 33 | (uint64_t)(uint32_t)rq->req_val << 41;
    const uint64_t now = continuous_ms();
    if (sig == lastSig && now - lastMs < 2000) { ++same; repeat = true; }
    else {
      log(6, "state op %d %c ret %d sta %u pending %u res %d rssi %d (+%u same)", type,
          cmd == SIOCSA80211 ? 'S' : 'G', e, current.state, pending, gAssocResult, current.signal_dbm, same);
      lastSig = sig; lastMs = now; same = 0;
    }
  }
  if (!repeat && (shown < 300 || first || joinState)) { ++shown; log(6, "request %u: type %d %s len %u val %d -> %d (len %u val %d)", shown, type, cmd == SIOCSA80211 ? "set" : "get", len, val, e, rq->req_len, rq->req_val); }
  return e;
}

void log_kinds(const char *way, const Kinds &k) {
  log(6, "%s arp %u ip4 %u ip6 %u other %u; dhcp discover %u offer %u request %u ack %u nak %u", way, k.arp, k.ip4, k.ip6, k.other, k.dhcp[1], k.dhcp[2],
      k.dhcp[3], k.dhcp[5], k.dhcp[6]);
}
// Whether the interface has an IPv4 address: 0 none, 1 self-assigned (169.254), 2 another one.
unsigned address_kind() {
  ifaddr_t *list = nullptr; unsigned kind = 0;
  if (ifnet_get_address_list_family(gIf, &list, AF_INET) || !list) return 0;
  for (ifaddr_t *a = list; *a; ++a) {
    struct sockaddr_in in; memset(&in, 0, sizeof in);
    if (ifaddr_address(*a, reinterpret_cast<struct sockaddr *>(&in), sizeof in)) continue;
    const uint8_t *b = reinterpret_cast<const uint8_t *>(&in.sin_addr); const unsigned k = b[0] == 169 && b[1] == 254 ? 1 : 2;
    if (k > kind) kind = k;
  }
  ifnet_free_address_list(list);
  return kind;
}
// Once a second: spare buffers go back, the link speed follows. The counters are printed 10 s after a join, then every minute.
void traffic(void *, wait_result_t) {
  static const char *const kinds[] = { "no IPv4 address", "a self-assigned IPv4 address", "an IPv4 address" };
  for (unsigned up = 0, last = 0;;) {
    IOSleep(1000); age_rx_spares();
    if (!gIf) gIf = axrpuck_wlan_ifnet();
    nw_wifi_status st; nw_wifi_status_get(&st);
    if (!gIf || st.state != NW_STA_UP) { up = 0; last = 0; continue; }
    if (st.tx_rate_100kbps) axrpuck_wlan_speed(static_cast<uint64_t>(st.tx_rate_100kbps) * 100000ULL);
    const unsigned kind = address_kind();
    if (kind != last || !up) log(6, "joined for %u s: %s", up, kinds[kind]);
    last = kind;
    if (++up != 10 && up % 60) continue;
    log(6, "frames to the stack %u, refused %u (last %d), no buffer %u, chained %u; not sent %u; %d dBm, %u.%u Mbit/s", gRxFrames, gRxErrors, gRxLastError,
        gRxNoBuffer, gRxChains, gTxRefused, st.signal_dbm, st.tx_rate_100kbps / 10, st.tx_rate_100kbps % 10);
    log_kinds("in", gKindsIn); log_kinds("out", gKindsOut);
  }
}

}  // namespace

extern "C" bool axrpuck_wifi_net_start(const uint8_t mac[6]) {
  static const AxrpuckWlanHandlers handlers = { ethernet_output, [](unsigned long cmd, void *data) -> int { return if_ioctl(cmd, data); } };
  if (!axrpuck_wlan_start(mac, &handlers)) return false;
  nw_wifi_set_events(&gEvents);
  thread_t t = nullptr;
  if (kernel_thread_start(traffic, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
  return true;
}
