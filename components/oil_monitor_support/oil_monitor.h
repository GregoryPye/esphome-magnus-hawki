#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <map>
#include <string>
#include <vector>
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#else
#include <chrono>
#endif

namespace oil_monitor {
struct Geometry {
  double height, curve, capacity, offset;
  bool valid() const {
    return std::isfinite(height) && std::isfinite(curve) && std::isfinite(capacity) &&
           std::isfinite(offset) && height > 0 && capacity > 0 && curve >= 0 && curve <= height;
  }
  // Constant length, straight sides below a half-elliptic roof.
  // Calibrated to full internal volume, not recommended fill volume.
  float litres(float raw) const {
    if (!valid() || !std::isfinite(raw) || raw <= 0 || raw > 3000) return NAN;
    const double ullage = raw - offset;
    // Allow modest over-range near empty (10% of calibrated tank height,
    // at least 20 mm). Clamp it to zero rather than suppressing a low-oil alert.
    // Retain the original 20 mm tolerance near full and reject gross over-range.
    const double empty_tolerance = std::max(20.0, 0.10 * height);
    if (ullage < -20 || ullage > height + empty_tolerance) return NAN;
    const double h = std::max(0.0, std::min(height, height - ullage));
    const double straight = height - curve;
    const double total = straight + curve * 0.7853981633974483;
    double volume = h;
    if (curve > 0 && h > straight) {
      const double t = std::max(0.0, std::min(1.0, (h - straight) / curve));
      volume = straight + curve * 0.5 * (std::asin(t) + t * std::sqrt(std::max(0.0, 1.0-t*t)));
    }
    return float(capacity * volume / total);
  }
  float percent(float raw) const { return 100.0f * litres(raw) / capacity; }
};

// Monotonic elapsed time: independent of HAWKi time, NTP, BST, or HA.
// ESP-IDF's 64-bit timer avoids the 49-day rollover of a 32-bit millisecond clock.
inline uint64_t uptime_seconds() {
#ifdef ESP_PLATFORM
  return uint64_t(esp_timer_get_time()/1000000);
#else
  return uint64_t(std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
#endif
}

// Independent diagnostic telemetry; no wall-clock or BLE connection needed.
struct Diagnostics {
  bool beacon_seen=false, marker_seen=false, interval_known=false;
  uint64_t last_beacon_uptime=0;
  uint32_t radar_marker=0, radar_interval=0;
  float last_beacon_rssi=NAN;
  unsigned ha_clients=0;

  void observe_beacon(float rssi, uint64_t up=uptime_seconds()) {
    if (!std::isfinite(rssi)) return;  // BLE RSSI sensor may publish NAN at scan end.
    beacon_seen=true;
    last_beacon_uptime=up;
    last_beacon_rssi=rssi;
  }
  float beacon_age(uint64_t up=uptime_seconds()) const {
    return beacon_seen && up>=last_beacon_uptime ? float(up-last_beacon_uptime) : NAN;
  }
  void observe_radar(const std::string &raw_timestamp) {
    if (raw_timestamp.empty() || raw_timestamp.size()>10) return;
    uint64_t parsed=0;
    for (char c:raw_timestamp) {
      if (c<'0' || c>'9') return;
      parsed=parsed*10+unsigned(c-'0');
      if (parsed>UINT32_MAX) return;
    }
    const uint32_t next=uint32_t(parsed);
    if (marker_seen) {
      const uint32_t delta=next-radar_marker;
      // Only called for accepted measurements, not repeated advertisements.
      // A stuck or backwards marker cannot establish the latest interval,
      // but its raw value must still follow the accepted ullage.
      interval_known=delta>0 && delta<0x80000000UL;
      radar_interval=interval_known ? delta : 0;
    }
    radar_marker=next;
    marker_seen=true;
  }
  float interval_seconds() const { return interval_known ? float(radar_interval) : NAN; }
  std::string device_time_label() const {
    if (!marker_seen) return "--";
    const std::time_t stamp=std::time_t(radar_marker);
    std::tm converted{};
    char buf[24];
    // Interpret the raw epoch as UTC-style calendar fields, never as a calibrated clock.
    if (uint64_t(stamp)!=radar_marker || !gmtime_r(&stamp,&converted) ||
        !std::strftime(buf,sizeof(buf),"%Y-%m-%d %H:%M:%S",&converted)) return "--";
    return buf;
  }
  static std::string elapsed_label(float seconds) {
    if (!std::isfinite(seconds) || seconds<0 || seconds>float(UINT32_MAX)) return "--";
    const uint64_t s=uint64_t(seconds);
    char buf[24];
    std::snprintf(buf,sizeof(buf),"%02llu:%02llu:%02llu",
      (unsigned long long)(s/3600),(unsigned long long)((s/60)%60),(unsigned long long)(s%60));
    return buf;
  }
  // HA Core uses "Home Assistant <version>" as its native API client identity.
  // Track overlapping connections without counting ordinary ESPHome log clients.
  static bool is_ha(const std::string &name) {
    return name=="Home Assistant" || name.rfind("Home Assistant ",0)==0;
  }
  void client_connected(const std::string &name) {
    if (is_ha(name)) ++ha_clients;
  }
  void client_disconnected(const std::string &name) {
    if (is_ha(name) && ha_clients>0) --ha_clients;
  }
  bool ha_connected() const { return ha_clients>0; }
};

struct Sample { std::time_t time; float raw; bool local; };

struct Monitor {
  std::map<int64_t, Sample> history;
  float raw=NAN;
  // 'measured' is receipt wall time for history only, never a HAWKi clock.
  std::time_t measured=0;
  bool have_change=false;
  uint64_t detected_uptime=0, restored_age_seconds=0;
  bool marker_seen=false;
  uint32_t radar_marker=0;
  struct PendingReference {
    bool valid=false;
    uint32_t marker=0, ullage=0;
    std::time_t received=0, ha_now=0;
    uint64_t loaded_uptime=0;
  } pending;
  std::time_t ha_clock_epoch=0;
  uint64_t ha_clock_uptime=0;
  float override_usage=NAN, override_days=NAN;
  uint64_t override_until=0;

  void trim(std::time_t now) {
    while (!history.empty() && history.begin()->second.time < now-8*86400)
      history.erase(history.begin());
    while (history.size()>194) history.erase(history.begin());
  }
  void insert(std::time_t stamp, float value, bool local, std::time_t now) {
    if (stamp<=0 || stamp>now+300 || stamp<now-8*86400 ||
        !std::isfinite(value) || value<=0 || value>3000) return;
    const int64_t key=stamp/3600;
    auto it=history.find(key);
    if (it==history.end() ||
        (local && (!it->second.local || stamp>=it->second.time)))
      history[key]={stamp,value,local};
    trim(now);
  }
  // Reset age on a new accepted measurement (timestamp or ullage changes),
  // never on an identical advertisement or merely reconnecting to HA.
  void ingest_advertisement(float v, bool fresh, std::time_t now,
                            uint64_t up=uptime_seconds()) {
    if (!std::isfinite(v) || v<=0 || v>3000) return;
    raw=v;
    // A first frame is a baseline, not evidence of a fresh radar measurement.
    if (!fresh) return;
    have_change=true;
    pending.valid=false;
    restored_age_seconds=0;
    detected_uptime=up;
    measured=now>=1700000000 ? now : 0;
    if (measured) insert(measured,v,true,now);
  }
  // The component calls this for every accepted advertisement, including its
  // first cached baseline. Keep the marker paired with the valid ullage.
  void ingest_radar(float v, bool fresh, uint32_t marker, std::time_t now,
                    uint64_t up=uptime_seconds()) {
    if (!std::isfinite(v) || v<=0 || v>3000) return;
    marker_seen=true;
    radar_marker=marker;
    ingest_advertisement(v,fresh,now,up);
    apply_pending_reference(up);
  }
  // A single text state preserves the measurement identity and receipt epoch
  // together. HA Recorder can recover it without inferring timestamps from
  // reconnects; receipt time is not the HAWKi clock.
  std::string measurement_reference() const {
    if (!have_change || !marker_seen || measured<1700000000 ||
        !std::isfinite(raw) || raw<=0 || raw>3000) return "--";
    char buf[48];
    std::snprintf(buf,sizeof(buf),"%u:%u:%lld",unsigned(radar_marker),
      unsigned(raw),static_cast<long long>(measured));
    return buf;
  }
  // Returns true only when the known BLE baseline matches both fields. A
  // pending reference can arrive before the first useful BLE advert.
  bool apply_pending_reference(uint64_t up=uptime_seconds()) {
    if (!pending.valid) return false;
    if (have_change || up<pending.loaded_uptime) {
      pending.valid=false;
      return false;
    }
    if (!marker_seen) return false;
    pending.valid=false;
    if (radar_marker!=pending.marker || raw!=float(pending.ullage)) return false;
    const auto elapsed=up-pending.loaded_uptime;
    const auto age=uint64_t(pending.ha_now-pending.received)+elapsed;
    if (age>8*86400) return false;
    have_change=true;
    restored_age_seconds=age;
    detected_uptime=up;
    measured=pending.received;
    insert(measured,raw,true,pending.ha_now+std::time_t(elapsed));
    return true;
  }
  // HA supplies current epoch as well as historical receipt time; no SNTP
  // sync is required to validate/import the history or start the age timer.
  // Never overwrite fresher locally accepted readings, even on HA restart.
  bool restore_reference(const std::string &reference, std::time_t ha_now,
                         uint64_t up=uptime_seconds()) {
    if (have_change || ha_now<1700000000) return false;
    unsigned long long marker=0, ullage=0, received=0;
    char trailing=0;
    if (std::sscanf(reference.c_str(),"%llu:%llu:%llu%c",&marker,&ullage,&received,&trailing)!=3 ||
        marker>UINT32_MAX || ullage==0 || ullage>3000 ||
        received<1700000000ULL || received>uint64_t(ha_now) ||
        uint64_t(ha_now)-received>8*86400) return false;
    pending={true,uint32_t(marker),uint32_t(ullage),std::time_t(received),ha_now,up};
    return apply_pending_reference(up);
  }
  void sync_wall_time(std::time_t now, uint64_t up=uptime_seconds()) {
    // History can acquire a wall time after SNTP sync, without resetting freshness.
    if(have_change && !measured && now>=1700000000 && up>=detected_uptime) {
      measured=now-std::time_t(up-detected_uptime);
      insert(measured,raw,true,now);
    }
  }
  void import_history(const std::vector<int32_t>& stamps, const std::vector<float>& values, std::time_t now) {
    if (now<1700000000 || stamps.size()!=values.size()) return;
    for (size_t i=0;i<stamps.size();++i) insert(stamps[i],values[i],false,now);
  }
  // HA's epoch is a fallback if the local SNTP clock has not synced.
  // Once supplied, the monotonic timer keeps it ticking without HA.
  std::time_t wall_now(std::time_t system_now, uint64_t up=uptime_seconds()) const {
    if (system_now>=1700000000) return system_now;
    if (ha_clock_epoch>=1700000000 && up>=ha_clock_uptime)
      return ha_clock_epoch+std::time_t(up-ha_clock_uptime);
    return system_now;
  }
  bool restore_state(const std::vector<int32_t>& stamps, const std::vector<float>& values,
                     const std::string& reference, std::time_t ha_now,
                     uint64_t up=uptime_seconds()) {
    if (ha_now<1700000000 || stamps.size()!=values.size()) return false;
    ha_clock_epoch=ha_now;
    ha_clock_uptime=up;
    // If a genuinely new local measurement arrived before the restore, give
    // it a wall time if needed and preserve it over the historical data.
    sync_wall_time(ha_now,up);
    import_history(stamps,values,ha_now);
    return restore_reference(reference,ha_now,up);
  }
  uint64_t elapsed_age(uint64_t up) const {
    return restored_age_seconds + up-detected_uptime;
  }
  bool stale(uint64_t up=uptime_seconds()) const {
    return !have_change || up<detected_uptime || elapsed_age(up)>6*3600;
  }
  float age_hours(uint64_t up=uptime_seconds()) const {
    if(!have_change || up<detected_uptime) return NAN;
    return float(elapsed_age(up))/3600.0f;
  }
  std::string age_label(uint64_t up=uptime_seconds()) const {
    if(!have_change || up<detected_uptime) return "Last read --";
    // Elapsed whole minutes since receipt of the new radar measurement.
    const uint64_t minutes=elapsed_age(up)/60;
    char buf[48];
    std::snprintf(buf,sizeof(buf),"Last read %02llu:%02llu ago",
        (unsigned long long)(minutes/60), (unsigned long long)(minutes%60));
    return buf;
  }
  float level(const Geometry& g) const { return g.litres(raw); }
  // Net change, not sum of downward fluctuations. Avoid reporting a 24h
  // estimate across a substantial upward step (likely delivery).
  float local_usage(const Geometry& g, std::time_t now, uint64_t up=uptime_seconds()) const {
    const float current=g.litres(raw);
    if (stale(up) || measured<=0 || now<1700000000 || !std::isfinite(current)) return NAN;
    const std::time_t target=measured-86400;
    const Sample* base=nullptr;
    double best=7201;
    for (const auto& kv:history) {
      const auto& s=kv.second;
      double delta=std::abs(std::difftime(s.time,target));
      if (delta<best && std::isfinite(g.litres(s.raw))) {best=delta; base=&s;}
    }
    if (!base || best>5400) return NAN;
    float previous=g.litres(base->raw);
    for (const auto& kv:history) {
      const auto& s=kv.second;
      if (s.time<=base->time || s.time>measured) continue;
      const float v=g.litres(s.raw);
      if (!std::isfinite(v)) continue;
      if (v-previous>30.0f) return NAN;
      previous=v;
    }
    if (current-previous>30.0f) return NAN;
    const double elapsed=std::difftime(measured,base->time);
    if (elapsed<=0) return NAN;
    return float(std::max(0.0, (g.litres(base->raw)-current)*86400.0/elapsed));
  }
  bool has_override(uint64_t up) const { return up<override_until; }
  float usage(const Geometry& g, std::time_t now, uint64_t up=uptime_seconds()) const {
    if (stale(up) || !std::isfinite(level(g))) return NAN;
    if (has_override(up) && std::isfinite(override_usage) && override_usage>=0) return override_usage;
    return local_usage(g,now,up);
  }
  float days(const Geometry& g, float alert, std::time_t now, uint64_t up=uptime_seconds()) const {
    float amount=level(g);
    if (!std::isfinite(amount) || stale(up)) return NAN;
    float reserve=g.capacity*alert/100.0f;
    if (amount<=reserve) return 0;
    if (has_override(up) && std::isfinite(override_days) && override_days>=0) return override_days;
    float u=usage(g,now,up);
    return std::isfinite(u) && u>0 ? (amount-reserve)/u : NAN;
  }
  void set_override(float usage, float days, int minutes, uint64_t up=uptime_seconds()) {
    override_usage=usage;
    override_days=days;
    override_until=minutes>0 ? up+60*std::min(minutes,1440) : 0;
  }
};
}
