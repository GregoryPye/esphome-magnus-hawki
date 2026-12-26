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
  // Heights are measured from the outlet plane to the tank brim.
  // Capacity is AVAILABLE brimful volume, excluding oil below the outlet.
  double height, curve, capacity, offset;
  // Optional enlarged band directly beneath the roof. Areas are percentages
  // of the reference straight body section, not percentages of capacity.
  // Defaults reproduce the previous model exactly.
  double band_height=0, band_area_percent=100;
  double lower_area_percent=100, roof_area_percent=100;
  // Nominal capacity is the percentage/alert reference, never a volume cap.
  // Zero preserves the legacy use of brimful capacity as the reference.
  double operational_capacity=0;
  double level_capacity() const {
    return operational_capacity>0 ? operational_capacity : capacity;
  }

  bool valid() const {
    return std::isfinite(height) && std::isfinite(curve) && std::isfinite(capacity) &&
           std::isfinite(offset) && std::isfinite(band_height) &&
           std::isfinite(band_area_percent) && std::isfinite(lower_area_percent) &&
           std::isfinite(roof_area_percent) &&
           std::isfinite(operational_capacity) && operational_capacity>=0 &&
           height > 0 && capacity > 0 && curve >= 0 && curve <= height &&
           band_height >= 0 && band_height <= height-curve &&
           band_area_percent > 0 && lower_area_percent > 0 &&
           lower_area_percent <= 100 && roof_area_percent > 0;
  }
  bool operator==(const Geometry& other) const {
    return height==other.height && curve==other.curve &&
      capacity==other.capacity && offset==other.offset &&
      band_height==other.band_height && band_area_percent==other.band_area_percent &&
      lower_area_percent==other.lower_area_percent && roof_area_percent==other.roof_area_percent &&
      operational_capacity==other.operational_capacity;
  }
  // Integral of horizontal cross-sectional area, in reference-area-mm.
  // Lower section tapers linearly from the specified area at the outlet
  // to 100% at the enlarged band. Band area is constant; the upper section
  // is a half-elliptic roof with an effective area factor for profiling.
  // The integral is analytical; no numerical loops on the ESP32.
  double volume_weight(double h) const {
    const double straight=height-curve;
    const double lower=straight-band_height;
    const double x=std::max(0.0,std::min(h,lower));
    const double lo=lower_area_percent/100.0;
    double volume=lo*x;
    if (lower>0) volume+=(1-lo)*x*x/(2*lower);
    volume+=band_area_percent/100.0*std::max(0.0,std::min(band_height,h-lower));
    if (curve>0 && h>straight) {
      const double t=std::max(0.0,std::min(1.0,(h-straight)/curve));
      volume+=roof_area_percent/100.0*curve*0.5*
        (std::asin(t)+t*std::sqrt(std::max(0.0,1.0-t*t)));
    }
    return volume;
  }
  float litres(float raw) const {
    if (!valid() || !std::isfinite(raw) || raw <= 0 || raw > 3000) return NAN;
    const double ullage=raw-offset;
    // Preserve the near-empty tolerance and reject gross over-range values.
    const double empty_tolerance=std::max(20.0,0.10*height);
    if (ullage < -20 || ullage > height+empty_tolerance) return NAN;
    const double h=std::max(0.0,std::min(height,height-ullage));
    return float(capacity*volume_weight(h)/volume_weight(height));
  }
  float percent(float raw) const { return 100.0f * litres(raw) / level_capacity(); }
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

inline int tank_fill_pixels(float percent, int height) {
  if (!std::isfinite(percent) || height<=0) return 0;
  return int(std::max(0.0f,std::min(100.0f,percent))*height/100.0f+0.5f);
}

struct Sample {
  std::time_t time; float raw; bool local; uint64_t up=0;
  // Filled only on derived, accepted history points.
  unsigned window_count=0;
  std::time_t window_start=0;
};
struct DailyUsage { float rate=NAN; unsigned days=0; };

// A separate volume-quality filter; BLE receipt and raw measurement age
// are deliberately independent. Every call represents one radar measurement.
struct LevelFilter {
  enum class Result { NONE, ACCEPTED, PENDING, INVALID };
  Result result=Result::NONE;
  std::vector<float> window;
  std::vector<std::time_t> window_times;
  Sample last{}, candidate{}, delivery{};
  bool has_last=false, has_candidate=false, has_delivery=false;
  float mean=NAN;

  bool accept(const Sample &s, const Geometry &g, unsigned n, float tolerance) {
    if (!std::isfinite(g.litres(s.raw))) {
      has_candidate=false;
      result=Result::INVALID;
      return false;
    }
    if (has_last && tolerance>0 && std::abs(s.raw-last.raw)>tolerance) {
      if (!has_candidate || std::abs(s.raw-candidate.raw)>tolerance) {
        candidate=s;
        has_candidate=true;
        result=Result::PENDING;
        return false;
      }
      // Both out-of-band measurements agreed. Replace the old window,
      // not the historical points. An upward volume step is a delivery.
      if (s.raw<last.raw) {
        delivery=s;
        has_delivery=true;
      }
      window.clear();
      window_times.clear();
      window.push_back(candidate.raw);
      window_times.push_back(candidate.time);
    }
    // With rejection disabled retain the legacy delivery test.
    if (has_last && tolerance==0 && g.litres(s.raw)-g.litres(last.raw)>30) {
      delivery=s;
      has_delivery=true;
    }
    has_candidate=false;
    window.push_back(s.raw);
    window_times.push_back(s.time);
    while (window.size()>n) {
      window.erase(window.begin());
      window_times.erase(window_times.begin());
    }
    double sum=0;
    for (float v:window) sum+=v;
    mean=float(sum/window.size());
    last=s;
    has_last=true;
    result=Result::ACCEPTED;
    return true;
  }
};

struct Monitor {
  // Exact radar receipts, not hourly means. The filtered map contains
  // only accepted samples and is rebuilt from raw receipts on restore.
  std::map<int64_t, Sample> raw_history, history;
  std::vector<Sample> untimed;
  Geometry calibration{1000,333,1200,0};
  unsigned average_samples=4;
  float rejection_mm=100;
  LevelFilter filter;
  static constexpr size_t max_samples=512;
  static bool raw_valid(float v) {
    return std::isfinite(v) && v>0 && v<16382;
  }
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
    while (!raw_history.empty() && raw_history.begin()->second.time < now-8*86400)
      raw_history.erase(raw_history.begin());
    while (raw_history.size()>max_samples) raw_history.erase(raw_history.begin());
  }
  void insert(std::time_t stamp, float value, bool local, std::time_t now, uint64_t up=0) {
    if (stamp<1700000000 || stamp>now+300 || stamp<now-8*86400 || !raw_valid(value)) return;
    auto it=raw_history.find(stamp);
    if (it==raw_history.end() || local)
      raw_history[stamp]={stamp,value,local,up};
  }
  void rebuild() {
    filter=LevelFilter{};
    history.clear();
    for (const auto &kv:raw_history) {
      const auto &s=kv.second;
      if (filter.accept(s,calibration,average_samples,rejection_mm))
        history[kv.first]={s.time,filter.mean,s.local,s.up,
                           unsigned(filter.window.size()),filter.window_times.front()};
    }
    // An offline ESP32 can still filter using its monotonic clock.
    for (const auto &s:untimed) filter.accept(s,calibration,average_samples,rejection_mm);
  }
  void configure(const Geometry &g, unsigned samples, float tolerance) {
    samples=std::max(1u,std::min(24u,samples));
    tolerance=std::isfinite(tolerance) ? std::max(0.0f,std::min(1000.0f,tolerance)) : 100;
    if (g==calibration && average_samples==samples && rejection_mm==tolerance) return;
    calibration=g;
    average_samples=samples;
    rejection_mm=tolerance;
    rebuild();
  }
  float filtered_ullage() const {
    if (filter.has_last) return filter.mean;
    // A cached startup baseline can give a provisional level, never a
    // fresh accepted measurement, timestamp or consumption estimate.
    return !have_change && std::isfinite(calibration.litres(raw)) ? raw : NAN;
  }
  bool rejected() const {
    return have_change && (filter.result==LevelFilter::Result::PENDING ||
                           filter.result==LevelFilter::Result::INVALID);
  }
  const char *filter_status() const {
    if (!have_change) return "Awaiting fresh measurement";
    switch (filter.result) {
      case LevelFilter::Result::ACCEPTED: return "Accepted";
      case LevelFilter::Result::PENDING: return "Awaiting confirmation";
      case LevelFilter::Result::INVALID: return "Outside tank geometry";
      default: return "No accepted measurement";
    }
  }
  std::time_t accepted_time() const { return filter.has_last ? filter.last.time : 0; }
  float accepted_age(uint64_t up=uptime_seconds()) const {
    if (!have_change || !filter.has_last || up<detected_uptime) return NAN;
    if (measured>0 && filter.last.time>0 && measured>=filter.last.time)
      return float(elapsed_age(up)+uint64_t(measured-filter.last.time));
    if (filter.last.local && up>=filter.last.up) return float(up-filter.last.up);
    return NAN;
  }
  bool data_stale(uint64_t up=uptime_seconds()) const {
    const float age=accepted_age(up);
    return stale(up) || !std::isfinite(age) || age>6*3600;
  }
  // Reset age on a new accepted measurement (timestamp or ullage changes),
  // never on an identical advertisement or merely reconnecting to HA.
  void ingest_advertisement(float v, bool fresh, std::time_t now,
                            uint64_t up=uptime_seconds()) {
    if (!raw_valid(v)) return;
    if (fresh && now>=1700000000) sync_wall_time(now,up);
    raw=v;
    // A first frame is a baseline, not evidence of a fresh radar measurement.
    if (!fresh) return;
    have_change=true;
    pending.valid=false;
    restored_age_seconds=0;
    detected_uptime=up;
    measured=now>=1700000000 ? now : 0;
    if (measured) {
      insert(measured,v,true,now,up);
      trim(now);
    } else {
      untimed.push_back({0,v,true,up});
      while (untimed.size()>max_samples) untimed.erase(untimed.begin());
    }
    rebuild();
  }
  // The component calls this for every accepted advertisement, including its
  // first cached baseline. Keep the marker paired with the valid ullage.
  void ingest_radar(float v, bool fresh, uint32_t marker, std::time_t now,
                    uint64_t up=uptime_seconds()) {
    if (!raw_valid(v)) return;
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
        !raw_valid(raw)) return "--";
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
    const auto now=pending.ha_now+std::time_t(elapsed);
    insert(measured,raw,true,now,up);
    trim(now);
    rebuild();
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
        marker>UINT32_MAX || ullage==0 || ullage>=16382 ||
        received<1700000000ULL || received>uint64_t(ha_now) ||
        uint64_t(ha_now)-received>8*86400) return false;
    pending={true,uint32_t(marker),uint32_t(ullage),std::time_t(received),ha_now,up};
    return apply_pending_reference(up);
  }
  void sync_wall_time(std::time_t now, uint64_t up=uptime_seconds()) {
    // Give all offline observations real receipt times, not just the latest.
    if (now<1700000000) return;
    bool changed=false;
    for (const auto &s:untimed) {
      if (up>=s.up) insert(now-std::time_t(up-s.up),s.raw,true,now,s.up);
      changed=true;
    }
    untimed.clear();
    if (have_change && !measured && up>=detected_uptime) {
      measured=now-std::time_t(up-detected_uptime);
      insert(measured,raw,true,now,detected_uptime);
      changed=true;
    }
    if (changed) { trim(now); rebuild(); }
  }
  void import_history(const std::vector<int32_t>& stamps, const std::vector<float>& values, std::time_t now) {
    if (now<1700000000 || stamps.size()!=values.size()) return;
    for (size_t i=0;i<stamps.size();++i) insert(stamps[i],values[i],false,now);
    trim(now);
    rebuild();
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
  // Compact summary footer: e.g. 0:33 ago. Other pages retain age_label().
  std::string age_duration_label(uint64_t up=uptime_seconds()) const {
    if(!have_change || up<detected_uptime) return "--";
    const uint64_t minutes=elapsed_age(up)/60;
    char buf[32];
    std::snprintf(buf,sizeof(buf),"%llu:%02llu ago",
        (unsigned long long)(minutes/60), (unsigned long long)(minutes%60));
    return buf;
  }
  float level(const Geometry& g) const { return g.litres(filtered_ullage()); }
  float percent(const Geometry& g) const { return g.percent(filtered_ullage()); }
  // Net change of two filtered endpoints, never the sum of noisy losses.
  float local_usage(const Geometry& g, std::time_t now, uint64_t up=uptime_seconds()) const {
    const float current=level(g);
    const auto end=accepted_time();
    if (data_stale(up) || end<=0 || now<1700000000 || !std::isfinite(current)) return NAN;
    const std::time_t target=end-86400;
    if (filter.has_delivery && (filter.delivery.time<=0 || filter.delivery.time>target)) return NAN;
    const Sample* base=nullptr;
    double best=7201;
    for (const auto& kv:history) {
      const auto& s=kv.second;
      double delta=std::abs(std::difftime(s.time,target));
      if (delta<best && std::isfinite(g.litres(s.raw))) {best=delta; base=&s;}
    }
    if (!base || best>5400 || (filter.has_delivery && base->time<filter.delivery.time)) return NAN;
    const double elapsed=std::difftime(end,base->time);
    if (elapsed<=0) return NAN;
    return float(std::max(0.0, (g.litres(base->raw)-current)*86400.0/elapsed));
  }
  bool has_override(uint64_t up) const { return up<override_until; }
  // Estimate a daily rate over the longest complete interval (up to a week).
  // Both endpoints use the configured, fully populated moving average.
  // Interpolate only between nearby accepted points; never extrapolate.
  // A confirmed delivery requires a wholly new post-delivery averaging window.
  DailyUsage daily_forecast(const Geometry& g, std::time_t now,
                            uint64_t up=uptime_seconds()) const {
    if (data_stale(up) || !std::isfinite(level(g))) return {};
    if (has_override(up) && std::isfinite(override_usage) && override_usage>=0)
      return {override_usage,0};
    const auto end=accepted_time();
    if (end<=0 || now<1700000000) return {};
    const auto eligible=[&](const Sample& s) {
      return s.window_count>=average_samples && s.window_start>0 &&
             std::isfinite(g.litres(s.raw)) &&
             (!filter.has_delivery ||
              (filter.delivery.time>0 && s.window_start>=filter.delivery.time));
    };
    const auto last=history.find(end);
    if (last==history.end() || !eligible(last->second)) return {};
    const float current=g.litres(last->second.raw);
    for (unsigned n=7; n>0; --n) {
      const auto target=end-std::time_t(n)*86400;
      const auto hi=history.lower_bound(target);
      if (hi==history.end() || !eligible(hi->second)) continue;
      double base;
      if (hi->first==target) base=g.litres(hi->second.raw);
      else {
        if (hi==history.begin()) continue;
        auto lo=hi; --lo;
        if (!eligible(lo->second) || target-lo->first>5400 ||
            hi->first-target>5400) continue;
        const double f=double(target-lo->first)/double(hi->first-lo->first);
        const double low=g.litres(lo->second.raw), high=g.litres(hi->second.raw);
        base=low+(high-low)*f;
      }
      return {float(std::max(0.0,(base-current)/n)),n};
    }
    return {};
  }
  float usage(const Geometry& g, std::time_t now, uint64_t up=uptime_seconds()) const {
    return daily_forecast(g,now,up).rate;
  }
  float days(const Geometry& g, float alert, std::time_t now, uint64_t up=uptime_seconds()) const {
    float amount=level(g);
    if (!std::isfinite(amount) || data_stale(up)) return NAN;
    float reserve=g.level_capacity()*alert/100.0f;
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
