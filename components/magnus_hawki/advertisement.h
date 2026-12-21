#pragma once
#include <cstdint>
#include <cstddef>

namespace esphome::magnus_hawki {

// Format reverse-engineered by Huckcity (PR #2, denislooby/esphome-magnus-hawki).
// Temperature interpretation by njc-paul in that PR's discussion.
struct Advertisement {
  uint32_t timestamp;
  uint16_t distance;
  uint8_t battery;
  int8_t temperature;
  uint8_t firmware;
  bool valid_distance() const { return distance > 0 && distance < 16382; }
  bool valid_battery() const { return battery <= 100; }
};

inline bool decode(const uint8_t *b, size_t len, Advertisement &out) {
  if (len != 10 || (b[0] & 0x0F) != 3) return false;
  out.timestamp = (b[0] >> 4) | (uint32_t(b[1]) << 4) | (uint32_t(b[2]) << 12) |
                  (uint32_t(b[3]) << 20) | (uint32_t(b[4] & 0x0F) << 28);
  out.distance = (b[4] >> 4) | (uint16_t(b[5]) << 4) | (uint16_t(b[6] & 3) << 12);
  out.battery = (b[7] >> 3) | ((b[8] & 3) << 5);
  const int raw = ((b[7] & 7) << 4) | (b[6] >> 4);
  out.temperature = (raw >= 64 ? raw - 128 : raw) + 7;
  out.firmware = b[9];
  return true;
}

enum class Order { BASELINE, DUPLICATE, NEWER, DISTANCE_CHANGED, OLDER, INVALID };

inline bool accepted(Order order) {
  return order == Order::BASELINE || order == Order::NEWER || order == Order::DISTANCE_CHANGED;
}

inline bool fresh(Order order) {
  return order == Order::NEWER || order == Order::DISTANCE_CHANGED;
}

inline const char *order_reason(Order order) {
  switch (order) {
    case Order::BASELINE: return "accepted: initial baseline";
    case Order::NEWER: return "accepted: newer timestamp";
    case Order::DISTANCE_CHANGED: return "accepted: ullage changed, same timestamp";
    case Order::DUPLICATE: return "ignored: identical timestamp and ullage";
    case Order::OLDER: return "rejected: older timestamp";
    case Order::INVALID: return "rejected: invalid/no-target ullage";
  }
  return "unknown";
}

struct ReadingOrder {
  bool seen{false};
  uint32_t marker{0};
  uint16_t distance{0};
  uint64_t last_seen{0};

  Order observe(const Advertisement &adv, uint64_t now, uint32_t &age_bound) {
    age_bound = 0;
    // An invalid/no-target packet must not hide a later valid reading or
    // advance the accepted measurement marker.
    if (!adv.valid_distance()) return Order::INVALID;
    if (!seen) {
      seen = true;
      marker = adv.timestamp;
      distance = adv.distance;
      last_seen = now;
      return Order::BASELINE;
    }
    const uint32_t delta = adv.timestamp - marker;
    if (delta == 0 && adv.distance == distance) {
      last_seen = now;
      return Order::DUPLICATE;
    }
    // Preserve the protection against out-of-order packets, including
    // 32-bit wraparound. A stuck clock is handled by the distance fallback.
    if (delta >= 0x80000000UL) return Order::OLDER;
    const uint64_t gap = now >= last_seen ? now - last_seen : UINT32_MAX;
    age_bound = gap >= UINT32_MAX ? UINT32_MAX : uint32_t(gap) + 1;
    marker = adv.timestamp;
    distance = adv.distance;
    last_seen = now;
    return delta == 0 ? Order::DISTANCE_CHANGED : Order::NEWER;
  }
};

}  // namespace esphome::magnus_hawki
