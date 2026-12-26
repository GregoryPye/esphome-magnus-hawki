#pragma once
#include <cstdint>
#include <cstddef>

namespace esphome::magnus_hawki {

// Format reverse-engineered by Huckcity (PR #2, denislooby/esphome-magnus-hawki).
// Signed temperature field identified by njc-paul in that PR discussion.
// Report the uncorrected value; the suggested +7 C offset did not match Kat's observations.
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
  out.temperature = raw >= 64 ? raw - 128 : raw;
  out.firmware = b[9];
  return true;
}

enum class Order { BASELINE, DUPLICATE, NEWER, DISTANCE_CHANGED, BACKWARD_PENDING, BACKWARD_CONFIRMED, INVALID };

inline bool accepted(Order order) {
  return order == Order::BASELINE || order == Order::NEWER || order == Order::DISTANCE_CHANGED ||
         order == Order::BACKWARD_CONFIRMED;
}

inline bool fresh(Order order) {
  return order == Order::NEWER || order == Order::DISTANCE_CHANGED ||
         order == Order::BACKWARD_CONFIRMED;
}

inline const char *order_reason(Order order) {
  switch (order) {
    case Order::BASELINE: return "accepted: initial baseline";
    case Order::NEWER: return "accepted: newer timestamp";
    case Order::DISTANCE_CHANGED: return "accepted: ullage changed, same timestamp";
    case Order::DUPLICATE: return "ignored: identical timestamp and ullage";
    case Order::BACKWARD_PENDING: return "waiting: backwards timestamp (confirm next matching advert)";
    case Order::BACKWARD_CONFIRMED: return "accepted: backwards timestamp confirmed";
    case Order::INVALID: return "rejected: invalid/no-target ullage";
  }
  return "unknown";
}

struct ReadingOrder {
  bool seen{false};
  uint32_t marker{0};
  uint16_t distance{0};
  uint64_t last_seen{0};
  bool backward_pending{false};
  uint32_t backward_marker{0};
  uint16_t backward_distance{0};

  Order observe(const Advertisement &adv, uint64_t now, uint32_t &age_bound) {
    age_bound = 0;
    // An invalid/no-target packet must not hide a later valid reading or
    // advance the accepted measurement marker.
    if (!adv.valid_distance()) {
      backward_pending = false;
      return Order::INVALID;
    }
    if (!seen) {
      seen = true;
      marker = adv.timestamp;
      distance = adv.distance;
      last_seen = now;
      return Order::BASELINE;
    }
    const uint32_t delta = adv.timestamp - marker;
    if (delta == 0 && adv.distance == distance) {
      backward_pending = false;
      last_seen = now;
      return Order::DUPLICATE;
    }
    // The decoded marker is not necessarily a monotonic clock. Confirm
    // backwards changes with two consecutive matching valid measurement
    // payloads before rebasing. A normal 32-bit wrap remains a forward change.
    const bool backward = delta >= 0x80000000UL;
    if (backward &&
        (!backward_pending || backward_marker != adv.timestamp ||
         backward_distance != adv.distance)) {
      backward_pending = true;
      backward_marker = adv.timestamp;
      backward_distance = adv.distance;
      return Order::BACKWARD_PENDING;
    }
    backward_pending = false;
    const uint64_t gap = now >= last_seen ? now - last_seen : UINT32_MAX;
    age_bound = gap >= UINT32_MAX ? UINT32_MAX : uint32_t(gap) + 1;
    marker = adv.timestamp;
    distance = adv.distance;
    last_seen = now;
    if (backward) return Order::BACKWARD_CONFIRMED;
    return delta == 0 ? Order::DISTANCE_CHANGED : Order::NEWER;
  }
};

}  // namespace esphome::magnus_hawki
