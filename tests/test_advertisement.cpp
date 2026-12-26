#include "../components/magnus_hawki/advertisement.h"
#include <cassert>
using namespace esphome::magnus_hawki;
int main() {
  Advertisement a{};
  const uint8_t sample[]{0x33,0x06,0xF2,0xAE,0xF6,0x2F,0x70,0x90,0x02,0x13};
  assert(decode(sample,10,a));
  assert(a.timestamp==1794056291 && a.distance==767 && a.battery==82 && a.firmware==19);
  assert(a.temperature==7 && a.valid_distance() && a.valid_battery());
  const uint8_t cold[]{0xE3,0x7C,0x3F,0x35,0x0E,0x24,0xB0,0x6F,0x02,0x13};
  assert(decode(cold,10,a) && a.temperature==-5);
  const uint8_t today[]{0x43,0xDC,0xFB,0xB2,0x56,0x14,0x70,0xA0,0x02,0x13};
  assert(decode(today,10,a) && a.temperature==7 && a.distance==325 && a.battery==84);
  const uint8_t zero[]{0x33,0x06,0xF2,0xAE,0xF6,0x2F,0x00,0x90,0x02,0x13};
  assert(decode(zero,10,a) && a.temperature==0);
  const uint8_t missing[]{0x23,0xA9,0xDA,0x98,0xE6,0xFF,0x63,0xE0,0x02,0x13};
  assert(decode(missing,10,a) && a.distance==16382 && !a.valid_distance() && a.battery==92);
  assert(!decode(sample,9,a));
  uint8_t invalid[10];
  for (size_t i=0;i<10;++i) invalid[i]=sample[i];
  invalid[0] &= 0xF0;
  assert(!decode(invalid,10,a));
  a.distance=0;
  assert(!a.valid_distance());
  a.distance=16383;
  assert(!a.valid_distance());
  a.battery=101;
  assert(!a.valid_battery());
  uint32_t bound;
  auto measure = [](uint32_t time, uint16_t ullage) {
    return Advertisement{time, ullage, 88, 29, 19};
  };
  ReadingOrder o;
  assert(o.observe(measure(1000,390),5,bound)==Order::BASELINE);
  assert(o.observe(measure(1000,390),100,bound)==Order::DUPLICATE);
  // Greg's observed failure: new ullage, exactly the same device timestamp.
  assert(o.observe(measure(1000,605),101,bound)==Order::DISTANCE_CHANGED && bound==2);
  assert(o.distance==605 && o.marker==1000);
  assert(o.observe(measure(1000,605),102,bound)==Order::DUPLICATE);
  // Even unchanged ullage is a new radar reading when timestamp advances.
  assert(o.observe(measure(2000,605),103,bound)==Order::NEWER && bound==2);
  assert(o.observe(measure(1000,390),200,bound)==Order::BACKWARD_PENDING);
  assert(o.distance==605 && o.marker==2000);
  assert(o.observe(measure(3000,16382),300,bound)==Order::INVALID);
  assert(o.marker==2000 && o.distance==605);
  assert(o.observe(measure(3000,605),3701,bound)==Order::NEWER && bound==3599);
  assert(accepted(Order::BASELINE) && !fresh(Order::BASELINE));
  assert(accepted(Order::DISTANCE_CHANGED) && fresh(Order::DISTANCE_CHANGED));
  assert(accepted(Order::NEWER) && fresh(Order::NEWER));
  assert(!accepted(Order::INVALID) && !accepted(Order::BACKWARD_PENDING) && !accepted(Order::DUPLICATE));
  assert(accepted(Order::BACKWARD_CONFIRMED) && fresh(Order::BACKWARD_CONFIRMED));
  assert(!fresh(Order::BACKWARD_PENDING));
  // Replay Greg's real observed backward jump (decoded from actual adverts).
  const uint8_t before[]{0xB3,0x74,0x93,0x18,0x16,0x31,0x60,0xC1,0x02,0x13};
  const uint8_t after[]{0x83,0x95,0x43,0x8B,0xE0,0x1F,0x60,0xC9,0x02,0x13};
  Advertisement prev{}, next{};
  assert(decode(before,10,prev) && prev.timestamp==1636382539 && prev.distance==785);
  assert(decode(after,10,next) && next.timestamp==146028888 && next.distance==510);
  ReadingOrder backwards;
  assert(backwards.observe(prev,1,bound)==Order::BASELINE);
  assert(backwards.observe(next,11,bound)==Order::BACKWARD_PENDING);
  assert(backwards.marker==prev.timestamp && backwards.distance==prev.distance && bound==0);
  // A repeat of the currently accepted pair cancels the pending candidate.
  assert(backwards.observe(prev,21,bound)==Order::DUPLICATE);
  assert(backwards.observe(next,31,bound)==Order::BACKWARD_PENDING);
  // An invalid or different measurement cannot confirm the candidate.
  assert(backwards.observe(measure(next.timestamp,0),41,bound)==Order::INVALID);
  assert(backwards.observe(next,51,bound)==Order::BACKWARD_PENDING);
  assert(backwards.observe(measure(next.timestamp,511),61,bound)==Order::BACKWARD_PENDING);
  assert(backwards.observe(next,71,bound)==Order::BACKWARD_PENDING);
  assert(backwards.observe(next,81,bound)==Order::BACKWARD_CONFIRMED && bound==61);
  assert(backwards.marker==next.timestamp && backwards.distance==510);
  assert(backwards.observe(next,91,bound)==Order::DUPLICATE && bound==0);
  // A backwards marker alone also constitutes a change after confirmation.
  assert(backwards.observe(measure(next.timestamp-1,510),101,bound)==Order::BACKWARD_PENDING);
  assert(backwards.observe(measure(next.timestamp-1,510),111,bound)==Order::BACKWARD_CONFIRMED);
  assert(backwards.observe(measure(next.timestamp+3600,510),121,bound)==Order::NEWER);
  ReadingOrder invalid_first;
  assert(invalid_first.observe(measure(1000,0),1,bound)==Order::INVALID);
  assert(!invalid_first.seen);
  assert(invalid_first.observe(measure(1000,605),2,bound)==Order::BASELINE);
  assert(invalid_first.observe(measure(1000,16383),3,bound)==Order::INVALID);
  assert(invalid_first.observe(measure(1000,605),4,bound)==Order::DUPLICATE);
  ReadingOrder wrap;
  assert(wrap.observe(measure(0xFFFFFFFE,600),0,bound)==Order::BASELINE);
  assert(wrap.observe(measure(1,600),1,bound)==Order::NEWER);
}
