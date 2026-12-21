#include "../components/magnus_hawki/advertisement.h"
#include <cassert>
using namespace esphome::magnus_hawki;
int main() {
  Advertisement a{};
  const uint8_t sample[]{0x33,0x06,0xF2,0xAE,0xF6,0x2F,0x70,0x90,0x02,0x13};
  assert(decode(sample,10,a));
  assert(a.timestamp==1794056291 && a.distance==767 && a.battery==82 && a.firmware==19);
  assert(a.temperature==14 && a.valid_distance() && a.valid_battery());
  const uint8_t cold[]{0xE3,0x7C,0x3F,0x35,0x0E,0x24,0xB0,0x6F,0x02,0x13};
  assert(decode(cold,10,a) && a.temperature==2);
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
  ReadingOrder o;
  assert(o.observe(1000,5,bound)==Order::BASELINE);
  assert(o.observe(1000,100,bound)==Order::DUPLICATE);
  assert(o.observe(2000,101,bound)==Order::NEWER && bound==2);
  assert(o.observe(1000,200,bound)==Order::OLDER);
  assert(o.observe(3000,3701,bound)==Order::NEWER && bound==3601);
  ReadingOrder wrap;
  assert(wrap.observe(0xFFFFFFFE,0,bound)==Order::BASELINE);
  assert(wrap.observe(1,1,bound)==Order::NEWER);
}
