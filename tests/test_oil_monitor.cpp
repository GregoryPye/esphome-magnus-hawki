#include "../components/oil_monitor_support/oil_monitor.h"
#include <cassert>
using namespace oil_monitor;
int main() {
  Monitor m;
  Geometry g{1000,333,1200,0};
  const std::time_t base=1800000000;
  m.ingest_advertisement(400,false,0,base,10);
  assert(m.stale(10) && m.raw==400);
  m.ingest_advertisement(400,true,2,base+3600,3610);
  assert(!m.stale(3610) && m.age_label(3610)=="Last read 00:01 ago");
  assert(m.age_hours(3610)>0 && m.age_hours(3610)<0.001f);
  assert(m.stale(3610+6*3600));
  m.ingest_advertisement(0,true,2,base+7200,7210);
  assert(m.raw==400);
  m.ingest_advertisement(410,true,8*3600,base+9*3600,32410);
  assert(m.stale(32410));
  m.ingest_advertisement(420,true,2,base+10*3600,36010);
  assert(!m.stale(36010));
  assert(std::isfinite(m.level(g)));
  assert(m.history.size()==3);
  Monitor no_clock;
  no_clock.ingest_advertisement(400,true,2,0,50);
  no_clock.sync_wall_time(base,60);
  assert(no_clock.measured==base-10 && no_clock.history.size()==1);
}
