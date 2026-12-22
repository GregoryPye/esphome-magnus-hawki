#include "../components/oil_monitor_support/oil_monitor.h"
#include <cassert>
#include <cmath>
using namespace oil_monitor;
static bool near(float a,float b) {return std::abs(a-b)<0.001f;}
int main() {
  constexpr std::time_t t=1800000000;
  const Geometry g{1000,333,1200,0};
  auto record=[&](Monitor& m,float raw,unsigned hour) {
    m.ingest_radar(raw,true,1000+3600*hour,t+3600*hour,3600*hour);
  };
  Monitor m;
  record(m,475,0); record(m,465,1); record(m,475,2); record(m,415,3);
  assert(near(m.filtered_ullage(),457.5));
  const auto before=m.filtered_ullage();
  record(m,1385,4);
  assert(m.raw==1385 && m.rejected() && m.filter.result==LevelFilter::Result::INVALID);
  assert(m.filtered_ullage()==before && m.accepted_time()==t+3*3600);
  assert(m.measured==t+4*3600 && m.age_hours(4*3600)==0);
  assert(m.raw_history.size()==5 && m.history.size()==4);
  assert(m.measurement_reference()=="15400:1385:"+std::to_string(t+4*3600));
  record(m,475,5);
  assert(!m.rejected() && near(m.filtered_ullage(),457.5));
  Monitor fill;
  record(fill,750,0); record(fill,755,1); record(fill,760,2); record(fill,765,3);
  assert(near(fill.filtered_ullage(),757.5));
  record(fill,250,4);
  assert(fill.rejected() && near(fill.filtered_ullage(),757.5));
  // Repeated BLE advertisements are not passed as fresh.
  fill.ingest_radar(250,false,1000+4*3600,t+4*3600+10,4*3600+10);
  assert(fill.rejected() && fill.filter.window.size()==4);
  record(fill,255,5);
  assert(!fill.rejected() && near(fill.filtered_ullage(),252.5));
  assert(fill.filter.has_delivery && fill.filter.delivery.time==t+5*3600);
  assert(fill.history.size()==5 && fill.raw_history.size()==6);
  record(fill,260,6); assert(near(fill.filtered_ullage(),255));
  record(fill,265,7); assert(near(fill.filtered_ullage(),257.5));
  record(fill,270,8); assert(near(fill.filtered_ullage(),262.5));
  // In-range isolated spike, then normal reading. Two dissimilar outliers
  // are not a confirmation; invalid sample interrupts a pending candidate.
  Monitor spike;
  record(spike,450,0); record(spike,750,1); record(spike,900,2);
  assert(spike.rejected() && spike.filtered_ullage()==450);
  record(spike,1385,3); record(spike,900,4);
  assert(spike.rejected() && spike.filtered_ullage()==450);
  record(spike,455,5);
  assert(near(spike.filtered_ullage(),452.5) && !spike.rejected());
  // Threshold alone disabled: N=1 gives original valid raw performance.
  spike.configure(g,1,0);
  assert(spike.filtered_ullage()==455 && spike.history.size()==5);
  spike.configure(g,1,100);
  assert(spike.filtered_ullage()==455 && spike.history.size()==2);
  // Restore raw history including invalid and pending samples, preserving age.
  Monitor source;
  record(source,750,0); record(source,755,1); record(source,1385,2); record(source,250,3);
  const auto ref=source.measurement_reference();
  const std::vector<int32_t> stamps{int32_t(t),int32_t(t+3600),int32_t(t+7200),int32_t(t+10800)};
  const std::vector<float> values{750,755,1385,250};
  Monitor restarted;
  restarted.ingest_radar(250,false,11800,0,1);
  assert(restarted.restore_state(stamps,values,ref,t+10810,2));
  assert(restarted.measured==t+10800 && restarted.accepted_time()==t+3600);
  assert(near(restarted.filtered_ullage(),752.5) && restarted.rejected());
  assert(restarted.raw_history.size()==4 && restarted.history.size()==2);
  assert(near(restarted.accepted_age(2),7210));
  restarted.ingest_radar(255,true,15400,t+14400,3592);
  assert(near(restarted.filtered_ullage(),252.5) && restarted.filter.has_delivery);
  assert(restarted.accepted_time()==t+14400 && !restarted.rejected());
  Monitor early;
  assert(!early.restore_state(stamps,values,ref,t+10810,2));
  early.ingest_radar(250,false,11800,0,12);
  assert(early.have_change && near(early.filtered_ullage(),752.5) && early.rejected());
  // A current local receipt before restore cannot be replaced by old HA data.
  Monitor newer;
  newer.ingest_radar(255,true,15400,t+14400,100);
  assert(!newer.restore_state(stamps,values,ref,t+14410,110));
  assert(near(newer.filtered_ullage(),252.5) && newer.measured==t+14400);
  // No RTC / network: filtering and quality-age operate on monotonic time.
  Monitor offline;
  offline.ingest_radar(450,true,1,0,10);
  offline.ingest_radar(460,true,2,0,3610);
  offline.ingest_radar(1385,true,3,0,7210);
  assert(near(offline.filtered_ullage(),455) && near(offline.accepted_age(7210),3600));
  offline.sync_wall_time(t+7200,7210);
  assert(offline.raw_history.size()==3 && offline.history.size()==2);
  assert(offline.accepted_time()==t+3600 && offline.measured==t+7200);
  assert(near(offline.accepted_age(7210),3600));
  // A string of rejected samples must not hide a stale filtered level.
  for(unsigned h=3;h<=9;++h) record(offline,1385,h);
  assert(!offline.stale(9*3600) && offline.data_stale(9*3600));
  // Filtered endpoint consumption over 24h and detection of a fill.
  Monitor usage;
  for(unsigned h=0;h<=30;++h) record(usage,400+float(h),h);
  float expected=g.litres(404.5f)-g.litres(428.5f);
  assert(near(usage.usage(g,t+30*3600,30*3600),expected));
  record(usage,200,31); record(usage,205,32);
  assert(std::isnan(usage.usage(g,t+32*3600,32*3600)));
  for(unsigned h=33;h<=56;++h) record(usage,205+float(h-32),h);
  assert(std::isfinite(usage.usage(g,t+56*3600,56*3600)));
  // Near empty tolerance retained. Physically valid but large drop: wait
  // one independent measurement, no early warning calculation.
  Monitor empty;
  record(empty,450,0); record(empty,1050,1);
  assert(empty.level(g)>0 && empty.rejected());
  record(empty,1060,2);
  assert(empty.level(g)==0 && empty.days(g,10,t+7200,7200)==0);
}
