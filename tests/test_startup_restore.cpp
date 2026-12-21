#include "../components/oil_monitor_support/oil_monitor.h"
#include <cassert>
using namespace oil_monitor;
int main() {
  constexpr uint32_t marker=1636382539;
  constexpr std::time_t now=1800000000;
  constexpr std::time_t received=now-3600;
  std::string ref=std::to_string(marker)+":605:"+std::to_string(received);
  const std::vector<int32_t> stamps{int32_t(received-86400)};
  const std::vector<float> ullages{590};
  Geometry g{1000,333,1200,0};
  Monitor m;
  m.ingest_radar(605,false,marker,0,12);
  assert(m.stale(12) && m.measurement_reference()=="--");
  assert(m.restore_state(stamps,ullages,ref,now,20));
  assert(m.measured==received && m.age_label(20)=="Last read 01:00 ago");
  assert(m.age_label(80)=="Last read 01:01 ago");
  assert(m.wall_now(0,80)==now+60);
  assert(m.measurement_reference()==ref);
  assert(m.history.size()==2);
  assert(m.usage(g,m.wall_now(0,20),20)>0);
  assert(m.days(g,10,m.wall_now(0,20),20)>0);
  assert(!m.stale(20+5*3600) && m.stale(21+5*3600));
  // An identical marker but new ullage is a genuinely new local measurement.
  m.ingest_radar(610,true,marker,now+120,140);
  assert(m.age_label(140)=="Last read 00:00 ago");
  assert(!m.restore_state(stamps,ullages,ref,now+120,140));
  assert(m.raw==610 && m.measured==now+120);
  Monitor different;
  different.ingest_radar(785,false,marker,0,20);
  assert(!different.restore_state(stamps,ullages,ref,now,21));
  assert(different.stale(21) && different.raw==785 && different.history.size()==1);
  Monitor wrong_marker;
  wrong_marker.ingest_radar(605,false,marker+3600,now,20);
  assert(!wrong_marker.restore_state(stamps,ullages,ref,now,21));
  assert(wrong_marker.stale(21));
  // HA sends history before the BLE baseline arrives.
  Monitor pending;
  assert(!pending.restore_state(stamps,ullages,ref,now,20));
  assert(pending.pending.valid && pending.history.size()==1);
  assert(pending.measurement_reference()=="--");
  pending.ingest_radar(605,false,marker,0,80);
  assert(pending.age_label(80)=="Last read 01:01 ago" && pending.measurement_reference()==ref);
  Monitor pending_mismatch;
  pending_mismatch.restore_state(stamps,ullages,ref,now,20);
  pending_mismatch.ingest_radar(785,false,marker,0,80);
  assert(!pending_mismatch.pending.valid && pending_mismatch.stale(80));
  // Local observation happened before time sync, so HA must timestamp it,
  // not replace it with an earlier saved reference.
  Monitor fresh;
  fresh.ingest_radar(610,true,marker,0,10);
  fresh.restore_state(stamps,ullages,ref,now,20);
  assert(fresh.measured==now-10 && fresh.raw==610 && fresh.age_label(20)=="Last read 00:00 ago");
  // Reject malformed, future and over-age references.
  Monitor invalid;
  invalid.ingest_radar(605,false,marker,now,10);
  assert(!invalid.restore_reference("invalid",now,10));
  assert(!invalid.restore_reference(std::to_string(marker)+":605:"+std::to_string(now+100),now,10));
  assert(!invalid.restore_reference(std::to_string(marker)+":605:"+std::to_string(now-9*86400),now,10));
  assert(invalid.stale(10));
  Monitor stale;
  stale.ingest_radar(605,false,marker,now,10);
  const auto old=std::to_string(marker)+":605:"+std::to_string(now-7*3600);
  assert(stale.restore_reference(old,now,10) && stale.stale(10));
  assert(stale.age_label(10)=="Last read 07:00 ago");
}
