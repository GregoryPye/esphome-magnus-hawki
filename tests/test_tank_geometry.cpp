#include "../components/oil_monitor_support/oil_monitor.h"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace oil_monitor;
static bool near(double a,double b,double tol=0.002) { return std::abs(a-b)<tol; }
int main() {
  // Existing four-argument geometry remains the legacy calculation.
  const Geometry legacy{740,470,1250,10};
  const double base=1250/(270+470*std::acos(-1.0)/4);
  for (int h=0; h<=740; ++h) {
    double v=base*h;
    if (h>270) {
      const double t=(h-270)/470.0;
      v=base*(270+235*(std::asin(t)+t*std::sqrt(1-t*t)));
    }
    assert(near(legacy.litres(750-h),v));
  }
  const Geometry g{740,470,1330,10,200,123,90,98};
  assert(g.valid());
  assert(near(g.litres(10),1330));
  assert(near(g.litres(750),0));
  assert(near(g.litres(800),0));
  assert(std::isnan(g.litres(900)));
  assert(std::isnan(g.litres(0)));
  assert(near(g.litres(325),910.52835));
  assert(near(g.litres(330),901.38585));
  assert(near(g.percent(325),100*g.litres(325)/1330));
  // The three areas are continuous in volume across boundaries,
  // with distinct local slopes. Raw measurement includes +10 offset.
  const double area=1330/g.volume_weight(740);
  assert(near(g.litres(680),area*70*.95));
  assert(near(g.litres(480)-g.litres(680),area*200*1.23));
  assert(near(g.litres(650)-g.litres(655),area*5*1.23));
  float prev=0;
  for (int raw=750;raw>=10;--raw) {
    float v=g.litres(raw);
    assert(v>=prev && v>=0 && v<=1330);
    prev=v;
  }
  auto invalid=g; invalid.band_height=271; assert(!invalid.valid());
  assert(std::isnan(invalid.litres(325)));
  invalid=g; invalid.roof_area_percent=NAN; assert(!invalid.valid());
  // Each shape parameter triggers configuration/recalculation. A 12-sample
  // setting and raw history survive the geometry change.
  Monitor m;
  m.configure(legacy,12,100);
  const std::time_t start=1800000000;
  for (unsigned i=0;i<12;++i)
    m.ingest_radar(310+i,true,100+i,start+i*3600,i*3600);
  const auto raw_count=m.raw_history.size();
  const float mean=m.filtered_ullage();
  m.configure(g,12,100);
  assert(m.average_samples==12 && m.rejection_mm==100);
  assert(m.raw_history.size()==raw_count && near(m.filtered_ullage(),mean));
  assert(near(m.level(m.calibration),g.litres(mean)));
  for (int i=0;i<4;++i) {
    auto altered=g;
    if(i==0) altered.band_height=199;
    if(i==1) altered.band_area_percent=124;
    if(i==2) altered.lower_area_percent=91;
    if(i==3) altered.roof_area_percent=99;
    m.configure(altered,12,100);
    assert(m.calibration==altered);
    assert(near(m.level(m.calibration),altered.litres(mean)));
  }
  std::cout<<"Kat geometry: "<<g.litres(325)<<" L at 325 mm raw ullage. Tests passed.\n";
}
