#include "lidar_elevation/grid.hpp"
#include <cassert>
#include <iostream>
using namespace lidar_elevation;
int main() {
  Config c;c.length=4;c.resolution=1;c.window=2;
  // At present-day epoch times, the strict source window excludes the boundary
  // but retains a point acquired one nanosecond later.
  {
    Config cfg; cfg.length=4; cfg.resolution=1; cfg.window=1.0;
    Grid timed(cfg);
    const int64_t first=1796888000000000000LL;
    const int64_t end=first+1000000000;
    timed.add(first*1e-9,{0,0,1},{{.5f,.5f,.2f}},1.f,first);
    timed.add((first+1)*1e-9,{0,0,1},{{1.5f,.5f,.2f}},1.f,first+1);
    auto result=timed.snapshot(end*1e-9,0,0,end);
    assert(!result.cells[10].valid && result.cells[11].valid);
    timed.reset();
    result=timed.snapshot(first*1e-9,0,0,first);
    assert(!result.cells[11].valid);
  }
  // A sub-cell movement changes disk membership without changing the grid center.
  // Compact both buffers, then move the lattice and verify eviction is permanent.
  {
    Grid moving(c);
    moving.add(1,{0,0,1},{{-.5f,.5f,.1f},{.5f,.5f,.2f},{2.5f,.5f,.3f}});
    const DiskWindow wide{0,0,4}, narrow{.4,.5,.6};
    auto first=moving.snapshot(1,0,0,std::nullopt,&wide);
    assert(first.cells[9].valid && first.cells[10].valid);
    auto shifted=moving.snapshot(1.1,1,0,std::nullopt,&wide);
    assert(shifted.cells[11].valid && shifted.cells[11].height>.29f);
    moving.snapshot(1.2,0,0,std::nullopt,&wide);
    auto cropped=moving.snapshot(1.3,.4,0,std::nullopt,&narrow);
    assert(!cropped.cells[9].valid && cropped.cells[10].valid);
    auto repeated=moving.snapshot(1.4,0,0,std::nullopt,&wide);
    assert(!repeated.cells[9].valid && repeated.cells[10].height==first.cells[10].height);
    auto returned=moving.snapshot(1.5,1,0,std::nullopt,&wide);
    assert(!returned.cells[8].valid && !returned.cells[11].valid);
    assert(returned.cells[9].height==first.cells[10].height);
  }
  Grid grid(c);
  std::vector<Point> scan={{.5f,.5f,.2f},{-.5f,.5f,.4f},{NAN,0,0}};
  grid.add(10,{0,0,1},scan);
  auto s=grid.snapshot(10,0,0);
  assert(s.cells[10].valid && s.cells[9].valid);
  assert(std::abs(s.cells[10].height-.2f)<1e-3);
  assert(!std::isfinite(s.cells[10].maximum));
  grid.add(10.1,{0,0,1},scan);s=grid.snapshot(10.1,0,0);
  assert(std::abs(s.cells[10].maximum-.2f)<1e-6);
  s=grid.snapshot(10.2,1,0);assert(std::abs(s.cells[9].height-.2f)<1e-3);
  // TF delay does not erase earlier scans or reset receipt-time expiry.
  grid.add(10.15,{0,0,1},{{1.5f,.5f,.3f}});
  s=grid.snapshot(10.3,0,0);assert(s.cells[10].valid && s.cells[11].valid);
  s=grid.snapshot(12.1,0,0);assert(!s.cells[10].valid && s.cells[11].valid);
  s=grid.snapshot(12.16,0,0);for(auto cell:s.cells) assert(!cell.valid);
  grid.add(13,{0,0,1},scan);s=grid.snapshot(1,0,0);
  for(auto cell:s.cells) assert(!cell.valid && !std::isfinite(cell.maximum));
  grid.add(2,{0,0,1},scan);grid.add(2.1,{0,0,1},scan);
  s=grid.snapshot(4.05,0,0);assert(s.cells[10].valid&&!std::isfinite(s.cells[10].maximum));
  // Both sources contribute; depth uses a higher noise variance. Expiry
  // removes the old source without discarding the still-live depth scan.
  Grid fused(c);
  fused.add(20,{0,0,1},{{.5f,.5f,.2f}},1.f);
  fused.add(20.5,{0,0,1},{{1.5f,.5f,.6f}},2.f);
  auto both=fused.snapshot(20.5,0,0);
  assert(both.cells[10].valid&&both.cells[11].valid);
  auto only_depth=fused.snapshot(22.1,0,0);
  assert(!only_depth.cells[10].valid&&only_depth.cells[11].valid);
  assert(std::abs(only_depth.cells[11].height-.6f)<.001);
  // 8 m / 0.2 m = 40 cells. Each block preserves the highest measured
  // height, with its variance; unobserved blocks remain unknown.
  Snapshot fine{200,.04,1.2,-.8,std::vector<Cell>(40000)};
  fine.cells[0]={-.4f,.1f,NAN,1,true};
  fine.cells[4*200+4]={-.2f,.2f,NAN,1,true};
  fine.cells[5]={.3f,.3f,NAN,1,true};
  auto coarse=downsample(fine,.2);
  assert(coarse.n==40&&coarse.cells.size()==1600&&coarse.resolution==.2);
  assert(coarse.cx==fine.cx&&coarse.cy==fine.cy);
  assert(coarse.cells[0].height==-.2f&&coarse.cells[0].variance==.2f);
  assert(coarse.cells[1].height==.3f&&!coarse.cells[2].valid);
  bool bad_ratio=false;
  try {downsample(fine,.18);}catch(const std::invalid_argument&){bad_ratio=true;}
  assert(bad_ratio);
  Config defaults;Grid recent(defaults);
  recent.add(30,{0,0,1},{{.1f,.1f,.2f}});
  auto live=downsample(recent.snapshot(30.99,0,0),.2);
  assert(std::any_of(live.cells.begin(),live.cells.end(),[](const Cell& c){return c.valid;}));
  auto gone=downsample(recent.snapshot(31,0,0),.2);
  for(auto cell:gone.cells) assert(!cell.valid);
  HeightFilter filter;filter.validate();Point origin{10,20,2};
  assert(filter.accepts({11,20,2.49f},origin));
  assert(!filter.accepts({11,20,2.51f},origin)); // near ramp cap 0.5 m
  assert(filter.accepts({12,20,2.79f},origin));
  assert(!filter.accepts({12,20,2.81f},origin)); // at 2 m cap 0.8 m
  assert(filter.accepts({14,20,2.99f},origin));
  assert(!filter.accepts({14,20,3.01f},origin)); // absolute upper cap 1 m
  assert(filter.accepts({11,20,1.f},origin)); // no lower-height clipping
  assert(!filter.accepts(origin,origin));
  assert(!filter.accepts({NAN,0,0},origin));
  // Variance recovery: a cleared obstacle must not lock out ground points
  // across the rest of the window.
  {
    Config vcfg; vcfg.length=4; vcfg.resolution=1; vcfg.window=2.0;
    Grid rec(vcfg);
    rec.add(10.0,{0,0,1},{{.5f,.5f,.8f}});
    rec.add(10.1,{0,0,1},{{.5f,.5f,.8f}});
    for(int k=0;k<6;++k) rec.add(10.2+k*0.1,{0,0,1},{{.5f,.5f,.0f}});
    auto recovered=rec.snapshot(10.8,0,0);
    assert(recovered.cells[10].valid && recovered.cells[10].height<0.15f);
  }
  // Multi-sensor out-of-order capture_ns: a midpoint-stamped LiDAR scan that
  // arrives slightly after a newer stereo frame must fuse in chronological
  // order, weight by sensor noise, and ignore scans older than the window.
  {
    Config mcfg; mcfg.length=4; mcfg.resolution=1; mcfg.window=0.5;
    Grid multi(mcfg);
    const int64_t t_stereo=1796888000120000000LL;
    const int64_t t_lidar=1796888000100000000LL;
    const int64_t t_expired=1796887999600000000LL;
    // Stereo arrives first at t=0.12s (noise=2.0), measuring z=0.16 at (.5,.5)
    multi.add(t_stereo*1e-9,{0,0,1},{{.5f,.5f,.16f}},2.0f,t_stereo);
    // Dual-LiDAR arrives second with midpoint t=0.10s (noise=1.0), measuring
    // z=0.10 at (.5,.5) and rear blind-spot cell (-.5,-.5) at z=0.35
    multi.add(t_lidar*1e-9,{0,0,1},{{.5f,.5f,.10f},{-.5f,-.5f,.35f}},1.0f,t_lidar);
    // Expired delayed scan (<= t_stereo - 0.5s) is ignored
    multi.add(t_expired*1e-9,{0,0,1},{{1.5f,1.5f,.90f}},1.0f,t_expired);
    auto snap=multi.snapshot(t_stereo*1e-9,0,0,t_stereo);
    assert(snap.cells[10].valid && snap.cells[5].valid && !snap.cells[15].valid);
    // Lower-noise LiDAR (1.0 vs 2.0) pulls fused (.5,.5) height (~0.12) closer
    // to 0.10 than 0.16, while preserving the latest observation stamp (t_stereo).
    assert(snap.cells[10].height>0.11f && snap.cells[10].height<0.125f);
    assert(std::abs(snap.cells[10].observed_at-t_stereo*1e-9)<1e-9);
    assert(std::abs(snap.cells[5].height-0.35f)<1e-3f);
  }
  bool rejected=false;try {Config bad;bad.resolution=0;Grid invalid(bad);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);std::cout<<"grid tests passed\n";
}
