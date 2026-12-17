#include "lidar_elevation/spatial_history.hpp"
#include <cassert>
#include <iostream>
using namespace lidar_elevation;

static int count(const Snapshot& s) {
  return std::count_if(s.cells.begin(),s.cells.end(),[](const Cell& c){return c.valid;});
}
int main() {
  Config cfg;cfg.length=4;cfg.resolution=1;cfg.window=1;
  Grid recent(cfg);SpatialHistory history;
  recent.add(10,{0,0,1},{{.5f,.5f,.8f},{-.5f,.5f,.2f}});
  auto a=history.update(10,recent.snapshot(10,0,0));
  assert(count(a)==2&&a.cells[10].observed_at==10);
  a=history.update(12,recent.snapshot(12,0,0));
  assert(count(a)==2&&a.cells[10].observed_at==10); // no timer-age refresh
  a=history.update(13,recent.snapshot(13,1,0));
  assert(count(a)==2&&a.cells[9].height>.79&&a.cells[8].height<.21);
  // Same physical x=.5 is now at column 1. Height and world location persist.
  assert(a.cx+(1-(a.n-1)*.5)*a.resolution==.5);
  a=history.update(14,recent.snapshot(14,3,0));assert(count(a)==0);
  a=history.update(15,recent.snapshot(15,0,0));assert(count(a)==0); // never resurrect evicted history
  recent.add(20,{0,0,1},{{.5f,.5f,.8f}});
  a=history.update(20,recent.snapshot(20,0,0));assert(a.cells[10].height>.79);
  recent.add(21.1,{0,0,1},{{.5f,.5f,.1f}});
  a=history.update(21.1,recent.snapshot(21.1,0,0));
  assert(a.cells[10].height<.11&&a.cells[10].observed_at==21.1); // new ground replaces old obstacle
  auto stale=a;stale.cells[10].height=2;stale.cells[10].observed_at=20;
  a=history.update(21.2,stale);assert(a.cells[10].height<.11);
  a=history.update(100,recent.snapshot(100,0,0));assert(count(a)==1); // no default temporal expiry
  a=history.update(1,recent.snapshot(1,0,0));assert(count(a)==0); // loop/clock rewind

  SpatialHistory capped(2);recent.add(2,{0,0,1},{{.5f,.5f,.3f}});
  auto same=recent.snapshot(2,0,0);
  assert(count(capped.update(2,same))==1);
  assert(count(capped.update(3.99,same))==1);
  assert(count(capped.update(4,same))==0); // repeated snapshots cannot defeat TTL
  history.reset();
  assert(count(history.update(5,recent.snapshot(5,-8,-8)))==0);
  for(int k=0;k<30;++k) {
    recent.add(10+k,{0,0,1},{{float(-k+.5),float(k+.5),.2f}});
    const auto& bounded=history.update(10+k,recent.snapshot(10+k,-k,k));
    assert(bounded.cells.size()==16&&count(bounded)<=16);
  }
  bool rejected=false;
  try {auto shifted=recent.snapshot(40,-29,29);shifted.cx+=.25;history.update(40,shifted);}
  catch(const std::invalid_argument&) {rejected=true;}
  assert(rejected);

  // Dynamic obstacle filtering: odom-extrapolated cell with large height delta
  // is visible in the current frame but not retained in spatial history.
  Grid dyn_recent(cfg);
  SpatialHistory dyn_hist(0, 0.2f, 0);
  dyn_recent.add(10,{0,0,1},{{.5f,.5f,.1f}});
  auto d=dyn_hist.update(10,dyn_recent.snapshot(10,0,0));
  assert(d.cells[10].valid && std::abs(d.cells[10].height-.1f)<1e-4f);
  dyn_recent.add(11.5,{0,0,1},{{.5f,.5f,1.0f}});
  d=dyn_hist.update(11.5,dyn_recent.snapshot(11.5,1,0));
  assert(d.cells[9].valid && std::abs(d.cells[9].height-1.0f)<1e-4f); // visible now
  d=dyn_hist.update(13.0,dyn_recent.snapshot(13.0,1,0));
  assert(d.cells[9].valid && std::abs(d.cells[9].height-.1f)<1e-4f); // not retained

  // Asymmetric ground recovery: an obstacle first seen on an empty cell enters
  // history, and subsequent lower ground observation overwrites it permanently.
  {
    Grid rec_grid(cfg);
    SpatialHistory rec_hist(0, 0.2f, 0);
    rec_grid.add(10,{0,0,1},{{.5f,.5f,1.0f}});
    auto r=rec_hist.update(10,rec_grid.snapshot(10,0,0));
    assert(r.cells[10].valid && std::abs(r.cells[10].height-1.0f)<1e-4f);
    rec_grid.add(11.5,{0,0,1},{{.5f,.5f,0.1f}});
    r=rec_hist.update(11.5,rec_grid.snapshot(11.5,0,0));
    assert(r.cells[10].valid && std::abs(r.cells[10].height-0.1f)<1e-4f);
    r=rec_hist.update(13.0,rec_grid.snapshot(13.0,0,0));
    assert(r.cells[10].valid && std::abs(r.cells[10].height-0.1f)<1e-4f);
  }

  // 1-cell dilation suppresses low-height skirt cells adjacent to dynamic core.
  {
    Grid sk_grid(cfg);
    SpatialHistory sk_hist(0, 0.2f, 2);
    // Establish ground on a 4x4 grid.
    std::vector<Point> ground;
    for(int y=0;y<4;++y) for(int x=0;x<4;++x)
      ground.push_back({x-1.5f, y-1.5f, 0.0f});
    sk_grid.add(10,{0,0,1},ground);
    sk_hist.update(10,sk_grid.snapshot(10,0,0));
    // Core dynamic cluster at (1,1),(2,1),(1,2) with height 0.8, plus skirt at (3,1) with height 0.15 (<0.2).
    std::vector<Point> obs=ground;
    obs[1*4+1].z=0.8f; obs[1*4+2].z=0.8f; obs[2*4+1].z=0.8f;
    obs[1*4+3].z=0.15f;
    sk_grid.add(11.5,{0,0,1},obs);
    auto cur=sk_hist.update(11.5,sk_grid.snapshot(11.5,0,0));
    assert(std::abs(cur.cells[1*4+3].height-0.15f)<1e-4f); // visible in current frame
    auto after=sk_hist.update(13.0,sk_grid.snapshot(13.0,0,0));
    assert(std::abs(after.cells[1*4+3].height-0.0f)<1e-4f); // skirt did not pollute history
  }

  // A diagonal cell can leave the disk while still inside the backing square.
  // Even a return within the raw-scan window cannot resurrect that observation.
  {
    Grid grid(cfg); SpatialHistory circular;
    const DiskWindow start{0,0,1.7}, shifted{-0.5,0,1.7};
    grid.add(10,{0,0,0},{{1.5f,.5f,.2f}});
    auto update=[&](double t,const DiskWindow& disk) {
      return circular.update(t,grid.snapshot(t,disk.x,disk.y,std::nullopt,&disk),0,&disk,-.38f);
    };
    auto view=update(10,start);
    assert(view.cells[11].valid && !view.cells[11].initial_ground);
    assert(!view.cells[15].valid && !view.cells[15].initial_ground);
    assert(view.cells[10].initial_ground && !view.cells[10].valid);
    update(10.1,shifted);
    view=update(10.2,start);
    assert(!view.cells[11].valid && !view.cells[11].initial_ground);
    assert(view.cells[10].initial_ground);
  }

  std::cout<<"spatial history tests passed: retention, world lattice, eviction, replacement, age, rewind, dynamic filter\n";
}
