#include "lidar_elevation/mean_fill.hpp"
#include "lidar_elevation/spatial_history.hpp"
#include <cassert>
#include <iostream>
using namespace lidar_elevation;
int main() {
  Snapshot s{7,.2,0,0,std::vector<Cell>(49)};
  for(int y=2;y<=4;++y) {
    auto& c=s.cells[y*7+2];c.valid=true;c.height=(y-2)*.3f;c.observed_at=1;
  }
  const auto z=meanFill(s);
  assert(std::abs(z[3*7+3]-.3f)<1e-6); // arithmetic mean of three measured neighbors
  for(int y=2;y<=4;++y) assert(z[y*7+2]==s.cells[y*7+2].height);
  assert(!s.cells[3*7+3].valid); // evidence unchanged
  assert(!std::isfinite(z[3*7+4])); // no recursive outward propagation
  assert(!std::isfinite(z[0])); // no distant/global fallback
  assert(!std::isfinite(meanFill(s,1,4)[3*7+3])); // insufficient support
  auto invalid=s;invalid.cells[2*7+2].height=NAN;
  assert(!std::isfinite(meanFill(invalid,1,3)[3*7+3]));
  Snapshot edge{7,.2,0,0,std::vector<Cell>(49)};
  for(int i:{1,7,8}) {edge.cells[i].valid=true;edge.cells[i].height=2;}
  assert(meanFill(edge)[0]==2); // edge uses actual neighbors, no duplicated padding
  Snapshot single{7,.2,0,0,std::vector<Cell>(49)};
  single.cells[3*7+3].valid=true;single.cells[3*7+3].height=.7f;
  const auto one=meanFill(single);
  assert(one[3*7+4]==.7f); // one measured neighbor is sufficient by default
  assert(!std::isfinite(one[3*7+5])); // filled cell cannot become another neighbor
  const auto expanded=expandingMeanFill(single);
  for(float v:expanded.heights) assert(v==.7f); // all holes can search measured support
  assert(expanded.radius_m[3*7+3]==0);
  assert(std::abs(expanded.radius_m[0]-.6f)<1e-6);
  assert(!single.cells[0].valid); // wide filling still never changes evidence
  const auto bounded=expandingMeanFill(single,1,1,2);
  assert(std::isfinite(bounded.heights[3*7+5])&&!std::isfinite(bounded.heights[0]));
  auto distant=s;distant.cells[48].valid=true;distant.cells[48].height=10;
  const auto nearby=expandingMeanFill(distant);
  assert(std::abs(nearby.heights[3*7+3]-.3f)<1e-6); // distant high return does not affect near mean
  assert(std::abs(nearby.heights[3*7+4]-.3f)<1e-6); // first supporting ring, not global minimum
  assert(std::abs(nearby.radius_m[3*7+4]-.4f)<1e-6);
  SpatialHistory history(2);
  auto before=history.update(1,s);
  auto display=meanFill(before);
  assert(std::isfinite(display[3*7+3]));
  Snapshot empty{7,.2,0,0,std::vector<Cell>(49)};
  auto retained=history.update(2,empty);
  assert(!retained.cells[3*7+3].valid); // display result did not become history
  auto expired=meanFill(history.update(3,empty));
  for(float v:expired) assert(!std::isfinite(v));
  for(float v:expandingMeanFill(empty).heights) assert(!std::isfinite(v));
  bool rejected=false;try {meanFill(s,0);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  std::cout<<"mean fill tests passed: average, measured preservation, support, no propagation, no history writeback\n";
}
