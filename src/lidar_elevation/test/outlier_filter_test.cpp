#include "lidar_elevation/outlier_filter.hpp"
#include "lidar_elevation/spatial_history.hpp"
#include "lidar_elevation/mean_fill.hpp"
#include <cassert>
#include <iostream>
using namespace lidar_elevation;
int main() {
  RadiusFilter radius;
  std::vector<Point> points;
  for(int y=0;y<10;++y) for(int x=0;x<10;++x) points.push_back({x*.04f-.2f,y*.04f-.2f,.1f});
  points.push_back({2,2,.1});points.push_back({NAN,0,0});
  auto kept=radius.apply(points);
  assert(kept.size()==100);for(const auto& p:kept) assert(p.z==.1f);
  // Hash-cell boundaries, negative coordinates, and exactly two neighbors.
  assert(radius.apply({{-.01f,0,0},{.01f,0,0},{.02f,0,0}}).size()==3);
  assert(radius.apply({{0,0,0}}).empty()); // self never counts as support
  assert(radius.apply({{0,0,0},{.1f,0,0}}).empty());
  assert(radius.apply({{0,0,0},{0,0,1},{0,0,2}}).empty()); // XY proximity alone is not sufficient
  Snapshot s{30,.04,0,0,std::vector<Cell>(900)};
  for(auto& c:s.cells) {c.valid=true;c.height=.1f;c.observed_at=1;}
  s.cells[10*30+10].height=.8f;s.cells[20*30+20].height=-.6f;
  // Real elevated plateau: retain its measured shape, including the edge.
  for(int y=3;y<7;++y) for(int x=3;x<7;++x) s.cells[y*30+x].height=.5f;
  GridOutlierFilter grid;
  auto cleaned=grid.apply(s);
  assert(!cleaned.cells[10*30+10].valid&&!cleaned.cells[20*30+20].valid);
  assert(cleaned.cells[0].valid&&cleaned.cells[0].height==.1f);
  for(int y=3;y<7;++y) for(int x=3;x<7;++x) assert(cleaned.cells[y*30+x].valid&&cleaned.cells[y*30+x].height==.5f);
  assert(s.cells[10*30+10].valid); // single immutable-input pass
  SpatialHistory history;
  const auto& stored=history.update(1,cleaned);
  assert(!stored.cells[10*30+10].valid);
  const auto display=meanFill(stored);
  assert(std::abs(display[10*30+10]-.1)<1e-6); // rejected spike cannot seed completion
  Snapshot blank{30,.04,0,0,std::vector<Cell>(900)};
  assert(!history.update(3,blank).cells[10*30+10].valid);
  bool bad=false;try {RadiusFilter invalid;invalid.radius=0;invalid.validate();}catch(const std::invalid_argument&){bad=true;}
  assert(bad);
  std::cout<<"outlier filter tests passed: sparse 3D returns, height spikes, real step preservation, exclusion from history and filling\n";
}
