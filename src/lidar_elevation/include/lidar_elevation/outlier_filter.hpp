#pragma once
#include "lidar_elevation/grid.hpp"
#include <cstdint>
#include <unordered_map>

namespace lidar_elevation {
struct RadiusFilter {
  double radius=.25;
  int min_neighbors=2; // excludes the query point
  void validate() const {
    if(!std::isfinite(radius)||radius<=0||radius>2||min_neighbors<1)
      throw std::invalid_argument("invalid radius outlier filter parameters");
  }
  std::vector<Point> apply(const std::vector<Point>& points) const {
    validate();
    struct Key {
      int64_t x,y,z;
      bool operator==(const Key& other) const {return x==other.x&&y==other.y&&z==other.z;}
    };
    struct Hash {
      size_t operator()(const Key& k) const {
        size_t h=std::hash<int64_t>{}(k.x);
        for(auto v:{k.y,k.z}) h^=std::hash<int64_t>{}(v)+size_t(0x9e3779b9)+(h<<6)+(h>>2);
        return h;
      }
    };
    const auto usable=[this](Point p) {
      return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
        std::abs(p.x/radius)<1e12&&std::abs(p.y/radius)<1e12&&std::abs(p.z/radius)<1e12;
    };
    const auto key=[this](Point p) {return Key{
      static_cast<int64_t>(std::floor(p.x/radius)),
      static_cast<int64_t>(std::floor(p.y/radius)),
      static_cast<int64_t>(std::floor(p.z/radius))};};
    std::unordered_map<Key,std::vector<size_t>,Hash> buckets;
    buckets.reserve(points.size());
    for(size_t i=0;i<points.size();++i) if(usable(points[i])) buckets[key(points[i])].push_back(i);
    std::vector<Point> kept;kept.reserve(points.size());
    const double r2=radius*radius;
    for(size_t i=0;i<points.size();++i) {
      const auto p=points[i];if(!usable(p)) continue;
      const auto k=key(p);int count=0;
      for(int dz=-1;dz<=1&&count<min_neighbors;++dz)
        for(int dy=-1;dy<=1&&count<min_neighbors;++dy)
          for(int dx=-1;dx<=1&&count<min_neighbors;++dx) {
            const auto found=buckets.find({k.x+dx,k.y+dy,k.z+dz});
            if(found==buckets.end()) continue;
            for(auto j:found->second) {
              if(j==i) continue;
              const auto q=points[j];
              const double x=double(p.x)-q.x,y=double(p.y)-q.y,z=double(p.z)-q.z;
              if(x*x+y*y+z*z<=r2&&++count>=min_neighbors) break;
            }
          }
      if(count>=min_neighbors) kept.push_back(p);
    }
    return kept;
  }
};

struct GridOutlierFilter {
  double radius=.25,height_tolerance=.20;
  int min_neighbors=2; // distinct fine cells; excludes self
  void validate() const {
    if(!std::isfinite(radius)||radius<=0||radius>2||
       !std::isfinite(height_tolerance)||height_tolerance<=0||min_neighbors<1)
      throw std::invalid_argument("invalid grid outlier filter parameters");
  }
  Snapshot apply(const Snapshot& input) const {
    validate();
    if(input.n<=0||!std::isfinite(input.resolution)||input.resolution<=0||
       input.cells.size()!=static_cast<size_t>(input.n)*input.n)
      throw std::invalid_argument("invalid grid outlier input");
    auto result=input;
    const int r=std::min(input.n-1,static_cast<int>(std::ceil(radius/input.resolution)));
    for(int y=0;y<input.n;++y) for(int x=0;x<input.n;++x) {
      const int i=y*input.n+x;const auto& c=input.cells[i];
      if(!c.valid||!std::isfinite(c.height)) {result.cells[i]=Cell{};continue;}
      int count=0;
      for(int yy=std::max(0,y-r);yy<=std::min(input.n-1,y+r)&&count<min_neighbors;++yy)
        for(int xx=std::max(0,x-r);xx<=std::min(input.n-1,x+r)&&count<min_neighbors;++xx) {
          if(xx==x&&yy==y) continue;
          const double dx=(xx-x)*input.resolution,dy=(yy-y)*input.resolution;
          if(dx*dx+dy*dy>radius*radius) continue;
          const auto& q=input.cells[yy*input.n+xx];
          if(q.valid&&std::isfinite(q.height)&&std::abs(q.height-c.height)<=height_tolerance) ++count;
        }
      if(count<min_neighbors) result.cells[i]=Cell{};
    }
    return result; // single pass; never smooth/move a retained measurement
  }
};
}
