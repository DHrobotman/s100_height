#pragma once
#include <utility>
#include "lidar_elevation/grid.hpp"

namespace lidar_elevation {
struct MeanFillResult { std::vector<float> heights, radius_m; };

// Expand each missing cell's square neighborhood until measured support is
// found, then take its arithmetic mean. Prefix sums make even full-map search
// cheap. No filled cell enters the support table or persistent history.
// max_radius=0 permits searching the whole local map.
inline MeanFillResult expandingMeanFill(const Snapshot& s, int radius=1,
                                        int min_neighbors=1, int max_radius=0) {
  const int limit=max_radius==0?s.n-1:max_radius;
  if(s.n<=0||s.cells.size()!=static_cast<size_t>(s.n)*s.n||radius<1||radius>=s.n||
     limit<radius||limit>=s.n||min_neighbors<1||
     min_neighbors>(2*limit+1)*(2*limit+1)-1)
    throw std::invalid_argument("invalid neighborhood mean-fill parameters");
  MeanFillResult out{std::vector<float>(s.cells.size(),NAN),std::vector<float>(s.cells.size(),NAN)};
  const int stride=s.n+1;
  std::vector<double> sum(stride*stride,0.);
  std::vector<int> count(stride*stride,0);
  for(int y=0;y<s.n;++y) for(int x=0;x<s.n;++x) {
    const size_t i=y*s.n+x;const auto& c=s.cells[i];
    const bool valid=c.valid&&std::isfinite(c.height);
    if(valid) {out.heights[i]=c.height;out.radius_m[i]=0;}
    const int k=(y+1)*stride+x+1;
    sum[k]=(valid?c.height:0.)+sum[k-1]+sum[k-stride]-sum[k-stride-1];
    count[k]=int(valid)+count[k-1]+count[k-stride]-count[k-stride-1];
  }
  if(count.back()<min_neighbors) return out;
  const auto query=[&](int x,int y,int r) {
    const int x0=std::max(0,x-r),y0=std::max(0,y-r);
    const int x1=std::min(s.n,x+r+1),y1=std::min(s.n,y+r+1);
    const int a=y1*stride+x1,b=y0*stride+x1,c=y1*stride+x0,d=y0*stride+x0;
    return std::pair<int,double>{count[a]-count[b]-count[c]+count[d],sum[a]-sum[b]-sum[c]+sum[d]};
  };
  for(int y=0;y<s.n;++y) for(int x=0;x<s.n;++x) {
    const size_t i=y*s.n+x;
    if(std::isfinite(out.heights[i])) continue;
    if(query(x,y,limit).first<min_neighbors) continue;
    int low=radius,high=limit;
    while(low<high) {
      const int mid=low+(high-low)/2;
      if(query(x,y,mid).first>=min_neighbors) high=mid;else low=mid+1;
    }
    const auto support=query(x,y,low);
    out.heights[i]=static_cast<float>(support.second/support.first);
    out.radius_m[i]=static_cast<float>(low*s.resolution);
  }
  return out;
}
// Fixed-neighborhood variant retained for explicit radius-limited use/tests.
inline std::vector<float> meanFill(const Snapshot& s, int radius=1, int min_neighbors=1) {
  return expandingMeanFill(s,radius,min_neighbors,radius).heights;
}
}
