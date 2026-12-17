#pragma once
#include "lidar_elevation/grid.hpp"

namespace lidar_elevation {

// Bounded odom-aligned fine-grid history with a separately marked startup ground prior.
// Recent scan fusion REPLACES a cell, including a lower new surface;
// historical values never become priors for that short-term fusion.
class SpatialHistory {
 public:
  explicit SpatialHistory(double max_age=0, float dynamic_threshold=0.0f, int dynamic_min_neighbors=2)
      :max_age_(max_age), dynamic_threshold_(dynamic_threshold), dynamic_min_neighbors_(dynamic_min_neighbors) {
    if(!std::isfinite(max_age)||max_age<0)
      throw std::invalid_argument("history_max_age_seconds must be finite and nonnegative");
    if(!std::isfinite(dynamic_threshold)||dynamic_threshold<0.0f)
      throw std::invalid_argument("dynamic_obstacle_height_threshold must be finite and nonnegative");
    if(dynamic_min_neighbors<0)
      throw std::invalid_argument("dynamic_obstacle_min_neighbors must be nonnegative");
  }
  void reset() { initialized_=false; state_.cells.clear(); output_.cells.clear(); dynamic_mask_.clear(); last_clock_=-INFINITY; }
  const std::vector<uint8_t>& dynamicMask() const { return dynamic_mask_; }

  const Snapshot& update(double now, const Snapshot& recent, float min_update_delta=0.0f,
                         const DiskWindow* window=nullptr, float initial_ground_z=NAN) {
    if(!std::isfinite(now)||!std::isfinite(recent.cx)||!std::isfinite(recent.cy)||
       !std::isfinite(recent.resolution)||recent.resolution<=0||recent.n<=0||
       recent.cells.size()!=static_cast<size_t>(recent.n)*recent.n)
      throw std::invalid_argument("invalid spatial history snapshot");
    if(now<last_clock_) reset();
    last_clock_=now;
    const bool initialize=!initialized_||state_.n!=recent.n||state_.resolution!=recent.resolution;
    if(initialize) {
      state_={recent.n,recent.resolution,recent.cx,recent.cy,
              std::vector<Cell>(recent.cells.size())};
      initialized_=true;
    } else if(state_.cx!=recent.cx||state_.cy!=recent.cy) {
      // Translate the storage window by whole fine cells. No yaw rotation and
      // no interpolation: a world location keeps the same measurement.
      const double sx=(recent.cx-state_.cx)/recent.resolution;
      const double sy=(recent.cy-state_.cy)/recent.resolution;
      if(std::abs(sx-std::round(sx))>1e-6||std::abs(sy-std::round(sy))>1e-6)
        throw std::invalid_argument("spatial history requires a fixed world lattice");
      std::vector<Cell> shifted(state_.cells.size());
      if(std::abs(sx)<recent.n&&std::abs(sy)<recent.n) {
        const int dx=static_cast<int>(std::round(sx)),dy=static_cast<int>(std::round(sy));
        for(int y=0;y<recent.n;++y) for(int x=0;x<recent.n;++x) {
          const int ox=x+dx,oy=y+dy;
          if(ox>=0&&oy>=0&&ox<recent.n&&oy<recent.n)
            shifted[y*recent.n+x]=state_.cells[oy*recent.n+ox];
        }
      }
      state_.cells=std::move(shifted);
      state_.cx=recent.cx;state_.cy=recent.cy;
    }
    const bool check_dynamic=dynamic_threshold_>0.0f;
    if(check_dynamic) {
      output_.n=state_.n;
      output_.resolution=state_.resolution;
      output_.cx=state_.cx;
      output_.cy=state_.cy;
      output_.cells.resize(state_.cells.size());
      dynamic_mask_.assign(state_.cells.size(),0);
      // Pass 1: mark raw dynamic candidates only on sudden height RISE.
      // A sudden DROP (dst.height - src.height > threshold) means an obstacle
      // left and ground recovered, so it must be allowed to overwrite dst.
      for(size_t i=0;i<recent.cells.size();++i) {
        const auto& src=recent.cells[i];const auto& dst=state_.cells[i];
        if(src.valid&&std::isfinite(src.height)&&std::isfinite(src.observed_at)&&
           src.observed_at<=now&&dst.valid&&src.observed_at>dst.observed_at&&
           (src.height-dst.height)>dynamic_threshold_) {
          dynamic_mask_[i]=1;
        }
      }
      // Pass 2: suppress isolated jitter cells that lack 3x3 spatial support,
      // then dilate by 1 cell to prevent obstacle edge/skirt leakage.
      if(dynamic_min_neighbors_>0) {
        std::vector<uint8_t> filtered(state_.cells.size(),0);
        const int n=state_.n;
        for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
          const size_t i=static_cast<size_t>(y)*n+x;
          if(!dynamic_mask_[i]) continue;
          int neighbors=0;
          for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
            if(dx==0&&dy==0) continue;
            const int nx=x+dx,ny=y+dy;
            if(nx>=0&&ny>=0&&nx<n&&ny<n&&dynamic_mask_[static_cast<size_t>(ny)*n+nx]) ++neighbors;
          }
          if(neighbors>=dynamic_min_neighbors_) filtered[i]=1;
        }
        std::vector<uint8_t> dilated=filtered;
        for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
          const size_t i=static_cast<size_t>(y)*n+x;
          if(!filtered[i]) continue;
          for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
            const int nx=x+dx,ny=y+dy;
            if(nx>=0&&ny>=0&&nx<n&&ny<n) {
              const size_t ni=static_cast<size_t>(ny)*n+nx;
              const auto& nsrc=recent.cells[ni];const auto& ndst=state_.cells[ni];
              const bool is_ground_recovery=nsrc.valid&&ndst.valid&&(ndst.height-nsrc.height)>dynamic_threshold_;
              if(!is_ground_recovery) dilated[ni]=1;
            }
          }
        }
        dynamic_mask_.swap(dilated);
      }
    }
    for(size_t i=0;i<recent.cells.size();++i) {
      const auto& src=recent.cells[i];auto& dst=state_.cells[i];
      if(window) {
        const double half=(recent.n-1)*0.5;
        const double wx=recent.cx+(static_cast<int>(i%recent.n)-half)*recent.resolution;
        const double wy=recent.cy+(static_cast<int>(i/recent.n)-half)*recent.resolution;
        if(!window->contains(wx,wy)) {
          dst=Cell{};
          if(check_dynamic) {output_.cells[i]=dst; dynamic_mask_[i]=0;}
          continue;
        }
        if(initialize && std::isfinite(initial_ground_z)) {
          dst.height=initial_ground_z;
          dst.initial_ground=true;
        }
      }
      const bool is_dynamic=check_dynamic&&dynamic_mask_[i]!=0;
      // An unchanged timer snapshot must NOT refresh a measurement's age.
      // Equal stamps can still have a different fused value as older scans
      // leave the recent window, so refresh the value but preserve its stamp.
      if(src.valid&&std::isfinite(src.height)&&std::isfinite(src.observed_at)&&
         src.observed_at<=now&&!is_dynamic) {
        if(!dst.valid||(src.observed_at>=dst.observed_at&&
           (min_update_delta<=0.0f||std::abs(src.height-dst.height)>=min_update_delta))) {
          dst=src;
        } else if(src.observed_at>dst.observed_at) {
          // Suppress small height jitter without losing the time of the measurement.
          dst.observed_at=src.observed_at;
        }
      }
      if(dst.valid&&max_age_>0&&now-dst.observed_at>=max_age_) dst=Cell{};
      if(check_dynamic) output_.cells[i]=is_dynamic?src:dst;
    }
    return check_dynamic?output_:state_;
  }
 private:
  Snapshot state_{};
  Snapshot output_{};
  std::vector<uint8_t> dynamic_mask_;
  bool initialized_=false;
  double max_age_,last_clock_=-INFINITY;
  float dynamic_threshold_=0.0f;
  int dynamic_min_neighbors_=2;
};
}
