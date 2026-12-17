#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <limits>
#include <stdexcept>
#include <vector>

namespace lidar_elevation {
struct Point { float x, y, z; };
struct Config {
  double length=8.0, resolution=0.04, window=1.0;
  float noise_factor=0.05f, initial_variance=1000.f;
  float gate=2.f, outlier_variance=0.01f, max_variance=100.f;
  int max_confirm_scans=2;
};
struct Cell {
  float height=0, variance=1000, maximum=std::numeric_limits<float>::quiet_NaN();
  unsigned scans=0;
  bool valid=false;
  // Time of the latest accepted measurement on the active fusion clock.
  double observed_at=-INFINITY;
  bool initial_ground=false;  // height is a startup prior, never a measured cell.
};
struct DiskWindow {
  double x, y, radius;
  bool contains(double wx, double wy) const {
    const double dx=wx-x, dy=wy-y;
    return dx*dx+dy*dy<=radius*radius;
  }
};
struct Snapshot { int n; double resolution, cx, cy; std::vector<Cell> cells; };
// World-frame measurements with a finite fusion window. Full window replay is the
// simple CPU baseline; no artificial obstacle heights feed back into evidence.
class Grid {
 public:
  explicit Grid(Config c={}) : c_(c) {
    if (!std::isfinite(c.length)||!std::isfinite(c.resolution)||!std::isfinite(c.window)||
        c.length<=0||c.resolution<=0||c.window<=0||c.length/c.resolution>1000||
        c.length<c.resolution||!std::isfinite(c.noise_factor)||c.noise_factor<=0||
        c.max_confirm_scans<1) throw std::invalid_argument("invalid grid configuration");
    n_=static_cast<int>(std::lround(c.length/c.resolution));
  }
  void reset() { scans_.clear(); clock_=-INFINITY; clock_ns_.reset(); }
  void advance(double now, std::optional<int64_t> capture_ns=std::nullopt) {
    if (!std::isfinite(now)) throw std::invalid_argument("invalid clock");
    if (now<clock_ || (capture_ns && clock_ns_ && *capture_ns<*clock_ns_)) scans_.clear();
    clock_=now;
    if (capture_ns) {
      clock_ns_=*capture_ns;
      // Epoch seconds cannot distinguish adjacent nanoseconds at the window boundary.
      const auto cutoff=*capture_ns-static_cast<int64_t>(std::llround(c_.window*1e9));
      while (!scans_.empty() && scans_.front().capture_ns<=cutoff) scans_.pop_front();
    } else {
      clock_ns_.reset();
      while (!scans_.empty() && scans_.front().received<=now-c_.window) scans_.pop_front();
    }
  }
  void add(double received, Point origin, std::vector<Point> points, float noise_multiplier=1.f,
           std::optional<int64_t> capture_ns=std::nullopt) {
    if(!std::isfinite(noise_multiplier)||noise_multiplier<=0) throw std::invalid_argument("invalid noise multiplier");
    if (!std::isfinite(received)) throw std::invalid_argument("invalid receipt time");
    if (capture_ns) {
      if (!clock_ns_ || *capture_ns>=*clock_ns_) {
        advance(received,capture_ns);
      } else {
        const auto cutoff=*clock_ns_-static_cast<int64_t>(std::llround(c_.window*1e9));
        if (*capture_ns<=cutoff) return;
      }
      Scan scan{received,origin,std::move(points),noise_multiplier,*capture_ns};
      const auto pos=std::upper_bound(scans_.begin(),scans_.end(),*capture_ns,
        [](int64_t ns,const Scan& s){return ns<s.capture_ns;});
      scans_.insert(pos,std::move(scan));
    } else {
      if (received>=clock_) advance(received);
      else if (received<=clock_-c_.window) return;
      Scan scan{received,origin,std::move(points),noise_multiplier,0};
      const auto pos=std::upper_bound(scans_.begin(),scans_.end(),received,
        [](double t,const Scan& s){return t<s.received;});
      scans_.insert(pos,std::move(scan));
    }
  }
  Snapshot snapshot(double now, double x, double y, std::optional<int64_t> capture_ns=std::nullopt,
                    const DiskWindow* window=nullptr) {
    advance(now,capture_ns);
    Snapshot out{n_,c_.resolution,
      std::round(x/c_.resolution)*c_.resolution,
      std::round(y/c_.resolution)*c_.resolution,std::vector<Cell>(n_*n_)};
    if(c_.initial_variance!=Cell{}.variance) for(auto& c:out.cells) c.variance=c_.initial_variance;
    // Clear used slots at reduction time so empty slots need no writes between scans.
    batch_.resize(out.cells.size());
    const double half=(n_-1)*0.5;
    // A sub-cell pose change can evict evidence even when the lattice stays fixed.
    if(window) {
      inside_.resize(out.cells.size());
      for(int y=0;y<n_;++y) for(int x=0;x<n_;++x)
        inside_[y*n_+x]=window->contains(out.cx+(x-half)*out.resolution,out.cy+(y-half)*out.resolution);
    }
    for(auto& scan:scans_) {
      // Keep point order and replay the original fusion math for every snapshot.
      // Only projection and noise are independent of the preceding scans.
      const bool reuse=scan.cx==out.cx && scan.cy==out.cy;
      if(!reuse) {
        scan.projected.resize(scan.points.size());
        for(size_t j=0;j<scan.points.size();++j) {
          const auto& p=scan.points[j];
          const double u=(p.x-out.cx)/out.resolution+half;
          const double v=(p.y-out.cy)/out.resolution+half;
          int i=-1;
          if(u>=-.5&&v>=-.5&&u<n_-.5&&v<n_-.5)
            i=static_cast<int>(std::floor(v+.5))*n_+static_cast<int>(std::floor(u+.5));
          const float dx=p.x-scan.origin.x,dy=p.y-scan.origin.y,dz=p.z-scan.origin.z;
          const float noise=std::max(1e-6f,scan.noise_multiplier*c_.noise_factor*(dx*dx+dy*dy+dz*dz));
          scan.projected[j]={i,p.z,noise};
        }
        scan.cx=out.cx; scan.cy=out.cy;
      }
      size_t kept=0;
      for(size_t j=0;j<scan.projected.size();++j) {
        const auto& p=scan.projected[j];
        const int i=p.index;
        if(window) {
          if(i>=0) {
            if(!inside_[i]) continue;
          } else {
            // A disk wider than the map can retain points outside this snapshot.
            const auto& raw=scan.points[j];
            const double ix=std::floor((raw.x-out.cx)/out.resolution+half+.5);
            const double iy=std::floor((raw.y-out.cy)/out.resolution+half+.5);
            if(!window->contains(out.cx+(ix-half)*out.resolution,out.cy+(iy-half)*out.resolution)) continue;
          }
          // Permanently evict out-of-window points from both arrays together.
          if(kept!=j) {
            scan.points[kept]=scan.points[j];
            scan.projected[kept]=p;
          }
          ++kept;
        }
        if(i<0||!std::isfinite(p.z)) continue;
        auto& b=batch_[i]; const auto& c=out.cells[i];
        const float noise=p.noise;
        // Match project one's variance-based admission formula. Batch updates
        // use the prior cell consistently (no CUDA atomic ordering dependence).
        if(std::abs(c.height-p.z)>c.variance*c_.gate) { ++b.rejected; continue; }
        b.h+=(c.height*noise+p.z*c.variance)/(c.variance+noise);
        b.v+=c.variance*noise/(c.variance+noise);
        b.top=std::max(b.top,p.z); ++b.count;
      }
      if(window) {
        scan.points.resize(kept);
        scan.projected.resize(kept);
      }
      for(size_t i=0;i<batch_.size();++i) {
        const auto b=batch_[i];
        if(!b.count&&!b.rejected) continue;
        batch_[i]=Batch{};
        auto& c=out.cells[i];
        if(b.count) {
          c.height=b.h/b.count; c.variance=b.v/b.count;
          if(c.variance>c_.max_variance) { c=Cell{}; c.variance=c_.initial_variance; continue; }
          c.valid=true; ++c.scans; c.observed_at=scan.received;
          if(c.scans>=static_cast<unsigned>(c_.max_confirm_scans))
            c.maximum=std::isfinite(c.maximum)?std::max(c.maximum,b.top):b.top;
        } else if(b.rejected>0) {
          // Double variance on scans where every point in this cell is rejected
          // so a cleared dynamic obstacle does not lock out ground recovery.
          c.variance=std::min(c_.max_variance,std::max(c.variance*2.0f,c.variance+b.rejected*c_.outlier_variance));
        }
      }
    }
    return out;
  }
 private:
  struct Batch { double h=0,v=0; unsigned count=0,rejected=0; float top=-INFINITY; };
  std::vector<Batch> batch_;
  std::vector<uint8_t> inside_;
  struct Projection {int index; float z,noise;};
  struct Scan { double received; Point origin; std::vector<Point> points; float noise_multiplier; int64_t capture_ns;
    double cx=NAN,cy=NAN;
    std::vector<Projection> projected{};
  };
  Config c_; int n_; double clock_=-INFINITY; std::optional<int64_t> clock_ns_; std::deque<Scan> scans_;
};
// Aggregate fine cells like project one's coarse height view: select the
// highest valid measured height in each block. No invented surface in holes.
inline Snapshot downsample(const Snapshot& fine, double resolution) {
  if(!std::isfinite(resolution)||resolution<fine.resolution)
    throw std::invalid_argument("invalid output resolution");
  const int factor=static_cast<int>(std::lround(resolution/fine.resolution));
  if(factor<1||std::abs(factor*fine.resolution-resolution)>1e-8||fine.n%factor)
    throw std::invalid_argument("output resolution must divide map and be a multiple of fusion resolution");
  const int n=fine.n/factor;
  Snapshot out{n,resolution,fine.cx,fine.cy,std::vector<Cell>(n*n)};
  for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
    auto& dst=out.cells[y*n+x];
    for(int dy=0;dy<factor;++dy) for(int dx=0;dx<factor;++dx) {
      const auto& src=fine.cells[(y*factor+dy)*fine.n+x*factor+dx];
      if(src.valid&&std::isfinite(src.height)&&(!dst.valid||src.height>dst.height)) dst=src;
    }
  }
  return out;
}

// Project-one is_valid_point geometry, in the gravity-aligned map frame.
// dz is relative to the capture-time LiDAR origin, NOT body-local Z.
struct HeightFilter {
  double min_distance=.1, max_height=1., ramp_a=.3, ramp_b=1., ramp_c=.5;
  void validate() const {
    if(!std::isfinite(min_distance)||min_distance<0||!std::isfinite(max_height)||max_height<=0||
       !std::isfinite(ramp_a)||ramp_a<0||!std::isfinite(ramp_b)||ramp_b<0||
       !std::isfinite(ramp_c)||ramp_c<0) throw std::invalid_argument("invalid height filter");
  }
  bool accepts(Point p, Point origin) const {
    const double dx=p.x-origin.x,dy=p.y-origin.y,dz=p.z-origin.z;
    if(!std::isfinite(dx)||!std::isfinite(dy)||!std::isfinite(dz)) return false;
    return dx*dx+dy*dy+dz*dz>=min_distance*min_distance &&
      dz<=std::min(max_height,std::max(std::hypot(dx,dy)-ramp_b,0.)*ramp_a+ramp_c);
  }
};
}
