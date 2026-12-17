#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>
#include "lidar_elevation/grid.hpp"
#include "lidar_elevation/mean_fill.hpp"

namespace lidar_elevation {

struct RectGridSpec {
  int nx;
  int ny;
  double x_min;
  double y_min;
  double resolution;
};

struct RectGrid {
  int nx = 0;
  int ny = 0;
  double x_min = 0.0;
  double y_min = 0.0;
  double resolution = 0.1;
  std::vector<Cell> cells;  // row-major: [iy * nx + ix]
};

inline void validateRectSpec(const RectGridSpec& spec) {
  if (spec.nx <= 0 || spec.ny <= 0 ||
      !std::isfinite(spec.x_min) || !std::isfinite(spec.y_min) ||
      !std::isfinite(spec.resolution) || spec.resolution <= 0.0) {
    throw std::invalid_argument("invalid rectangular grid specification");
  }
}

inline double sweptRadius(const RectGridSpec& spec) {
  const double half=0.5*spec.resolution;
  const double xmax=spec.x_min+(spec.nx-1)*spec.resolution;
  const double ymax=spec.y_min+(spec.ny-1)*spec.resolution;
  return std::hypot(std::max(std::abs(spec.x_min),std::abs(xmax))+half,
                    std::max(std::abs(spec.y_min),std::abs(ymax))+half);
}

enum class SampleMode { Max, Mean };

/// Resample an odom-aligned fine Snapshot into a rectangular base_yaw grid
/// centered at (base_x, base_y, base_z) rotated by base_yaw.
/// Output cell heights are relative to base_z (z_ground - base_z).
inline RectGrid sampleBaseYawGrid(const Snapshot& fine,
                                  double base_x,
                                  double base_y,
                                  double base_z,
                                  double base_yaw,
                                  const RectGridSpec& spec,
                                  SampleMode mode = SampleMode::Max) {
  validateRectSpec(spec);
  if (fine.n <= 0 || !std::isfinite(fine.resolution) || fine.resolution <= 0.0 ||
      !std::isfinite(fine.cx) || !std::isfinite(fine.cy) ||
      fine.cells.size() != static_cast<size_t>(fine.n) * fine.n ||
      !std::isfinite(base_x) || !std::isfinite(base_y) ||
      !std::isfinite(base_z) || !std::isfinite(base_yaw)) {
    throw std::invalid_argument("invalid input to sampleBaseYawGrid");
  }

  RectGrid out{spec.nx, spec.ny, spec.x_min, spec.y_min, spec.resolution,
               std::vector<Cell>(static_cast<size_t>(spec.nx) * spec.ny)};

  const double c = std::cos(base_yaw);
  const double s = std::sin(base_yaw);
  const double x_max = spec.x_min + (spec.nx - 1) * spec.resolution;
  const double y_max = spec.y_min + (spec.ny - 1) * spec.resolution;
  const double half = 0.5 * spec.resolution + 1e-6;
  const double fine_half = (fine.n - 1) * 0.5;
  const float fbase_z = static_cast<float>(base_z);

  const double max_r = sweptRadius(spec) + fine.resolution;
  const int fx_min = std::max(0, static_cast<int>(std::floor((base_x - max_r - fine.cx) / fine.resolution + fine_half)));
  const int fx_max = std::min(fine.n - 1, static_cast<int>(std::ceil((base_x + max_r - fine.cx) / fine.resolution + fine_half)));
  const int fy_min = std::max(0, static_cast<int>(std::floor((base_y - max_r - fine.cy) / fine.resolution + fine_half)));
  const int fy_max = std::min(fine.n - 1, static_cast<int>(std::ceil((base_y + max_r - fine.cy) / fine.resolution + fine_half)));

  std::vector<double> mean_sum;
  std::vector<int> mean_count;
  if (mode == SampleMode::Mean) {
    mean_sum.assign(out.cells.size(), 0.0);
    mean_count.assign(out.cells.size(), 0);
  }

  for (int fy = fy_min; fy <= fy_max; ++fy) {
    const double wy = fine.cy + (fy - fine_half) * fine.resolution;
    const double dy = wy - base_y;
    for (int fx = fx_min; fx <= fx_max; ++fx) {
      const Cell& src = fine.cells[static_cast<size_t>(fy) * fine.n + fx];
      if ((!src.valid && !src.initial_ground) || !std::isfinite(src.height)) continue;

      const double wx = fine.cx + (fx - fine_half) * fine.resolution;
      const double dx = wx - base_x;
      const double bx = c * dx + s * dy;
      const double by = -s * dx + c * dy;

      if (bx < spec.x_min - half || bx > x_max + half ||
          by < spec.y_min - half || by > y_max + half) {
        continue;
      }

      const int ix = std::clamp(
          static_cast<int>(std::lround((bx - spec.x_min) / spec.resolution)),
          0, spec.nx - 1);
      const int iy = std::clamp(
          static_cast<int>(std::lround((by - spec.y_min) / spec.resolution)),
          0, spec.ny - 1);

      const float rel_h = src.height - fbase_z;
      if (!std::isfinite(rel_h)) continue;
      const size_t out_idx = static_cast<size_t>(iy) * spec.nx + ix;
      Cell& dst = out.cells[out_idx];
      if (src.initial_ground) {
        if (!dst.valid) {
          dst.initial_ground = true;
          dst.height = rel_h;
        }
        continue;
      }
      const float rel_max = std::isfinite(src.maximum)
          ? (src.maximum - fbase_z)
          : std::numeric_limits<float>::quiet_NaN();
      if (mode == SampleMode::Mean) {
        mean_sum[out_idx] += rel_h;
        mean_count[out_idx] += 1;
        if (!dst.valid || src.observed_at > dst.observed_at) {
          dst = src;
          dst.maximum = rel_max;
        }
        dst.valid = true;
      } else if (!dst.valid || rel_h > dst.height) {
        dst = src;
        dst.height = rel_h;
        dst.maximum = rel_max;
      }
    }
  }
  if (mode == SampleMode::Mean) {
    for (size_t i = 0; i < out.cells.size(); ++i) {
      if (mean_count[i] > 0) {
        out.cells[i].height = static_cast<float>(mean_sum[i] / mean_count[i]);
      }
    }
  }
  return out;
}

/// Prefix-sum expanding neighborhood mean fill on a rectangular grid.
inline MeanFillResult expandingMeanFillRect(const RectGrid& g,
                                            int radius = 1,
                                            int min_neighbors = 1,
                                            int max_radius = 0) {
  const int max_dim = std::max(g.nx, g.ny);
  const int limit = (max_radius == 0) ? (max_dim - 1) : std::min(max_radius, max_dim - 1);
  if (g.nx <= 0 || g.ny <= 0 ||
      g.cells.size() != static_cast<size_t>(g.nx) * g.ny ||
      radius < 1 || radius >= max_dim ||
      limit < radius || min_neighbors < 1 ||
      min_neighbors > (2 * limit + 1) * (2 * limit + 1) - 1) {
    throw std::invalid_argument("invalid rectangular neighborhood mean-fill parameters");
  }

  MeanFillResult out{
      std::vector<float>(g.cells.size(), std::numeric_limits<float>::quiet_NaN()),
      std::vector<float>(g.cells.size(), std::numeric_limits<float>::quiet_NaN())};
  const int stride = g.nx + 1;
  std::vector<double> sum(static_cast<size_t>(g.ny + 1) * stride, 0.0);
  std::vector<int> count(static_cast<size_t>(g.ny + 1) * stride, 0);

  for (int y = 0; y < g.ny; ++y) {
    for (int x = 0; x < g.nx; ++x) {
      const size_t i = static_cast<size_t>(y) * g.nx + x;
      const auto& c = g.cells[i];
      const bool valid = c.valid && std::isfinite(c.height);
      if (valid) {
        out.heights[i] = c.height;
        out.radius_m[i] = 0.0f;
      }
      const int k = (y + 1) * stride + x + 1;
      sum[k] = (valid ? c.height : 0.0) + sum[k - 1] + sum[k - stride] - sum[k - stride - 1];
      count[k] = static_cast<int>(valid) + count[k - 1] + count[k - stride] - count[k - stride - 1];
    }
  }
  if (count.back() < min_neighbors) return out;

  const auto query = [&](int x, int y, int r) {
    const int x0 = std::max(0, x - r);
    const int y0 = std::max(0, y - r);
    const int x1 = std::min(g.nx, x + r + 1);
    const int y1 = std::min(g.ny, y + r + 1);
    const int a = y1 * stride + x1;
    const int b = y0 * stride + x1;
    const int c = y1 * stride + x0;
    const int d = y0 * stride + x0;
    return std::pair<int, double>{
        count[a] - count[b] - count[c] + count[d],
        sum[a] - sum[b] - sum[c] + sum[d]};
  };

  for (int y = 0; y < g.ny; ++y) {
    for (int x = 0; x < g.nx; ++x) {
      const size_t i = static_cast<size_t>(y) * g.nx + x;
      if (std::isfinite(out.heights[i])) continue;
      if (query(x, y, limit).first < min_neighbors) continue;
      int low = radius;
      int high = limit;
      while (low < high) {
        const int mid = low + (high - low) / 2;
        if (query(x, y, mid).first >= min_neighbors) high = mid;
        else low = mid + 1;
      }
      const auto support = query(x, y, low);
      out.heights[i] = static_cast<float>(support.second / support.first);
      out.radius_m[i] = static_cast<float>(low * g.resolution);
    }
  }
  return out;
}

/// Step-aware blind-spot completion for locomotion:
/// Along each forward X-ray (fixed iy), if an unobserved gap is bracketed by
/// a step (|z_left - z_right| >= step_threshold):
///   - Down-step (z_left > z_right): vertical drop at left, backfill with z_right.
///   - Up-step   (z_right > z_left): vertical rise at right, fill with z_left.
/// Non-step gaps fall back to expandingMeanFillRect.
inline MeanFillResult stepAwareFillRect(const RectGrid& g,
                                        double step_threshold = 0.08,
                                        int radius = 1,
                                        int min_neighbors = 1,
                                        int max_radius = 0) {
  MeanFillResult out = expandingMeanFillRect(g, radius, min_neighbors, max_radius);
  if (!std::isfinite(step_threshold) || step_threshold <= 0.0) return out;
  for (int iy = 0; iy < g.ny; ++iy) {
    int ix = 0;
    while (ix < g.nx) {
      const auto& c = g.cells[static_cast<size_t>(iy) * g.nx + ix];
      if (c.valid && std::isfinite(c.height)) {
        ++ix;
        continue;
      }
      const int start = ix;
      while (ix < g.nx) {
        const auto& cc = g.cells[static_cast<size_t>(iy) * g.nx + ix];
        if (cc.valid && std::isfinite(cc.height)) break;
        ++ix;
      }
      const int end = ix - 1;
      const int left = start - 1;
      const int right = ix;
      if (left >= 0 && right < g.nx) {
        const float z_left = g.cells[static_cast<size_t>(iy) * g.nx + left].height;
        const float z_right = g.cells[static_cast<size_t>(iy) * g.nx + right].height;
        if (z_left - z_right >= step_threshold) {
          for (int k = start; k <= end; ++k) {
            out.heights[static_cast<size_t>(iy) * g.nx + k] = z_right;
          }
        } else if (z_right - z_left >= step_threshold) {
          for (int k = start; k <= end; ++k) {
            out.heights[static_cast<size_t>(iy) * g.nx + k] = z_left;
          }
        }
      }
    }
  }
  return out;
}

/// Locomotion observation: clip(z_base - z_ground - height_offset, -1, 1)
/// where rel_z = z_ground - z_base, so -rel_z = z_base - z_ground.
inline float computeLocomotionObs(float rel_z, float height_offset = 0.38f) {
  if (!std::isfinite(rel_z)) return std::numeric_limits<float>::quiet_NaN();
  return std::clamp(-rel_z - height_offset, -1.0f, 1.0f);
}

}  // namespace lidar_elevation
