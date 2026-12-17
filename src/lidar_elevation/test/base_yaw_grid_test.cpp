#include <cassert>
#include <cmath>
#include "lidar_elevation/base_yaw_grid.hpp"

using namespace lidar_elevation;

namespace {
Snapshot makeFine(double cx, double cy, int n, double res, float base_height) {
  Snapshot s{n, res, cx, cy, std::vector<Cell>(static_cast<size_t>(n) * n)};
  for (auto& c : s.cells) {
    c.valid = true;
    c.height = base_height;
    c.observed_at = 1.0;
  }
  return s;
}

void setWorldPoint(Snapshot& s, double wx, double wy, float h) {
  const double half = (s.n - 1) * 0.5;
  const int fx = static_cast<int>(std::lround((wx - s.cx) / s.resolution + half));
  const int fy = static_cast<int>(std::lround((wy - s.cy) / s.resolution + half));
  assert(fx >= 0 && fx < s.n && fy >= 0 && fy < s.n);
  auto& c = s.cells[static_cast<size_t>(fy) * s.n + fx];
  c.valid = true;
  c.height = h;
}
}  // namespace

int main() {
  const RectGridSpec fdm_spec{46, 60, -0.5, -2.95, 0.10};
  const RectGridSpec loco_spec{16, 11, -0.5, -0.5, 0.10};

  // 1. Identity yaw: obstacle at (1.0, 0.5) in odom, base at (0, 0, 0.40)
  {
    auto fine = makeFine(0.0, 0.0, 220, 0.05, 0.02f);
    setWorldPoint(fine, 1.0, 0.5, 0.22f);
    auto fdm = sampleBaseYawGrid(fine, 0.0, 0.0, 0.40, 0.0, fdm_spec);
    const int ix = 15;  // -0.5 + 15*0.1 = 1.0
    const int iy = 34;  // -2.95 + 34*0.1 = 0.45, 35 -> 0.55; 0.50 rounds to 35 or 34
    const int iy_alt = 35;
    assert(fdm.cells[iy * 46 + ix].valid || fdm.cells[iy_alt * 46 + ix].valid);
    float max_h = std::max(fdm.cells[iy * 46 + ix].height, fdm.cells[iy_alt * 46 + ix].height);
    assert(std::abs(max_h - (0.22f - 0.40f)) < 1e-4f);

    auto loco = sampleBaseYawGrid(fine, 0.0, 0.0, 0.40, 0.0, loco_spec);
    const int lix = 15;  // 1.0
    const int liy = 10;  // 0.5
    assert(loco.cells[liy * 16 + lix].valid);
    assert(std::abs(loco.cells[liy * 16 + lix].height - (0.22f - 0.40f)) < 1e-4f);
  }

  // 2. 90 deg yaw: base at (1.0, 2.0, 0.50), yaw = +pi/2 (facing +Y in odom)
  // World point at (1.0, 3.0) is +1.0 m in front of robot (bx = 1.0, by = 0.0)
  {
    auto fine = makeFine(1.2, 2.2, 220, 0.05, 0.12f);
    setWorldPoint(fine, 1.0, 3.0, 0.32f);
    const double yaw = M_PI * 0.5;
    auto loco = sampleBaseYawGrid(fine, 1.0, 2.0, 0.50, yaw, loco_spec);
    const int ix = 15;  // bx = 1.0
    const int iy = 5;   // by = 0.0
    assert(loco.cells[iy * 16 + ix].valid);
    assert(std::abs(loco.cells[iy * 16 + ix].height - (0.32f - 0.50f)) < 1e-4f);
  }

  // 3. Rectangular mean fill on a hole
  {
    RectGrid g{16, 11, -0.5, -0.5, 0.10, std::vector<Cell>(16 * 11)};
    for (int y = 0; y < 11; ++y) {
      for (int x = 0; x < 16; ++x) {
        if (x == 5 && y == 5) continue;
        auto& c = g.cells[y * 16 + x];
        c.valid = true;
        c.height = -0.38f;
      }
    }
    auto res = expandingMeanFillRect(g, 1, 1, 0);
    assert(std::abs(res.heights[5 * 16 + 5] - (-0.38f)) < 1e-5f);
    assert(std::abs(res.radius_m[5 * 16 + 5] - 0.10f) < 1e-5f);
  }

  // 4. Locomotion obs_measured formula & clipping
  {
    assert(std::abs(computeLocomotionObs(-0.38f) - 0.0f) < 1e-5f);
    assert(std::abs(computeLocomotionObs(-1.50f) - 1.0f) < 1e-5f);
    assert(std::abs(computeLocomotionObs(0.70f) - (-1.0f)) < 1e-5f);
    assert(std::isnan(computeLocomotionObs(NAN)));
  }

  // 5. SampleMode::Mean vs SampleMode::Max
  {
    auto fine = makeFine(0.0, 0.0, 220, 0.05, 0.0f);
    // Two fine cells in the same 0.10m cell around (0.0, 0.0): one at 0.0, one at 0.40
    setWorldPoint(fine, 0.025, 0.025, 0.40f);
    auto max_grid = sampleBaseYawGrid(fine, 0.0, 0.0, 0.0, 0.0, loco_spec, SampleMode::Max);
    auto mean_grid = sampleBaseYawGrid(fine, 0.0, 0.0, 0.0, 0.0, loco_spec, SampleMode::Mean);
    const int idx = 5 * 16 + 5;  // (0.0, 0.0)
    assert(std::abs(max_grid.cells[idx].height - 0.40f) < 1e-4f);
    assert(mean_grid.cells[idx].height < 0.35f && mean_grid.cells[idx].height > 0.01f);
  }

  // 6. stepAwareFillRect: down-step and up-step vertical edges
  {
    RectGrid g{16, 11, -0.5, -0.5, 0.10, std::vector<Cell>(16 * 11)};
    // iy=2: down-step (-0.38 for ix<=4, gap 5..7, -0.68 for ix>=8)
    for (int ix = 0; ix < 16; ++ix) {
      if (ix >= 5 && ix <= 7) continue;
      auto& c = g.cells[2 * 16 + ix];
      c.valid = true;
      c.height = (ix <= 4) ? -0.38f : -0.68f;
    }
    // iy=5: up-step (-0.68 for ix<=4, gap 5..7, -0.38 for ix>=8)
    for (int ix = 0; ix < 16; ++ix) {
      if (ix >= 5 && ix <= 7) continue;
      auto& c = g.cells[5 * 16 + ix];
      c.valid = true;
      c.height = (ix <= 4) ? -0.68f : -0.38f;
    }
    auto res = stepAwareFillRect(g, 0.08, 1, 1, 0);
    for (int ix = 5; ix <= 7; ++ix) {
      assert(std::abs(res.heights[2 * 16 + ix] - (-0.68f)) < 1e-5f);
      assert(std::abs(res.heights[5 * 16 + ix] - (-0.68f)) < 1e-5f);
    }
  }

  return 0;
}
