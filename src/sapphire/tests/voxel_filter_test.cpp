#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <sapphire/common/voxel_filter.hpp>
#include <stdexcept>
#include <string>

namespace {

[[noreturn]] void fail(const std::string& message) {
  std::cerr << "FAILED: " << message << '\n';
  std::exit(EXIT_FAILURE);
}

void expect(bool condition, const std::string& message) {
  if (!condition) {
    fail(message);
  }
}

void expectNear(double actual, double expected, double tolerance, const std::string& message) {
  if (std::abs(actual - expected) > tolerance) {
    fail(message);
  }
}

sapphire::Point makePoint(float x, float y, float z, float intensity, double timestamp) {
  sapphire::Point point{};
  point.x = x;
  point.y = y;
  point.z = z;
  point.data[3] = 1.0f;
  point.intensity = intensity;
  point.timestamp = timestamp;
  return point;
}

void testLidarPreprocessing() {
  sapphire::Config::Odometry::CropBox box{-0.5, -0.5, -0.5, 0.5, 0.5, 0.5};
  sapphire::PointCloud input;
  input.push_back(makePoint(0.5f, 0.0f, 0.0f, 0.0f, 10.0));
  input.push_back(makePoint(0.6f, 0.0f, 0.0f, 0.0f, -1.0));
  input.push_back(makePoint(0.7f, 0.0f, 0.0f, 0.0f, -2.0));
  input.push_back(makePoint(2.0f, 0.0f, 0.0f, 0.0f, 2.0));
  input.push_back(makePoint(0.8f, 0.0f, 0.0f, 0.0f, std::numeric_limits<double>::quiet_NaN()));

  const auto unbounded = sapphire::preprocessLidar(input, box);
  expect(unbounded.pc->size() == 3 && unbounded.end_time == 2.0, "default crop keeps distant points");
  const auto bounded = sapphire::preprocessLidar(input, box, 1.0);
  expect(bounded.pc->size() == 2 && bounded.start_time == -2.0 && bounded.end_time == -1.0,
         "time bounds must come from retained points even when timestamps arrive unordered");
  expect(bounded.pc->front().timestamp == -1.0, "retained point order must stay unchanged");
}

void testCentroidsPreserveFields() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(0.1f, 0.2f, 0.3f, 2.0f, 1.0));
  cloud.push_back(makePoint(0.3f, 0.4f, 0.5f, 4.0f, 3.0));

  const auto result = sapphire::deterministicVoxelDownsample(cloud, 1.0);
  expect(result->size() == 1, "same-voxel points must be merged");
  expectNear(result->front().x, 0.2, 1e-6, "centroid X");
  expectNear(result->front().y, 0.3, 1e-6, "centroid Y");
  expectNear(result->front().z, 0.4, 1e-6, "centroid Z");
  expectNear(result->front().intensity, 3.0, 1e-6, "mean intensity");
  expectNear(result->front().timestamp, 2.0, 1e-12, "mean timestamp");
  expectNear(result->front().data[3], 1.0, 1e-6, "homogeneous W");
}

void testNegativeCoordinatesUseFloor() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(-0.1f, 0.0f, 0.0f, 1.0f, 0.0));
  cloud.push_back(makePoint(0.1f, 0.0f, 0.0f, 2.0f, 0.0));

  const auto result = sapphire::deterministicVoxelDownsample(cloud, 1.0);
  expect(result->size() == 2, "negative and positive points must occupy different voxels");
  expect(result->points[0].x < 0.0f, "voxel output must be ordered by signed coordinate");
}

void testParallelPathIsDeterministic() {
  sapphire::PointCloud cloud;
  constexpr size_t voxel_count = 100;
  constexpr size_t points_per_voxel = 50;
  cloud.reserve(voxel_count * points_per_voxel);
  for (size_t voxel = 0; voxel < voxel_count; ++voxel) {
    for (size_t sample = 0; sample < points_per_voxel; ++sample) {
      cloud.push_back(makePoint(static_cast<float>(voxel) + 0.1f + static_cast<float>(sample) * 0.01f, 0.2f, 0.3f, static_cast<float>(sample),
                                static_cast<double>(sample) * 0.001));
    }
  }

  const auto first = sapphire::deterministicVoxelDownsample(cloud, 1.0, 4);
  const auto second = sapphire::deterministicVoxelDownsample(cloud, 1.0, 4);
  expect(first->size() == voxel_count, "parallel filtering must emit exactly one point per voxel");
  expect(second->size() == first->size(), "parallel filtering must preserve output count");
  for (size_t i = 0; i < first->size(); ++i) {
    const auto& lhs = first->points[i];
    const auto& rhs = second->points[i];
    expect(lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z, "parallel centroid coordinates must be repeatable");
    expect(lhs.intensity == rhs.intensity, "parallel intensity must be repeatable");
    expect(lhs.timestamp == rhs.timestamp, "parallel timestamp must be repeatable");
  }
}

void testInvalidLeafSizeRejected() {
  bool threw = false;
  try {
    sapphire::deterministicVoxelDownsample(sapphire::PointCloud{}, 0.0);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  expect(threw, "zero leaf size must be rejected");
}

void testKeepNearestKeepsClosestPointWithItsOwnFields() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(0.04f, 0.0f, 0.0f, 11.0f, 100.0));
  cloud.push_back(makePoint(0.01f, 0.0f, 0.0f, 22.0f, 101.0));
  cloud.width = 2;
  cloud.height = 1;

  const auto reduced = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  expect(reduced->points.size() == 1, "one cell keeps one point");
  // 0.01 m is closer to the cell centre than 0.04 m, so the second point wins
  // and keeps its own intensity and timestamp instead of an average.
  expectNear(reduced->points.front().x, 0.01, 1e-6, "closest point must be kept");
  expect(reduced->points.front().intensity == 22.0f, "intensity must be the kept point's own");
  expect(reduced->points.front().timestamp == 101.0, "timestamp must be the kept point's own");
}

void testKeepNearestKeepsOnePointPerCell() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(0.02f, 0.0f, 0.0f, 1.0f, 100.0));
  cloud.push_back(makePoint(0.03f, 0.0f, 0.0f, 2.0f, 100.1));
  cloud.push_back(makePoint(0.12f, 0.0f, 0.0f, 3.0f, 100.2));
  cloud.push_back(makePoint(0.13f, 0.0f, 0.0f, 4.0f, 100.3));
  cloud.width = 4;
  cloud.height = 1;

  const auto reduced = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  expect(reduced->points.size() == 2, "two cells keep two points");
  // Output order follows the input order of the kept points.
  expectNear(reduced->points[0].x, 0.02, 1e-6, "first cell keeps the nearer point");
  expectNear(reduced->points[1].x, 0.12, 1e-6, "second cell keeps the nearer point");
}

void testKeepNearestTieKeepsEarlierPoint() {
  sapphire::PointCloud cloud;
  // Both are 0.02 m from the centre of their cell.
  cloud.push_back(makePoint(0.02f, 0.0f, 0.0f, 1.0f, 100.0));
  cloud.push_back(makePoint(-0.02f, 0.0f, 0.0f, 2.0f, 100.1));
  cloud.width = 2;
  cloud.height = 1;

  const auto first = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  const auto second = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  expect(first->points.size() == 1, "a tie keeps one point");
  expect(first->points.front().timestamp == 100.0, "a tie keeps the earlier point");
  expect(second->points.size() == first->points.size(), "repeated runs must agree on the count");
  expect(second->points.front().timestamp == first->points.front().timestamp, "repeated runs must agree on the point");
}

void testKeepNearestInheritsCloudFields() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(0.01f, 0.0f, 0.0f, 1.0f, 100.0));
  cloud.width = 1;
  cloud.height = 1;
  cloud.is_dense = false;
  cloud.header.seq = 7;
  cloud.sensor_origin_ = Eigen::Vector4f(1.0f, 2.0f, 3.0f, 1.0f);

  const auto reduced = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  expect(reduced->header.seq == 7, "header must be inherited");
  expect(!reduced->is_dense, "is_dense must be inherited");
  expect(reduced->sensor_origin_ == cloud.sensor_origin_, "sensor_origin_ must be inherited");
  expect(reduced->width == 1 && reduced->height == 1, "width and height must describe the output");
}

void testKeepNearestSkipsNonFiniteAndRejectsBadLeaf() {
  sapphire::PointCloud cloud;
  cloud.push_back(makePoint(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 1.0f, 100.0));
  cloud.push_back(makePoint(0.01f, 0.0f, 0.0f, 2.0f, 100.1));
  cloud.width = 2;
  cloud.height = 1;

  const auto reduced = sapphire::keepNearestVoxelPoint(cloud, 0.1);
  expect(reduced->points.size() == 1, "a non-finite point must be skipped");
  expect(reduced->points.front().timestamp == 100.1, "the finite point must survive");

  bool threw = false;
  try {
    sapphire::keepNearestVoxelPoint(cloud, 0.0);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  expect(threw, "zero leaf size must be rejected");

  threw = false;
  try {
    sapphire::keepNearestVoxelPoint(cloud, -0.1);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  expect(threw, "negative leaf size must be rejected");
}

}  // namespace

int main() {
  testLidarPreprocessing();
  testCentroidsPreserveFields();
  testNegativeCoordinatesUseFloor();
  testParallelPathIsDeterministic();
  testInvalidLeafSizeRejected();
  testKeepNearestKeepsClosestPointWithItsOwnFields();
  testKeepNearestKeepsOnePointPerCell();
  testKeepNearestTieKeepsEarlierPoint();
  testKeepNearestInheritsCloudFields();
  testKeepNearestSkipsNonFiniteAndRejectsBadLeaf();
  std::cout << "All voxel filter tests passed\n";
  return EXIT_SUCCESS;
}
