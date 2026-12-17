#pragma once

#include <sapphire/common/types.hpp>

namespace sapphire {

struct LidarData {
  double start_time = 0.0;
  double end_time = 0.0;
  PointCloudConstPtr pc;
};

/// Retain finite points outside the LiDAR-frame crop box and collect their time bounds.
LidarData preprocessLidar(const PointCloud& points, const Config::Odometry::CropBox& box, double max_range_m = 0.0);

/// Apply source-frame range and crop filters before the optional rigid transform.
LidarData preprocessLidar(const PointCloud& points, const Config::Odometry::CropBox* box,
                          double min_range_m, double max_range_m, const Isometry3f* transform, std::size_t& invalid_points);

/// Deterministic centroid voxel-grid downsampling.
///
/// Voxel-key generation and sorting are parallelized with OpenMP. The final
/// reduction is serial and uses the original point index as a tie-breaker, so
/// repeated runs produce the same point order and floating-point sums.
PointCloudPtr deterministicVoxelDownsample(const PointCloud& points, double leaf_size, int max_threads = 4);

/// Keep one original point per voxel cell: the one nearest the cell centre.
///
/// Unlike deterministicVoxelDownsample() this returns a real measurement: the
/// coordinates, intensity and timestamp of the kept point are its own, never an
/// average, so a scan can still be deskewed per point afterwards. Cell indices
/// use round(), matching Registration::VoxelSampler. Output order is the input
/// order of the kept points, and a tie on the distance keeps the earlier point.
/// Points with non-finite coordinates are skipped.
///
/// Throws std::invalid_argument when `leaf_size` is not finite and positive.
PointCloudPtr keepNearestVoxelPoint(const PointCloud& points, double leaf_size);

}  // namespace sapphire
