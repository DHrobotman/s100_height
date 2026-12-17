#pragma once

#include <cstddef>
#include <limits>
#include <sapphire/common/types.hpp>
#include <vector>

namespace sapphire_ros2 {

/// One released scan cycle: its timestamp and the batches it collected.
struct ScanCycle {
  /// Latest point timestamp of the newest batch. Infinite when no batch carries
  /// a finite timestamp.
  double stamp = -std::numeric_limits<double>::infinity();
  std::vector<sapphire::PointCloudConstPtr> batches;
};

/// Collects the per-LiDAR deskewed batches that belong to one scan cycle.
///
/// A rig emits one batch per LiDAR, so publishing each batch on its own makes
/// the output alternate between partial fields of view. The cycle is complete
/// once every registered LiDAR has contributed. A LiDAR that is late or missing
/// must not stall the output, so a cycle that has waited longer than the
/// timeout is released with whatever it has.
class ScanCycleBuffer {
 public:
  /// Starts with single-LiDAR defaults. A rig calls configure() once its
  /// registration is loaded.
  ScanCycleBuffer() = default;

  /// Set how many batches complete a cycle and how long the buffer waits for them.
  void configure(std::size_t lidar_count, double timeout_s);

  /// Add one batch. `last_point_stamp` is the timestamp of the batch, and
  /// `now_s` is the node clock time of the arrival. A null or empty cloud is
  /// ignored, so every batch the buffer holds can be merged.
  void add(sapphire::PointCloudConstPtr cloud, double last_point_stamp, double now_s);

  /// True once every registered LiDAR has contributed.
  bool complete() const;

  /// True when the cycle is holding batches and has waited longer than the timeout.
  bool timed_out(double now_s) const;

  bool empty() const { return batches_.empty(); }
  std::size_t lidar_count() const { return lidar_count_; }

  /// Move the collected cycle out, leaving the buffer empty. Reading the stamp
  /// and the batches from one released cycle keeps them consistent.
  ScanCycle release();

  void clear();

 private:
  struct Batch {
    sapphire::PointCloudConstPtr cloud;
    double last_point_stamp;
  };

  std::vector<Batch> batches_;
  std::size_t lidar_count_ = 1;
  double timeout_s_ = 0.25;
  double first_arrival_s_ = 0.0;
};

}  // namespace sapphire_ros2
