#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <sapphire/system/pipeline.hpp>
#include <vector>

namespace sapphire {

/// Processes packets from registered LiDARs in the common reference frame.
class LidarInput {
 public:
  using Id = std::uint32_t;

  struct Source {
    Id id;
    Isometry3d T_reference_lidar;
    std::optional<Config::Odometry::CropBox> crop_box;
    double min_range_m = 0.;
    double max_range_m = 0.;
  };

  static constexpr std::size_t kMaxPendingPoints = 1000000;

  struct Stats {
    std::size_t input_frames = 0;
    AbnormalLidarPackets abnormal;
    std::size_t invalid_points = 0;
    std::size_t filtered_points = 0;
    std::size_t late_points = 0;
    std::size_t overflow_points = 0;
    std::size_t pending_points = 0;
    std::size_t peak_pending_points = 0;
    std::size_t emitted_points = 0;
    std::size_t imu_uncovered_points = 0;
    std::size_t batches = 0;
    std::size_t multi_lidar_batches = 0;
    std::size_t splits = 0;
    std::size_t emitted_tail_points = 0;
  };

  LidarInput(Pipeline& pipeline, std::vector<Source> sources);
  ~LidarInput();

  /// Queue a packet and try to submit one IMU-covered observation synchronously.
  bool enqueue(Id source, const PointCloudConstPtr& points);
  /// Queue without running the estimator on the caller (e.g. a sensor callback).
  void queuePacket(Id source, const PointCloudConstPtr& points);
  /// Decoders supply the unfiltered wire count when they have removed invalid returns.
  bool queuePacket(Id source, const PointCloudConstPtr& points, std::size_t raw_points);
  /// Check an original packet before decoding or updating sensor clock state.
  bool discardAbnormalPacket(Id source, std::size_t raw_points, std::size_t available_points);
  bool discardAbnormalPacket(Id source, std::size_t raw_points) { return discardAbnormalPacket(source, raw_points, raw_points); }
  /// Process the IMU-covered prefix for one arrival. Retain later points until the next arrival or flush.
  enum class BatchResult { empty, consumed, corrected };
  BatchResult processNextBatch(bool flush = false);
  bool processNext(bool flush = false) { return processNextBatch(flush) != BatchResult::empty; }
  Stats stats() const;

 private:
  class Impl;
  Pipeline& pipeline_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sapphire
