#include <sapphire_ros2/scan_cycle.hpp>

#include <algorithm>
#include <utility>

namespace sapphire_ros2 {

void ScanCycleBuffer::configure(std::size_t lidar_count, double timeout_s) {
  lidar_count_ = lidar_count;
  timeout_s_ = timeout_s;
}

void ScanCycleBuffer::add(sapphire::PointCloudConstPtr cloud, double last_point_stamp, double now_s) {
  if (!cloud || cloud->points.empty()) {
    return;
  }
  if (batches_.empty()) {
    first_arrival_s_ = now_s;
  }
  batches_.push_back({std::move(cloud), last_point_stamp});
}

bool ScanCycleBuffer::complete() const {
  return batches_.size() >= lidar_count_;
}

bool ScanCycleBuffer::timed_out(double now_s) const {
  return !batches_.empty() && now_s - first_arrival_s_ > timeout_s_;
}

ScanCycle ScanCycleBuffer::release() {
  ScanCycle cycle;
  cycle.batches.reserve(batches_.size());
  for (const Batch& batch : batches_) {
    cycle.stamp = std::max(cycle.stamp, batch.last_point_stamp);
    cycle.batches.push_back(batch.cloud);
  }
  batches_.clear();
  return cycle;
}

void ScanCycleBuffer::clear() {
  batches_.clear();
}

}  // namespace sapphire_ros2
