#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <sapphire_ros2/conversion.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <stdexcept>
#include <vector>

namespace sapphire_ros2 {
namespace {

constexpr uint32_t kPointStep = 24;
constexpr uint32_t kOffsetX = 0;
constexpr uint32_t kOffsetY = 4;
constexpr uint32_t kOffsetZ = 8;
constexpr uint32_t kOffsetIntensity = 12;
constexpr uint32_t kOffsetTimestamp = 16;

/// Upper bound on the bin count, so a tiny angle_increment cannot allocate
/// an unbounded ranges array.
constexpr std::size_t kMaximumLaserScanBins = 100000;

/// Angular width of one bin of the diagnostic world-frame scan, in radians.
constexpr double kWorldScanAngleIncrement = 1.7453292519943295e-4;  // 0.01 degrees

/// Upper bound on the bin count of the diagnostic world-frame scan.
constexpr std::size_t kMaximumWorldScanBins = 40000;

/// Headroom above the farthest reading of the diagnostic world-frame scan, so a
/// consumer that honours range_max keeps every reading.
constexpr double kWorldScanRangeMargin = 1.05;

/// Bins covering [angle_min, angle_max] at `increment`, including the closing edge.
std::size_t scan_bin_count(double angle_min, double angle_max, double increment) {
  return static_cast<std::size_t>(std::floor((angle_max - angle_min) / increment + 1e-9)) + 1;
}

/// Bin for `azimuth`, clamped into [0, bins).
std::size_t scan_bin_index(double azimuth, double angle_min, double increment, std::size_t bins) {
  const std::size_t bin = static_cast<std::size_t>((azimuth - angle_min) / increment);
  return bin < bins ? bin : bins - 1;
}

/// Bins of a scan under construction: the nearest reading wins and an empty bin
/// holds +inf, which is what both scan builders publish.
class ScanBins {
 public:
  explicit ScanBins(std::size_t count)
      : ranges_(count, std::numeric_limits<float>::infinity()), intensities_(count, 0.0f) {}

  void keep_nearest(std::size_t bin, double range, float intensity) {
    if (static_cast<float>(range) < ranges_[bin]) {
      ranges_[bin] = static_cast<float>(range);
      intensities_[bin] = intensity;
    }
  }

  std::size_t size() const { return ranges_.size(); }
  std::vector<float> take_ranges() { return std::move(ranges_); }
  std::vector<float> take_intensities() { return std::move(intensities_); }

 private:
  std::vector<float> ranges_;
  std::vector<float> intensities_;
};

sensor_msgs::msg::PointField make_field(const std::string& name, uint32_t offset, uint8_t datatype) {
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

template <typename T>
void append_scalar(std::vector<uint8_t>& bytes, const T& value) {
  const auto* source = reinterpret_cast<const uint8_t*>(&value);
  bytes.insert(bytes.end(), source, source + sizeof(T));
}

}  // namespace

double stamp_to_seconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

builtin_interfaces::msg::Time stamp_from_seconds(double stamp) {
  if (!std::isfinite(stamp) || stamp < 0.0) {
    throw std::invalid_argument("ROS 2 timestamps must be finite and non-negative");
  }
  constexpr double kNanosecondsPerSecond = 1e9;
  constexpr double kMaximumRos2Time = static_cast<double>(std::numeric_limits<int32_t>::max()) + 1.0;
  if (stamp >= kMaximumRos2Time) {
    throw std::out_of_range("timestamp exceeds ROS 2 builtin_interfaces/Time range");
  }
  const double whole_seconds = std::floor(stamp);
  int32_t seconds = static_cast<int32_t>(whole_seconds);
  uint32_t nanoseconds = static_cast<uint32_t>(std::llround((stamp - whole_seconds) * kNanosecondsPerSecond));
  if (nanoseconds == 1000000000u) {
    ++seconds;
    nanoseconds = 0;
  }
  builtin_interfaces::msg::Time result;
  result.sec = seconds;
  result.nanosec = nanoseconds;
  return result;
}

sapphire::sensor::CloudView make_cloud_view(const sensor_msgs::msg::PointCloud2& message) {
  sapphire::sensor::CloudView view;
  view.fields.reserve(message.fields.size());
  for (const sensor_msgs::msg::PointField& field : message.fields) {
    view.fields.push_back({field.name, field.offset, field.datatype, field.count});
  }
  view.data = message.data.empty() ? nullptr : message.data.data();
  view.data_size = message.data.size();
  view.width = message.width;
  view.point_count = static_cast<size_t>(message.width) * static_cast<size_t>(message.height);
  view.point_step = message.point_step;
  view.row_step = message.row_step;
  view.is_bigendian = message.is_bigendian;
  view.header_stamp = stamp_to_seconds(message.header.stamp);
  return view;
}

sapphire::ImuData to_core_imu(const sensor_msgs::msg::Imu& message) {
  sapphire::ImuData imu;
  imu.stamp = stamp_to_seconds(message.header.stamp);
  imu.accel = Eigen::Vector3d(message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z);
  imu.gyro = Eigen::Vector3d(message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);
  return imu;
}

sapphire::PointCloudPtr to_core_cloud(const sapphire::sensor::DecodeResult& decoded, double time_offset_s) {
  if (!std::isfinite(time_offset_s)) {
    throw std::invalid_argument("lidar time offset must be finite");
  }
  auto cloud = std::make_shared<sapphire::PointCloud>();
  cloud->points.reserve(decoded.points.size());
  for (const sapphire::sensor::CanonicalPoint& source : decoded.points) {
    sapphire::Point point;
    point.x = source.x;
    point.y = source.y;
    point.z = source.z;
    point.data[3] = 1.0f;
    point.intensity = source.intensity;
    point.timestamp = source.stamp + time_offset_s;
    cloud->points.push_back(point);
  }
  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = false;
  return cloud;
}

geometry_msgs::msg::Pose to_ros_pose(const sapphire::Isometry3d& transform) {
  geometry_msgs::msg::Pose pose;
  const Eigen::Vector3d translation = transform.translation();
  pose.position.x = translation.x();
  pose.position.y = translation.y();
  pose.position.z = translation.z();

  Eigen::Quaterniond rotation(transform.rotation());
  rotation.normalize();
  pose.orientation.x = rotation.x();
  pose.orientation.y = rotation.y();
  pose.orientation.z = rotation.z();
  pose.orientation.w = rotation.w();
  return pose;
}

nav_msgs::msg::Odometry to_ros_odometry(const sapphire::OdometryResult& result, const std::string& world_frame, const std::string& child_frame,
                                        const sapphire::Isometry3d& T_child_lidar) {
  const sapphire::Isometry3d T_world_child = result.T_world_lidar * T_child_lidar;
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp_from_seconds(result.stamp);
  message.header.frame_id = world_frame;
  message.child_frame_id = child_frame;
  message.pose.pose = to_ros_pose(T_world_child);

  const Eigen::Vector3d velocity_child = T_world_child.rotation().transpose() * result.v_world;
  message.twist.twist.linear.x = velocity_child.x();
  message.twist.twist.linear.y = velocity_child.y();
  message.twist.twist.linear.z = velocity_child.z();
  const Eigen::Vector3d omega = T_child_lidar.linear().transpose() * result.omega_lidar;
  message.twist.twist.angular.x = omega.x();
  message.twist.twist.angular.y = omega.y();
  message.twist.twist.angular.z = omega.z();
  return message;
}

LaserScanParams LaserScanParams::s100() {
  LaserScanParams params;
  params.height_in_pose_frame = true;
  params.z_below = 0.15;
  params.z_above = 0.30;
  params.range_min = 0.25;
  params.range_max = 5.0;
  params.angle_increment = 2.0 * kPi / 360;
  params.angle_max = kPi - params.angle_increment;
  return params;
}

void validate_laser_scan_params(const LaserScanParams& params) {
  const auto finite = [](double value) { return std::isfinite(value); };
  if (!finite(params.z_below) || !finite(params.z_above) || !finite(params.z_offset) || !finite(params.angle_min) ||
      !finite(params.angle_max) || !finite(params.angle_increment) || !finite(params.range_min) || !finite(params.range_max)) {
    throw std::invalid_argument("laser scan parameters must be finite");
  }
  if (params.z_below < 0.0 || params.z_above < 0.0) {
    throw std::invalid_argument("laser scan slab bounds must not be negative");
  }
  if (params.angle_increment <= 0.0) {
    throw std::invalid_argument("laser scan angle_increment must be positive");
  }
  if (params.angle_max <= params.angle_min) {
    throw std::invalid_argument("laser scan angle_max must be greater than angle_min");
  }
  if (params.range_min < 0.0 || params.range_max <= params.range_min) {
    throw std::invalid_argument("laser scan range_max must be greater than a non-negative range_min");
  }
  if (scan_bin_count(params.angle_min, params.angle_max, params.angle_increment) > kMaximumLaserScanBins) {
    throw std::invalid_argument("laser scan angle_increment is too small for the angle range");
  }
}

PointStampBounds point_stamp_bounds(const sapphire::PointCloud& cloud) {
  PointStampBounds bounds;
  for (const sapphire::Point& point : cloud.points) {
    if (std::isfinite(point.timestamp)) {
      bounds.first = std::min(bounds.first, point.timestamp);
      bounds.last = std::max(bounds.last, point.timestamp);
    }
  }
  return bounds;
}

bool interpolate_pose(const std::vector<PoseSample>& history, double stamp, double max_gap, sapphire::Isometry3d& pose) {
  if (history.empty() || !std::isfinite(stamp) || !(max_gap > 0.0)) {
    return false;
  }
  const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
                                      [](const PoseSample& sample, double value) { return sample.stamp < value; });
  const auto to_isometry = [](const PoseSample& sample) {
    sapphire::Isometry3d result = sapphire::Isometry3d::Identity();
    result.translation() = sample.translation;
    result.linear() = sample.rotation.normalized().toRotationMatrix();
    return result;
  };
  if (upper != history.end() && upper->stamp == stamp) {
    pose = to_isometry(*upper);
    return true;
  }
  // Outside the history, or no sample after the stamp: never extrapolate.
  if (upper == history.begin() || upper == history.end()) {
    return false;
  }
  const PoseSample& lower = *(upper - 1);
  const PoseSample& higher = *upper;
  const double gap = higher.stamp - lower.stamp;
  if (!(gap > 0.0) || gap > max_gap) {
    return false;
  }
  const double ratio = (stamp - lower.stamp) / gap;
  pose = sapphire::Isometry3d::Identity();
  pose.translation() = lower.translation + ratio * (higher.translation - lower.translation);
  pose.linear() = lower.rotation.normalized().slerp(ratio, higher.rotation.normalized()).toRotationMatrix();
  return true;
}

namespace {

/// Serialize a range of clouds as one self-describing PointCloud2 message.
template <typename CloudRange>
sensor_msgs::msg::PointCloud2 serialize_clouds(const CloudRange& clouds, const builtin_interfaces::msg::Time& stamp,
                                              const std::string& frame_id, bool is_dense) {
  constexpr std::size_t kMaximumPoints = std::numeric_limits<uint32_t>::max() / kPointStep;
  std::size_t total = 0;
  for (const auto& cloud : clouds) {
    total += cloud->points.size();
  }
  if (total > kMaximumPoints) {
    throw std::overflow_error("point cloud exceeds ROS PointCloud2 row_step range");
  }

  sensor_msgs::msg::PointCloud2 message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  message.height = 1;
  message.width = static_cast<uint32_t>(total);
  message.fields.reserve(5);
  message.fields.push_back(make_field("x", kOffsetX, sensor_msgs::msg::PointField::FLOAT32));
  message.fields.push_back(make_field("y", kOffsetY, sensor_msgs::msg::PointField::FLOAT32));
  message.fields.push_back(make_field("z", kOffsetZ, sensor_msgs::msg::PointField::FLOAT32));
  message.fields.push_back(make_field("intensity", kOffsetIntensity, sensor_msgs::msg::PointField::FLOAT32));
  message.fields.push_back(make_field("timestamp", kOffsetTimestamp, sensor_msgs::msg::PointField::FLOAT64));
  message.is_bigendian = false;
  message.point_step = kPointStep;
  message.row_step = message.width * kPointStep;
  message.is_dense = is_dense;
  message.data.reserve(static_cast<std::size_t>(message.row_step) * message.height);

  for (const auto& cloud : clouds) {
    for (const sapphire::Point& point : cloud->points) {
      append_scalar(message.data, point.x);
      append_scalar(message.data, point.y);
      append_scalar(message.data, point.z);
      append_scalar(message.data, point.intensity);
      append_scalar(message.data, point.timestamp);
    }
  }
  return message;
}

}  // namespace

sensor_msgs::msg::PointCloud2 to_ros_point_cloud(const sapphire::PointCloud& cloud, const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& frame_id) {
  const std::array<const sapphire::PointCloud*, 1> clouds{&cloud};
  return serialize_clouds(clouds, stamp, frame_id, cloud.is_dense);
}

sensor_msgs::msg::PointCloud2 to_ros_point_cloud(const CloudBatch& clouds, const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& frame_id) {
  return serialize_clouds(clouds, stamp, frame_id, false);
}

namespace {

/// Project a range of world-frame clouds into a 2D scan in the pose frame.
template <typename CloudRange>
sensor_msgs::msg::LaserScan build_laser_scan(const CloudRange& clouds, const sapphire::Isometry3d& T_world_pose,
                                             const LaserScanParams& params, const builtin_interfaces::msg::Time& stamp,
                                             const std::string& frame_id) {
  validate_laser_scan_params(params);
  if (!T_world_pose.matrix().allFinite()) {
    throw std::invalid_argument("laser scan pose must be finite");
  }

  const std::size_t bins = scan_bin_count(params.angle_min, params.angle_max, params.angle_increment);
  // A full turn without a duplicate endpoint wraps the last half-bin onto the first.
  const bool circular = std::abs(params.angle_min + kPi) < 1e-9 &&
                        std::abs(bins * params.angle_increment - 2.0 * kPi) < 1e-9;
  const Eigen::Vector3d origin = T_world_pose.translation();
  const Eigen::Matrix3d inverse = T_world_pose.rotation().transpose();
  const double z_low = params.z_offset - params.z_below;
  const double z_high = params.z_offset + params.z_above;

  ScanBins scan_bins(bins);
  double first_stamp = std::numeric_limits<double>::infinity();
  double last_stamp = -std::numeric_limits<double>::infinity();

  for (const auto& cloud : clouds) {
    for (const sapphire::Point& point : cloud->points) {
      if (std::isfinite(point.timestamp)) {
        first_stamp = std::min(first_stamp, point.timestamp);
        last_stamp = std::max(last_stamp, point.timestamp);
      }
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3d delta = point.getVector3fMap().cast<double>() - origin;
      const double height = params.height_in_pose_frame ? inverse.row(2).dot(delta) : delta.z();
      if (height < z_low || height > z_high) {
        continue;
      }
      const double local_x = inverse.row(0).dot(delta);
      const double local_y = inverse.row(1).dot(delta);
      const double range = std::hypot(local_x, local_y);
      if (range < params.range_min || range > params.range_max) {
        continue;
      }
      const double azimuth = std::atan2(local_y, local_x);
      if (circular) {
        const auto bin = static_cast<std::size_t>(std::floor((azimuth + kPi) / params.angle_increment + 0.5));
        scan_bins.keep_nearest(bin % bins, range, point.intensity);
        continue;
      }
      if (azimuth < params.angle_min || azimuth > params.angle_max) {
        continue;
      }
      scan_bins.keep_nearest(scan_bin_index(azimuth, params.angle_min, params.angle_increment, bins), range, point.intensity);
    }
  }

  sensor_msgs::msg::LaserScan message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  message.angle_min = static_cast<float>(params.angle_min);
  message.angle_max = static_cast<float>(params.angle_max);
  message.angle_increment = static_cast<float>(params.angle_increment);
  message.range_min = static_cast<float>(params.range_min);
  message.range_max = static_cast<float>(params.range_max);
  message.ranges = scan_bins.take_ranges();
  message.intensities = scan_bins.take_intensities();
  const double span = last_stamp > first_stamp ? last_stamp - first_stamp : 0.0;
  message.scan_time = static_cast<float>(span);
  message.time_increment = static_cast<float>(span / static_cast<double>(message.ranges.size()));
  return message;
}

}  // namespace

sensor_msgs::msg::LaserScan to_ros_laser_scan(const sapphire::PointCloud& cloud, const sapphire::Isometry3d& T_world_pose,
                                              const LaserScanParams& params, const builtin_interfaces::msg::Time& stamp,
                                              const std::string& frame_id) {
  const std::array<const sapphire::PointCloud*, 1> clouds{&cloud};
  return build_laser_scan(clouds, T_world_pose, params, stamp, frame_id);
}

sensor_msgs::msg::LaserScan to_ros_laser_scan(const CloudBatch& clouds, const sapphire::Isometry3d& T_world_pose,
                                              const LaserScanParams& params, const builtin_interfaces::msg::Time& stamp,
                                              const std::string& frame_id) {
  return build_laser_scan(clouds, T_world_pose, params, stamp, frame_id);
}

sensor_msgs::msg::LaserScan to_ros_laser_scan_in_world(const sensor_msgs::msg::LaserScan& scan,
                                                      const sapphire::Isometry3d& T_world_pose, const std::string& world_frame) {
  if (!T_world_pose.matrix().allFinite()) {
    throw std::invalid_argument("laser scan pose must be finite");
  }

  struct WorldReading {
    double azimuth;
    double range;
    float intensity;
  };
  std::vector<WorldReading> readings;
  double azimuth_min = std::numeric_limits<double>::infinity();
  double azimuth_max = -std::numeric_limits<double>::infinity();
  double range_max = 0.0;
  for (std::size_t index = 0; index < scan.ranges.size(); ++index) {
    const float range = scan.ranges[index];
    if (!std::isfinite(range)) {
      continue;
    }
    const double azimuth = static_cast<double>(scan.angle_min) + static_cast<double>(index) * static_cast<double>(scan.angle_increment);
    // Where a consumer of the pose-frame scan draws this reading.
    const Eigen::Vector3d world = T_world_pose * Eigen::Vector3d(range * std::cos(azimuth), range * std::sin(azimuth), 0.0);
    const WorldReading reading{std::atan2(world.y(), world.x()), std::hypot(world.x(), world.y()),
                               index < scan.intensities.size() ? scan.intensities[index] : 0.0f};
    azimuth_min = std::min(azimuth_min, reading.azimuth);
    azimuth_max = std::max(azimuth_max, reading.azimuth);
    range_max = std::max(range_max, reading.range);
    readings.push_back(reading);
  }

  sensor_msgs::msg::LaserScan message;
  message.header.stamp = scan.header.stamp;
  message.header.frame_id = world_frame;
  if (readings.empty()) {
    return message;
  }

  double increment = kWorldScanAngleIncrement;
  const double span = azimuth_max - azimuth_min;
  if (span / increment + 1.0 > static_cast<double>(kMaximumWorldScanBins)) {
    increment = span / static_cast<double>(kMaximumWorldScanBins - 1);
  }
  const std::size_t bins = scan_bin_count(azimuth_min, azimuth_max, increment);

  ScanBins scan_bins(bins);
  for (const WorldReading& reading : readings) {
    scan_bins.keep_nearest(scan_bin_index(reading.azimuth, azimuth_min, increment, bins), reading.range, reading.intensity);
  }

  message.angle_min = static_cast<float>(azimuth_min);
  message.angle_max = static_cast<float>(azimuth_min + static_cast<double>(bins - 1) * increment);
  message.angle_increment = static_cast<float>(increment);
  message.range_min = 0.0f;
  message.range_max = static_cast<float>(std::max(1.0, range_max * kWorldScanRangeMargin));
  message.ranges = scan_bins.take_ranges();
  message.intensities = scan_bins.take_intensities();
  message.scan_time = scan.scan_time;
  message.time_increment = scan.time_increment;
  return message;
}

const char* datatype_label(uint8_t datatype) {
  switch (datatype) {
    case sensor_msgs::msg::PointField::INT8:
      return "I8";
    case sensor_msgs::msg::PointField::UINT8:
      return "U8";
    case sensor_msgs::msg::PointField::INT16:
      return "I16";
    case sensor_msgs::msg::PointField::UINT16:
      return "U16";
    case sensor_msgs::msg::PointField::INT32:
      return "I32";
    case sensor_msgs::msg::PointField::UINT32:
      return "U32";
    case sensor_msgs::msg::PointField::FLOAT32:
      return "F32";
    case sensor_msgs::msg::PointField::FLOAT64:
      return "F64";
    default:
      return "?";
  }
}

}  // namespace sapphire_ros2
