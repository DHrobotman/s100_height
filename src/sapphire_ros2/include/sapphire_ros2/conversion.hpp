#pragma once

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <cstddef>
#include <cstdint>
#include <geometry_msgs/msg/pose.hpp>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <sapphire/common/cloud_decode.hpp>
#include <sapphire/common/types.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>

namespace sapphire_ros2 {

/// Half a turn in radians. The launch defaults for laser_scan_angle_min and
/// laser_scan_angle_max parse this same decimal.
constexpr double kPi = 3.141592653589793;

/// Default angular width of one scan bin: 0.25 degrees. The launch default for
/// laser_scan_angle_increment parses this same decimal, so the two agree bit for bit.
constexpr double kDefaultAngleIncrement = 0.004363323129985824;

/// Convert a ROS 2 timestamp to seconds without discarding nanoseconds.
double stamp_to_seconds(const builtin_interfaces::msg::Time& stamp);

/// Convert absolute seconds to a ROS 2 timestamp.
/// Throws std::invalid_argument for unsupported values.
builtin_interfaces::msg::Time stamp_from_seconds(double stamp);

/// Build the core's zero-copy view over a ROS PointCloud2 payload.
sapphire::sensor::CloudView make_cloud_view(const sensor_msgs::msg::PointCloud2& message);

/// Convert ROS IMU fields to the core IMU type.
sapphire::ImuData to_core_imu(const sensor_msgs::msg::Imu& message);

/// Materialize core points from a successful decode.
sapphire::PointCloudPtr to_core_cloud(const sapphire::sensor::DecodeResult& decoded, double time_offset_s = 0.0);

/// Convert a core isometry to a normalized ROS pose.
geometry_msgs::msg::Pose to_ros_pose(const sapphire::Isometry3d& transform);

/// Convert an odometry result with an explicit output frame.
nav_msgs::msg::Odometry to_ros_odometry(const sapphire::OdometryResult& result, const std::string& world_frame, const std::string& child_frame,
                                        const sapphire::Isometry3d& T_child_lidar = sapphire::Isometry3d::Identity());

/// Serialize the Sapphire point cloud directly to a self-describing
/// PointCloud2 message. The layout is x/y/z/intensity/timestamp.
sensor_msgs::msg::PointCloud2 to_ros_point_cloud(const sapphire::PointCloud& cloud, const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& frame_id);

/// World-frame clouds a message is built from. A scan cycle collects one batch
/// per LiDAR, and building the message straight from the batches avoids merging
/// them into a temporary cloud first.
using CloudBatch = std::vector<sapphire::PointCloudConstPtr>;

/// Serialize the batches of one scan cycle as a single PointCloud2 message.
sensor_msgs::msg::PointCloud2 to_ros_point_cloud(const CloudBatch& clouds, const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& frame_id);

/// Settings for the 2D scan projected out of the world-frame deskewed cloud.
///
/// Generic profiles use a gravity-aligned slab. S100 cuts in the calibrated body frame.
struct LaserScanParams {
  static LaserScanParams s100();
  bool height_in_pose_frame = false;
  /// Keep points with z >= z_ref - z_below, in metres. Must be >= 0.
  double z_below = 0.10;
  /// Keep points with z <= z_ref + z_above, in metres. Must be >= 0.
  double z_above = 1.0;
  /// Added to the pose origin z before the slab is applied, in metres.
  double z_offset = 0.0;
  /// Scan start angle in the pose frame, in radians. +X is angle 0, +Y is +pi/2.
  double angle_min = -kPi;
  /// Scan end angle in the pose frame, in radians.
  double angle_max = kPi;
  /// Angular width of one bin, in radians. Must be > 0.
  double angle_increment = kDefaultAngleIncrement;
  /// Readings below this range are dropped, in metres. Must be >= 0.
  double range_min = 0.3;
  /// Readings above this range are dropped, in metres. Must be > range_min.
  double range_max = 50.0;
};

/// Reject scan settings that cannot produce a usable message.
/// Throws std::invalid_argument. Called by to_ros_laser_scan().
void validate_laser_scan_params(const LaserScanParams& params);

/// Earliest and latest finite point timestamps of a cloud, in seconds.
struct PointStampBounds {
  double first = std::numeric_limits<double>::infinity();
  double last = -std::numeric_limits<double>::infinity();
};

/// Point timestamps of the cloud. Both bounds stay infinite when no point
/// carries a finite timestamp.
PointStampBounds point_stamp_bounds(const sapphire::PointCloud& cloud);

/// One transform of the pose stream the node broadcasts on TF.
struct PoseSample {
  double stamp = 0.0;
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
};

/// Interpolate the pose at `stamp` from a history sorted by ascending stamp.
///
/// The interpolation matches what a TF consumer computes for the same stamp:
/// linear for the translation, shortest-path slerp for the rotation. It returns
/// false, leaving `pose` untouched, when the history does not bracket `stamp`,
/// when the bracketing samples are further apart than `max_gap`, or when the
/// inputs are not usable. It never extrapolates.
bool interpolate_pose(const std::vector<PoseSample>& history, double stamp, double max_gap, sapphire::Isometry3d& pose);

/// Project the world-frame deskewed cloud into a 2D scan in the pose frame.
///
/// Points inside the selected height slab are binned by pose-frame azimuth. A bin
/// keeps the nearest reading; empty bins hold +inf. `intensities` carries the
/// intensity of the point that won the bin.
///
/// `scan_time` is the point-time span of the whole cloud. LaserScan has no
/// per-ray time array, so `time_increment` is the uniform approximation
/// `scan_time / ranges.size()`.
///
/// Throws std::invalid_argument for invalid params or a non-finite transform.
sensor_msgs::msg::LaserScan to_ros_laser_scan(const sapphire::PointCloud& cloud, const sapphire::Isometry3d& T_world_pose,
                                              const LaserScanParams& params, const builtin_interfaces::msg::Time& stamp,
                                              const std::string& frame_id);

/// Project the batches of one scan cycle into the same 2D scan. The batches are
/// read in place, so no merged cloud is built.
sensor_msgs::msg::LaserScan to_ros_laser_scan(const CloudBatch& clouds, const sapphire::Isometry3d& T_world_pose,
                                              const LaserScanParams& params, const builtin_interfaces::msg::Time& stamp,
                                              const std::string& frame_id);

/// Re-express a pose-frame scan in the world frame, for diagnostics.
///
/// Every finite reading is placed where a consumer of the pose-frame scan draws
/// it, `T_world_pose * (range * cos, range * sin, 0)`, and the resulting world
/// points are re-binned by azimuth around the world origin. A consumer of this
/// message therefore needs no transform, which makes it easy to compare the
/// scan against the world map.
///
/// Readings are quantised to the new bins, so a point can sit up to half an
/// angular bin away from where it started, and two readings that share a bin
/// keep only the nearer one. Azimuths are taken in [-pi, pi], so a scan that
/// straddles the seam spans nearly a full turn and its bins widen up to the cap.
/// The message reports range_min 0 so no reading is dropped on the way out.
///
/// Returns a message with no ranges when the input carries no finite reading;
/// the caller must check that before publishing.
sensor_msgs::msg::LaserScan to_ros_laser_scan_in_world(const sensor_msgs::msg::LaserScan& scan,
                                                      const sapphire::Isometry3d& T_world_pose, const std::string& world_frame);

const char* datatype_label(uint8_t datatype);

}  // namespace sapphire_ros2
