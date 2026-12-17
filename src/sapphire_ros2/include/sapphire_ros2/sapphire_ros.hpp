#pragma once

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sapphire/system/lidar_rig.hpp>

#include <atomic>
#include <builtin_interfaces/msg/time.hpp>
#include <condition_variable>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sapphire/system/pipeline.hpp>
#include <sapphire/common/cloud_decode.hpp>
#include <sapphire/system/lidar_input.hpp>
#include <sapphire_ros2/conversion.hpp>
#include <sapphire_ros2/scan_cycle.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <shared_mutex>
#include <string>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <thread>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

namespace sapphire_ros2 {

/// Sapphire ROS2 wrapper — LiDAR + IMU → odometry
/// Handles ROS data I/O + message conversion. Core algorithms in sapphire::Pipeline.
class SapphireRos : public rclcpp::Node {
 public:
  SapphireRos();
  ~SapphireRos() override;

  /// Stop sensor input, finish mapping, then write the TUM trajectory.
  /// Safe to call more than once. The first call runs finishMapping() and
  /// reports the write. A repeated call returns true.
  /// Returns false when the configured trajectory is empty or the write
  /// fails. An empty output path and a missing pipeline are successful.
  /// Must not be called from a sensor callback.
  bool saveTrajectory();

 private:
  void stopAcceptingSensorData();
  // ── Callbacks ─────────────────────────────────────────────────
  void lidar_callback(std::size_t index, const sensor_msgs::msg::PointCloud2& msg);
  void imu_callback(const sensor_msgs::msg::Imu& msg);
  void pgo_visualization_callback();

  // ── Helpers ───────────────────────────────────────────────────
  void wake_lidar_worker();
  void run_lidar_worker();
  void process_lidar_batches(bool flush);
  void publish_tracked_scan();
  void configure_s100(sapphire::LidarRig& rig, const std::string& file);
  void publish_elevation(const sapphire::OdometryResult& result);
  void publish_diagnostics(const sapphire::OdometryResult& result);
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  bool local_ = false;
  std::string odom_frame_, yaw_frame_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_pub_;
  double radius_sq_ = 0., min_z_ = 0., max_z_ = 0.;
  double max_accel_ = 0., max_gyro_ = 0.;
  ScanCycleBuffer elevation_cycle_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr optimized_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr constraints_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr prior_sub_;
  void prior_callback(const nav_msgs::msg::Odometry& m);
  void publish_odometry(const sapphire::OdometryResult& result);
  /// Send the odometry pose on TF.
  void broadcast_transform(const nav_msgs::msg::Odometry& message);
  /// Append the broadcast pose to the history the scan interpolates.
  void record_pose_sample(const nav_msgs::msg::Odometry& message);
  /// Buffer the deskewed batch of this scan and publish the scan cycle once
  /// every registered LiDAR has contributed, or once the cycle timed out.
  void publish_scan_cycle();
  /// Merge the buffered batches and publish the deskewed cloud and the 2D scan.
  void flush_scan_cycle();
  void publish_pgo_visualization();
  /// Replace the whole lidar-rate path with the latest per-keyframe replay.
  void publish_trajectory();
  /// Frame the odometry, TF, and the 2D scan are expressed in.
  const std::string& poseFrameName() const;
  void publishFinalOutputs(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                           const sapphire::MapTrajectory& trajectory);
  void publishPoseGraphView(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                            const builtin_interfaces::msg::Time& stamp, bool require_subscribers);

  // ── Publishers ───────────────────────────────────────────────
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_world_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pgo_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pgo_graph_pub_;
  rclcpp::TimerBase::SharedPtr pgo_visualization_timer_;

  // ── Subscriptions ────────────────────────────────────────────
  struct LidarStream {
    sapphire::LidarInput::Id id;
    std::string topic;
    sapphire::sensor::LidarTimeSession time;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription;
  };
  std::vector<LidarStream> lidar_streams_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::CallbackGroup::SharedPtr lidar_cb_group_;
  rclcpp::CallbackGroup::SharedPtr imu_cb_group_;

  // ── Core ─────────────────────────────────────────────────────
  std::string config_file_;
  std::string world_frame_ = "map";
  std::string lidar_frame_ = "lidar";
  std::string imu_frame_ = "imu";
  std::string base_frame_ = "base_link";
  std::string pose_frame_ = "lidar";
  double lidar_time_offset_s_ = 0.0;
  double imu_time_offset_s_ = 0.0;
  sapphire::Isometry3d T_pose_lidar_ = sapphire::Isometry3d::Identity();
  LaserScanParams laser_scan_params_;
  /// Publish the diagnostic scan re-expressed in world_frame. Mirrors the
  /// publish_laser_scan_world parameter default.
  bool publish_laser_scan_world_ = true;
  /// Batches of the scan cycle being collected. Only the lidar worker thread
  /// touches it, through publish_scan_cycle() and flush_scan_cycle(), so it
  /// needs no lock of its own.
  ScanCycleBuffer scan_cycle_;
  /// Every transform the node broadcast on TF, sorted by ascending stamp and
  /// trimmed to the last kPoseHistorySeconds.
  std::vector<PoseSample> pose_history_;
  std::mutex pose_history_mutex_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<sapphire::Pipeline> pipeline_;
  std::unique_ptr<sapphire::LidarInput> lidar_input_;
  double acceleration_scale_ = 1.0;
  std::filesystem::path trajectory_output_path_;
  std::atomic<bool> trajectory_saved_{false};
  std::atomic<bool> sensor_input_stopped_{false};
  std::shared_mutex callback_gate_;
  std::mutex lidar_work_mutex_;
  std::condition_variable lidar_work_ready_;
  bool lidar_work_pending_ = false;
  std::thread lidar_worker_;
  std::mutex odometry_publish_mutex_;
  int64_t last_tf_stamp_ns_ = 0;
  std::mutex trajectory_publish_mutex_;
  bool trajectory_published_ = false;
  sapphire::Isometry3d trajectory_last_pose_ = sapphire::Isometry3d::Identity();
  size_t trajectory_samples_published_ = 0;
  size_t trajectory_revision_published_ = 0;
};

}  // namespace sapphire_ros2
