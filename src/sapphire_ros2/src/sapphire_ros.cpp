#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <thread>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <sapphire/common/config.hpp>
#include <sapphire/common/tum.hpp>
#include <sapphire/system/lidar_rig.hpp>
#include <sapphire_ros2/conversion.hpp>
#include <sapphire_ros2/sapphire_ros.hpp>
#include <stdexcept>
#include <string>
#include <utility>

namespace sapphire_ros2 {

namespace {

/// How long a scan cycle may wait for the remaining LiDARs. The gap between the
/// batches of one cycle is far below this, so a healthy cycle is never split.
constexpr double kScanCycleTimeout = 0.25;

/// The pose history covers this much time, so a cycle can always be bracketed.
constexpr double kPoseHistorySeconds = 3.0;

/// Widest accepted gap between the two poses that bracket a scan cycle stamp.
constexpr double kPoseBracketMaxGap = 0.1;

}  // namespace

SapphireRos::SapphireRos() : Node("sapphire_ros") {
  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] node starting");

  config_file_ = this->declare_parameter<std::string>("config_file", "");
  if (config_file_.empty()) {
    throw std::invalid_argument("config_file must not be empty");
  }
  world_frame_ = this->declare_parameter<std::string>("world_frame", "map");
  lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "lidar");
  imu_frame_ = this->declare_parameter<std::string>("imu_frame", "imu");
  pose_frame_ = this->declare_parameter<std::string>("pose_frame", "lidar");
  lidar_time_offset_s_ = this->declare_parameter<double>("lidar_time_offset", 0.0);
  imu_time_offset_s_ = this->declare_parameter<double>("imu_time_offset", 0.0);
  if (world_frame_.empty() || lidar_frame_.empty() || imu_frame_.empty()) {
    throw std::invalid_argument("world_frame, lidar_frame, and imu_frame must not be empty");
  }
  if (!std::isfinite(lidar_time_offset_s_) || !std::isfinite(imu_time_offset_s_)) {
    throw std::invalid_argument("sensor time offsets must be finite");
  }

  const auto sensor_file = this->declare_parameter<std::string>("sensor_file", "");
  auto rig = sapphire::loadLidarRig(config_file_, sensor_file);
  auto& config = rig.config;
  const auto calibration = declare_parameter<std::string>("calibration.file", "");
  local_ = !calibration.empty();
  if (declare_parameter("calibration.required", false) && !local_) throw std::invalid_argument("S100 calibration.file is required");
  odom_frame_ = world_frame_;
  if (local_) configure_s100(rig, calibration);
  const bool multi_lidar = local_ || rig.lidars.size() > 1;
  if (multi_lidar) {
    if (pose_frame_ != "lidar" && pose_frame_ != "base") {
      throw std::invalid_argument("multi-LiDAR pose_frame must be 'base'");
    }
    pose_frame_ = "base";
    if (!local_) base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    if (base_frame_.empty()) throw std::invalid_argument("base_frame must not be empty");
  } else if (pose_frame_ != "lidar" && pose_frame_ != "imu") {
    throw std::invalid_argument("pose_frame must be either 'lidar' or 'imu'");
  }
  config.methodB.map_directory = this->declare_parameter<std::string>("map_directory", "");
  trajectory_output_path_ = sapphire::trajectoryOutputPath(config);
  const std::string trajectory_output_override = this->declare_parameter<std::string>("trajectory_output", "");
  if (!trajectory_output_override.empty()) {
    trajectory_output_path_ = trajectory_output_override;
  }
  if (pose_frame_ == "imu") {
    T_pose_lidar_ = config.extrinsics.T_imu_lidar.inverse();
  }
  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] loaded algorithm config: %s", config_file_.c_str());
  if (trajectory_output_path_.empty()) {
    RCLCPP_INFO(this->get_logger(),
                "[sapphire_ros2] TUM trajectory dump is off "
                "(output.trajectory_dir is empty)");
  } else {
    RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] TUM trajectory will be saved on exit: %s", trajectory_output_path_.c_str());
  }
  pipeline_ = std::make_unique<sapphire::Pipeline>(config);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  lidar_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  imu_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto deskewed_qos = rclcpp::SensorDataQoS();
  deskewed_qos.keep_last(1);
  auto reliable_qos = rclcpp::QoS(10).reliable();

  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("sapphire/odometry", reliable_qos);
  if (local_) {
    optimized_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>("sapphire/pgo/map_from_odom", 5);
    constraints_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("sapphire/pgo/constraints", 1);
    if (declare_parameter("prior_pgo_enabled", false)) {
      prior_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          "sapphire/pgo/pcd_observation", reliable_qos, [this](const nav_msgs::msg::Odometry& m) { prior_callback(m); });
    }
  }
  auto trajectory_qos = rclcpp::QoS(1).reliable().transient_local();
  trajectory_pub_ = this->create_publisher<nav_msgs::msg::Path>("sapphire/trajectory", trajectory_qos);

  deskewed_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sapphire/deskewed", deskewed_qos);
  laser_scan_params_.z_below = this->declare_parameter<double>("laser_scan_z_below", laser_scan_params_.z_below);
  laser_scan_params_.z_above = this->declare_parameter<double>("laser_scan_z_above", laser_scan_params_.z_above);
  laser_scan_params_.z_offset = this->declare_parameter<double>("laser_scan_z_offset", laser_scan_params_.z_offset);
  laser_scan_params_.angle_min = this->declare_parameter<double>("laser_scan_angle_min", laser_scan_params_.angle_min);
  laser_scan_params_.angle_max = this->declare_parameter<double>("laser_scan_angle_max", laser_scan_params_.angle_max);
  laser_scan_params_.angle_increment = this->declare_parameter<double>("laser_scan_angle_increment", laser_scan_params_.angle_increment);
  laser_scan_params_.range_min = this->declare_parameter<double>("laser_scan_range_min", laser_scan_params_.range_min);
  laser_scan_params_.range_max = this->declare_parameter<double>("laser_scan_range_max", laser_scan_params_.range_max);
  validate_laser_scan_params(laser_scan_params_);
  laser_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("sapphire/laser_scan", deskewed_qos);
  publish_laser_scan_world_ = this->declare_parameter<bool>("publish_laser_scan_world", true);
  laser_scan_world_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("sapphire/laser_scan_world", deskewed_qos);
  auto visualization_qos = rclcpp::QoS(1).reliable().transient_local();
  pgo_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sapphire/pgo/map", visualization_qos);
  pgo_graph_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("sapphire/pgo/graph", visualization_qos);
  pgo_visualization_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this]() { pgo_visualization_callback(); }, lidar_cb_group_);

  acceleration_scale_ = rig.acceleration_scale;
  scan_cycle_.configure(rig.lidars.size(), kScanCycleTimeout);
  std::vector<sapphire::LidarInput::Source> sources;
  sources.reserve(rig.lidars.size());
  rclcpp::SubscriptionOptions lidar_options;
  lidar_options.callback_group = lidar_cb_group_;
  lidar_options.qos_overriding_options = rclcpp::QosOverridingOptions({rclcpp::QosPolicyKind::Reliability});
  const auto lidar_qos = rclcpp::SensorDataQoS().keep_last(32);
  for (const auto& lidar : rig.lidars) {
    sources.push_back(lidar.source);
    const auto index = lidar_streams_.size();
    auto subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar.topic, lidar_qos, [this, index](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { lidar_callback(index, *msg); }, lidar_options);
    lidar_streams_.push_back({lidar.source.id, lidar.topic, sapphire::makeLidarTimeSession(lidar.decode), std::move(subscription)});
  }
  lidar_input_ = std::make_unique<sapphire::LidarInput>(*pipeline_, std::move(sources));

  rclcpp::SubscriptionOptions imu_options;
  imu_options.callback_group = imu_cb_group_;
  imu_options.qos_overriding_options = lidar_options.qos_overriding_options;
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      rig.imu_topic, rclcpp::SensorDataQoS().keep_last(256), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imu_callback(*msg); }, imu_options);

  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] ready");
  lidar_worker_ = std::thread(&SapphireRos::run_lidar_worker, this);
}

SapphireRos::~SapphireRos() {
  try {
    (void)saveTrajectory();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] shutdown failed: %s", error.what());
  }
}

void SapphireRos::stopAcceptingSensorData() {
  {
    std::lock_guard work(lidar_work_mutex_);
    sensor_input_stopped_.store(true);
  }
  lidar_work_ready_.notify_one();
  lidar_worker_.join();

  // saveTrajectory() can run while the executor is still spinning. Wait for
  // callbacks that started before the stop request to queue their last points.
  {
    std::unique_lock callbacks(callback_gate_);
    lidar_streams_.clear();
    imu_sub_.reset();
    prior_sub_.reset();
  }
  pgo_visualization_timer_->cancel();
  process_lidar_batches(true);
  const auto stats = lidar_input_->stats();
  RCLCPP_INFO(this->get_logger(), "LiDAR input: packets=%zu batches=%zu joint=%zu abnormal=%zu overflow_points=%zu",
              stats.input_frames, stats.batches, stats.multi_lidar_batches, stats.abnormal.frames, stats.overflow_points);
}

bool SapphireRos::saveTrajectory() {
  if (trajectory_saved_.exchange(true)) {
    return true;
  }
  stopAcceptingSensorData();
  if (!pipeline_) {
    return true;
  }

  pipeline_->finishMapping();
  const sapphire::PoseGraphSnapshot snapshot = pipeline_->poseGraphSnapshot();
  const sapphire::PointCloudConstPtr map = pipeline_->latestPoseGraphMap();
  sapphire::MapTrajectory trajectory = pipeline_->mapTrajectory();
  publishFinalOutputs(snapshot, map, trajectory);
  if (trajectory_output_path_.empty()) {
    return true;
  }

  for (sapphire::MapTrajectorySample& sample : trajectory.samples) {
    sample.T_map_lidar = sample.T_map_lidar * T_pose_lidar_;
  }
  const sapphire::TrajectorySaveReport report = sapphire::saveMapTrajectory(trajectory_output_path_, trajectory);
  switch (report.status) {
    case sapphire::TrajectorySaveStatus::NotConfigured:
      return true;
    case sapphire::TrajectorySaveStatus::Empty:
      RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] empty TUM trajectory for %s", trajectory_output_path_.c_str());
      return false;
    case sapphire::TrajectorySaveStatus::Written:
      RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] wrote %zu TUM poses to %s", report.result.written, trajectory_output_path_.c_str());
      if (report.result.skipped > 0) {
        RCLCPP_WARN(this->get_logger(),
                    "[sapphire_ros2] skipped %zu trajectory poses with "
                    "non-finite values or non-increasing timestamps",
                    report.result.skipped);
      }
      return true;
    case sapphire::TrajectorySaveStatus::IoFailure:
      RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] failed to write TUM trajectory: %s", report.error.c_str());
      return false;
  }
  return false;
}

void SapphireRos::wake_lidar_worker() {
  {
    std::lock_guard lock(lidar_work_mutex_);
    lidar_work_pending_ = true;
  }
  lidar_work_ready_.notify_one();
}

void SapphireRos::process_lidar_batches(bool flush) {
  using Result = sapphire::LidarInput::BatchResult;
  for (;;) {
    pipeline_->requestFullDeskew(elevation_pub_ && elevation_pub_->get_subscription_count() > 0);
    const auto result = lidar_input_->processNextBatch(flush);
    if (result == Result::empty) {
      return;
    }
    if (result == Result::corrected) {
      publish_tracked_scan();
    }
  }
}

void SapphireRos::run_lidar_worker() {
  for (;;) {
    {
      std::unique_lock lock(lidar_work_mutex_);
      lidar_work_ready_.wait(lock, [this] { return sensor_input_stopped_.load() || lidar_work_pending_; });
      if (sensor_input_stopped_.load()) {
        return;
      }
      lidar_work_pending_ = false;
    }
    try {
      process_lidar_batches(false);
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] LiDAR processing failed: %s", error.what());
    }
  }
}

void SapphireRos::lidar_callback(std::size_t index, const sensor_msgs::msg::PointCloud2& msg) {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  auto& stream = lidar_streams_[index];
  try {
    const auto raw_points = static_cast<std::size_t>(msg.width) * msg.height;
    if (lidar_input_->discardAbnormalPacket(stream.id, raw_points)) {
      return;
    }
    const auto view = make_cloud_view(msg);
    if (!std::isfinite(view.header_stamp)) {
      return;
    }
    const auto decoded = stream.time.decode(view);
    if (lidar_input_->discardAbnormalPacket(stream.id, raw_points, decoded.points.size())) {
      return;
    }

    auto time = stream.time;
    const auto classified = time.commit(decoded);
    if (!classified.accept) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Dropping %s: %s", stream.topic.c_str(), classified.drop_reason.c_str());
      return;
    }
    if (!lidar_input_->queuePacket(stream.id, to_core_cloud(decoded, lidar_time_offset_s_), raw_points)) {
      return;
    }
    stream.time = std::move(time);
    if (classified.just_locked) {
      RCLCPP_INFO(this->get_logger(), "%s point time: field=%s unit=%s ref=%s span=%.6f s", stream.topic.c_str(),
                  decoded.time.field.c_str(), stream.time.config().time_unit.c_str(), stream.time.config().time_ref.c_str(), decoded.time.span_s);
    } else if (classified.warn_span_ratio) {
      RCLCPP_WARN(this->get_logger(), "%s scan duration changed from %.6f to %.6f s", stream.topic.c_str(), classified.locked_span_s, classified.span_s);
    }
    if (classified.warn_header_mismatch) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "%s point/header offset: %.6f s", stream.topic.c_str(),
                           classified.header_offset_s);
    }
    wake_lidar_worker();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] LiDAR input on %s failed: %s", stream.topic.c_str(), error.what());
  }
}

void SapphireRos::imu_callback(const sensor_msgs::msg::Imu& msg) {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  try {
    auto reading = to_core_imu(msg);
    reading.stamp += imu_time_offset_s_;
    reading.accel *= acceleration_scale_;
    if (local_ && (!reading.isFinite() || reading.accel.norm() > max_accel_ || reading.gyro.norm() > max_gyro_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Skipping invalid S100 IMU sample");
      return;
    }
    pipeline_->pushImu(reading);
    if (const auto propagated = pipeline_->latestPropagatedResult(local_)) {
      publish_odometry(*propagated);
    }
    wake_lidar_worker();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] IMU input failed: %s", error.what());
  }
}

void SapphireRos::publish_tracked_scan() {
  const auto result = pipeline_->latestResult(local_);
  if (!result.converged) return;
  const auto propagated = pipeline_->latestPropagatedResult(local_);
  publish_odometry(propagated.value_or(result));
  if (elevation_pub_) publish_elevation(result);
  if (diagnostics_pub_) publish_diagnostics(result);
  publish_scan_cycle();
  publish_trajectory();
}

const std::string& SapphireRos::poseFrameName() const {
  return pose_frame_ == "base" ? base_frame_ : (pose_frame_ == "imu" ? imu_frame_ : lidar_frame_);
}

void SapphireRos::publish_odometry(const sapphire::OdometryResult& result) {
  const auto msg = to_ros_odometry(result, odom_frame_, poseFrameName(), T_pose_lidar_);
  const int64_t stamp_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL + static_cast<int64_t>(msg.header.stamp.nanosec);

  // Lock order: odometry_publish_mutex_ before pose_history_mutex_. The scan
  // path only ever takes the latter.
  std::lock_guard<std::mutex> lock(odometry_publish_mutex_);
  if (stamp_ns <= last_tf_stamp_ns_) {
    return;
  }
  last_tf_stamp_ns_ = stamp_ns;
  odom_pub_->publish(msg);

  broadcast_transform(msg);
  record_pose_sample(msg);
}

void SapphireRos::broadcast_transform(const nav_msgs::msg::Odometry& msg) {
  geometry_msgs::msg::TransformStamped transform;
  transform.header = msg.header;
  transform.child_frame_id = msg.child_frame_id;
  transform.transform.translation.x = msg.pose.pose.position.x;
  transform.transform.translation.y = msg.pose.pose.position.y;
  transform.transform.translation.z = msg.pose.pose.position.z;
  transform.transform.rotation = msg.pose.pose.orientation;
  tf_broadcaster_->sendTransform(transform);
  if (!local_) return;
  transform.child_frame_id = yaw_frame_;
  const auto& q = msg.pose.pose.orientation;
  const double yaw = std::atan2(2.*(q.w*q.z + q.x*q.y), 1.-2.*(q.y*q.y + q.z*q.z));
  transform.transform.rotation.x = transform.transform.rotation.y = 0.;
  transform.transform.rotation.z = std::sin(0.5*yaw);
  transform.transform.rotation.w = std::cos(0.5*yaw);
  tf_broadcaster_->sendTransform(transform);
  const auto correction = to_ros_pose(pipeline_->mapFromOdom());
  transform.header.frame_id = world_frame_;
  transform.child_frame_id = odom_frame_;
  transform.transform.translation.x = correction.position.x;
  transform.transform.translation.y = correction.position.y;
  transform.transform.translation.z = correction.position.z;
  transform.transform.rotation = correction.orientation;
  tf_broadcaster_->sendTransform(transform);
  // A separate topic, never a second TF authority. Stamp the correction with
  // the odometry sample on which it first becomes available.
  if (optimized_pub_ && optimized_pub_->get_subscription_count()) {
    const auto optimized = to_ros_pose(pipeline_->optimizedMapFromOdom());
    transform.transform.translation.x = optimized.position.x;
    transform.transform.translation.y = optimized.position.y;
    transform.transform.translation.z = optimized.position.z;
    transform.transform.rotation = optimized.orientation;
    optimized_pub_->publish(transform);
  }
}

void SapphireRos::prior_callback(const nav_msgs::msg::Odometry& m) {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load() || m.header.frame_id != world_frame_ || m.child_frame_id != odom_frame_) return;
  const auto stamp = stamp_to_seconds(m.header.stamp);
  const auto& q = m.pose.pose.orientation;
  const Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
  if (!(std::abs(r.norm() - 1.) < .001)) return;
  const auto& p = m.pose.pose.position;
  auto observed = sapphire::Isometry3d::Identity();
  observed.linear() = r.normalized().toRotationMatrix();
  observed.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  sapphire::Isometry3d body;
  {
    std::lock_guard lock(pose_history_mutex_);
    if (pose_history_.empty() || pose_history_.back().stamp - stamp > .5 ||
        !interpolate_pose(pose_history_, stamp, kPoseBracketMaxGap, body)) return;
  }
  const auto change = (pipeline_->optimizedMapFromOdom() * body).inverse() * observed * body;
  if (!change.matrix().allFinite() || change.translation().norm() > .2 || Eigen::AngleAxisd(change.linear()).angle() > .08) {
    RCLCPP_WARN(get_logger(), "Rejected inconsistent PCD observation at %.6f", stamp);
    return;
  }
  const auto& cov = m.pose.covariance;
  for (size_t i = 0; i < cov.size(); ++i) {
    const auto expected = (i % 7 != 0) ? 0. : (i < 21 ? cov[0] : cov[21]);
    if (!std::isfinite(cov[i]) || cov[i] != expected) return;
  }
  const bool queued = pipeline_->queuePrior(stamp, observed, std::sqrt(cov[0]), std::sqrt(cov[21]));
  RCLCPP_INFO(get_logger(), "PCD observation stamp=%.6f queued=%d", stamp, static_cast<int>(queued));
}

void SapphireRos::record_pose_sample(const nav_msgs::msg::Odometry& msg) {
  // Keep exactly what TF carries, so interpolating this history at a scan stamp
  // reproduces the transform a consumer computes for the same stamp.
  PoseSample sample;
  sample.stamp = stamp_to_seconds(msg.header.stamp);
  sample.translation = Eigen::Vector3d(msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z);
  sample.rotation = Eigen::Quaterniond(msg.pose.pose.orientation.w, msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                                       msg.pose.pose.orientation.z);
  std::lock_guard<std::mutex> history_lock(pose_history_mutex_);
  pose_history_.push_back(sample);
  const double cutoff = sample.stamp - kPoseHistorySeconds;
  const auto first = std::find_if(pose_history_.begin(), pose_history_.end(),
                                  [cutoff](const PoseSample& entry) { return entry.stamp >= cutoff; });
  if (first != pose_history_.begin()) {
    pose_history_.erase(pose_history_.begin(), first);
  }
}

void SapphireRos::publish_trajectory() {
  if (!trajectory_pub_) {
    return;
  }

  // Lidar callbacks and the visualization timer both publish. Keep the
  // read, the freshness check, and the send under one lock so an older
  // snapshot cannot replace a path that already includes a later loop.
  std::lock_guard<std::mutex> lock(trajectory_publish_mutex_);
  const sapphire::MapTrajectory trajectory = pipeline_->mapTrajectory();
  if (trajectory.samples.empty()) {
    return;
  }
  const bool newer_revision = trajectory.revision > trajectory_revision_published_;
  const bool more_samples = trajectory.revision == trajectory_revision_published_ && trajectory.samples.size() > trajectory_samples_published_;
  const auto& last_pose = trajectory.samples.back().T_map_lidar;
  const bool corrected = trajectory.revision == trajectory_revision_published_ && trajectory.samples.size() == trajectory_samples_published_ &&
                         last_pose.matrix() != trajectory_last_pose_.matrix();
  if (trajectory_published_ && !newer_revision && !more_samples && !corrected) {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = world_frame_;
  path.header.stamp = stamp_from_seconds(trajectory.samples.back().stamp);
  path.poses.reserve(trajectory.samples.size());
  for (const sapphire::MapTrajectorySample& sample : trajectory.samples) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = world_frame_;
    pose.header.stamp = stamp_from_seconds(sample.stamp);
    pose.pose = to_ros_pose(sample.T_map_lidar * T_pose_lidar_);
    path.poses.push_back(std::move(pose));
  }
  trajectory_pub_->publish(path);
  trajectory_published_ = true;
  trajectory_last_pose_ = last_pose;
  trajectory_samples_published_ = trajectory.samples.size();
  trajectory_revision_published_ = trajectory.revision;
}

void SapphireRos::publishFinalOutputs(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                                        const sapphire::MapTrajectory& trajectory) {
  if (trajectory_pub_ && !trajectory.samples.empty()) {
    nav_msgs::msg::Path path;
    path.header.frame_id = world_frame_;
    path.header.stamp = stamp_from_seconds(trajectory.samples.back().stamp);
    path.poses.reserve(trajectory.samples.size());
    for (const sapphire::MapTrajectorySample& sample : trajectory.samples) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = world_frame_;
      pose.header.stamp = stamp_from_seconds(sample.stamp);
      pose.pose = to_ros_pose(sample.T_map_lidar * T_pose_lidar_);
      path.poses.push_back(std::move(pose));
    }
    std::lock_guard<std::mutex> lock(trajectory_publish_mutex_);
    trajectory_pub_->publish(path);
    trajectory_published_ = true;
    trajectory_last_pose_ = trajectory.samples.back().T_map_lidar;
    trajectory_samples_published_ = trajectory.samples.size();
    trajectory_revision_published_ = trajectory.revision;
  }
  publishPoseGraphView(snapshot, map, static_cast<builtin_interfaces::msg::Time>(this->now()), false);
}

void SapphireRos::publishPoseGraphView(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                                       const builtin_interfaces::msg::Time& stamp, bool require_subscribers) {
  // Export the actual accepted factors, not graph marker endpoints. Each
  // covariance is in GTSAM tangent order (rotation, translation), row major.
  if (constraints_pub_ && constraints_pub_->get_subscription_count() && !snapshot.optimized_poses.empty()) {
    std_msgs::msg::Float64MultiArray out;
    out.layout.dim.resize(2);
    auto& rows = out.layout.dim[0];
    auto& cols = out.layout.dim[1];
    rows.label = "sapphire_loop_v1";
    rows.size = snapshot.loop_edges.size();
    cols.label = "src,dst,src_s,dst_s,global,xyz,xyzw,cov6x6";
    cols.size = cols.stride = 48;
    rows.stride = rows.size * cols.size;
    out.data.reserve(rows.stride);
    for (const auto& edge : snapshot.loop_edges) {
      const auto t = edge.target_from_source.translation();
      const Eigen::Quaterniond q(edge.target_from_source.linear());
      out.data.insert(out.data.end(), {double(edge.source), double(edge.target), edge.source_stamp, edge.target_stamp,
                                      double(edge.global), t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()});
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) out.data.push_back(edge.covariance(r, c));
    }
    constraints_pub_->publish(out);
  }
  const bool publish_graph = pgo_graph_pub_ && (!require_subscribers || pgo_graph_pub_->get_subscription_count() > 0);
  if (publish_graph && !snapshot.optimized_poses.empty()) {
      visualization_msgs::msg::Marker odometry_edges;
      odometry_edges.header.stamp = stamp;
      odometry_edges.header.frame_id = world_frame_;
      odometry_edges.ns = "odometry_edges";
      odometry_edges.id = 0;
      odometry_edges.type = visualization_msgs::msg::Marker::LINE_LIST;
      odometry_edges.action = visualization_msgs::msg::Marker::ADD;
      odometry_edges.pose.orientation.w = 1.0;
      odometry_edges.scale.x = 0.05;
      odometry_edges.color.r = 0.1f;
      odometry_edges.color.g = 0.8f;
      odometry_edges.color.b = 0.2f;
      odometry_edges.color.a = 1.0f;
      odometry_edges.points.reserve((snapshot.optimized_poses.size() - 1) * 2);

      auto graph_point = [](const sapphire::Isometry3d& pose) {
        geometry_msgs::msg::Point point;
        point.x = pose.translation().x();
        point.y = pose.translation().y();
        point.z = pose.translation().z();
        return point;
      };
      for (size_t i = 1; i < snapshot.optimized_poses.size(); ++i) {
        odometry_edges.points.push_back(graph_point(snapshot.optimized_poses[i - 1]));
        odometry_edges.points.push_back(graph_point(snapshot.optimized_poses[i]));
      }

      visualization_msgs::msg::Marker loop_edges;
      loop_edges.header = odometry_edges.header;
      loop_edges.ns = "loop_edges";
      loop_edges.id = 0;
      loop_edges.type = visualization_msgs::msg::Marker::LINE_LIST;
      loop_edges.action = visualization_msgs::msg::Marker::ADD;
      loop_edges.pose.orientation.w = 1.0;
      loop_edges.scale.x = 0.12;
      loop_edges.color.r = 1.0f;
      loop_edges.color.g = 0.1f;
      loop_edges.color.b = 0.1f;
      loop_edges.color.a = 1.0f;
      loop_edges.points.reserve(snapshot.loop_edges.size() * 2);
      for (const sapphire::PoseGraphEdge& edge : snapshot.loop_edges) {
        if (edge.source >= snapshot.optimized_poses.size() || edge.target >= snapshot.optimized_poses.size()) {
          continue;
        }
        loop_edges.points.push_back(graph_point(snapshot.optimized_poses[edge.source]));
        loop_edges.points.push_back(graph_point(snapshot.optimized_poses[edge.target]));
      }

      visualization_msgs::msg::Marker nodes;
      nodes.header = odometry_edges.header;
      nodes.ns = "nodes";
      nodes.id = 0;
      nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      nodes.action = visualization_msgs::msg::Marker::ADD;
      nodes.pose.orientation.w = 1.0;
      nodes.scale.x = 0.15;
      nodes.scale.y = 0.15;
      nodes.scale.z = 0.15;
      nodes.color.r = 0.1f;
      nodes.color.g = 0.4f;
      nodes.color.b = 1.0f;
      nodes.color.a = 1.0f;
      nodes.points.reserve(snapshot.optimized_poses.size());
      for (const sapphire::Isometry3d& pose : snapshot.optimized_poses) {
        nodes.points.push_back(graph_point(pose));
      }

      visualization_msgs::msg::MarkerArray graph;
      graph.markers.push_back(std::move(odometry_edges));
      graph.markers.push_back(std::move(loop_edges));
      graph.markers.push_back(std::move(nodes));
      pgo_graph_pub_->publish(graph);
  }

  const bool publish_map = pgo_map_pub_ && (!require_subscribers || pgo_map_pub_->get_subscription_count() > 0);
  if (publish_map && map && !map->empty()) {
    pgo_map_pub_->publish(to_ros_point_cloud(*map, stamp, world_frame_));
  }
}

void SapphireRos::publish_pgo_visualization() {
  publish_trajectory();
  const auto stamp = static_cast<builtin_interfaces::msg::Time>(this->now());
  sapphire::PoseGraphSnapshot snapshot;
  sapphire::PointCloudConstPtr map;
  if ((pgo_graph_pub_ && pgo_graph_pub_->get_subscription_count() > 0) ||
      (constraints_pub_ && constraints_pub_->get_subscription_count())) {
    pipeline_->requestPoseGraphSnapshot();
    snapshot = pipeline_->poseGraphSnapshot();
  }
  if (pgo_map_pub_ && pgo_map_pub_->get_subscription_count() > 0) {
    pipeline_->requestPoseGraphMap();
    map = pipeline_->latestPoseGraphMap();
  }
  publishPoseGraphView(snapshot, map, stamp, true);
}

void SapphireRos::pgo_visualization_callback() {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  try {
    publish_pgo_visualization();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] PGO visualization failed: %s", error.what());
  }
}

void SapphireRos::publish_scan_cycle() {
  const bool want_deskewed = deskewed_pub_->get_subscription_count() > 0;
  const bool want_scan = laser_scan_pub_->get_subscription_count() > 0;
  const bool want_world_scan = publish_laser_scan_world_ && laser_scan_world_pub_->get_subscription_count() > 0;
  if (!want_deskewed && !want_scan && !want_world_scan) {
    scan_cycle_.clear();
    return;
  }

  auto cloud = pipeline_->latestDeskewed(local_);
  if (!cloud || cloud->points.empty()) return;

  // A rig emits one batch per LiDAR, so the batches of one cycle are collected
  // and published as one merged cloud and one merged scan.
  const double now_s = this->now().seconds();
  if (scan_cycle_.timed_out(now_s)) {
    flush_scan_cycle();
  }
  // Read the batch timestamp before the cloud is moved: the arguments of one
  // call are evaluated in an unspecified order, so moving and reading the same
  // cloud in one expression can dereference an emptied pointer.
  const double last_point_stamp = point_stamp_bounds(*cloud).last;
  scan_cycle_.add(std::move(cloud), last_point_stamp, now_s);

  if (scan_cycle_.complete()) {
    flush_scan_cycle();
  }
}

void SapphireRos::flush_scan_cycle() {
  if (scan_cycle_.empty()) return;

  // The merged cloud is one snapshot of the world, so it carries one timestamp:
  // the latest point of its newest batch.
  const ScanCycle cycle = scan_cycle_.release();
  const double stamp = cycle.stamp;
  const std::size_t batches = cycle.batches.size();
  std::size_t points = 0;
  for (const auto& cloud : cycle.batches) {
    points += cloud->points.size();
  }

  // The scan is projected with the transform a consumer reads from TF at the
  // same stamp, so the two can never disagree. No extrapolation: a cycle whose
  // stamp is not bracketed closely enough is dropped instead of guessed.
  sapphire::Isometry3d T_world_pose = sapphire::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(pose_history_mutex_);
    if (!interpolate_pose(pose_history_, stamp, kPoseBracketMaxGap, T_world_pose)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "[sapphire_ros2] skipping scan cycle: no pose within %.3f s of the cloud stamp %.3f",
                           kPoseBracketMaxGap, stamp);
      scan_cycle_.clear();
      return;
    }
  }

  const auto stamp_msg = stamp_from_seconds(stamp);
  if (deskewed_pub_->get_subscription_count() > 0) {
    deskewed_pub_->publish(to_ros_point_cloud(cycle.batches, stamp_msg, odom_frame_));
  }

  // The pose-frame scan feeds both its own topic and the diagnostic world-frame
  // scan, so it is built whenever either of them has a subscriber.
  const bool want_scan = laser_scan_pub_->get_subscription_count() > 0;
  const bool want_world_scan = publish_laser_scan_world_ && laser_scan_world_pub_->get_subscription_count() > 0;
  if (!want_scan && !want_world_scan) return;

  auto message = to_ros_laser_scan(cycle.batches, T_world_pose, laser_scan_params_, stamp_msg,
                                   local_ ? "base_link" : poseFrameName());
  // All deskewed S100 returns share the same body pose, including both LiDARs.
  if (local_) message.time_increment = 0.0f;
  if (want_scan) {
    laser_scan_pub_->publish(message);
  }

  // Diagnostic: the same scan re-expressed in world_frame, so it can be compared
  // against the world map without any transform on the consumer side.
  if (want_world_scan) {
    const auto world_message = to_ros_laser_scan_in_world(message, T_world_pose, odom_frame_);
    if (!world_message.ranges.empty()) {
      laser_scan_world_pub_->publish(world_message);
    }
  }

  std::size_t returns = 0;
  for (const float range : message.ranges) {
    if (std::isfinite(range)) ++returns;
  }
  // Per-cycle diagnostics stay out of the terminal by default; raise the logger
  // to debug (--ros-args --log-level sapphire_ros:=debug) to see them again.
  RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                       "[sapphire_ros2] scan cycle: %zu/%zu LiDAR batches, %zu points, stamp=%.3f, z_offset=%.3f m, %zu/%zu bins with a return",
                       batches, scan_cycle_.lidar_count(), points, stamp,
                       laser_scan_params_.z_offset,
                       returns, message.ranges.size());
}

}  // namespace sapphire_ros2
