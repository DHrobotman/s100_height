#include <yaml-cpp/yaml.h>

#include <cmath>
#include <iomanip>
#include <sapphire_ros2/sapphire_ros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sstream>

namespace sapphire_ros2 {
namespace {
sapphire::Isometry3d loadCalibratedTransform(const YAML::Node& root, const std::string& key) {
  const YAML::Node value = root["extrinsic_transforms"][key];
  if (!value || !value.IsSequence() || value.size() != 4) {
    throw std::runtime_error("missing 4x4 extrinsic_transforms." + key);
  }

  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  for (size_t row = 0; row < 4; ++row) {
    if (!value[row].IsSequence() || value[row].size() != 4) {
      throw std::runtime_error("extrinsic_transforms." + key + " is not a 4x4 matrix");
    }
    for (size_t col = 0; col < 4; ++col) {
      matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) = value[row][col].as<double>();
    }
  }

  if (!matrix.allFinite() || (matrix.row(3) - Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)).norm() > 1e-6) {
    throw std::runtime_error("extrinsic_transforms." + key + " is not a finite SE(3) matrix");
  }

  const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
  if (std::abs(rotation.determinant() - 1.0) > 1e-3 || (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 1e-3) {
    throw std::runtime_error("extrinsic_transforms." + key + " rotation is invalid");
  }

  sapphire::Isometry3d transform = sapphire::Isometry3d::Identity();
  transform.linear() = Eigen::Quaterniond(rotation).normalized().toRotationMatrix();
  transform.translation() = matrix.topRightCorner<3, 1>();
  return transform;
}

}  // namespace

void SapphireRos::configure_s100(sapphire::LidarRig& rig, const std::string& file) {
  const auto mode = declare_parameter<std::string>("lidar_mode", "dual");
  if (mode != "dual" && mode != "front") throw std::invalid_argument("lidar_mode must be front or dual");
  if (rig.lidars.size() != 2 || rig.lidars[0].source.id != 0 || rig.lidars[1].source.id != 1)
    throw std::invalid_argument("S100 needs front and rear AIRY profiles in ID order");
  // Use only the AIRY decoding and noise settings from the profile. The S100
  // calibration and front IMU replace the reference robot's mounts and rear IMU.
  const auto yaml = YAML::LoadFile(file);
  const auto base_imu = loadCalibratedTransform(yaml, "imu_front_to_base");
  const auto base_front = base_imu * loadCalibratedTransform(yaml, "lidar_front_to_imu_front");
  rig.config.extrinsics.T_imu_lidar = base_imu.inverse();
  rig.lidars[0].source.T_reference_lidar = base_front;
  rig.lidars[0].topic = "lidar/points";
  if (mode == "dual") {
    rig.lidars[1].source.T_reference_lidar = base_front * loadCalibratedTransform(yaml, "lidar_back_to_lidar_front");
    rig.lidars[1].topic = "lidar/rear_points";
  } else {
    rig.lidars.resize(1);
    rig.lidars.front().overlaps.clear();
  }
  rig.imu_topic = "imu/data";
  rig.acceleration_scale = declare_parameter("acc_scale", 9.80665);
  max_accel_ = declare_parameter("imu_guard.max_accel_mps2", 120.);
  max_gyro_ = declare_parameter("imu_guard.max_gyro_radps", 20.);
  const auto parent = declare_parameter<std::string>("parent_map_frame", "map");
  world_frame_ = declare_parameter<std::string>("map_frame", "sapphire_map");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "sapphire_odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "sapphire_base_link");
  yaw_frame_ = declare_parameter<std::string>("base_yaw_frame", "base_yaw");
  laser_scan_params_ = LaserScanParams::s100();
  if (world_frame_.empty() || odom_frame_.empty() || base_frame_.empty() || yaw_frame_.empty() || odom_frame_ == world_frame_ ||
      odom_frame_ == base_frame_ || yaw_frame_ == base_frame_)
    throw std::invalid_argument("invalid S100 TF frames");

  const auto radius = declare_parameter("elevation_cloud.max_radius", 5.5);
  min_z_ = declare_parameter("elevation_cloud.min_z", -1.5);
  max_z_ = declare_parameter("elevation_cloud.max_z", 1.5);
  for (double x : {radius, rig.acceleration_scale, max_accel_, max_gyro_})
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("invalid radius, IMU scale or limit");
  if (!std::isfinite(min_z_) || !std::isfinite(max_z_) || min_z_ >= max_z_) throw std::invalid_argument("invalid elevation height bounds");
  radius_sq_ = radius * radius;
  if (declare_parameter("elevation_cloud.enabled", true)) {
    elevation_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("sapphire/elevation_cloud", rclcpp::SensorDataQoS());
    elevation_cycle_.configure(rig.lidars.size(), 0.25);
  }

  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("sapphire/diagnostics", 10);
  static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
  auto link = [this](const std::string& from, const std::string& to, const sapphire::Isometry3d& t) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = from;
    tf.header.stamp = now();
    tf.child_frame_id = to;
    tf.transform.translation.x = t.translation().x();
    tf.transform.translation.y = t.translation().y();
    tf.transform.translation.z = t.translation().z();
    tf.transform.rotation = to_ros_pose(t).orientation;
    static_tf_->sendTransform(tf);
  };
  link(base_frame_, lidar_frame_, base_front);
  // Both names refer to the body origin and axes in the S100 calibration.
  if (base_frame_ != "base_link") link(base_frame_, "base_link", sapphire::Isometry3d::Identity());
  if (!parent.empty() && parent != world_frame_) link(parent, world_frame_, sapphire::Isometry3d::Identity());
  if (yaw_frame_ != "base_link_fix") link(yaw_frame_, "base_link_fix", sapphire::Isometry3d::Identity());
  RCLCPP_INFO(get_logger(), "S100 %s with front IMU, extrinsics from %s", mode.c_str(), file.c_str());
}

void SapphireRos::publish_elevation(const sapphire::OdometryResult& result) {
  if (!elevation_pub_->get_subscription_count()) {
    elevation_cycle_.clear();
    return;
  }
  const auto scan = pipeline_->fullScan();
  if (!scan.cloud || scan.stamp != result.stamp) return;
  const double time = now().seconds();
  // A batch has its own corrected IMU end pose, including when the two
  // scanners finish at different times. Crop before joining the batches.
  auto kept = std::make_shared<sapphire::PointCloud>();
  kept->reserve(scan.cloud->size());
  const auto origin = result.T_world_lidar.translation();
  for (const auto& point : *scan.cloud) {
    const Eigen::Vector3d xyz = scan.odom_from_imu * point.getVector3fMap().cast<double>();
    const Eigen::Vector3d d = xyz - origin;
    if (!d.allFinite() || d.head<2>().squaredNorm() > radius_sq_ || d.z() < min_z_ || d.z() > max_z_) continue;
    kept->push_back(point);
    kept->back().getVector3fMap() = xyz.cast<float>();
  }
  auto flush = [this] {
    const auto cycle = elevation_cycle_.release();
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = odom_frame_;
    msg.header.stamp = stamp_from_seconds(cycle.stamp);
    sensor_msgs::PointCloud2Modifier mod(msg);
    using Field = sensor_msgs::msg::PointField;
    mod.setPointCloud2Fields(3, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32);
    size_t n = 0;
    for (const auto& batch : cycle.batches) n += batch->size();
    msg.height = 1;
    mod.resize(n);
    msg.is_dense = true;
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
    for (const auto& batch : cycle.batches)
      for (const auto& p : *batch) {
        *x = p.x;
        *y = p.y;
        *z = p.z;
        ++x;
        ++y;
        ++z;
      }
    elevation_pub_->publish(std::move(msg));
  };
  if (elevation_cycle_.timed_out(time)) flush();
  elevation_cycle_.add(std::move(kept), scan.stamp, time);
  if (elevation_cycle_.complete()) flush();
}
namespace {

template <typename T>
diagnostic_msgs::msg::KeyValue diagnosticValue(const std::string& key, const T& value) {
  std::ostringstream stream;
  stream << std::setprecision(8) << value;
  diagnostic_msgs::msg::KeyValue output;
  output.key = key;
  output.value = stream.str();
  return output;
}

std::string vectorString(const Eigen::Vector3d& value) {
  std::ostringstream stream;
  stream << std::setprecision(8) << value.x() << "," << value.y() << "," << value.z();
  return stream.str();
}

}  // namespace

void SapphireRos::publish_diagnostics(const sapphire::OdometryResult& result) {
  if (diagnostics_pub_->get_subscription_count() == 0) {
    return;
  }

  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(result.stamp * 1e9)));

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "sapphire/odometry";
  status.hardware_id = "sapphire";
  status.level = result.converged ? diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN;
  status.message = result.converged ? "odometry initialized" : "scan registration rejected";

  const sapphire::PoseGraphStats pose_graph = pipeline_->poseGraphStats();
  const Eigen::Vector3d accel_bias = pipeline_->accelBias();
  const Eigen::Vector3d gyro_bias = pipeline_->gyroBias();
  status.values = {
      diagnosticValue("velocity_world_mps", vectorString(result.v_world)),
      diagnosticValue("accel_bias_mps2", vectorString(accel_bias)),
      diagnosticValue("gyro_bias_radps", vectorString(gyro_bias)),
      diagnosticValue("pgo_keyframes", pose_graph.keyframes),
      diagnosticValue("pgo_optimized_poses", pose_graph.optimized_poses),
      diagnosticValue("pgo_loop_candidates", pose_graph.loop_candidates),
      diagnosticValue("pgo_loop_registration_failures", pose_graph.loop_registration_failures),
      diagnosticValue("pgo_loop_edges", pose_graph.loop_edges),
      diagnosticValue("pcd_prior_accepted", pose_graph.prior_accepted),
      diagnosticValue("pcd_prior_rejected", pose_graph.prior_rejected),
      diagnosticValue("pcd_prior_last_accepted", pose_graph.last_prior_accepted),
      diagnosticValue("pcd_prior_last_stamp_ns", static_cast<int64_t>(std::llround(pose_graph.last_prior_stamp * 1e9))),
      diagnosticValue("pgo_dropped_frames", pose_graph.dropped_frames),
      diagnosticValue("pgo_correction_translation_m", pose_graph.correction_translation),
      diagnosticValue("pgo_correction_rotation_rad", pose_graph.correction_rotation),
      diagnosticValue("pgo_revision", pose_graph.revision),
  };
  message.status.push_back(std::move(status));
  diagnostics_pub_->publish(message);
}

}  // namespace sapphire_ros2
