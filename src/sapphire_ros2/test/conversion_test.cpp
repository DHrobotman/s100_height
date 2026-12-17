#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <Eigen/Geometry>
#include <sapphire_ros2/conversion.hpp>
#include <stdexcept>
#include <vector>

namespace {

double read_float64(const std::vector<uint8_t>& data, size_t offset) {
  double value = 0.0;
  std::memcpy(&value, data.data() + offset, sizeof(value));
  return value;
}

TEST(StampConversion, PreservesExactFractionalSeconds) {
  const auto stamp = sapphire_ros2::stamp_from_seconds(1700000000.125);
  EXPECT_EQ(stamp.sec, 1700000000);
  EXPECT_EQ(stamp.nanosec, 125000000u);
  EXPECT_DOUBLE_EQ(sapphire_ros2::stamp_to_seconds(stamp), 1700000000.125);
}

TEST(StampConversion, RejectsInvalidRos2Times) {
  EXPECT_THROW(sapphire_ros2::stamp_from_seconds(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  EXPECT_THROW(sapphire_ros2::stamp_from_seconds(-1.0), std::invalid_argument);
  EXPECT_THROW(sapphire_ros2::stamp_from_seconds(2147483648.0), std::out_of_range);
}

TEST(ImuConversion, CopiesTimeAccelerationAndGyro) {
  sensor_msgs::msg::Imu message;
  message.header.stamp = sapphire_ros2::stamp_from_seconds(1700000001.25);
  message.linear_acceleration.x = 1.0;
  message.linear_acceleration.y = 2.0;
  message.linear_acceleration.z = 9.8;
  message.angular_velocity.x = 0.1;
  message.angular_velocity.y = 0.2;
  message.angular_velocity.z = 0.3;

  const sapphire::ImuData imu = sapphire_ros2::to_core_imu(message);
  EXPECT_DOUBLE_EQ(imu.stamp, 1700000001.25);
  EXPECT_DOUBLE_EQ(imu.accel.x(), 1.0);
  EXPECT_DOUBLE_EQ(imu.accel.y(), 2.0);
  EXPECT_DOUBLE_EQ(imu.accel.z(), 9.8);
  EXPECT_DOUBLE_EQ(imu.gyro.x(), 0.1);
  EXPECT_DOUBLE_EQ(imu.gyro.y(), 0.2);
  EXPECT_DOUBLE_EQ(imu.gyro.z(), 0.3);
}

TEST(PointCloudConversion, RoundTripsFieldsAndTimestamps) {
  sapphire::PointCloud cloud;
  sapphire::Point point;
  point.x = 1.0f;
  point.y = 2.0f;
  point.z = 3.0f;
  point.intensity = 4.0f;
  point.timestamp = 1700000002.125;
  cloud.push_back(point);
  cloud.width = 1;
  cloud.height = 1;
  cloud.is_dense = false;

  const auto stamp = sapphire_ros2::stamp_from_seconds(1700000002.125);
  const auto message = sapphire_ros2::to_ros_point_cloud(cloud, stamp, "lidar");

  ASSERT_EQ(message.fields.size(), 5u);
  EXPECT_EQ(message.header.frame_id, "lidar");
  EXPECT_EQ(message.header.stamp.sec, stamp.sec);
  EXPECT_EQ(message.header.stamp.nanosec, stamp.nanosec);
  EXPECT_EQ(message.width, 1u);
  EXPECT_EQ(message.height, 1u);
  EXPECT_EQ(message.point_step, 24u);
  EXPECT_EQ(message.row_step, 24u);
  ASSERT_EQ(message.data.size(), 24u);
  EXPECT_NEAR(read_float64(message.data, 16), point.timestamp, 1e-12);

  const sapphire::sensor::CloudView view = sapphire_ros2::make_cloud_view(message);
  sapphire::sensor::DecodeConfig config;
  config.time_field = "timestamp";
  config.time_unit = "s";
  config.time_ref = "absolute";
  const sapphire::sensor::DecodeResult decoded = sapphire::sensor::decode(view, config);
  ASSERT_EQ(decoded.points.size(), 1u);
  EXPECT_DOUBLE_EQ(decoded.points.front().stamp, point.timestamp);
  EXPECT_FLOAT_EQ(decoded.points.front().intensity, point.intensity);

  const sapphire::PointCloudPtr core_cloud = sapphire_ros2::to_core_cloud(decoded);
  ASSERT_EQ(core_cloud->points.size(), 1u);
  EXPECT_EQ(core_cloud->width, 1u);
  EXPECT_EQ(core_cloud->height, 1u);
  EXPECT_FLOAT_EQ(core_cloud->points.front().x, point.x);
  EXPECT_DOUBLE_EQ(core_cloud->points.front().timestamp, point.timestamp);

  const sapphire::PointCloudPtr shifted_cloud = sapphire_ros2::to_core_cloud(decoded, 0.0015);
  EXPECT_DOUBLE_EQ(shifted_cloud->points.front().timestamp, point.timestamp + 0.0015);
}

TEST(OdometryConversion, UsesWorldAndChildFrames) {
  sapphire::OdometryResult result;
  result.stamp = 1700000003.5;
  result.T_world_lidar = sapphire::Isometry3d::Identity();
  result.T_world_lidar.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  result.v_world = Eigen::Vector3d(0.5, 0.0, 0.0);

  const auto message = sapphire_ros2::to_ros_odometry(result, "map", "lidar");
  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.child_frame_id, "lidar");
  EXPECT_DOUBLE_EQ(message.pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(message.pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(message.pose.pose.position.z, 3.0);
  EXPECT_DOUBLE_EQ(message.twist.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(message.pose.pose.orientation.w, 1.0);
}

TEST(OdometryConversion, CanExpressPoseInImuFrame) {
  sapphire::OdometryResult result;
  result.stamp = 1700000004.0;
  result.T_world_lidar = sapphire::Isometry3d::Identity();

  sapphire::Isometry3d T_imu_lidar = sapphire::Isometry3d::Identity();
  T_imu_lidar.translation() = Eigen::Vector3d(0.1, 0.2, 0.3);
  const auto message = sapphire_ros2::to_ros_odometry(result, "map", "imu", T_imu_lidar.inverse());

  EXPECT_EQ(message.child_frame_id, "imu");
  EXPECT_NEAR(message.pose.pose.position.x, -0.1, 1e-12);
  EXPECT_NEAR(message.pose.pose.position.y, -0.2, 1e-12);
  EXPECT_NEAR(message.pose.pose.position.z, -0.3, 1e-12);
}

using Row = std::array<double, 5>;  // x, y, z, intensity, timestamp

sapphire::PointCloud make_cloud(const std::vector<Row>& rows) {
  sapphire::PointCloud cloud;
  for (const Row& row : rows) {
    sapphire::Point point;
    point.x = static_cast<float>(row[0]);
    point.y = static_cast<float>(row[1]);
    point.z = static_cast<float>(row[2]);
    point.intensity = static_cast<float>(row[3]);
    point.timestamp = row[4];
    cloud.push_back(point);
  }
  cloud.width = static_cast<uint32_t>(cloud.points.size());
  cloud.height = 1;
  cloud.is_dense = false;
  return cloud;
}

/// Angle increment that puts pi/2 wide bins over [-pi, pi].
sapphire_ros2::LaserScanParams quarter_turn_bins() {
  sapphire_ros2::LaserScanParams params;
  params.angle_increment = M_PI / 2.0;
  return params;
}

TEST(LaserScanConversion, CropsWorldSlabAndKeepsNearestReadingPerBin) {
  // Pose at (10, 0, 2) yawed 90 degrees, so pose +X points along world +Y.
  sapphire::Isometry3d T_world_pose = sapphire::Isometry3d::Identity();
  T_world_pose.translation() = Eigen::Vector3d(10.0, 0.0, 2.0);
  T_world_pose.linear() = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  std::vector<Row> rows;
  // Points are placed at bin centres so float round-trips cannot move them
  // across a bin boundary. Bins over [-pi, pi] with pi/2 steps:
  // 0: [-pi, -pi/2)  1: [-pi/2, 0)  2: [0, pi/2)  3: [pi/2, pi)  4: [pi, pi]
  const auto add = [&](double range, double azimuth, double z, double intensity, double stamp) {
    const Eigen::Vector3d world = T_world_pose * Eigen::Vector3d(range * std::cos(azimuth), range * std::sin(azimuth), z);
    rows.push_back({world.x(), world.y(), world.z(), intensity, stamp});
  };
  add(2.0, M_PI / 4.0, 0.0, 11.0, 100.00);         // bin 2, nearer reading
  add(5.0, M_PI / 4.0 + 0.1, 0.0, 12.0, 100.05);   // bin 2, farther reading
  add(4.0, 3.0 * M_PI / 4.0, 0.0, 13.0, 100.10);   // bin 3
  add(3.0, -3.0 * M_PI / 4.0, 0.0, 14.0, 100.20);  // bin 0
  add(0.1, M_PI / 4.0, 0.0, 15.0, 100.00);         // below range_min
  add(60.0, M_PI / 4.0, 0.0, 16.0, 100.00);        // above range_max
  add(3.0, M_PI / 4.0, -1.0, 17.0, 100.00);        // world z below the slab: ground
  add(3.0, M_PI / 4.0, 0.5, 18.0, 100.00);         // world z above the slab
  rows.push_back({std::numeric_limits<double>::quiet_NaN(), 0.0, 2.0, 19.0, 100.0});

  const sapphire::PointCloud cloud = make_cloud(rows);
  const auto stamp = sapphire_ros2::stamp_from_seconds(100.2);
  const auto scan = sapphire_ros2::to_ros_laser_scan(cloud, T_world_pose, quarter_turn_bins(), stamp, "base_link");

  EXPECT_EQ(scan.header.frame_id, "base_link");
  EXPECT_EQ(scan.header.stamp.sec, stamp.sec);
  EXPECT_EQ(scan.header.stamp.nanosec, stamp.nanosec);
  ASSERT_EQ(scan.ranges.size(), 5u);  // [-pi, pi] in pi/2 steps, plus the pi edge bin
  ASSERT_EQ(scan.intensities.size(), scan.ranges.size());
  EXPECT_FLOAT_EQ(scan.angle_min, static_cast<float>(-M_PI));
  EXPECT_FLOAT_EQ(scan.angle_max, static_cast<float>(M_PI));
  EXPECT_FLOAT_EQ(scan.angle_increment, static_cast<float>(M_PI / 2.0));
  EXPECT_FLOAT_EQ(scan.range_min, 0.3f);
  EXPECT_FLOAT_EQ(scan.range_max, 50.0f);

  // The nearer of the two readings in bin 2 wins.
  EXPECT_NEAR(scan.ranges[2], 2.0f, 1e-4);
  EXPECT_FLOAT_EQ(scan.intensities[2], 11.0f);
  EXPECT_NEAR(scan.ranges[3], 4.0f, 1e-4);
  EXPECT_FLOAT_EQ(scan.intensities[3], 13.0f);
  EXPECT_NEAR(scan.ranges[0], 3.0f, 1e-4);
  EXPECT_FLOAT_EQ(scan.intensities[0], 14.0f);
  // Bins with no surviving point stay empty.
  EXPECT_TRUE(std::isinf(scan.ranges[1]));
  EXPECT_TRUE(std::isinf(scan.ranges[4]));
  EXPECT_FLOAT_EQ(scan.intensities[1], 0.0f);

  EXPECT_NEAR(scan.scan_time, 0.2f, 1e-6);
  EXPECT_NEAR(scan.time_increment, 0.2f / 5.0f, 1e-6);
}

TEST(LaserScanConversion, WorldSlabIgnoresPoseTilt) {
  // Pitched 20 degrees at z = 0.5: the slab stays horizontal in the world frame.
  sapphire::Isometry3d T_world_pose = sapphire::Isometry3d::Identity();
  T_world_pose.translation() = Eigen::Vector3d(0.0, 0.0, 0.5);
  T_world_pose.linear() = Eigen::AngleAxisd(20.0 * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();

  // A point on the pose XY plane ahead of the robot. A pose-frame z band would
  // keep it; the world slab drops it because the tilt pushes it below z_ref.
  const Eigen::Vector3d on_pose_plane = T_world_pose * Eigen::Vector3d(3.0, 0.0, 0.0);
  ASSERT_LT(on_pose_plane.z(), 0.4);
  // A point at the pose height in the world frame, off the pose XY plane.
  const Eigen::Vector3d at_pose_height(3.0, 0.0, 0.5);
  const Eigen::Vector3d local = T_world_pose.inverse() * at_pose_height;
  ASSERT_GT(std::abs(local.z()), 0.5);

  const sapphire::PointCloud cloud = make_cloud({
      {on_pose_plane.x(), on_pose_plane.y(), on_pose_plane.z(), 21.0, 100.0},
      {at_pose_height.x(), at_pose_height.y(), at_pose_height.z(), 22.0, 100.0},
  });
  const auto scan = sapphire_ros2::to_ros_laser_scan(cloud, T_world_pose, quarter_turn_bins(),
                                                    sapphire_ros2::stamp_from_seconds(100.0), "base_link");

  ASSERT_EQ(scan.ranges.size(), 5u);
  EXPECT_NEAR(scan.ranges[2], static_cast<float>(std::hypot(local.x(), local.y())), 1e-4);
  EXPECT_FLOAT_EQ(scan.intensities[2], 22.0f);
}

TEST(LaserScanConversion, S100ProjectsInTiltedBaseLinkAndWrapsRearBin) {
  sapphire::Isometry3d pose = sapphire::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(2.0, -3.0, 1.0);
  pose.linear() = (Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitZ()) *
                   Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()) *
                   Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitX())).toRotationMatrix();
  std::vector<Row> rows;
  const auto add = [&](double degrees, double distance, double height) {
    const double a = degrees * M_PI / 180.;
    const Eigen::Vector3d p = pose * Eigen::Vector3d(distance * std::cos(a), distance * std::sin(a), height);
    rows.push_back({p.x(), p.y(), p.z(), 1.0, 100.0});
  };
  add(-0.4, 2., -0.14);
  add(0., 1., -0.16);
  add(0., 1., 0.31);
  add(0., 0.24, 0.);
  add(90., 4.99, 0.29);
  add(-90., 5.01, 0.);
  add(-179.8, 3., 0.);
  add(179.8, 1., 0.);
  add(179.4, 2., 0.);
  const auto scan = sapphire_ros2::to_ros_laser_scan(make_cloud(rows), pose, sapphire_ros2::LaserScanParams::s100(),
                                                    sapphire_ros2::stamp_from_seconds(100.), "base_link");
  ASSERT_EQ(scan.ranges.size(), 360u);
  EXPECT_NEAR(scan.ranges[180], 2., 1e-5);
  EXPECT_NEAR(scan.ranges[270], 4.99, 1e-5);
  EXPECT_TRUE(std::isinf(scan.ranges[90]));
  EXPECT_NEAR(scan.ranges[0], 1., 1e-5);
  EXPECT_NEAR(scan.ranges[359], 2., 1e-5);
}

TEST(LaserScanConversion, RejectsInvalidParameters) {
  const sapphire::PointCloud cloud = make_cloud({{1.0, 0.0, 0.0, 1.0, 100.0}});
  const sapphire::Isometry3d pose = sapphire::Isometry3d::Identity();
  const auto stamp = sapphire_ros2::stamp_from_seconds(100.0);
  const auto run = [&](const sapphire_ros2::LaserScanParams& params) {
    return sapphire_ros2::to_ros_laser_scan(cloud, pose, params, stamp, "base_link");
  };

  auto params = quarter_turn_bins();
  params.angle_increment = 0.0;
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.angle_max = params.angle_min;
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.range_min = -0.1;
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.range_max = params.range_min;
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.z_below = -0.1;
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.z_above = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(run(params), std::invalid_argument);

  params = quarter_turn_bins();
  params.angle_increment = 1e-6;
  EXPECT_THROW(run(params), std::invalid_argument);

  sapphire::Isometry3d broken = sapphire::Isometry3d::Identity();
  broken.translation() = Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_THROW(sapphire_ros2::to_ros_laser_scan(cloud, broken, quarter_turn_bins(), stamp, "base_link"), std::invalid_argument);
}

TEST(LaserScanConversion, ReportsPointStampBounds) {
  const sapphire::PointCloud cloud = make_cloud({
      {0.0, 0.0, 0.0, 1.0, 100.5},
      {0.0, 0.0, 0.0, 1.0, 100.0},
      {0.0, 0.0, 0.0, 1.0, std::numeric_limits<double>::quiet_NaN()},
  });
  const sapphire_ros2::PointStampBounds bounds = sapphire_ros2::point_stamp_bounds(cloud);
  EXPECT_DOUBLE_EQ(bounds.first, 100.0);
  EXPECT_DOUBLE_EQ(bounds.last, 100.5);
}

sapphire_ros2::PoseSample pose_sample(double stamp, double x, double y, double z, double yaw) {
  sapphire_ros2::PoseSample sample;
  sample.stamp = stamp;
  sample.translation = Eigen::Vector3d(x, y, z);
  sample.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return sample;
}

TEST(PoseInterpolation, InterpolatesBetweenBracketingSamples) {
  const std::vector<sapphire_ros2::PoseSample> history{
      pose_sample(100.00, 0.0, 0.0, 0.0, 0.0),
      pose_sample(100.10, 2.0, 0.0, 1.0, M_PI / 2.0),
  };
  sapphire::Isometry3d pose = sapphire::Isometry3d::Identity();

  ASSERT_TRUE(sapphire_ros2::interpolate_pose(history, 100.05, 0.1, pose));
  EXPECT_NEAR(pose.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(pose.translation().z(), 0.5, 1e-9);
  // Halfway through a quarter turn.
  EXPECT_NEAR(Eigen::AngleAxisd(pose.rotation()).angle(), M_PI / 4.0, 1e-9);

  // A stamp that lands exactly on a sample returns that sample.
  ASSERT_TRUE(sapphire_ros2::interpolate_pose(history, 100.10, 0.1, pose));
  EXPECT_NEAR(pose.translation().x(), 2.0, 1e-9);
  EXPECT_NEAR(Eigen::AngleAxisd(pose.rotation()).angle(), M_PI / 2.0, 1e-9);
}

TEST(PoseInterpolation, RefusesToExtrapolateOrBridgeGaps) {
  const std::vector<sapphire_ros2::PoseSample> history{
      pose_sample(100.00, 0.0, 0.0, 0.0, 0.0),
      pose_sample(100.10, 1.0, 0.0, 0.0, 0.0),
      pose_sample(100.40, 2.0, 0.0, 0.0, 0.0),
  };
  sapphire::Isometry3d pose = sapphire::Isometry3d::Identity();

  // Before the first and after the last sample.
  EXPECT_FALSE(sapphire_ros2::interpolate_pose(history, 99.99, 0.1, pose));
  EXPECT_FALSE(sapphire_ros2::interpolate_pose(history, 100.41, 0.1, pose));
  // Bracketing samples 300 ms apart exceed the 100 ms limit.
  EXPECT_FALSE(sapphire_ros2::interpolate_pose(history, 100.25, 0.1, pose));
  // The same stamp is fine when the gap limit allows it.
  EXPECT_TRUE(sapphire_ros2::interpolate_pose(history, 100.25, 0.5, pose));

  // Empty history and unusable inputs.
  EXPECT_FALSE(sapphire_ros2::interpolate_pose({}, 100.0, 0.1, pose));
  EXPECT_FALSE(sapphire_ros2::interpolate_pose(history, std::numeric_limits<double>::quiet_NaN(), 0.1, pose));
  EXPECT_FALSE(sapphire_ros2::interpolate_pose(history, 100.05, 0.0, pose));
}

TEST(LaserScanConversion, ReExpressesScanInWorldFrame) {
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "base_link";
  scan.angle_min = static_cast<float>(-M_PI);
  scan.angle_max = static_cast<float>(M_PI);
  scan.angle_increment = static_cast<float>(M_PI / 2.0);
  scan.range_min = 0.3f;
  scan.range_max = 50.0f;
  const float no_return = std::numeric_limits<float>::infinity();
  scan.ranges = {no_return, 2.0f, no_return, 4.0f, no_return};
  scan.intensities = {0.0f, 11.0f, 0.0f, 13.0f, 0.0f};

  // Pose at (10, 0, 2) yawed 90 degrees, so pose +X points along world +Y.
  sapphire::Isometry3d T_world_pose = sapphire::Isometry3d::Identity();
  T_world_pose.translation() = Eigen::Vector3d(10.0, 0.0, 2.0);
  T_world_pose.linear() = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const auto world = sapphire_ros2::to_ros_laser_scan_in_world(scan, T_world_pose, "map");
  EXPECT_EQ(world.header.frame_id, "map");
  ASSERT_FALSE(world.ranges.empty());

  // Reading 2 m at -90 degrees and 4 m at +90 degrees both land on the world
  // +X axis, at 12 m and 6 m from the origin, so one bin holds the nearer one.
  const auto finite = std::find_if(world.ranges.begin(), world.ranges.end(), [](float value) { return std::isfinite(value); });
  ASSERT_NE(finite, world.ranges.end());
  const std::size_t index = static_cast<std::size_t>(std::distance(world.ranges.begin(), finite));
  const double azimuth = static_cast<double>(world.angle_min) + static_cast<double>(index) * static_cast<double>(world.angle_increment);
  EXPECT_NEAR(*finite, 6.0f, 1e-3);
  EXPECT_NEAR(std::cos(azimuth) * *finite, 6.0, 0.05);
  EXPECT_NEAR(std::sin(azimuth) * *finite, 0.0, 0.05);
  EXPECT_FLOAT_EQ(world.intensities[index], 13.0f);

  // A scan without finite readings produces no ranges.
  sensor_msgs::msg::LaserScan empty = scan;
  empty.ranges.assign(5, no_return);
  EXPECT_TRUE(sapphire_ros2::to_ros_laser_scan_in_world(empty, T_world_pose, "map").ranges.empty());
}

}  // namespace
