#include <gtest/gtest.h>

#include <limits>
#include <sapphire_ros2/scan_cycle.hpp>
#include <vector>

namespace {

sapphire::PointCloudPtr cloud_of(std::size_t points, double first_stamp) {
  auto cloud = std::make_shared<sapphire::PointCloud>();
  for (std::size_t index = 0; index < points; ++index) {
    sapphire::Point point;
    point.x = static_cast<float>(index);
    point.timestamp = first_stamp + static_cast<double>(index) * 0.001;
    cloud->points.push_back(point);
  }
  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = false;
  return cloud;
}

}  // namespace

TEST(ScanCycleBuffer, ReleasesOnceEveryLidarContributed) {
  sapphire_ros2::ScanCycleBuffer buffer;
  buffer.configure(2, 0.25);
  EXPECT_TRUE(buffer.empty());
  EXPECT_FALSE(buffer.complete());
  EXPECT_FALSE(buffer.timed_out(10.0));
  EXPECT_EQ(buffer.lidar_count(), 2u);

  buffer.add(cloud_of(3, 100.00), 100.02, 10.00);
  EXPECT_FALSE(buffer.complete());
  EXPECT_FALSE(buffer.timed_out(10.10));

  buffer.add(cloud_of(4, 100.05), 100.09, 10.05);
  EXPECT_TRUE(buffer.complete());

  const sapphire_ros2::ScanCycle cycle = buffer.release();
  ASSERT_EQ(cycle.batches.size(), 2u);
  // The cycle stamp is the latest point of its newest batch.
  EXPECT_DOUBLE_EQ(cycle.stamp, 100.09);
  EXPECT_TRUE(buffer.empty());
  // The batches come out in arrival order, and a message can be built from them
  // without merging them first.
  ASSERT_EQ(cycle.batches.front()->points.size(), 3u);
  ASSERT_EQ(cycle.batches.back()->points.size(), 4u);
  EXPECT_FLOAT_EQ(cycle.batches.front()->points.front().x, 0.0f);
  EXPECT_FLOAT_EQ(cycle.batches.back()->points.back().x, 3.0f);
}

TEST(ScanCycleBuffer, ReleasesWhatItHasAfterTheTimeout) {
  sapphire_ros2::ScanCycleBuffer buffer;
  buffer.configure(2, 0.25);
  buffer.add(cloud_of(3, 100.00), 100.02, 10.00);

  EXPECT_FALSE(buffer.timed_out(10.20));
  EXPECT_TRUE(buffer.timed_out(10.30));
  EXPECT_FALSE(buffer.complete());

  const sapphire_ros2::ScanCycle cycle = buffer.release();
  EXPECT_DOUBLE_EQ(cycle.stamp, 100.02);
  EXPECT_EQ(cycle.batches.size(), 1u);

  buffer.clear();
  EXPECT_TRUE(buffer.empty());
  EXPECT_FALSE(buffer.timed_out(99.0));
}

TEST(ScanCycleBuffer, ReportsNoStampWithoutBatches) {
  sapphire_ros2::ScanCycleBuffer buffer;
  const sapphire_ros2::ScanCycle cycle = buffer.release();
  EXPECT_EQ(cycle.stamp, -std::numeric_limits<double>::infinity());
  EXPECT_TRUE(cycle.batches.empty());
}

TEST(ScanCycleBuffer, IgnoresBatchesItCannotMerge) {
  sapphire_ros2::ScanCycleBuffer buffer;
  buffer.configure(1, 0.25);
  buffer.add(nullptr, 100.0, 10.0);
  buffer.add(cloud_of(0, 100.0), 100.0, 10.0);
  EXPECT_TRUE(buffer.empty());
  EXPECT_FALSE(buffer.complete());
  EXPECT_FALSE(buffer.timed_out(99.0));
}
