#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "fastlio_terrain_navigation_cpp/sensor_gateway_core.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/msg/point_field.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

constexpr std::uint32_t kPointStep = 26;

void append_point(
  sensor_msgs::msg::PointCloud2 & cloud,
  float x, float y, float z, double timestamp)
{
  const auto offset = cloud.data.size();
  cloud.data.resize(offset + kPointStep, 0);
  std::memcpy(cloud.data.data() + offset, &x, sizeof(x));
  std::memcpy(cloud.data.data() + offset + 4, &y, sizeof(y));
  std::memcpy(cloud.data.data() + offset + 8, &z, sizeof(z));
  std::memcpy(cloud.data.data() + offset + 18, &timestamp, sizeof(timestamp));
  ++cloud.width;
  cloud.row_step = cloud.width * cloud.point_step;
}

sensor_msgs::msg::PointCloud2 make_cloud()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp.sec = 10;
  cloud.header.frame_id = "rslidar_tail";
  cloud.height = 1;
  cloud.width = 0;
  cloud.point_step = kPointStep;
  cloud.is_bigendian = false;
  cloud.fields = {
    sensor_msgs::msg::PointField().set__name("x").set__offset(0).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("y").set__offset(4).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("z").set__offset(8).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("timestamp").set__offset(18).set__datatype(
      sensor_msgs::msg::PointField::FLOAT64).set__count(1),
  };
  return cloud;
}

double point_timestamp(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t index)
{
  double timestamp = 0.0;
  std::memcpy(
    &timestamp, cloud.data.data() + index * cloud.point_step + 18,
    sizeof(timestamp));
  return timestamp;
}

TEST(EpochOffsetEstimator, LocksToIntegerEpochOffset)
{
  EpochOffsetEstimator estimator(5, 0.90);
  constexpr std::int64_t offset_seconds = 1'790'171'634LL;
  for (std::int64_t index = 0; index < 5; ++index) {
    const auto sensor_ns = (4'000LL + index) * 1'000'000'000LL;
    const auto delay_ns = (100LL + index * 20LL) * 1'000'000LL;
    estimator.observe(
      sensor_ns, sensor_ns + offset_seconds * 1'000'000'000LL + delay_ns);
  }
  EXPECT_TRUE(estimator.locked());
  EXPECT_EQ(estimator.offset_seconds(), offset_seconds);
}

TEST(EpochOffsetEstimator, ResetsAfterSensorClockRollback)
{
  EpochOffsetEstimator estimator(2, 0.90);
  constexpr std::int64_t offset_seconds = 1'790'000'000LL;
  for (std::int64_t index = 0; index < 2; ++index) {
    const auto sensor_ns = (100LL + index) * 1'000'000'000LL;
    estimator.observe(
      sensor_ns, sensor_ns + offset_seconds * 1'000'000'000LL + 100'000'000LL);
  }
  ASSERT_TRUE(estimator.locked());
  estimator.observe(
    1'000'000'000LL,
    (offset_seconds + 1LL) * 1'000'000'000LL + 100'000'000LL);
  EXPECT_FALSE(estimator.locked());
  EXPECT_EQ(estimator.sample_count(), 1U);
}

TEST(PointCloudFilter, FiltersVoxelsAndAdjustsAllTimestamps)
{
  auto cloud = make_cloud();
  append_point(cloud, 1.01F, 0.0F, 0.0F, 10.00);
  append_point(cloud, 1.04F, 0.0F, 0.0F, 10.01);
  append_point(cloud, 2.00F, 0.0F, 0.1F, 10.02);
  append_point(cloud, 40.0F, 0.0F, 0.0F, 10.03);
  append_point(
    cloud, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 10.04);

  CloudFilterConfig config;
  config.voxel_size = 0.10;
  config.min_range = 0.35;
  config.max_range = 30.0;
  config.min_z = -1.0;
  config.max_z = 1.0;
  CloudFilterStats stats;
  const auto filtered = filter_point_cloud(
    cloud, config, 100'000'000'000LL, &stats);

  EXPECT_EQ(stats.input_points, 5U);
  EXPECT_EQ(stats.finite_points, 4U);
  ASSERT_EQ(filtered.width, 2U);
  EXPECT_EQ(filtered.height, 1U);
  EXPECT_EQ(filtered.header.stamp.sec, 110);
  EXPECT_NEAR(point_timestamp(filtered, 0), 110.00, 1e-9);
  EXPECT_NEAR(point_timestamp(filtered, 1), 110.02, 1e-9);
}

}  // namespace
}  // namespace fastlio_terrain_navigation_cpp
