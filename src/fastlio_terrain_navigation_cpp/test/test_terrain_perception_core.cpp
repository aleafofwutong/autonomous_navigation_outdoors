#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "fastlio_terrain_navigation_cpp/terrain_perception_core.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/msg/point_field.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

sensor_msgs::msg::PointCloud2 semantic_cloud(const std::vector<Vec3> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp.sec = 10;
  cloud.header.frame_id = "lidar";
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.point_step = 32;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_dense = true;
  cloud.fields = {
    sensor_msgs::msg::PointField().set__name("x").set__offset(0).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("y").set__offset(4).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("z").set__offset(8).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("intensity").set__offset(12).set__datatype(
      sensor_msgs::msg::PointField::UINT8).set__count(1),
    sensor_msgs::msg::PointField().set__name("ring").set__offset(16).set__datatype(
      sensor_msgs::msg::PointField::UINT16).set__count(1),
    sensor_msgs::msg::PointField().set__name("timestamp").set__offset(24).set__datatype(
      sensor_msgs::msg::PointField::FLOAT64).set__count(1)};
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
  for (std::size_t index = 0; index < points.size(); ++index) {
    const auto offset = index * cloud.point_step;
    const float xyz[3] = {
      static_cast<float>(points[index].x), static_cast<float>(points[index].y),
      static_cast<float>(points[index].z)};
    const std::uint8_t intensity = static_cast<std::uint8_t>(30 + index);
    const std::uint16_t ring = static_cast<std::uint16_t>(7 + index);
    const double timestamp = 10.25 + index;
    std::memcpy(cloud.data.data() + offset, xyz, sizeof(xyz));
    std::memcpy(cloud.data.data() + offset + 12, &intensity, sizeof(intensity));
    std::memcpy(cloud.data.data() + offset + 16, &ring, sizeof(ring));
    std::memcpy(cloud.data.data() + offset + 24, &timestamp, sizeof(timestamp));
  }
  return cloud;
}

template<typename ValueT>
ValueT value_at(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t point, std::size_t offset)
{
  ValueT value{};
  std::memcpy(&value, cloud.data.data() + point * cloud.point_step + offset, sizeof(value));
  return value;
}

TEST(SemanticRegistration, PreservesOrganizationAndSemanticBytes)
{
  auto cloud = semantic_cloud({{1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}});
  cloud.height = 2;
  cloud.width = 1;
  cloud.row_step = cloud.point_step;
  const RigidTransform sensor_to_body{{1.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
  const RigidTransform body_to_map{{0.0, 2.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};

  const auto output = transform_cloud_preserving_fields(
    cloud, sensor_to_body, body_to_map, "map");

  EXPECT_EQ(output.height, 2U);
  EXPECT_EQ(output.width, 1U);
  EXPECT_EQ(output.row_step, 32U);
  EXPECT_EQ(output.header.frame_id, "map");
  EXPECT_FLOAT_EQ(value_at<float>(output, 0, 0), 2.0F);
  EXPECT_FLOAT_EQ(value_at<float>(output, 0, 4), 4.0F);
  EXPECT_EQ(value_at<std::uint8_t>(output, 0, 12), 30U);
  EXPECT_EQ(value_at<std::uint16_t>(output, 1, 16), 8U);
  EXPECT_DOUBLE_EQ(value_at<double>(output, 1, 24), 11.25);
}

TEST(PoseInterpolation, InterpolatesSixDegreesOfFreedom)
{
  std::deque<PoseSample> samples{
    {1'000, {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}}},
    {2'000, {{2.0, 4.0, 6.0}, {0.0, 0.0, 1.0, 0.0}}}};
  const auto pose = interpolate_pose(samples, 1'500, 500);
  ASSERT_TRUE(pose.has_value());
  EXPECT_DOUBLE_EQ(pose->translation.x, 1.0);
  EXPECT_DOUBLE_EQ(pose->translation.y, 2.0);
  const auto rotated = apply_transform({1.0, 0.0, 0.0}, {{0.0, 0.0, 0.0}, pose->rotation});
  EXPECT_NEAR(rotated.x, 0.0, 1e-9);
  EXPECT_NEAR(rotated.y, 1.0, 1e-9);
}

TEST(RibbonFusion, ProjectsMaskAndCarriesLidarSemantics)
{
  const auto cloud = semantic_cloud({{0.0, 0.0, 2.0}, {1.0, 0.0, 2.0}});
  sensor_msgs::msg::Image mask;
  mask.header = cloud.header;
  mask.width = 5;
  mask.height = 5;
  mask.encoding = "mono8";
  mask.step = 5;
  mask.data.assign(25, 0);
  mask.data[2 * 5 + 2] = 255;
  sensor_msgs::msg::CameraInfo camera;
  camera.width = 5;
  camera.height = 5;
  camera.k[0] = 2.0;
  camera.k[2] = 2.0;
  camera.k[4] = 2.0;
  camera.k[5] = 2.0;
  RibbonFusionConfig config;
  config.mask_search_radius_px = 0;
  config.lidar_to_base.translation.x = 0.3;

  const auto result = fuse_ribbon_points(cloud, mask, camera, config, "base_link");

  EXPECT_EQ(result.projected_points, 2U);
  ASSERT_EQ(result.matched_points, 1U);
  EXPECT_EQ(result.cloud.header.frame_id, "base_link");
  EXPECT_FLOAT_EQ(value_at<float>(result.cloud, 0, 0), 0.3F);
  EXPECT_FLOAT_EQ(value_at<float>(result.cloud, 0, 12), 1.0F);
  EXPECT_FLOAT_EQ(value_at<float>(result.cloud, 0, 16), 30.0F);
  EXPECT_EQ(value_at<std::uint16_t>(result.cloud, 0, 20), 7U);
  EXPECT_DOUBLE_EQ(value_at<double>(result.cloud, 0, 24), 10.25);
}

TEST(LocalTerrainMap, MarksStepSlopeAndRibbonAsLethal)
{
  const auto cloud = semantic_cloud({
    {-0.45, -0.45, 0.0}, {-0.44, -0.44, 0.45},
    {0.05, 0.05, 0.0}, {0.06, 0.06, 0.0},
    {0.55, 0.05, 0.5}, {0.56, 0.06, 0.5}});
  LocalMapConfig config;
  config.width = 2.0;
  config.height = 2.0;
  config.resolution = 0.5;
  config.minimum_range = 0.0;
  config.maximum_range = 2.0;
  config.self_filter_radius = 0.0;
  config.minimum_relative_z = -1.0;
  config.maximum_relative_z = 1.0;
  config.minimum_points_per_cell = 2;

  const auto result = build_local_map(
    cloud, {0.0, 0.0, 0.0}, config, {{-0.75, 0.75, 0.0}});

  ASSERT_EQ(result.costs.size(), 16U);
  EXPECT_EQ(result.costs[1 * 4 + 1], 100);
  EXPECT_EQ(result.costs[2 * 4 + 2], 100);
  EXPECT_EQ(result.costs[2 * 4 + 3], 100);
  EXPECT_EQ(result.costs[3 * 4 + 0], 100);
}

TEST(LocalTerrainMap, RemovesRobotBodyReturns)
{
  const auto cloud = semantic_cloud({
    {0.10, 0.10, 0.0}, {0.11, 0.11, 0.8},
    {0.80, 0.10, 0.0}, {0.81, 0.11, 0.0}});
  LocalMapConfig config;
  config.width = 2.0;
  config.height = 2.0;
  config.resolution = 0.5;
  config.minimum_range = 0.0;
  config.maximum_range = 2.0;
  config.self_filter_radius = 0.48;
  config.minimum_points_per_cell = 2;

  const auto result = build_local_map(cloud, {0.0, 0.0, 0.0}, config);

  EXPECT_EQ(result.accepted_points, 2U);
  EXPECT_EQ(result.costs[2 * 4 + 2], -1);
  EXPECT_EQ(result.costs[2 * 4 + 3], 0);
}

TEST(LocalTerrainMap, NoisyTraversableSlopeIsNotAnObstacle)
{
  std::vector<Vec3> points;
  for (int row = 0; row < 7; ++row) {
    for (int column = 0; column < 7; ++column) {
      const double x = -0.30 + 0.10 * column;
      const double y = -0.30 + 0.10 * row;
      const double z = x * std::tan(18.0 * M_PI / 180.0);
      points.push_back({x - 0.01, y, z - 0.015});
      points.push_back({x + 0.01, y, z + 0.015});
    }
  }
  LocalMapConfig config;
  config.width = 1.0;
  config.height = 1.0;
  config.resolution = 0.10;
  config.minimum_range = 0.0;
  config.maximum_range = 2.0;
  config.self_filter_radius = 0.0;

  const auto result = build_local_map(
    semantic_cloud(points), {0.0, 0.0, 0.0}, config);

  EXPECT_EQ(std::count(result.costs.begin(), result.costs.end(), 100), 0);
}

TEST(LocalTerrainMap, RejectsSustainedSlopeAboveLimit)
{
  std::vector<Vec3> points;
  for (int row = 0; row < 7; ++row) {
    for (int column = 0; column < 7; ++column) {
      const double x = -0.30 + 0.10 * column;
      const double y = -0.30 + 0.10 * row;
      const double z = x * std::tan(42.0 * M_PI / 180.0);
      points.push_back({x - 0.01, y, z});
      points.push_back({x + 0.01, y, z});
    }
  }
  LocalMapConfig config;
  config.width = 1.0;
  config.height = 1.0;
  config.resolution = 0.10;
  config.minimum_range = 0.0;
  config.maximum_range = 2.0;
  config.self_filter_radius = 0.0;

  const auto result = build_local_map(
    semantic_cloud(points), {0.0, 0.0, 0.0}, config);

  EXPECT_GT(std::count(result.costs.begin(), result.costs.end(), 100), 20);
}

}  // namespace
}  // namespace fastlio_terrain_navigation_cpp
