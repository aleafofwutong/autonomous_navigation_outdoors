#ifndef FASTLIO_TERRAIN_NAVIGATION_CPP__TERRAIN_PERCEPTION_CORE_HPP_
#define FASTLIO_TERRAIN_NAVIGATION_CPP__TERRAIN_PERCEPTION_CORE_HPP_

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace fastlio_terrain_navigation_cpp
{

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct RigidTransform
{
  Vec3 translation;
  Quaternion rotation;
};

struct PoseSample
{
  std::int64_t stamp_ns{0};
  RigidTransform pose;
};

Vec3 apply_transform(const Vec3 & point, const RigidTransform & transform);
Quaternion normalized(const Quaternion & quaternion);

std::optional<RigidTransform> interpolate_pose(
  const std::deque<PoseSample> & samples,
  std::int64_t stamp_ns,
  std::int64_t tolerance_ns);

sensor_msgs::msg::PointCloud2 transform_cloud_preserving_fields(
  const sensor_msgs::msg::PointCloud2 & input,
  const RigidTransform & sensor_to_body,
  const RigidTransform & body_to_output,
  const std::string & output_frame);

struct RibbonFusionConfig
{
  RigidTransform lidar_to_camera;
  RigidTransform lidar_to_base;
  int mask_search_radius_px{2};
  double minimum_depth{0.20};
  double maximum_depth{15.0};
};

struct RibbonFusionResult
{
  sensor_msgs::msg::PointCloud2 cloud;
  std::size_t projected_points{0};
  std::size_t matched_points{0};
};

RibbonFusionResult fuse_ribbon_points(
  const sensor_msgs::msg::PointCloud2 & lidar,
  const sensor_msgs::msg::Image & mask,
  const sensor_msgs::msg::CameraInfo & camera_info,
  const RibbonFusionConfig & config,
  const std::string & output_frame);

struct LocalMapConfig
{
  double width{6.0};
  double height{6.0};
  double resolution{0.10};
  double minimum_range{0.35};
  double maximum_range{6.0};
  double self_filter_radius{0.48};
  double minimum_relative_z{-1.5};
  double maximum_relative_z{1.2};
  double maximum_step_height{0.35};
  double maximum_slope_degrees{35.0};
  std::size_t slope_window_radius_cells{2};
  double slope_height_noise_tolerance{0.03};
  std::size_t minimum_points_per_cell{2};
};

struct LocalMapResult
{
  std::uint32_t width{0};
  std::uint32_t height{0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<std::int8_t> costs;
  std::vector<Vec3> obstacle_points;
  std::vector<Vec3> clearing_points;
  std::size_t accepted_points{0};
};

LocalMapResult build_local_map(
  const sensor_msgs::msg::PointCloud2 & registered_cloud,
  const Vec3 & robot_position,
  const LocalMapConfig & config,
  const std::vector<Vec3> & ribbon_points_map = {});

sensor_msgs::msg::PointCloud2 make_xyzi_cloud(
  const std::vector<Vec3> & points,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp,
  float intensity = 100.0F);

}  // namespace fastlio_terrain_navigation_cpp

#endif  // FASTLIO_TERRAIN_NAVIGATION_CPP__TERRAIN_PERCEPTION_CORE_HPP_
