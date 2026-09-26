#include "fastlio_terrain_navigation_cpp/surface_astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

const sensor_msgs::msg::PointField * find_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  const auto iterator = std::find_if(
    cloud.fields.begin(), cloud.fields.end(),
    [&name](const auto & field) {return field.name == name;});
  return iterator == cloud.fields.end() ? nullptr : &(*iterator);
}

float read_float32(const std::uint8_t * data)
{
  float value = 0.0F;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

}  // namespace

void SurfaceAStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::PlannerException("Surface3D planner lifecycle node expired");
  }
  node_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  const auto declare = [&node, this](const std::string & key, const auto & value) {
      nav2_util::declare_parameter_if_not_declared(
        node, name_ + "." + key, rclcpp::ParameterValue(value));
    };
  declare("elevation_topic", std::string("/terrain_map/elevation"));
  declare("slope_topic", std::string("/terrain_map/slope"));
  declare("roughness_topic", std::string("/terrain_map/roughness"));
  declare("step_topic", std::string("/terrain_map/step"));
  declare("tolerance", 0.30);
  declare("path_z_offset", 0.04);
  declare("max_slope_deg", 35.0);
  declare("max_step_height", 0.35);
  declare("max_roughness", 0.08);
  declare("cost_weight", 2.5);
  declare("slope_weight", 1.5);
  declare("roughness_weight", 1.0);
  declare("step_weight", 1.5);
  declare("max_iterations", 1000000);
  declare("maximum_traversable_cost", 180);
  declare("allow_inflated_start_escape", true);
  declare("allow_unknown", false);
  declare("require_terrain_layers", true);

  tolerance_ = node->get_parameter(name_ + ".tolerance").as_double();
  path_z_offset_ = node->get_parameter(name_ + ".path_z_offset").as_double();
  config_.maximum_slope_degrees =
    node->get_parameter(name_ + ".max_slope_deg").as_double();
  config_.maximum_step_height =
    node->get_parameter(name_ + ".max_step_height").as_double();
  config_.maximum_roughness =
    node->get_parameter(name_ + ".max_roughness").as_double();
  config_.cost_weight = node->get_parameter(name_ + ".cost_weight").as_double();
  config_.slope_weight = node->get_parameter(name_ + ".slope_weight").as_double();
  config_.roughness_weight =
    node->get_parameter(name_ + ".roughness_weight").as_double();
  config_.step_weight = node->get_parameter(name_ + ".step_weight").as_double();
  config_.maximum_iterations = static_cast<std::size_t>(std::max<std::int64_t>(
      1, node->get_parameter(name_ + ".max_iterations").as_int()));
  config_.lethal_cost = static_cast<std::uint8_t>(std::clamp<std::int64_t>(
      node->get_parameter(name_ + ".maximum_traversable_cost").as_int(), 1, 254));
  allow_inflated_start_escape_ =
    node->get_parameter(name_ + ".allow_inflated_start_escape").as_bool();
  config_.allow_unknown = node->get_parameter(name_ + ".allow_unknown").as_bool();
  config_.require_terrain_layers =
    node->get_parameter(name_ + ".require_terrain_layers").as_bool();

  const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  elevation_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    node->get_parameter(name_ + ".elevation_topic").as_string(), map_qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
      update_layer(*message, Layer::Elevation);
    });
  slope_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    node->get_parameter(name_ + ".slope_topic").as_string(), map_qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
      update_layer(*message, Layer::Slope);
    });
  roughness_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    node->get_parameter(name_ + ".roughness_topic").as_string(), map_qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
      update_layer(*message, Layer::Roughness);
    });
  step_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    node->get_parameter(name_ + ".step_topic").as_string(), map_qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
      update_layer(*message, Layer::Step);
    });

  RCLCPP_INFO(
    node->get_logger(),
    "%s configured for surface-constrained 3D A*: slope<=%.1f deg step<=%.2f m cost<%u",
    name_.c_str(), config_.maximum_slope_degrees, config_.maximum_step_height,
    static_cast<unsigned int>(config_.lethal_cost));
}

void SurfaceAStarPlanner::cleanup()
{
  elevation_subscription_.reset();
  slope_subscription_.reset();
  roughness_subscription_.reset();
  step_subscription_.reset();
  std::lock_guard<std::mutex> lock(layers_mutex_);
  elevation_.clear();
  slope_.clear();
  roughness_.clear();
  step_.clear();
}

void SurfaceAStarPlanner::activate() {}
void SurfaceAStarPlanner::deactivate() {}

void SurfaceAStarPlanner::update_layer(
  const sensor_msgs::msg::PointCloud2 & message, Layer layer)
{
  auto node = node_.lock();
  if (!node || costmap_ == nullptr) {
    return;
  }
  if (message.header.frame_id != global_frame_ || message.is_bigendian) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 5000,
      "Ignoring terrain layer in frame '%s'; expected '%s'",
      message.header.frame_id.c_str(), global_frame_.c_str());
    return;
  }
  const auto * x_field = find_field(message, "x");
  const auto * y_field = find_field(message, "y");
  const auto * z_field = find_field(message, "z");
  const auto * intensity_field = find_field(message, "intensity");
  if (x_field == nullptr || y_field == nullptr || z_field == nullptr ||
    (layer != Layer::Elevation && intensity_field == nullptr) ||
    x_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
    y_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
    z_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
    (intensity_field != nullptr &&
    intensity_field->datatype != sensor_msgs::msg::PointField::FLOAT32) ||
    message.point_step == 0 ||
    message.row_step < message.width * message.point_step ||
    message.data.size() < static_cast<std::size_t>(message.row_step) * message.height)
  {
    RCLCPP_ERROR_THROTTLE(
      node->get_logger(), *node->get_clock(), 5000,
      "Terrain layer PointCloud2 layout is invalid");
    return;
  }

  unsigned int width;
  unsigned int height;
  double resolution;
  double origin_x;
  double origin_y;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    width = costmap_->getSizeInCellsX();
    height = costmap_->getSizeInCellsY();
    resolution = costmap_->getResolution();
    origin_x = costmap_->getOriginX();
    origin_y = costmap_->getOriginY();
  }
  std::vector<float> values(
    static_cast<std::size_t>(width) * height,
    std::numeric_limits<float>::quiet_NaN());
  for (std::uint32_t row = 0; row < message.height; ++row) {
    const auto row_offset = static_cast<std::size_t>(row) * message.row_step;
    for (std::uint32_t column = 0; column < message.width; ++column) {
      const auto offset = row_offset + static_cast<std::size_t>(column) * message.point_step;
      const auto * point = message.data.data() + offset;
      const float x = read_float32(point + x_field->offset);
      const float y = read_float32(point + y_field->offset);
      const float value = layer == Layer::Elevation ?
        read_float32(point + z_field->offset) :
        read_float32(point + intensity_field->offset);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(value)) {
        continue;
      }
      const int map_x = static_cast<int>(std::floor((x - origin_x) / resolution));
      const int map_y = static_cast<int>(std::floor((y - origin_y) / resolution));
      if (map_x >= 0 && map_y >= 0 &&
        map_x < static_cast<int>(width) && map_y < static_cast<int>(height))
      {
        values[static_cast<std::size_t>(map_y) * width + map_x] = value;
      }
    }
  }
  std::lock_guard<std::mutex> lock(layers_mutex_);
  switch (layer) {
    case Layer::Elevation:
      elevation_ = std::move(values);
      break;
    case Layer::Slope:
      slope_ = std::move(values);
      break;
    case Layer::Roughness:
      roughness_ = std::move(values);
      break;
    case Layer::Step:
      step_ = std::move(values);
      break;
  }
}

std::size_t SurfaceAStarPlanner::nearest_traversable_goal(
  const SurfaceGrid & grid, unsigned int requested_x,
  unsigned int requested_y) const
{
  const auto requested = static_cast<std::size_t>(requested_y) * grid.width + requested_x;
  if (surface_cell_is_traversable(grid, requested, config_)) {
    return requested;
  }
  const int radius = static_cast<int>(std::ceil(tolerance_ / grid.resolution));
  std::size_t best = grid.width * grid.height;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const int x = static_cast<int>(requested_x) + dx;
      const int y = static_cast<int>(requested_y) + dy;
      const double distance = grid.resolution * std::hypot(dx, dy);
      if (x < 0 || y < 0 || x >= static_cast<int>(grid.width) ||
        y >= static_cast<int>(grid.height) || distance > tolerance_ ||
        distance >= best_distance)
      {
        continue;
      }
      const auto index = static_cast<std::size_t>(y) * grid.width + x;
      if (surface_cell_is_traversable(grid, index, config_)) {
        best = index;
        best_distance = distance;
      }
    }
  }
  return best;
}

geometry_msgs::msg::Quaternion SurfaceAStarPlanner::terrain_orientation(
  const SurfaceGrid & grid, std::size_t index, double yaw) const
{
  const int x = static_cast<int>(index % grid.width);
  const int y = static_cast<int>(index / grid.width);
  const auto elevation = [&grid](int cell_x, int cell_y, float fallback) {
      if (cell_x < 0 || cell_y < 0 ||
        cell_x >= static_cast<int>(grid.width) || cell_y >= static_cast<int>(grid.height))
      {
        return fallback;
      }
      const float value = grid.elevation[
        static_cast<std::size_t>(cell_y) * grid.width + cell_x];
      return std::isfinite(value) ? value : fallback;
    };
  const float center = grid.elevation[index];
  const double dz_dx = (
    elevation(x + 1, y, center) - elevation(x - 1, y, center)) /
    (2.0 * grid.resolution);
  const double dz_dy = (
    elevation(x, y + 1, center) - elevation(x, y - 1, center)) /
    (2.0 * grid.resolution);
  const double forward_slope = dz_dx * std::cos(yaw) + dz_dy * std::sin(yaw);
  const double lateral_slope = -dz_dx * std::sin(yaw) + dz_dy * std::cos(yaw);
  tf2::Quaternion quaternion;
  quaternion.setRPY(std::atan(lateral_slope), -std::atan(forward_slope), yaw);
  return tf2::toMsg(quaternion);
}

nav_msgs::msg::Path SurfaceAStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  auto node = node_.lock();
  if (!node || costmap_ == nullptr) {
    throw nav2_core::PlannerException("Surface3D planner is not configured");
  }
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    throw nav2_core::PlannerException("Surface3D start and goal must use the global frame");
  }

  SurfaceGrid grid;
  unsigned int start_x;
  unsigned int start_y;
  unsigned int goal_x;
  unsigned int goal_y;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    grid.width = costmap_->getSizeInCellsX();
    grid.height = costmap_->getSizeInCellsY();
    grid.resolution = costmap_->getResolution();
    grid.origin_x = costmap_->getOriginX();
    grid.origin_y = costmap_->getOriginY();
    const auto size = grid.width * grid.height;
    grid.costs.assign(costmap_->getCharMap(), costmap_->getCharMap() + size);
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y) ||
      !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y))
    {
      throw nav2_core::PlannerException("Surface3D start or goal is outside the terrain map");
    }
  }
  {
    std::lock_guard<std::mutex> lock(layers_mutex_);
    grid.elevation = elevation_;
    grid.slope = slope_;
    grid.roughness = roughness_;
    grid.step = step_;
  }
  const auto expected_size = grid.width * grid.height;
  if (grid.elevation.size() != expected_size ||
    (config_.require_terrain_layers &&
    (grid.slope.size() != expected_size || grid.roughness.size() != expected_size ||
    grid.step.size() != expected_size)))
  {
    throw nav2_core::PlannerException("Surface3D is waiting for synchronized terrain layers");
  }

  const auto start_index = static_cast<std::size_t>(start_y) * grid.width + start_x;
  const auto original_start_cost = grid.costs[start_index];
  const bool inflated_start_escape = allow_inflated_start_escape_ &&
    original_start_cost >= config_.lethal_cost && original_start_cost < 254 &&
    surface_geometry_is_traversable(grid, start_index, config_);
  if (inflated_start_escape) {
    // The robot already occupies this geometrically safe cell. Permit the
    // first expansion out of inflation, but never override lethal (254),
    // unknown (255), slope, step, roughness, cliff or overhang constraints.
    grid.costs[start_index] = 0;
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 5000,
      "%s escaping inflated start cell cost=%u using verified terrain geometry",
      name_.c_str(), static_cast<unsigned int>(original_start_cost));
  }
  if (!surface_cell_is_traversable(grid, start_index, config_)) {
    std::ostringstream message;
    message << "Surface3D start is not traversable: cost=" <<
      static_cast<int>(original_start_cost) << " z=" << grid.elevation[start_index];
    if (!grid.slope.empty()) {
      message << " slope=" << grid.slope[start_index] <<
        " roughness=" << grid.roughness[start_index] << " step=" << grid.step[start_index];
    }
    throw nav2_core::PlannerException(message.str());
  }
  const auto goal_index = nearest_traversable_goal(grid, goal_x, goal_y);
  if (goal_index >= expected_size) {
    throw nav2_core::PlannerException(
            "Surface3D goal has no traversable terrain within tolerance");
  }
  const auto indices = plan_surface_path(grid, start_index, goal_index, config_);
  if (indices.empty()) {
    throw nav2_core::PlannerException(
            "Surface3D found no slope/step-safe route over the measured surface");
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node->now();
  path.poses.reserve(indices.size());
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const auto index = indices[i];
    unsigned int map_x = static_cast<unsigned int>(index % grid.width);
    unsigned int map_y = static_cast<unsigned int>(index / grid.width);
    double x;
    double y;
    costmap_->mapToWorld(map_x, map_y, x, y);
    if (i == 0) {
      x = start.pose.position.x;
      y = start.pose.position.y;
    } else if (i + 1 == indices.size() && goal_index ==
      static_cast<std::size_t>(goal_y) * grid.width + goal_x)
    {
      x = goal.pose.position.x;
      y = goal.pose.position.y;
    }
    double yaw = tf2::getYaw(goal.pose.orientation);
    if (i + 1 < indices.size()) {
      const auto next = indices[i + 1];
      const double dx = static_cast<double>(next % grid.width) - map_x;
      const double dy = static_cast<double>(next / grid.width) - map_y;
      yaw = std::atan2(dy, dx);
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = grid.elevation[index] + path_z_offset_;
    pose.pose.orientation = terrain_orientation(grid, index, yaw);
    path.poses.push_back(std::move(pose));
  }
  RCLCPP_INFO(
    node->get_logger(), "%s planned %zu surface poses (3D length and terrain constraints)",
    name_.c_str(), path.poses.size());
  return path;
}

}  // namespace fastlio_terrain_navigation_cpp

PLUGINLIB_EXPORT_CLASS(
  fastlio_terrain_navigation_cpp::SurfaceAStarPlanner,
  nav2_core::GlobalPlanner)
