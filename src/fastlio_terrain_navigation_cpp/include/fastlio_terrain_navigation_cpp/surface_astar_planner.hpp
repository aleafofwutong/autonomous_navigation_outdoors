#ifndef FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_PLANNER_HPP_
#define FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"

#include "fastlio_terrain_navigation_cpp/surface_astar_core.hpp"

namespace fastlio_terrain_navigation_cpp
{

class SurfaceAStarPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  enum class Layer {Elevation, Slope, Roughness, Step};

  void update_layer(
    const sensor_msgs::msg::PointCloud2 & message,
    Layer layer);
  std::size_t nearest_traversable_goal(
    const SurfaceGrid & grid,
    unsigned int requested_x,
    unsigned int requested_y) const;
  geometry_msgs::msg::Quaternion terrain_orientation(
    const SurfaceGrid & grid,
    std::size_t index,
    double yaw) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::string global_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  SurfaceAStarConfig config_;
  double tolerance_{0.30};
  double path_z_offset_{0.04};
  bool allow_inflated_start_escape_{true};

  std::mutex layers_mutex_;
  std::vector<float> elevation_;
  std::vector<float> slope_;
  std::vector<float> roughness_;
  std::vector<float> step_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr slope_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr roughness_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr step_subscription_;
};

}  // namespace fastlio_terrain_navigation_cpp

#endif  // FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_PLANNER_HPP_
