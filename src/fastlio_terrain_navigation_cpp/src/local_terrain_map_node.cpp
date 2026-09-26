#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "fastlio_terrain_navigation_cpp/terrain_perception_core.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

std::vector<Vec3> read_compact_xyz(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.is_bigendian || cloud.point_step < 12 ||
    cloud.row_step < cloud.width * cloud.point_step ||
    cloud.data.size() < static_cast<std::size_t>(cloud.row_step) * cloud.height)
  {
    throw std::invalid_argument("invalid fused ribbon PointCloud2 layout");
  }
  std::vector<Vec3> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    for (std::uint32_t column = 0; column < cloud.width; ++column) {
      const auto offset = static_cast<std::size_t>(row) * cloud.row_step +
        static_cast<std::size_t>(column) * cloud.point_step;
      float xyz[3];
      std::memcpy(xyz, cloud.data.data() + offset, sizeof(xyz));
      if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) {
        points.push_back({xyz[0], xyz[1], xyz[2]});
      }
    }
  }
  return points;
}

RigidTransform inverse_transform(const RigidTransform & transform)
{
  const auto q = normalized(transform.rotation);
  const Quaternion inverse_rotation{-q.x, -q.y, -q.z, q.w};
  RigidTransform rotation_only{{0.0, 0.0, 0.0}, inverse_rotation};
  const auto inverse_translation = apply_transform(
    {-transform.translation.x, -transform.translation.y, -transform.translation.z},
    rotation_only);
  return {inverse_translation, inverse_rotation};
}

}  // namespace

class LocalTerrainMap : public rclcpp::Node
{
public:
  LocalTerrainMap()
  : Node("local_terrain_map")
  {
    declare_parameter("input_cloud_topic", "/navigation/front_cloud_registered");
    declare_parameter("odometry_topic", "/odom/current_pose");
    declare_parameter("ribbon_cloud_topic", "/red_boundary/lidar_fused_cloud");
    declare_parameter("output_grid_topic", "/terrain_map/local_obstacle_grid");
    declare_parameter("output_cloud_topic", "/terrain_map/local_obstacle_cloud");
    declare_parameter("output_clearing_cloud_topic", "/terrain_map/local_clearing_cloud");
    declare_parameter("status_topic", "/terrain_map/local_map_status");
    declare_parameter("map_frame", "odom");
    declare_parameter("base_frame", "base_link");
    declare_parameter("update_frequency", 10.0);
    declare_parameter("width", 6.0);
    declare_parameter("height", 6.0);
    declare_parameter("resolution", 0.10);
    declare_parameter("minimum_range", 0.35);
    declare_parameter("maximum_range", 6.0);
    declare_parameter("self_filter_radius", 0.48);
    declare_parameter("minimum_relative_z", -1.5);
    declare_parameter("maximum_relative_z", 1.2);
    declare_parameter("maximum_step_height", 0.35);
    declare_parameter("maximum_slope_degrees", 35.0);
    declare_parameter("slope_window_radius_cells", 2);
    declare_parameter("slope_height_noise_tolerance", 0.03);
    declare_parameter("minimum_points_per_cell", 2);
    declare_parameter("ribbon_observation_ttl_s", 0.50);

    map_frame_ = get_parameter("map_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    config_.width = get_parameter("width").as_double();
    config_.height = get_parameter("height").as_double();
    config_.resolution = get_parameter("resolution").as_double();
    config_.minimum_range = get_parameter("minimum_range").as_double();
    config_.maximum_range = get_parameter("maximum_range").as_double();
    config_.self_filter_radius = get_parameter("self_filter_radius").as_double();
    config_.minimum_relative_z = get_parameter("minimum_relative_z").as_double();
    config_.maximum_relative_z = get_parameter("maximum_relative_z").as_double();
    config_.maximum_step_height = get_parameter("maximum_step_height").as_double();
    config_.maximum_slope_degrees = get_parameter("maximum_slope_degrees").as_double();
    config_.slope_window_radius_cells = static_cast<std::size_t>(
      std::max<std::int64_t>(1, get_parameter("slope_window_radius_cells").as_int()));
    config_.slope_height_noise_tolerance =
      get_parameter("slope_height_noise_tolerance").as_double();
    config_.minimum_points_per_cell = static_cast<std::size_t>(
      std::max<std::int64_t>(1, get_parameter("minimum_points_per_cell").as_int()));
    ribbon_ttl_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(
        std::max(0.0, get_parameter("ribbon_observation_ttl_s").as_double())));
    const double frequency = get_parameter("update_frequency").as_double();
    if (frequency <= 0.0) {
      throw std::invalid_argument("update_frequency must be positive");
    }

    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    grid_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      get_parameter("output_grid_topic").as_string(), rclcpp::QoS(1).reliable());
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("output_cloud_topic").as_string(), sensor_qos);
    clearing_cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("output_clearing_cloud_topic").as_string(), sensor_qos);
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      get_parameter("status_topic").as_string(), rclcpp::QoS(1).reliable());
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      get_parameter("input_cloud_topic").as_string(), sensor_qos,
      std::bind(&LocalTerrainMap::on_cloud, this, std::placeholders::_1));
    ribbon_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      get_parameter("ribbon_cloud_topic").as_string(), sensor_qos,
      std::bind(&LocalTerrainMap::on_ribbon, this, std::placeholders::_1));
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odometry_topic").as_string(), rclcpp::QoS(50),
      std::bind(&LocalTerrainMap::on_odometry, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / frequency)),
      std::bind(&LocalTerrainMap::update, this));
    RCLCPP_INFO(get_logger(), "C++ local terrain map ready at %.1f Hz", frequency);
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cloud_ = message;
  }

  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const auto & pose = message->pose.pose;
    const RigidTransform transform{
      {pose.position.x, pose.position.y, pose.position.z},
      normalized({pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w})};
    std::lock_guard<std::mutex> lock(mutex_);
    body_to_map_ = transform;
  }

  void on_ribbon(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    try {
      auto points = read_compact_xyz(*message);
      std::lock_guard<std::mutex> lock(mutex_);
      ribbon_points_base_ = std::move(points);
      ribbon_received_ = std::chrono::steady_clock::now();
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  void publish_status(const std::string & value)
  {
    std_msgs::msg::String message;
    message.data = value;
    status_publisher_->publish(message);
  }

  void update()
  {
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    std::optional<RigidTransform> body_to_map;
    std::vector<Vec3> ribbon_base;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud = cloud_;
      body_to_map = body_to_map_;
      if (ribbon_received_ &&
        std::chrono::steady_clock::now() - *ribbon_received_ <= ribbon_ttl_)
      {
        ribbon_base = ribbon_points_base_;
      }
    }
    if (!cloud || !body_to_map) {
      publish_status("waiting_for_registered_cloud_and_odometry");
      return;
    }
    std::vector<Vec3> ribbon_map;
    ribbon_map.reserve(ribbon_base.size());
    for (const auto & point : ribbon_base) {
      ribbon_map.push_back(apply_transform(point, *body_to_map));
    }
    const auto started = std::chrono::steady_clock::now();
    try {
      const auto result = build_local_map(
        *cloud, body_to_map->translation, config_, ribbon_map);
      nav_msgs::msg::OccupancyGrid grid;
      grid.header = cloud->header;
      grid.header.frame_id = map_frame_;
      grid.info.map_load_time = cloud->header.stamp;
      grid.info.resolution = static_cast<float>(config_.resolution);
      grid.info.width = result.width;
      grid.info.height = result.height;
      grid.info.origin.position.x = result.origin_x;
      grid.info.origin.position.y = result.origin_y;
      grid.info.origin.orientation.w = 1.0;
      grid.data = result.costs;
      grid_publisher_->publish(grid);

      const auto map_to_body = inverse_transform(*body_to_map);
      std::vector<Vec3> obstacles_base;
      obstacles_base.reserve(result.obstacle_points.size());
      for (const auto & point : result.obstacle_points) {
        obstacles_base.push_back(apply_transform(point, map_to_body));
      }
      cloud_publisher_->publish(make_xyzi_cloud(
          obstacles_base, base_frame_, cloud->header.stamp));
      std::vector<Vec3> clearing_base;
      clearing_base.reserve(result.clearing_points.size());
      for (const auto & point : result.clearing_points) {
        clearing_base.push_back(apply_transform(point, map_to_body));
      }
      clearing_cloud_publisher_->publish(make_xyzi_cloud(
          clearing_base, base_frame_, cloud->header.stamp, 0.0F));
      const auto milliseconds = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
      std::ostringstream status;
      status << "ok input=" << result.accepted_points <<
        " obstacles=" << result.obstacle_points.size() <<
        " ribbon=" << ribbon_map.size() << " elapsed_ms=" << milliseconds;
      publish_status(status.str());
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      publish_status(std::string("error: ") + error.what());
    }
  }

  std::string map_frame_;
  std::string base_frame_;
  LocalMapConfig config_;
  std::chrono::steady_clock::duration ribbon_ttl_{};
  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_;
  std::optional<RigidTransform> body_to_map_;
  std::vector<Vec3> ribbon_points_base_;
  std::optional<std::chrono::steady_clock::time_point> ribbon_received_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_cloud_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ribbon_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace fastlio_terrain_navigation_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fastlio_terrain_navigation_cpp::LocalTerrainMap>());
  rclcpp::shutdown();
  return 0;
}
