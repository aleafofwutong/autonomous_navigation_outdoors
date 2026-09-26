#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "fastlio_terrain_navigation_cpp/sensor_gateway_core.hpp"
#include "fastlio_terrain_navigation_cpp/terrain_perception_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace fastlio_terrain_navigation_cpp
{

class RibbonLidarFusion : public rclcpp::Node
{
public:
  RibbonLidarFusion()
  : Node("ribbon_lidar_fusion")
  {
    declare_parameter("lidar_topic", "/front_lidar");
    declare_parameter("mask_topic", "/red_boundary/mask");
    declare_parameter("camera_info_topic", "/front_camera/camera_info");
    declare_parameter("output_cloud_topic", "/red_boundary/lidar_fused_cloud");
    declare_parameter("valid_topic", "/red_boundary/lidar_fusion_valid");
    declare_parameter("status_topic", "/red_boundary/lidar_fusion_status");
    declare_parameter("base_frame", "base_link");
    declare_parameter("extrinsics_verified", false);
    declare_parameter("lidar_to_camera_translation", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("lidar_to_camera_rotation_xyzw", std::vector<double>{0.0, 0.0, 0.0, 1.0});
    declare_parameter("lidar_to_base_translation", std::vector<double>{0.36615, 0.0, 0.0});
    declare_parameter(
      "lidar_to_base_rotation_xyzw",
      std::vector<double>{0.0, 0.707106781187, 0.0, 0.707106781187});
    declare_parameter("maximum_time_difference_s", 0.12);
    declare_parameter("mask_search_radius_px", 2);
    declare_parameter("minimum_depth", 0.20);
    declare_parameter("maximum_depth", 15.0);
    declare_parameter("minimum_matched_points", 3);

    verified_ = get_parameter("extrinsics_verified").as_bool();
    base_frame_ = get_parameter("base_frame").as_string();
    maximum_time_difference_ns_ = static_cast<std::int64_t>(
      std::max(0.0, get_parameter("maximum_time_difference_s").as_double()) * 1e9);
    minimum_matched_points_ = static_cast<std::size_t>(
      std::max<std::int64_t>(1, get_parameter("minimum_matched_points").as_int()));
    config_.lidar_to_camera = read_transform(
      "lidar_to_camera_translation", "lidar_to_camera_rotation_xyzw");
    config_.lidar_to_base = read_transform(
      "lidar_to_base_translation", "lidar_to_base_rotation_xyzw");
    config_.mask_search_radius_px = static_cast<int>(get_parameter("mask_search_radius_px").as_int());
    config_.minimum_depth = get_parameter("minimum_depth").as_double();
    config_.maximum_depth = get_parameter("maximum_depth").as_double();

    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(2);
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("output_cloud_topic").as_string(), sensor_qos);
    valid_publisher_ = create_publisher<std_msgs::msg::Bool>(
      get_parameter("valid_topic").as_string(), rclcpp::QoS(1).reliable());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      get_parameter("status_topic").as_string(), rclcpp::QoS(1).reliable());
    mask_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      get_parameter("mask_topic").as_string(), sensor_qos,
      std::bind(&RibbonLidarFusion::on_mask, this, std::placeholders::_1));
    camera_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      get_parameter("camera_info_topic").as_string(), sensor_qos,
      std::bind(&RibbonLidarFusion::on_camera_info, this, std::placeholders::_1));
    lidar_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      get_parameter("lidar_topic").as_string(), sensor_qos,
      std::bind(&RibbonLidarFusion::on_lidar, this, std::placeholders::_1));
    publish_state(false, verified_ ? "waiting_for_mask_and_camera_info" : "extrinsics_not_verified");
  }

private:
  RigidTransform read_transform(const std::string & translation_name, const std::string & rotation_name)
  {
    const auto translation = get_parameter(translation_name).as_double_array();
    const auto rotation = get_parameter(rotation_name).as_double_array();
    if (translation.size() != 3 || rotation.size() != 4) {
      throw std::invalid_argument("rigid transform requires xyz translation and xyzw quaternion");
    }
    return {{translation[0], translation[1], translation[2]},
      normalized({rotation[0], rotation[1], rotation[2], rotation[3]})};
  }

  void publish_state(bool valid, const std::string & status)
  {
    std_msgs::msg::Bool valid_message;
    valid_message.data = valid;
    valid_publisher_->publish(valid_message);
    std_msgs::msg::String status_message;
    status_message.data = status;
    status_publisher_->publish(status_message);
  }

  void on_mask(const sensor_msgs::msg::Image::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mask_ = message;
  }

  void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    camera_info_ = message;
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    if (!verified_) {
      publish_state(false, "extrinsics_not_verified");
      return;
    }
    sensor_msgs::msg::Image::SharedPtr mask;
    sensor_msgs::msg::CameraInfo::SharedPtr camera;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mask = mask_;
      camera = camera_info_;
    }
    if (!mask || !camera) {
      publish_state(false, "waiting_for_mask_and_camera_info");
      return;
    }
    const auto lidar_stamp = stamp_to_nanoseconds(message->header.stamp);
    const auto mask_stamp = stamp_to_nanoseconds(mask->header.stamp);
    if (lidar_stamp <= 0 || mask_stamp <= 0 ||
      std::llabs(lidar_stamp - mask_stamp) > maximum_time_difference_ns_)
    {
      publish_state(false, "lidar_camera_timestamp_mismatch");
      return;
    }
    try {
      auto result = fuse_ribbon_points(*message, *mask, *camera, config_, base_frame_);
      const bool valid = result.matched_points >= minimum_matched_points_;
      if (valid) {
        cloud_publisher_->publish(std::move(result.cloud));
      }
      publish_state(
        valid,
        valid ? "ok" : "no_projected_lidar_returns_on_red_mask");
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      publish_state(false, std::string("error: ") + error.what());
    }
  }

  bool verified_{false};
  std::string base_frame_;
  std::int64_t maximum_time_difference_ns_{0};
  std::size_t minimum_matched_points_{3};
  RibbonFusionConfig config_;
  std::mutex mutex_;
  sensor_msgs::msg::Image::SharedPtr mask_;
  sensor_msgs::msg::CameraInfo::SharedPtr camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mask_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_subscription_;
};

}  // namespace fastlio_terrain_navigation_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fastlio_terrain_navigation_cpp::RibbonLidarFusion>());
  rclcpp::shutdown();
  return 0;
}
