#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "fastlio_terrain_navigation_cpp/sensor_gateway_core.hpp"
#include "fastlio_terrain_navigation_cpp/terrain_perception_core.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace fastlio_terrain_navigation_cpp
{

class SemanticCloudRegister : public rclcpp::Node
{
public:
  SemanticCloudRegister()
  : Node("semantic_cloud_register")
  {
    declare_parameter("input_cloud_topic", "/front_lidar");
    declare_parameter("odometry_topic", "/odom/current_pose");
    declare_parameter("output_cloud_topic", "/navigation/front_cloud_registered");
    declare_parameter("output_odometry_topic", "/navigation/odometry_3d");
    declare_parameter("status_topic", "/navigation/cloud_registration_status");
    declare_parameter("map_frame", "odom");
    declare_parameter("sensor_translation", std::vector<double>{0.36615, 0.0, 0.0});
    declare_parameter(
      "sensor_rotation_xyzw",
      std::vector<double>{0.0, 0.707106781187, 0.0, 0.707106781187});
    declare_parameter("maximum_pose_time_error_s", 0.10);
    declare_parameter("pose_history_duration_s", 3.0);
    declare_parameter("maximum_output_rate_hz", 10.0);

    map_frame_ = get_parameter("map_frame").as_string();
    sensor_to_body_ = read_transform("sensor_translation", "sensor_rotation_xyzw");
    tolerance_ns_ = static_cast<std::int64_t>(
      std::max(0.0, get_parameter("maximum_pose_time_error_s").as_double()) * 1e9);
    history_ns_ = static_cast<std::int64_t>(
      std::max(0.1, get_parameter("pose_history_duration_s").as_double()) * 1e9);
    const double output_rate = get_parameter("maximum_output_rate_hz").as_double();
    if (output_rate < 0.0) {
      throw std::invalid_argument("maximum_output_rate_hz must not be negative");
    }
    minimum_period_ = output_rate > 0.0 ?
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / output_rate)) :
      std::chrono::steady_clock::duration::zero();

    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(2);
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("output_cloud_topic").as_string(), sensor_qos);
    odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
      get_parameter("output_odometry_topic").as_string(), rclcpp::QoS(20));
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      get_parameter("status_topic").as_string(), rclcpp::QoS(1).reliable());
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odometry_topic").as_string(), rclcpp::QoS(50),
      std::bind(&SemanticCloudRegister::on_odometry, this, std::placeholders::_1));
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      get_parameter("input_cloud_topic").as_string(), sensor_qos,
      std::bind(&SemanticCloudRegister::on_cloud, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "semantic-preserving registration ready; output=%s frame=%s",
      get_parameter("output_cloud_topic").as_string().c_str(), map_frame_.c_str());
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

  void publish_status(const std::string & value)
  {
    std_msgs::msg::String message;
    message.data = value;
    status_publisher_->publish(message);
  }

  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const auto stamp_ns = stamp_to_nanoseconds(message->header.stamp);
    if (stamp_ns <= 0) {
      return;
    }
    const auto & pose = message->pose.pose;
    PoseSample sample{
      stamp_ns,
      {{pose.position.x, pose.position.y, pose.position.z},
        normalized({pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w})}};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!poses_.empty() && stamp_ns < poses_.back().stamp_ns) {
        poses_.clear();
      }
      poses_.push_back(sample);
      while (!poses_.empty() && stamp_ns - poses_.front().stamp_ns > history_ns_) {
        poses_.pop_front();
      }
    }
    odometry_publisher_->publish(*message);
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    const auto now = std::chrono::steady_clock::now();
    if (last_publication_ && minimum_period_ != std::chrono::steady_clock::duration::zero() &&
      now - *last_publication_ < minimum_period_)
    {
      return;
    }
    std::deque<PoseSample> poses;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      poses = poses_;
    }
    const auto pose = interpolate_pose(
      poses, stamp_to_nanoseconds(message->header.stamp), tolerance_ns_);
    if (!pose) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "waiting for timestamp-aligned 6DoF odometry");
      publish_status("waiting_for_time_aligned_odometry");
      return;
    }
    try {
      cloud_publisher_->publish(transform_cloud_preserving_fields(
          *message, sensor_to_body_, *pose, map_frame_));
      last_publication_ = now;
      publish_status("ok_semantic_fields_preserved");
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      publish_status(std::string("error: ") + error.what());
    }
  }

  std::string map_frame_;
  RigidTransform sensor_to_body_;
  std::int64_t tolerance_ns_{0};
  std::int64_t history_ns_{0};
  std::chrono::steady_clock::duration minimum_period_{};
  std::optional<std::chrono::steady_clock::time_point> last_publication_;
  std::mutex mutex_;
  std::deque<PoseSample> poses_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
};

}  // namespace fastlio_terrain_navigation_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fastlio_terrain_navigation_cpp::SemanticCloudRegister>());
  rclcpp::shutdown();
  return 0;
}
