#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "fastlio_terrain_navigation_cpp/sensor_gateway_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

class RateGate
{
public:
  void set_rate(double rate_hz)
  {
    if (rate_hz < 0.0) {
      throw std::invalid_argument("rate must not be negative");
    }
    enabled_ = rate_hz > 0.0;
    period_ = enabled_ ?
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / rate_hz)) :
      std::chrono::steady_clock::duration::zero();
    last_.reset();
  }

  bool ready()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!enabled_ || !last_ || now - *last_ >= period_) {
      last_ = now;
      return true;
    }
    return false;
  }

private:
  bool enabled_{false};
  std::chrono::steady_clock::duration period_{};
  std::optional<std::chrono::steady_clock::time_point> last_;
};

struct StreamCounters
{
  std::uint64_t received{0};
  std::uint64_t published{0};
  std::uint64_t throttled{0};
  std::uint64_t rejected{0};
};

}  // namespace

class SensorGateway : public rclcpp::Node
{
public:
  SensorGateway()
  : Node("sensor_gateway"), rear_time_estimator_(20, 0.90)
  {
    declare_parameters();
    load_parameters();

    const auto input_qos = rclcpp::SensorDataQoS().keep_last(1);
    const auto output_qos = rclcpp::SensorDataQoS().keep_last(1);

    front_cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      front_cloud_output_, output_qos);
    rear_cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      rear_cloud_output_, output_qos);
    front_imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      front_imu_output_, output_qos);
    rear_imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      rear_imu_output_, output_qos);
    front_camera_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      front_camera_output_, output_qos);
    rear_camera_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      rear_camera_output_, output_qos);
    front_camera_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      front_camera_info_output_, rclcpp::QoS(1).reliable().transient_local());
    rear_camera_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      rear_camera_info_output_, rclcpp::QoS(1).reliable().transient_local());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).reliable());

    front_cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      front_cloud_input_, input_qos,
      std::bind(&SensorGateway::on_front_cloud, this, std::placeholders::_1));
    rear_cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      rear_cloud_input_, input_qos,
      std::bind(&SensorGateway::on_rear_cloud, this, std::placeholders::_1));
    front_imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      front_imu_input_, input_qos,
      std::bind(&SensorGateway::on_front_imu, this, std::placeholders::_1));
    rear_imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      rear_imu_input_, input_qos,
      std::bind(&SensorGateway::on_rear_imu, this, std::placeholders::_1));
    front_camera_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      front_camera_input_, input_qos,
      std::bind(&SensorGateway::on_front_camera, this, std::placeholders::_1));
    rear_camera_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      rear_camera_input_, input_qos,
      std::bind(&SensorGateway::on_rear_camera, this, std::placeholders::_1));
    front_camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      front_camera_info_input_, rclcpp::QoS(1).reliable(),
      [this](sensor_msgs::msg::CameraInfo::UniquePtr message) {
        front_camera_info_publisher_->publish(std::move(message));
      });
    rear_camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      rear_camera_info_input_, rclcpp::QoS(1).reliable(),
      [this](sensor_msgs::msg::CameraInfo::UniquePtr message) {
        rear_camera_info_publisher_->publish(std::move(message));
      });

    status_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&SensorGateway::publish_status, this));

    RCLCPP_INFO(
      get_logger(),
      "C++ sensor gateway ready: clouds %.2f Hz, IMUs %.2f Hz, cameras %.2f Hz, voxel %.3f m",
      cloud_rate_hz_, imu_rate_hz_, camera_rate_hz_, cloud_filter_.voxel_size);
  }

private:
  void declare_parameters()
  {
    declare_parameter("front_cloud_input", "/front_lidar");
    declare_parameter("rear_cloud_input", "/rear_lidar");
    declare_parameter("front_imu_input", "/front_lidar/imu");
    declare_parameter("rear_imu_input", "/rear_lidar/imu");
    declare_parameter("front_camera_input", "/front_camera/image_compressed");
    declare_parameter("rear_camera_input", "/rear_camera/image_compressed");
    declare_parameter("front_camera_info_input", "/front_camera/camera_info");
    declare_parameter("rear_camera_info_input", "/rear_camera/camera_info");
    declare_parameter("front_cloud_output", "/remote/front_lidar");
    declare_parameter("rear_cloud_output", "/remote/rear_lidar");
    declare_parameter("front_imu_output", "/remote/front_lidar/imu");
    declare_parameter("rear_imu_output", "/remote/rear_lidar/imu");
    declare_parameter("front_camera_output", "/remote/front_camera/image_compressed");
    declare_parameter("rear_camera_output", "/remote/rear_camera/image_compressed");
    declare_parameter("front_camera_info_output", "/remote/front_camera/camera_info");
    declare_parameter("rear_camera_info_output", "/remote/rear_camera/camera_info");
    declare_parameter("status_topic", "/remote/sensor_gateway/status");
    declare_parameter("cloud_rate_hz", 3.0);
    declare_parameter("imu_rate_hz", 50.0);
    declare_parameter("camera_rate_hz", 5.0);
    declare_parameter("voxel_size", 0.10);
    declare_parameter("min_range", 0.35);
    declare_parameter("max_range", 30.0);
    declare_parameter("min_z", -3.0);
    declare_parameter("max_z", 3.0);
    declare_parameter("align_rear_time", true);
    declare_parameter("alignment_samples", 20);
    declare_parameter("alignment_max_message_age", 0.90);
  }

  void load_parameters()
  {
    front_cloud_input_ = get_parameter("front_cloud_input").as_string();
    rear_cloud_input_ = get_parameter("rear_cloud_input").as_string();
    front_imu_input_ = get_parameter("front_imu_input").as_string();
    rear_imu_input_ = get_parameter("rear_imu_input").as_string();
    front_camera_input_ = get_parameter("front_camera_input").as_string();
    rear_camera_input_ = get_parameter("rear_camera_input").as_string();
    front_camera_info_input_ = get_parameter("front_camera_info_input").as_string();
    rear_camera_info_input_ = get_parameter("rear_camera_info_input").as_string();
    front_cloud_output_ = get_parameter("front_cloud_output").as_string();
    rear_cloud_output_ = get_parameter("rear_cloud_output").as_string();
    front_imu_output_ = get_parameter("front_imu_output").as_string();
    rear_imu_output_ = get_parameter("rear_imu_output").as_string();
    front_camera_output_ = get_parameter("front_camera_output").as_string();
    rear_camera_output_ = get_parameter("rear_camera_output").as_string();
    front_camera_info_output_ = get_parameter("front_camera_info_output").as_string();
    rear_camera_info_output_ = get_parameter("rear_camera_info_output").as_string();
    status_topic_ = get_parameter("status_topic").as_string();

    cloud_rate_hz_ = get_parameter("cloud_rate_hz").as_double();
    imu_rate_hz_ = get_parameter("imu_rate_hz").as_double();
    camera_rate_hz_ = get_parameter("camera_rate_hz").as_double();
    cloud_filter_.voxel_size = get_parameter("voxel_size").as_double();
    cloud_filter_.min_range = get_parameter("min_range").as_double();
    cloud_filter_.max_range = get_parameter("max_range").as_double();
    cloud_filter_.min_z = get_parameter("min_z").as_double();
    cloud_filter_.max_z = get_parameter("max_z").as_double();
    align_rear_time_ = get_parameter("align_rear_time").as_bool();

    const auto alignment_samples = get_parameter("alignment_samples").as_int();
    if (alignment_samples < 2) {
      throw std::invalid_argument("alignment_samples must be at least 2");
    }
    rear_time_estimator_ = EpochOffsetEstimator(
      static_cast<std::size_t>(alignment_samples),
      get_parameter("alignment_max_message_age").as_double());

    front_cloud_gate_.set_rate(cloud_rate_hz_);
    rear_cloud_gate_.set_rate(cloud_rate_hz_);
    front_imu_gate_.set_rate(imu_rate_hz_);
    rear_imu_gate_.set_rate(imu_rate_hz_);
    front_camera_gate_.set_rate(camera_rate_hz_);
    rear_camera_gate_.set_rate(camera_rate_hz_);
  }

  void on_front_cloud(sensor_msgs::msg::PointCloud2::UniquePtr message)
  {
    ++front_cloud_counters_.received;
    if (!front_cloud_gate_.ready()) {
      ++front_cloud_counters_.throttled;
      return;
    }
    publish_filtered_cloud(*message, 0, front_cloud_publisher_, front_cloud_counters_);
  }

  void on_rear_cloud(sensor_msgs::msg::PointCloud2::UniquePtr message)
  {
    ++rear_cloud_counters_.received;
    std::int64_t offset_ns = 0;
    if (align_rear_time_) {
      rear_time_estimator_.observe(
        stamp_to_nanoseconds(message->header.stamp), get_clock()->now().nanoseconds());
      if (!rear_time_estimator_.locked()) {
        ++rear_cloud_counters_.rejected;
        return;
      }
      offset_ns = rear_time_estimator_.offset_ns();
    }
    if (!rear_cloud_gate_.ready()) {
      ++rear_cloud_counters_.throttled;
      return;
    }
    publish_filtered_cloud(
      *message, offset_ns, rear_cloud_publisher_, rear_cloud_counters_);
  }

  void publish_filtered_cloud(
    const sensor_msgs::msg::PointCloud2 & message,
    std::int64_t offset_ns,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher,
    StreamCounters & counters)
  {
    try {
      CloudFilterStats stats;
      auto output = filter_point_cloud(message, cloud_filter_, offset_ns, &stats);
      publisher->publish(std::move(output));
      ++counters.published;
      last_input_points_ = stats.input_points;
      last_output_points_ = stats.output_points;
    } catch (const std::exception & error) {
      ++counters.rejected;
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "point cloud rejected: %s", error.what());
    }
  }

  void on_front_imu(sensor_msgs::msg::Imu::UniquePtr message)
  {
    ++front_imu_counters_.received;
    if (!front_imu_gate_.ready()) {
      ++front_imu_counters_.throttled;
      return;
    }
    front_imu_publisher_->publish(std::move(message));
    ++front_imu_counters_.published;
  }

  void on_rear_imu(sensor_msgs::msg::Imu::UniquePtr message)
  {
    ++rear_imu_counters_.received;
    if (align_rear_time_) {
      if (!rear_time_estimator_.locked()) {
        ++rear_imu_counters_.rejected;
        return;
      }
      message->header.stamp = nanoseconds_to_stamp(
        stamp_to_nanoseconds(message->header.stamp) + rear_time_estimator_.offset_ns());
    }
    if (!rear_imu_gate_.ready()) {
      ++rear_imu_counters_.throttled;
      return;
    }
    rear_imu_publisher_->publish(std::move(message));
    ++rear_imu_counters_.published;
  }

  void on_front_camera(sensor_msgs::msg::CompressedImage::UniquePtr message)
  {
    ++front_camera_counters_.received;
    if (!front_camera_gate_.ready()) {
      ++front_camera_counters_.throttled;
      return;
    }
    front_camera_publisher_->publish(std::move(message));
    ++front_camera_counters_.published;
  }

  void on_rear_camera(sensor_msgs::msg::CompressedImage::UniquePtr message)
  {
    ++rear_camera_counters_.received;
    if (!rear_camera_gate_.ready()) {
      ++rear_camera_counters_.throttled;
      return;
    }
    rear_camera_publisher_->publish(std::move(message));
    ++rear_camera_counters_.published;
  }

  void publish_status()
  {
    std_msgs::msg::String status;
    std::ostringstream stream;
    stream << "rear_time=";
    if (!align_rear_time_) {
      stream << "passthrough";
    } else if (rear_time_estimator_.locked()) {
      stream << "locked offset_s=" << rear_time_estimator_.offset_seconds();
    } else {
      stream << "calibrating samples=" << rear_time_estimator_.sample_count();
    }
    stream << " cloud_points=" << last_input_points_ << "->" << last_output_points_;
    stream << " front_cloud=" << front_cloud_counters_.published << "/" <<
      front_cloud_counters_.received;
    stream << " rear_cloud=" << rear_cloud_counters_.published << "/" <<
      rear_cloud_counters_.received;
    stream << " front_camera=" << front_camera_counters_.published << "/" <<
      front_camera_counters_.received;
    stream << " rear_camera=" << rear_camera_counters_.published << "/" <<
      rear_camera_counters_.received;
    status.data = stream.str();
    status_publisher_->publish(status);
  }

  CloudFilterConfig cloud_filter_;
  EpochOffsetEstimator rear_time_estimator_;
  bool align_rear_time_{true};
  double cloud_rate_hz_{3.0};
  double imu_rate_hz_{50.0};
  double camera_rate_hz_{5.0};

  std::string front_cloud_input_;
  std::string rear_cloud_input_;
  std::string front_imu_input_;
  std::string rear_imu_input_;
  std::string front_camera_input_;
  std::string rear_camera_input_;
  std::string front_camera_info_input_;
  std::string rear_camera_info_input_;
  std::string front_cloud_output_;
  std::string rear_cloud_output_;
  std::string front_imu_output_;
  std::string rear_imu_output_;
  std::string front_camera_output_;
  std::string rear_camera_output_;
  std::string front_camera_info_output_;
  std::string rear_camera_info_output_;
  std::string status_topic_;

  RateGate front_cloud_gate_;
  RateGate rear_cloud_gate_;
  RateGate front_imu_gate_;
  RateGate rear_imu_gate_;
  RateGate front_camera_gate_;
  RateGate rear_camera_gate_;

  StreamCounters front_cloud_counters_;
  StreamCounters rear_cloud_counters_;
  StreamCounters front_imu_counters_;
  StreamCounters rear_imu_counters_;
  StreamCounters front_camera_counters_;
  StreamCounters rear_camera_counters_;
  std::size_t last_input_points_{0};
  std::size_t last_output_points_{0};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr front_cloud_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rear_cloud_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr front_imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr rear_imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr front_camera_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr rear_camera_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr front_camera_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rear_camera_info_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr front_cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr rear_cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr front_imu_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr rear_imu_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr front_camera_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr rear_camera_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr front_camera_info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr rear_camera_info_subscription_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace fastlio_terrain_navigation_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<fastlio_terrain_navigation_cpp::SensorGateway>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("sensor_gateway"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
