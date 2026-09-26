#ifndef FASTLIO_TERRAIN_NAVIGATION_CPP__SENSOR_GATEWAY_CORE_HPP_
#define FASTLIO_TERRAIN_NAVIGATION_CPP__SENSOR_GATEWAY_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace fastlio_terrain_navigation_cpp
{

struct CloudFilterConfig
{
  double voxel_size{0.10};
  double min_range{0.35};
  double max_range{30.0};
  double min_z{-3.0};
  double max_z{3.0};
};

struct CloudFilterStats
{
  std::size_t input_points{0};
  std::size_t finite_points{0};
  std::size_t output_points{0};
};

class EpochOffsetEstimator
{
public:
  explicit EpochOffsetEstimator(
    std::size_t required_samples = 20,
    double maximum_message_age_seconds = 0.90);

  bool observe(std::int64_t sensor_stamp_ns, std::int64_t host_stamp_ns);
  void reset();

  bool locked() const noexcept;
  std::int64_t offset_ns() const noexcept;
  std::int64_t offset_seconds() const noexcept;
  std::size_t sample_count() const noexcept;

private:
  std::size_t required_samples_;
  std::int64_t maximum_message_age_ns_;
  std::deque<std::int64_t> candidates_;
  std::optional<std::int64_t> offset_seconds_;
  std::optional<std::int64_t> last_sensor_stamp_ns_;
};

std::int64_t stamp_to_nanoseconds(const builtin_interfaces::msg::Time & stamp);
builtin_interfaces::msg::Time nanoseconds_to_stamp(std::int64_t nanoseconds);

sensor_msgs::msg::PointCloud2 filter_point_cloud(
  const sensor_msgs::msg::PointCloud2 & input,
  const CloudFilterConfig & config,
  std::int64_t stamp_offset_ns = 0,
  CloudFilterStats * stats = nullptr);

}  // namespace fastlio_terrain_navigation_cpp

#endif  // FASTLIO_TERRAIN_NAVIGATION_CPP__SENSOR_GATEWAY_CORE_HPP_
