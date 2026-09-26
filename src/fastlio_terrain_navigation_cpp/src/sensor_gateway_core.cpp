#include "fastlio_terrain_navigation_cpp/sensor_gateway_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "sensor_msgs/msg/point_field.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000LL;

struct VoxelKey
{
  std::int32_t x;
  std::int32_t y;
  std::int32_t z;

  bool operator==(const VoxelKey & other) const noexcept
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const noexcept
  {
    std::size_t seed = std::hash<std::int32_t>{}(key.x);
    seed ^= std::hash<std::int32_t>{}(key.y) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<std::int32_t>{}(key.z) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

const sensor_msgs::msg::PointField * find_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const char * name)
{
  const auto iterator = std::find_if(
    cloud.fields.begin(), cloud.fields.end(),
    [name](const sensor_msgs::msg::PointField & field) {return field.name == name;});
  return iterator == cloud.fields.end() ? nullptr : &(*iterator);
}

void validate_float_field(
  const sensor_msgs::msg::PointField * field, const char * name,
  std::uint32_t point_step)
{
  if (field == nullptr || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
    field->count != 1 || field->offset + sizeof(float) > point_step)
  {
    throw std::invalid_argument(std::string("PointCloud2 requires float32 field ") + name);
  }
}

float read_float(const std::uint8_t * point, std::uint32_t offset)
{
  float value = 0.0F;
  std::memcpy(&value, point + offset, sizeof(value));
  return value;
}

std::int64_t floor_divide(std::int64_t numerator, std::int64_t denominator)
{
  std::int64_t quotient = numerator / denominator;
  const std::int64_t remainder = numerator % denominator;
  if (remainder != 0 && ((remainder < 0) != (denominator < 0))) {
    --quotient;
  }
  return quotient;
}

}  // namespace

EpochOffsetEstimator::EpochOffsetEstimator(
  std::size_t required_samples, double maximum_message_age_seconds)
: required_samples_(required_samples),
  maximum_message_age_ns_(static_cast<std::int64_t>(
      maximum_message_age_seconds * static_cast<double>(kNanosecondsPerSecond)))
{
  if (required_samples_ < 2) {
    throw std::invalid_argument("required_samples must be at least 2");
  }
  if (maximum_message_age_seconds <= 0.0 || maximum_message_age_seconds >= 1.0) {
    throw std::invalid_argument("maximum_message_age_seconds must be in (0, 1)");
  }
}

bool EpochOffsetEstimator::observe(
  std::int64_t sensor_stamp_ns, std::int64_t host_stamp_ns)
{
  if (sensor_stamp_ns <= 0 || host_stamp_ns <= 0) {
    return false;
  }
  if (last_sensor_stamp_ns_ && sensor_stamp_ns + kNanosecondsPerSecond < *last_sensor_stamp_ns_) {
    reset();
  }
  last_sensor_stamp_ns_ = sensor_stamp_ns;

  const std::int64_t delta_ns = host_stamp_ns - sensor_stamp_ns;
  const std::int64_t candidate_seconds = floor_divide(delta_ns, kNanosecondsPerSecond);
  const std::int64_t residual_ns = delta_ns - candidate_seconds * kNanosecondsPerSecond;
  if (residual_ns < 0 || residual_ns > maximum_message_age_ns_) {
    return false;
  }

  if (offset_seconds_) {
    if (candidate_seconds == *offset_seconds_) {
      return true;
    }
    reset();
    last_sensor_stamp_ns_ = sensor_stamp_ns;
  }

  candidates_.push_back(candidate_seconds);
  if (candidates_.size() > required_samples_) {
    candidates_.pop_front();
  }
  if (candidates_.size() < required_samples_) {
    return false;
  }

  std::unordered_map<std::int64_t, std::size_t> counts;
  for (const auto candidate : candidates_) {
    ++counts[candidate];
  }
  const auto winner = std::max_element(
    counts.begin(), counts.end(),
    [](const auto & left, const auto & right) {return left.second < right.second;});
  if (winner != counts.end() && winner->second == required_samples_) {
    offset_seconds_ = winner->first;
    return true;
  }
  return false;
}

void EpochOffsetEstimator::reset()
{
  candidates_.clear();
  offset_seconds_.reset();
  last_sensor_stamp_ns_.reset();
}

bool EpochOffsetEstimator::locked() const noexcept
{
  return offset_seconds_.has_value();
}

std::int64_t EpochOffsetEstimator::offset_ns() const noexcept
{
  return offset_seconds_.value_or(0) * kNanosecondsPerSecond;
}

std::int64_t EpochOffsetEstimator::offset_seconds() const noexcept
{
  return offset_seconds_.value_or(0);
}

std::size_t EpochOffsetEstimator::sample_count() const noexcept
{
  return candidates_.size();
}

std::int64_t stamp_to_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond + stamp.nanosec;
}

builtin_interfaces::msg::Time nanoseconds_to_stamp(std::int64_t nanoseconds)
{
  const std::int64_t seconds = floor_divide(nanoseconds, kNanosecondsPerSecond);
  const std::int64_t remainder = nanoseconds - seconds * kNanosecondsPerSecond;
  if (seconds < std::numeric_limits<std::int32_t>::min() ||
    seconds > std::numeric_limits<std::int32_t>::max())
  {
    throw std::overflow_error("timestamp seconds exceed ROS builtin_interfaces/Time range");
  }
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(seconds);
  stamp.nanosec = static_cast<std::uint32_t>(remainder);
  return stamp;
}

sensor_msgs::msg::PointCloud2 filter_point_cloud(
  const sensor_msgs::msg::PointCloud2 & input,
  const CloudFilterConfig & config,
  std::int64_t stamp_offset_ns,
  CloudFilterStats * stats)
{
  if (input.is_bigendian) {
    throw std::invalid_argument("big-endian PointCloud2 is not supported");
  }
  if (input.point_step == 0 || config.voxel_size <= 0.0 || config.min_range < 0.0 ||
    config.max_range <= config.min_range || config.max_z <= config.min_z)
  {
    throw std::invalid_argument("invalid point cloud or filter configuration");
  }

  const auto * x_field = find_field(input, "x");
  const auto * y_field = find_field(input, "y");
  const auto * z_field = find_field(input, "z");
  validate_float_field(x_field, "x", input.point_step);
  validate_float_field(y_field, "y", input.point_step);
  validate_float_field(z_field, "z", input.point_step);

  const auto * timestamp_field = find_field(input, "timestamp");
  const bool adjust_point_timestamp =
    stamp_offset_ns != 0 && timestamp_field != nullptr &&
    timestamp_field->datatype == sensor_msgs::msg::PointField::FLOAT64 &&
    timestamp_field->count == 1 &&
    timestamp_field->offset + sizeof(double) <= input.point_step;

  CloudFilterStats local_stats;
  local_stats.input_points = static_cast<std::size_t>(input.width) * input.height;
  const double min_range_squared = config.min_range * config.min_range;
  const double max_range_squared = config.max_range * config.max_range;
  const double inverse_voxel_size = 1.0 / config.voxel_size;
  const double offset_seconds = static_cast<double>(stamp_offset_ns) * 1e-9;

  sensor_msgs::msg::PointCloud2 output;
  output.header = input.header;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.header.stamp = nanoseconds_to_stamp(
    stamp_to_nanoseconds(input.header.stamp) + stamp_offset_ns);
  output.height = 1;
  output.width = 0;
  output.row_step = 0;
  output.data.reserve(local_stats.input_points * input.point_step / 4U);

  std::unordered_set<VoxelKey, VoxelKeyHash> occupied;
  occupied.reserve(local_stats.input_points / 4U + 1U);

  for (std::uint32_t row = 0; row < input.height; ++row) {
    const std::size_t row_offset = static_cast<std::size_t>(row) * input.row_step;
    for (std::uint32_t column = 0; column < input.width; ++column) {
      const std::size_t point_offset = row_offset + static_cast<std::size_t>(column) * input.point_step;
      if (point_offset + input.point_step > input.data.size()) {
        throw std::invalid_argument("PointCloud2 data is shorter than its layout");
      }
      const std::uint8_t * point = input.data.data() + point_offset;
      const float x = read_float(point, x_field->offset);
      const float y = read_float(point, y_field->offset);
      const float z = read_float(point, z_field->offset);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      ++local_stats.finite_points;
      const double range_squared = static_cast<double>(x) * x + static_cast<double>(y) * y;
      if (range_squared < min_range_squared || range_squared > max_range_squared ||
        z < config.min_z || z > config.max_z)
      {
        continue;
      }

      const VoxelKey key{
        static_cast<std::int32_t>(std::floor(x * inverse_voxel_size)),
        static_cast<std::int32_t>(std::floor(y * inverse_voxel_size)),
        static_cast<std::int32_t>(std::floor(z * inverse_voxel_size))};
      if (!occupied.insert(key).second) {
        continue;
      }

      const std::size_t output_offset = output.data.size();
      output.data.insert(output.data.end(), point, point + input.point_step);
      if (adjust_point_timestamp) {
        double point_timestamp = 0.0;
        std::memcpy(
          &point_timestamp,
          output.data.data() + output_offset + timestamp_field->offset,
          sizeof(point_timestamp));
        if (std::isfinite(point_timestamp)) {
          point_timestamp += offset_seconds;
          std::memcpy(
            output.data.data() + output_offset + timestamp_field->offset,
            &point_timestamp,
            sizeof(point_timestamp));
        }
      }
    }
  }

  local_stats.output_points = output.data.size() / input.point_step;
  output.width = static_cast<std::uint32_t>(local_stats.output_points);
  output.row_step = output.width * output.point_step;
  output.is_dense = true;
  if (stats != nullptr) {
    *stats = local_stats;
  }
  return output;
}

}  // namespace fastlio_terrain_navigation_cpp
