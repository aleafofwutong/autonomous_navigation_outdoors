#include "fastlio_terrain_navigation_cpp/terrain_perception_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

#include "sensor_msgs/msg/point_field.hpp"

namespace fastlio_terrain_navigation_cpp
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

const sensor_msgs::msg::PointField * find_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  const auto iterator = std::find_if(
    cloud.fields.begin(), cloud.fields.end(),
    [&name](const auto & field) {return field.name == name;});
  return iterator == cloud.fields.end() ? nullptr : &(*iterator);
}

void validate_xyz(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const sensor_msgs::msg::PointField * field,
  const char * name)
{
  if (field == nullptr || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
    field->count != 1 || field->offset + sizeof(float) > cloud.point_step)
  {
    throw std::invalid_argument(std::string("PointCloud2 requires scalar float32 field ") + name);
  }
}

float read_float32(const std::uint8_t * data)
{
  float value = 0.0F;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

double read_numeric(
  const std::uint8_t * point, const sensor_msgs::msg::PointField * field,
  double fallback = 0.0)
{
  if (field == nullptr || field->count != 1) {
    return fallback;
  }
  const auto * data = point + field->offset;
  switch (field->datatype) {
    case sensor_msgs::msg::PointField::INT8: {
        std::int8_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::UINT8: {
        std::uint8_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::INT16: {
        std::int16_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::UINT16: {
        std::uint16_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::INT32: {
        std::int32_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::UINT32: {
        std::uint32_t value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    case sensor_msgs::msg::PointField::FLOAT32:
      return read_float32(data);
    case sensor_msgs::msg::PointField::FLOAT64: {
        double value;
        std::memcpy(&value, data, sizeof(value));
        return value;
      }
    default:
      return fallback;
  }
}

template<typename CallbackT>
void for_each_point(const sensor_msgs::msg::PointCloud2 & cloud, CallbackT callback)
{
  if (cloud.point_step == 0 || cloud.row_step < cloud.width * cloud.point_step ||
    cloud.data.size() < static_cast<std::size_t>(cloud.row_step) * cloud.height)
  {
    throw std::invalid_argument("PointCloud2 data is shorter than its declared layout");
  }
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    const auto row_offset = static_cast<std::size_t>(row) * cloud.row_step;
    for (std::uint32_t column = 0; column < cloud.width; ++column) {
      const auto offset = row_offset + static_cast<std::size_t>(column) * cloud.point_step;
      callback(cloud.data.data() + offset, offset);
    }
  }
}

Quaternion slerp(Quaternion first, Quaternion second, double fraction)
{
  first = normalized(first);
  second = normalized(second);
  double dot = first.x * second.x + first.y * second.y + first.z * second.z + first.w * second.w;
  if (dot < 0.0) {
    second = {-second.x, -second.y, -second.z, -second.w};
    dot = -dot;
  }
  dot = std::clamp(dot, -1.0, 1.0);
  if (dot > 0.9995) {
    return normalized({
      first.x + fraction * (second.x - first.x),
      first.y + fraction * (second.y - first.y),
      first.z + fraction * (second.z - first.z),
      first.w + fraction * (second.w - first.w)});
  }
  const double angle = std::acos(dot);
  const double sine = std::sin(angle);
  const double first_weight = std::sin((1.0 - fraction) * angle) / sine;
  const double second_weight = std::sin(fraction * angle) / sine;
  return {
    first_weight * first.x + second_weight * second.x,
    first_weight * first.y + second_weight * second.y,
    first_weight * first.z + second_weight * second.z,
    first_weight * first.w + second_weight * second.w};
}

bool mask_hit(const sensor_msgs::msg::Image & mask, int x, int y, int radius)
{
  if (mask.step < mask.width || mask.data.size() < static_cast<std::size_t>(mask.step) * mask.height) {
    throw std::invalid_argument("mask data is shorter than its declared layout");
  }
  for (int dy = -radius; dy <= radius; ++dy) {
    const int row = y + dy;
    if (row < 0 || row >= static_cast<int>(mask.height)) {
      continue;
    }
    for (int dx = -radius; dx <= radius; ++dx) {
      const int column = x + dx;
      if (column >= 0 && column < static_cast<int>(mask.width) &&
        mask.data[static_cast<std::size_t>(row) * mask.step + column] != 0)
      {
        return true;
      }
    }
  }
  return false;
}

struct Cell
{
  float minimum_z{std::numeric_limits<float>::infinity()};
  float maximum_z{-std::numeric_limits<float>::infinity()};
  double sum_z{0.0};
  std::uint32_t count{0};

  double elevation() const
  {
    return count == 0 ? std::numeric_limits<double>::quiet_NaN() :
           sum_z / static_cast<double>(count);
  }
};

}  // namespace

Quaternion normalized(const Quaternion & quaternion)
{
  const double norm = std::sqrt(
    quaternion.x * quaternion.x + quaternion.y * quaternion.y +
    quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  if (!std::isfinite(norm) || norm <= std::numeric_limits<double>::epsilon()) {
    throw std::invalid_argument("quaternion must be finite and non-zero");
  }
  return {quaternion.x / norm, quaternion.y / norm, quaternion.z / norm, quaternion.w / norm};
}

Vec3 apply_transform(const Vec3 & point, const RigidTransform & transform)
{
  const auto q = normalized(transform.rotation);
  const Vec3 q_vector{q.x, q.y, q.z};
  const Vec3 first_cross{
    q_vector.y * point.z - q_vector.z * point.y,
    q_vector.z * point.x - q_vector.x * point.z,
    q_vector.x * point.y - q_vector.y * point.x};
  const Vec3 second_cross{
    q_vector.y * first_cross.z - q_vector.z * first_cross.y,
    q_vector.z * first_cross.x - q_vector.x * first_cross.z,
    q_vector.x * first_cross.y - q_vector.y * first_cross.x};
  return {
    point.x + 2.0 * (q.w * first_cross.x + second_cross.x) + transform.translation.x,
    point.y + 2.0 * (q.w * first_cross.y + second_cross.y) + transform.translation.y,
    point.z + 2.0 * (q.w * first_cross.z + second_cross.z) + transform.translation.z};
}

std::optional<RigidTransform> interpolate_pose(
  const std::deque<PoseSample> & samples, std::int64_t stamp_ns, std::int64_t tolerance_ns)
{
  if (samples.empty() || stamp_ns <= 0 || tolerance_ns < 0) {
    return std::nullopt;
  }
  auto after = std::lower_bound(
    samples.begin(), samples.end(), stamp_ns,
    [](const PoseSample & sample, std::int64_t stamp) {return sample.stamp_ns < stamp;});
  if (after != samples.end() && after->stamp_ns == stamp_ns) {
    return after->pose;
  }
  if (after == samples.begin()) {
    return after->stamp_ns - stamp_ns <= tolerance_ns ?
           std::optional<RigidTransform>(after->pose) : std::nullopt;
  }
  if (after == samples.end()) {
    const auto & last = samples.back();
    return stamp_ns - last.stamp_ns <= tolerance_ns ?
           std::optional<RigidTransform>(last.pose) : std::nullopt;
  }
  const auto & before = *(after - 1);
  if (stamp_ns - before.stamp_ns > tolerance_ns || after->stamp_ns - stamp_ns > tolerance_ns) {
    return std::nullopt;
  }
  const double fraction = static_cast<double>(stamp_ns - before.stamp_ns) /
    static_cast<double>(after->stamp_ns - before.stamp_ns);
  return RigidTransform{
    {before.pose.translation.x + fraction * (after->pose.translation.x - before.pose.translation.x),
      before.pose.translation.y + fraction * (after->pose.translation.y - before.pose.translation.y),
      before.pose.translation.z + fraction * (after->pose.translation.z - before.pose.translation.z)},
    slerp(before.pose.rotation, after->pose.rotation, fraction)};
}

sensor_msgs::msg::PointCloud2 transform_cloud_preserving_fields(
  const sensor_msgs::msg::PointCloud2 & input, const RigidTransform & sensor_to_body,
  const RigidTransform & body_to_output, const std::string & output_frame)
{
  if (input.is_bigendian) {
    throw std::invalid_argument("big-endian PointCloud2 is not supported");
  }
  const auto * x_field = find_field(input, "x");
  const auto * y_field = find_field(input, "y");
  const auto * z_field = find_field(input, "z");
  validate_xyz(input, x_field, "x");
  validate_xyz(input, y_field, "y");
  validate_xyz(input, z_field, "z");
  auto output = input;
  output.header.frame_id = output_frame;
  for_each_point(input, [&](const std::uint8_t * point, std::size_t offset) {
    const Vec3 raw{
      read_float32(point + x_field->offset), read_float32(point + y_field->offset),
      read_float32(point + z_field->offset)};
    if (!std::isfinite(raw.x) || !std::isfinite(raw.y) || !std::isfinite(raw.z)) {
      return;
    }
    const auto transformed = apply_transform(apply_transform(raw, sensor_to_body), body_to_output);
    const float coordinates[3] = {
      static_cast<float>(transformed.x), static_cast<float>(transformed.y),
      static_cast<float>(transformed.z)};
    const std::uint32_t offsets[3] = {x_field->offset, y_field->offset, z_field->offset};
    for (std::size_t index = 0; index < 3; ++index) {
      std::memcpy(output.data.data() + offset + offsets[index], &coordinates[index], sizeof(float));
    }
  });
  return output;
}

RibbonFusionResult fuse_ribbon_points(
  const sensor_msgs::msg::PointCloud2 & lidar, const sensor_msgs::msg::Image & mask,
  const sensor_msgs::msg::CameraInfo & camera_info, const RibbonFusionConfig & config,
  const std::string & output_frame)
{
  if (lidar.is_bigendian ||
    (mask.encoding != "mono8" && mask.encoding != "8UC1"))
  {
    throw std::invalid_argument("fusion requires little-endian lidar and mono8 mask");
  }
  if (camera_info.k[0] <= 0.0 || camera_info.k[4] <= 0.0 ||
    camera_info.width == 0 || camera_info.height == 0 ||
    mask.width == 0 || mask.height == 0)
  {
    throw std::invalid_argument("invalid or mismatched camera calibration");
  }
  const double scale_x = static_cast<double>(mask.width) / camera_info.width;
  const double scale_y = static_cast<double>(mask.height) / camera_info.height;
  const double fx = camera_info.k[0] * scale_x;
  const double fy = camera_info.k[4] * scale_y;
  const double cx = camera_info.k[2] * scale_x;
  const double cy = camera_info.k[5] * scale_y;
  const auto * x_field = find_field(lidar, "x");
  const auto * y_field = find_field(lidar, "y");
  const auto * z_field = find_field(lidar, "z");
  const auto * intensity_field = find_field(lidar, "intensity");
  const auto * ring_field = find_field(lidar, "ring");
  const auto * timestamp_field = find_field(lidar, "timestamp");
  validate_xyz(lidar, x_field, "x");
  validate_xyz(lidar, y_field, "y");
  validate_xyz(lidar, z_field, "z");

  RibbonFusionResult result;
  auto & output = result.cloud;
  output.header = lidar.header;
  output.header.frame_id = output_frame;
  output.height = 1;
  output.is_bigendian = false;
  output.is_dense = true;
  output.point_step = 32;
  output.fields = {
    sensor_msgs::msg::PointField().set__name("x").set__offset(0).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("y").set__offset(4).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("z").set__offset(8).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("intensity").set__offset(12).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("reflectivity").set__offset(16).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("ring").set__offset(20).set__datatype(
      sensor_msgs::msg::PointField::UINT16).set__count(1),
    sensor_msgs::msg::PointField().set__name("timestamp").set__offset(24).set__datatype(
      sensor_msgs::msg::PointField::FLOAT64).set__count(1)};

  for_each_point(lidar, [&](const std::uint8_t * point, std::size_t) {
    const Vec3 lidar_point{
      read_float32(point + x_field->offset), read_float32(point + y_field->offset),
      read_float32(point + z_field->offset)};
    if (!std::isfinite(lidar_point.x) || !std::isfinite(lidar_point.y) || !std::isfinite(lidar_point.z)) {
      return;
    }
    const auto camera_point = apply_transform(lidar_point, config.lidar_to_camera);
    if (camera_point.z < config.minimum_depth || camera_point.z > config.maximum_depth) {
      return;
    }
    const int u = static_cast<int>(std::lround(fx * camera_point.x / camera_point.z + cx));
    const int v = static_cast<int>(std::lround(fy * camera_point.y / camera_point.z + cy));
    if (u < 0 || v < 0 || u >= static_cast<int>(mask.width) || v >= static_cast<int>(mask.height)) {
      return;
    }
    ++result.projected_points;
    if (!mask_hit(mask, u, v, std::max(0, config.mask_search_radius_px))) {
      return;
    }
    ++result.matched_points;
    const auto base_point = apply_transform(lidar_point, config.lidar_to_base);
    const std::size_t offset = output.data.size();
    output.data.resize(offset + output.point_step, 0);
    const float xyz[3] = {
      static_cast<float>(base_point.x), static_cast<float>(base_point.y),
      static_cast<float>(base_point.z)};
    const float semantic_id = 1.0F;
    const float reflectivity = static_cast<float>(read_numeric(point, intensity_field));
    const auto ring = static_cast<std::uint16_t>(std::clamp(read_numeric(point, ring_field), 0.0, 65535.0));
    const double timestamp = read_numeric(point, timestamp_field);
    std::memcpy(output.data.data() + offset, xyz, sizeof(xyz));
    std::memcpy(output.data.data() + offset + 12, &semantic_id, sizeof(semantic_id));
    std::memcpy(output.data.data() + offset + 16, &reflectivity, sizeof(reflectivity));
    std::memcpy(output.data.data() + offset + 20, &ring, sizeof(ring));
    std::memcpy(output.data.data() + offset + 24, &timestamp, sizeof(timestamp));
  });
  output.width = static_cast<std::uint32_t>(result.matched_points);
  output.row_step = output.width * output.point_step;
  return result;
}

LocalMapResult build_local_map(
  const sensor_msgs::msg::PointCloud2 & cloud, const Vec3 & robot,
  const LocalMapConfig & config, const std::vector<Vec3> & ribbon_points_map)
{
  if (config.width <= 0.0 || config.height <= 0.0 || config.resolution <= 0.0 ||
    config.minimum_range < 0.0 || config.maximum_range <= config.minimum_range ||
    config.self_filter_radius < 0.0 ||
    config.maximum_step_height <= 0.0 || config.maximum_slope_degrees <= 0.0 ||
    config.maximum_slope_degrees >= 90.0 || config.slope_window_radius_cells == 0 ||
    config.slope_height_noise_tolerance < 0.0 || config.minimum_points_per_cell == 0)
  {
    throw std::invalid_argument("invalid local map configuration");
  }
  const auto * x_field = find_field(cloud, "x");
  const auto * y_field = find_field(cloud, "y");
  const auto * z_field = find_field(cloud, "z");
  validate_xyz(cloud, x_field, "x");
  validate_xyz(cloud, y_field, "y");
  validate_xyz(cloud, z_field, "z");

  LocalMapResult result;
  result.width = static_cast<std::uint32_t>(std::ceil(config.width / config.resolution));
  result.height = static_cast<std::uint32_t>(std::ceil(config.height / config.resolution));
  result.origin_x = robot.x - 0.5 * result.width * config.resolution;
  result.origin_y = robot.y - 0.5 * result.height * config.resolution;
  result.costs.assign(static_cast<std::size_t>(result.width) * result.height, -1);
  std::vector<Cell> cells(result.costs.size());

  for_each_point(cloud, [&](const std::uint8_t * point, std::size_t) {
    const Vec3 value{
      read_float32(point + x_field->offset), read_float32(point + y_field->offset),
      read_float32(point + z_field->offset)};
    const double relative_x = value.x - robot.x;
    const double relative_y = value.y - robot.y;
    const double range_squared = relative_x * relative_x + relative_y * relative_y;
    if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z) ||
      range_squared < config.minimum_range * config.minimum_range ||
      range_squared > config.maximum_range * config.maximum_range ||
      range_squared < config.self_filter_radius * config.self_filter_radius ||
      value.z < robot.z + config.minimum_relative_z || value.z > robot.z + config.maximum_relative_z)
    {
      return;
    }
    const int column = static_cast<int>(std::floor((value.x - result.origin_x) / config.resolution));
    const int row = static_cast<int>(std::floor((value.y - result.origin_y) / config.resolution));
    if (column < 0 || row < 0 || column >= static_cast<int>(result.width) || row >= static_cast<int>(result.height)) {
      return;
    }
    ++result.accepted_points;
    auto & cell = cells[static_cast<std::size_t>(row) * result.width + column];
    cell.minimum_z = std::min(cell.minimum_z, static_cast<float>(value.z));
    cell.maximum_z = std::max(cell.maximum_z, static_cast<float>(value.z));
    cell.sum_z += value.z;
    ++cell.count;
  });

  for (std::size_t index = 0; index < cells.size(); ++index) {
    const auto & cell = cells[index];
    if (cell.count < config.minimum_points_per_cell) {
      continue;
    }
    result.costs[index] = cell.maximum_z - cell.minimum_z > config.maximum_step_height ? 100 : 0;
  }
  const auto is_known = [&cells, &config](std::size_t index) {
      return cells[index].count >= config.minimum_points_per_cell;
    };
  const auto axis_gradient = [
    &cells, &config, &result, &is_known](
    std::uint32_t column, std::uint32_t row, int dx, int dy)
    -> std::optional<double>
    {
      const auto center_index = static_cast<std::size_t>(row) * result.width + column;
      int negative_distance = 0;
      int positive_distance = 0;
      std::size_t negative_index = center_index;
      std::size_t positive_index = center_index;
      for (std::size_t offset = 1; offset <= config.slope_window_radius_cells; ++offset) {
        const int negative_x = static_cast<int>(column) - dx * static_cast<int>(offset);
        const int negative_y = static_cast<int>(row) - dy * static_cast<int>(offset);
        if (negative_x >= 0 && negative_y >= 0 &&
          negative_x < static_cast<int>(result.width) &&
          negative_y < static_cast<int>(result.height))
        {
          const auto index = static_cast<std::size_t>(negative_y) * result.width + negative_x;
          if (is_known(index)) {
            negative_distance = static_cast<int>(offset);
            negative_index = index;
          }
        }
        const int positive_x = static_cast<int>(column) + dx * static_cast<int>(offset);
        const int positive_y = static_cast<int>(row) + dy * static_cast<int>(offset);
        if (positive_x >= 0 && positive_y >= 0 &&
          positive_x < static_cast<int>(result.width) &&
          positive_y < static_cast<int>(result.height))
        {
          const auto index = static_cast<std::size_t>(positive_y) * result.width + positive_x;
          if (is_known(index)) {
            positive_distance = static_cast<int>(offset);
            positive_index = index;
          }
        }
      }
      if (negative_distance > 0 && positive_distance > 0) {
        const double rise = cells[positive_index].elevation() -
          cells[negative_index].elevation();
        const double distance = (negative_distance + positive_distance) * config.resolution;
        const double filtered_rise = std::copysign(
          std::max(0.0, std::abs(rise) - config.slope_height_noise_tolerance), rise);
        return filtered_rise / distance;
      }
      const int distance_cells = positive_distance > 0 ? positive_distance : negative_distance;
      if (distance_cells == 0) {
        return std::nullopt;
      }
      const auto neighbor_index = positive_distance > 0 ? positive_index : negative_index;
      double rise = cells[neighbor_index].elevation() - cells[center_index].elevation();
      if (negative_distance > 0) {
        rise = -rise;
      }
      rise = std::copysign(
        std::max(0.0, std::abs(rise) - config.slope_height_noise_tolerance), rise);
      return rise / (distance_cells * config.resolution);
    };
  for (std::uint32_t row = 0; row < result.height; ++row) {
    for (std::uint32_t column = 0; column < result.width; ++column) {
      const std::size_t index = static_cast<std::size_t>(row) * result.width + column;
      if (!is_known(index) || result.costs[index] == 100) {
        continue;
      }
      const auto gradient_x = axis_gradient(column, row, 1, 0);
      const auto gradient_y = axis_gradient(column, row, 0, 1);
      if (!gradient_x && !gradient_y) {
        continue;
      }
      const double slope_degrees = std::atan(std::hypot(
          gradient_x.value_or(0.0), gradient_y.value_or(0.0))) * 180.0 / kPi;
      if (slope_degrees > config.maximum_slope_degrees) {
        result.costs[index] = 100;
      }
    }
  }
  for (const auto & point : ribbon_points_map) {
    const int column = static_cast<int>(std::floor((point.x - result.origin_x) / config.resolution));
    const int row = static_cast<int>(std::floor((point.y - result.origin_y) / config.resolution));
    if (column >= 0 && row >= 0 && column < static_cast<int>(result.width) && row < static_cast<int>(result.height)) {
      result.costs[static_cast<std::size_t>(row) * result.width + column] = 100;
    }
  }
  for (std::uint32_t row = 0; row < result.height; ++row) {
    for (std::uint32_t column = 0; column < result.width; ++column) {
      const std::size_t index = static_cast<std::size_t>(row) * result.width + column;
      if (cells[index].count >= config.minimum_points_per_cell) {
        result.clearing_points.push_back({
          result.origin_x + (column + 0.5) * config.resolution,
          result.origin_y + (row + 0.5) * config.resolution,
          cells[index].minimum_z});
      }
      if (result.costs[index] == 100) {
        const double z = cells[index].count > 0 ? cells[index].maximum_z : robot.z;
        result.obstacle_points.push_back({
          result.origin_x + (column + 0.5) * config.resolution,
          result.origin_y + (row + 0.5) * config.resolution, z});
      }
    }
  }
  return result;
}

sensor_msgs::msg::PointCloud2 make_xyzi_cloud(
  const std::vector<Vec3> & points, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, float intensity)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.fields = {
    sensor_msgs::msg::PointField().set__name("x").set__offset(0).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("y").set__offset(4).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("z").set__offset(8).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1),
    sensor_msgs::msg::PointField().set__name("intensity").set__offset(12).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1)};
  cloud.data.resize(points.size() * cloud.point_step);
  for (std::size_t index = 0; index < points.size(); ++index) {
    const float packed[4] = {
      static_cast<float>(points[index].x), static_cast<float>(points[index].y),
      static_cast<float>(points[index].z), intensity};
    std::memcpy(cloud.data.data() + index * cloud.point_step, packed, sizeof(packed));
  }
  return cloud;
}

}  // namespace fastlio_terrain_navigation_cpp
