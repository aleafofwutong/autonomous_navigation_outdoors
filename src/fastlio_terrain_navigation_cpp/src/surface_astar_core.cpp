#include "fastlio_terrain_navigation_cpp/surface_astar_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fastlio_terrain_navigation_cpp
{
namespace
{

constexpr std::uint8_t kUnknownCost = 255;

void validate_grid(const SurfaceGrid & grid)
{
  const auto size = grid.width * grid.height;
  if (grid.width == 0 || grid.height == 0 || grid.resolution <= 0.0 ||
    grid.costs.size() != size || grid.elevation.size() != size)
  {
    throw std::invalid_argument("surface grid dimensions are inconsistent");
  }
  for (const auto * layer : {&grid.slope, &grid.roughness, &grid.step}) {
    if (!layer->empty() && layer->size() != size) {
      throw std::invalid_argument("surface layer dimensions are inconsistent");
    }
  }
}

double normalized_layer_cost(float value, double maximum)
{
  if (!std::isfinite(value) || maximum <= 0.0) {
    return 0.0;
  }
  return std::clamp(static_cast<double>(value) / maximum, 0.0, 1.0);
}

double heuristic(const SurfaceGrid & grid, std::size_t from, std::size_t goal)
{
  const auto from_x = static_cast<double>(from % grid.width);
  const auto from_y = static_cast<double>(from / grid.width);
  const auto goal_x = static_cast<double>(goal % grid.width);
  const auto goal_y = static_cast<double>(goal / grid.width);
  const double dx = (goal_x - from_x) * grid.resolution;
  const double dy = (goal_y - from_y) * grid.resolution;
  const double dz = static_cast<double>(grid.elevation[goal]) -
    static_cast<double>(grid.elevation[from]);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::vector<double> hard_hazard_clearance(
  const SurfaceGrid & grid, const SurfaceAStarConfig & config)
{
  const auto size = grid.width * grid.height;
  std::vector<double> distance(size, std::numeric_limits<double>::infinity());
  using QueueEntry = std::pair<double, std::size_t>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
  for (std::size_t index = 0; index < size; ++index) {
    const auto cost = grid.costs[index];
    const bool hard_cost = (!config.allow_unknown && cost == kUnknownCost) ||
      (cost != kUnknownCost && cost >= 254);
    if (hard_cost || !surface_geometry_is_traversable(grid, index, config)) {
      distance[index] = 0.0;
      open.emplace(0.0, index);
    }
  }
  const std::array<std::pair<int, int>, 8> neighbors{{
    {-1, -1}, {0, -1}, {1, -1}, {-1, 0},
    {1, 0}, {-1, 1}, {0, 1}, {1, 1}}};
  while (!open.empty()) {
    const auto [current_distance, current] = open.top();
    open.pop();
    if (current_distance > distance[current]) {
      continue;
    }
    const int current_x = static_cast<int>(current % grid.width);
    const int current_y = static_cast<int>(current / grid.width);
    for (const auto & [dx, dy] : neighbors) {
      const int next_x = current_x + dx;
      const int next_y = current_y + dy;
      if (next_x < 0 || next_y < 0 ||
        next_x >= static_cast<int>(grid.width) ||
        next_y >= static_cast<int>(grid.height))
      {
        continue;
      }
      const auto next = static_cast<std::size_t>(next_y) * grid.width +
        static_cast<std::size_t>(next_x);
      const double candidate = current_distance + grid.resolution * std::hypot(dx, dy);
      if (candidate < distance[next]) {
        distance[next] = candidate;
        open.emplace(candidate, next);
      }
    }
  }
  return distance;
}

bool transition_is_traversable(
  const SurfaceGrid & grid, std::size_t from, std::size_t to,
  int dx, int dy, const SurfaceAStarConfig & config)
{
  if (!surface_cell_is_traversable(grid, to, config)) {
    return false;
  }
  const double planar_distance = grid.resolution * std::hypot(dx, dy);
  const double rise = std::abs(
    static_cast<double>(grid.elevation[to]) -
    static_cast<double>(grid.elevation[from]));
  if (rise > config.maximum_step_height) {
    return false;
  }
  const double edge_slope = std::atan2(rise, planar_distance) * 180.0 / M_PI;
  return edge_slope <= config.maximum_slope_degrees;
}

}  // namespace

bool surface_cell_is_traversable(
  const SurfaceGrid & grid, std::size_t index,
  const SurfaceAStarConfig & config)
{
  if (index >= grid.costs.size() || index >= grid.elevation.size()) {
    return false;
  }
  const auto cost = grid.costs[index];
  if ((!config.allow_unknown && cost == kUnknownCost) ||
    (cost != kUnknownCost && cost >= config.lethal_cost))
  {
    return false;
  }
  return surface_geometry_is_traversable(grid, index, config);
}

bool surface_geometry_is_traversable(
  const SurfaceGrid & grid, std::size_t index,
  const SurfaceAStarConfig & config)
{
  if (index >= grid.elevation.size() || !std::isfinite(grid.elevation[index])) {
    return false;
  }
  const bool layers_present = !grid.slope.empty() &&
    !grid.roughness.empty() && !grid.step.empty();
  if (config.require_terrain_layers && !layers_present) {
    return false;
  }
  if (!layers_present) {
    return true;
  }
  const float slope = grid.slope[index];
  const float roughness = grid.roughness[index];
  const float step = grid.step[index];
  if (config.require_terrain_layers &&
    (!std::isfinite(slope) || !std::isfinite(roughness) || !std::isfinite(step)))
  {
    return false;
  }
  return (!std::isfinite(slope) || slope <= config.maximum_slope_degrees) &&
         (!std::isfinite(roughness) || roughness <= config.maximum_roughness) &&
         (!std::isfinite(step) || step <= config.maximum_step_height);
}

std::vector<std::size_t> plan_surface_path(
  const SurfaceGrid & grid, std::size_t start_index,
  std::size_t goal_index, const SurfaceAStarConfig & config)
{
  validate_grid(grid);
  if (config.minimum_clearance < 0.0 || config.preferred_clearance < 0.0 ||
    config.clearance_weight < 0.0 ||
    (config.preferred_clearance > 0.0 &&
    config.preferred_clearance < config.minimum_clearance))
  {
    throw std::invalid_argument("surface clearance configuration is invalid");
  }
  const auto size = grid.width * grid.height;
  if (start_index >= size || goal_index >= size ||
    !surface_cell_is_traversable(grid, start_index, config) ||
    !surface_cell_is_traversable(grid, goal_index, config))
  {
    return {};
  }
  if (start_index == goal_index) {
    return {start_index};
  }

  const auto clearance = hard_hazard_clearance(grid, config);
  if (clearance[goal_index] < config.minimum_clearance) {
    return {};
  }

  using QueueEntry = std::pair<double, std::size_t>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
  std::vector<double> distance(size, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(size, size);
  std::vector<bool> closed(size, false);
  distance[start_index] = 0.0;
  open.emplace(heuristic(grid, start_index, goal_index), start_index);
  const std::array<std::pair<int, int>, 8> neighbors{{
    {-1, -1}, {0, -1}, {1, -1}, {-1, 0},
    {1, 0}, {-1, 1}, {0, 1}, {1, 1}}};

  std::size_t iterations = 0;
  while (!open.empty() && iterations++ < config.maximum_iterations) {
    const auto current = open.top().second;
    open.pop();
    if (closed[current]) {
      continue;
    }
    closed[current] = true;
    if (current == goal_index) {
      break;
    }
    const int current_x = static_cast<int>(current % grid.width);
    const int current_y = static_cast<int>(current / grid.width);
    for (const auto & [dx, dy] : neighbors) {
      const int next_x = current_x + dx;
      const int next_y = current_y + dy;
      if (next_x < 0 || next_y < 0 ||
        next_x >= static_cast<int>(grid.width) ||
        next_y >= static_cast<int>(grid.height))
      {
        continue;
      }
      const auto next = static_cast<std::size_t>(next_y) * grid.width +
        static_cast<std::size_t>(next_x);
      if (closed[next] ||
        !transition_is_traversable(grid, current, next, dx, dy, config))
      {
        continue;
      }
      if (clearance[next] < config.minimum_clearance &&
        clearance[next] + 1e-9 < clearance[current])
      {
        // A robot already inside the inset band may monotonically retreat to
        // safety, but a new route may never move closer to the hard edge.
        continue;
      }
      if (dx != 0 && dy != 0) {
        const auto horizontal = static_cast<std::size_t>(current_y) * grid.width +
          static_cast<std::size_t>(next_x);
        const auto vertical = static_cast<std::size_t>(next_y) * grid.width +
          static_cast<std::size_t>(current_x);
        if (!transition_is_traversable(grid, current, horizontal, dx, 0, config) ||
          !transition_is_traversable(grid, current, vertical, 0, dy, config))
        {
          continue;
        }
      }
      const double planar = grid.resolution * std::hypot(dx, dy);
      const double dz = static_cast<double>(grid.elevation[next]) -
        static_cast<double>(grid.elevation[current]);
      const double spatial = std::hypot(planar, dz);
      const double map_cost = grid.costs[next] == kUnknownCost ? 1.0 :
        static_cast<double>(grid.costs[next]) /
        std::max(1.0, static_cast<double>(config.lethal_cost - 1));
      double clearance_penalty = 0.0;
      if (config.preferred_clearance > 0.0 &&
        std::isfinite(clearance[next]) &&
        clearance[next] < config.preferred_clearance)
      {
        const double deficit =
          (config.preferred_clearance - clearance[next]) /
          config.preferred_clearance;
        clearance_penalty = config.clearance_weight * deficit * deficit;
      }
      const double terrain_factor = 1.0 +
        config.cost_weight * map_cost +
        config.slope_weight * normalized_layer_cost(
        grid.slope.empty() ? NAN : grid.slope[next], config.maximum_slope_degrees) +
        config.roughness_weight * normalized_layer_cost(
        grid.roughness.empty() ? NAN : grid.roughness[next], config.maximum_roughness) +
        config.step_weight * normalized_layer_cost(
        grid.step.empty() ? NAN : grid.step[next], config.maximum_step_height) +
        clearance_penalty;
      const double candidate = distance[current] + spatial * terrain_factor;
      if (candidate < distance[next]) {
        distance[next] = candidate;
        parent[next] = current;
        open.emplace(candidate + heuristic(grid, next, goal_index), next);
      }
    }
  }

  if (parent[goal_index] == size) {
    return {};
  }
  std::vector<std::size_t> path;
  for (auto current = goal_index; current != start_index; current = parent[current]) {
    path.push_back(current);
  }
  path.push_back(start_index);
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace fastlio_terrain_navigation_cpp
