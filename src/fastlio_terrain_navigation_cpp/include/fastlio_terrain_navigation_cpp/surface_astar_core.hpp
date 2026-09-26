#ifndef FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_CORE_HPP_
#define FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace fastlio_terrain_navigation_cpp
{

struct SurfaceGrid
{
  std::size_t width{0};
  std::size_t height{0};
  double resolution{0.1};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<std::uint8_t> costs;
  std::vector<float> elevation;
  std::vector<float> slope;
  std::vector<float> roughness;
  std::vector<float> step;
};

struct SurfaceAStarConfig
{
  double maximum_slope_degrees{35.0};
  double maximum_step_height{0.35};
  double maximum_roughness{0.08};
  double cost_weight{2.5};
  double slope_weight{1.5};
  double roughness_weight{1.0};
  double step_weight{1.5};
  // Keep the route away from cliffs, hard obstacles and the measured/unknown
  // boundary. The minimum is a hard center-point clearance; the preferred
  // distance adds a smooth medial-axis bias without making wide open areas
  // artificially expensive.
  double minimum_clearance{0.0};
  double preferred_clearance{0.0};
  double clearance_weight{0.0};
  std::size_t maximum_iterations{1000000};
  // Reject the high-cost inflation band before the robot footprint reaches a
  // terrain edge. Values at or above this threshold are not expanded by A*.
  std::uint8_t lethal_cost{180};
  bool allow_unknown{false};
  bool require_terrain_layers{true};
};

bool surface_geometry_is_traversable(
  const SurfaceGrid & grid,
  std::size_t index,
  const SurfaceAStarConfig & config);

bool surface_cell_is_traversable(
  const SurfaceGrid & grid,
  std::size_t index,
  const SurfaceAStarConfig & config);

std::vector<std::size_t> plan_surface_path(
  const SurfaceGrid & grid,
  std::size_t start_index,
  std::size_t goal_index,
  const SurfaceAStarConfig & config);

}  // namespace fastlio_terrain_navigation_cpp

#endif  // FASTLIO_TERRAIN_NAVIGATION_CPP__SURFACE_ASTAR_CORE_HPP_
