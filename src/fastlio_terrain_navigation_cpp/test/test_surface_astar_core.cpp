#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "fastlio_terrain_navigation_cpp/surface_astar_core.hpp"

namespace
{

using fastlio_terrain_navigation_cpp::SurfaceAStarConfig;
using fastlio_terrain_navigation_cpp::SurfaceGrid;
using fastlio_terrain_navigation_cpp::plan_surface_path;
using fastlio_terrain_navigation_cpp::surface_cell_is_traversable;
using fastlio_terrain_navigation_cpp::surface_geometry_is_traversable;

SurfaceGrid flat_grid(std::size_t width = 7, std::size_t height = 5)
{
  SurfaceGrid grid;
  grid.width = width;
  grid.height = height;
  grid.resolution = 0.1;
  const auto size = width * height;
  grid.costs.assign(size, 0);
  grid.elevation.assign(size, 0.0F);
  grid.slope.assign(size, 0.0F);
  grid.roughness.assign(size, 0.0F);
  grid.step.assign(size, 0.0F);
  return grid;
}

TEST(SurfaceAStarCore, PlansOverMeasuredSurface)
{
  const auto grid = flat_grid();
  const auto path = plan_surface_path(grid, 2 * grid.width, 2 * grid.width + 6, {});

  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front(), 2 * grid.width);
  EXPECT_EQ(path.back(), 2 * grid.width + 6);
}

TEST(SurfaceAStarCore, RejectsSlopeRoughnessAndStepLimits)
{
  auto grid = flat_grid();
  SurfaceAStarConfig config;
  const auto cell = 2 * grid.width + 3;

  grid.slope[cell] = 35.1F;
  EXPECT_FALSE(surface_cell_is_traversable(grid, cell, config));
  grid.slope[cell] = 0.0F;
  grid.roughness[cell] = 0.081F;
  EXPECT_FALSE(surface_cell_is_traversable(grid, cell, config));
  grid.roughness[cell] = 0.0F;
  grid.step[cell] = 0.351F;
  EXPECT_FALSE(surface_cell_is_traversable(grid, cell, config));
}

TEST(SurfaceAStarCore, DetoursAroundUnsafeVerticalTransition)
{
  auto grid = flat_grid();
  const auto blocked = 2 * grid.width + 3;
  grid.elevation[blocked] = 0.40F;
  const auto path = plan_surface_path(grid, 2 * grid.width, 2 * grid.width + 6, {});

  ASSERT_FALSE(path.empty());
  EXPECT_EQ(std::find(path.begin(), path.end(), blocked), path.end());
  EXPECT_TRUE(
    std::any_of(
      path.begin(), path.end(), [&grid](std::size_t index) {
        return index / grid.width != 2;
      }));
}

TEST(SurfaceAStarCore, DoesNotCutDiagonalObstacleCorners)
{
  auto grid = flat_grid(3, 3);
  grid.costs[1] = 254;
  grid.costs[3] = 254;

  const auto path = plan_surface_path(grid, 0, 4, {});

  EXPECT_TRUE(path.empty());
}

TEST(SurfaceAStarCore, RejectsHighInflationBeforeFootprintReachesTerrainEdge)
{
  auto grid = flat_grid();
  SurfaceAStarConfig config;
  const auto cell = 2 * grid.width + 3;

  grid.costs[cell] = config.lethal_cost;

  EXPECT_FALSE(surface_cell_is_traversable(grid, cell, config));
  EXPECT_TRUE(surface_geometry_is_traversable(grid, cell, config));
}

TEST(SurfaceAStarCore, StillRejectsUnsafeGeometryWhenMapCostIsClear)
{
  auto grid = flat_grid();
  SurfaceAStarConfig config;
  const auto cell = 2 * grid.width + 3;

  grid.slope[cell] = 42.0F;

  EXPECT_FALSE(surface_geometry_is_traversable(grid, cell, config));
  EXPECT_FALSE(surface_cell_is_traversable(grid, cell, config));
}

TEST(SurfaceAStarCore, PrefersCenterOfInflatedNarrowCorridor)
{
  auto grid = flat_grid(9, 5);
  SurfaceAStarConfig config;
  config.cost_weight = 8.0;
  for (std::size_t x = 0; x < grid.width; ++x) {
    grid.costs[x] = 254;
    grid.costs[4 * grid.width + x] = 254;
  }
  for (std::size_t x = 1; x + 1 < grid.width; ++x) {
    grid.costs[grid.width + x] = 150;
    grid.costs[3 * grid.width + x] = 150;
  }

  const auto start = grid.width;
  const auto goal = grid.width + grid.width - 1;
  const auto path = plan_surface_path(grid, start, goal, config);

  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(
    std::any_of(
      path.begin(), path.end(), [&grid](std::size_t index) {
        return index / grid.width == 2;
      }));
}

TEST(SurfaceAStarCore, UsesHardEdgeDistanceToFollowCorridorCenter)
{
  auto grid = flat_grid(15, 7);
  SurfaceAStarConfig config;
  config.minimum_clearance = 0.09;
  config.preferred_clearance = 0.30;
  config.clearance_weight = 12.0;
  for (std::size_t x = 0; x < grid.width; ++x) {
    grid.costs[x] = 254;
    grid.costs[6 * grid.width + x] = 254;
  }
  const auto start = grid.width;
  const auto goal = grid.width + grid.width - 1;

  const auto path = plan_surface_path(grid, start, goal, config);

  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(
    std::any_of(
      path.begin(), path.end(), [&grid](std::size_t index) {
        return index / grid.width == 3;
      }));
}

TEST(SurfaceAStarCore, RejectsGoalInsideHardEdgeInset)
{
  auto grid = flat_grid(9, 7);
  SurfaceAStarConfig config;
  config.minimum_clearance = 0.20;
  config.preferred_clearance = 0.30;
  config.clearance_weight = 8.0;
  for (std::size_t x = 0; x < grid.width; ++x) {
    grid.costs[x] = 254;
    grid.costs[6 * grid.width + x] = 254;
  }

  const auto path = plan_surface_path(
    grid, 3 * grid.width, grid.width + grid.width - 1, config);

  EXPECT_TRUE(path.empty());
}

TEST(SurfaceAStarCore, RequiresCompleteTerrainLayersByDefault)
{
  auto grid = flat_grid();
  grid.slope.clear();

  EXPECT_TRUE(plan_surface_path(grid, 0, grid.width - 1, {}).empty());
}

}  // namespace
