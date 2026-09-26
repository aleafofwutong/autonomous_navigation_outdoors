"""Vectorized 2.5D elevation mapping and geometric traversability analysis."""

from dataclasses import dataclass
import math
from typing import Dict

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree


UNKNOWN_COST = -1
LETHAL_COST = 100


@dataclass(frozen=True)
class TerrainLimits:
    max_slope_deg: float = 35.0
    max_step_height: float = 0.35
    max_roughness: float = 0.08
    overhang_min_span: float = 0.45
    overhang_evidence_threshold: int = 4
    overhang_hit_increment: int = 3
    overhang_decay_per_cloud: int = 1
    overhang_evidence_max: int = 60
    gradient_discontinuity: float = 0.15
    slope_window_radius_cells: int = 2
    slope_height_noise_tolerance: float = 0.0
    min_points_per_cell: int = 1


def voxel_downsample(points: np.ndarray, leaf_size: float) -> np.ndarray:
    """Keep one centroid for every 3D voxel."""
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError('points must be an N x 3-or-larger array')
    if not math.isfinite(leaf_size) or leaf_size <= 0.0:
        raise ValueError('leaf_size must be positive and finite')
    finite = np.isfinite(points[:, :3]).all(axis=1)
    points = points[finite, :3]
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    keys = np.floor(points / leaf_size).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    count = np.bincount(inverse).astype(np.float64)
    result = np.empty((count.size, 3), dtype=np.float32)
    for axis in range(3):
        result[:, axis] = np.bincount(
            inverse, weights=points[:, axis], minlength=count.size
        ) / count
    return result


def adaptive_radius_outlier_filter(
    points: np.ndarray,
    sensor_position: np.ndarray,
    min_neighbors: int,
    base_radius: float,
    range_ratio: float,
) -> np.ndarray:
    """Remove isolated returns with a radius that grows with sensor range.

    A fixed radius removes valid far-range lidar rings because their angular
    spacing grows with distance. ``min_neighbors`` counts other nearby
    returns, excluding the query point itself. The kth-neighbour threshold
    keeps surfaces with repeated local support while rejecting isolated
    multipath returns.
    """
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError('points must be an N x 3-or-larger array')
    if min_neighbors < 0:
        raise ValueError('min_neighbors must be non-negative')
    if not math.isfinite(base_radius) or base_radius <= 0.0:
        raise ValueError('base_radius must be positive and finite')
    if not math.isfinite(range_ratio) or range_ratio < 0.0:
        raise ValueError('range_ratio must be non-negative and finite')

    xyz = np.ascontiguousarray(points[:, :3])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if min_neighbors == 0:
        return xyz
    if xyz.shape[0] <= min_neighbors:
        return np.empty((0, 3), dtype=np.float32)

    sensor_position = np.asarray(sensor_position, dtype=np.float32).reshape(3)
    ranges = np.linalg.norm(xyz - sensor_position, axis=1)
    distances, _indices = cKDTree(xyz).query(
        xyz,
        k=min_neighbors + 1,
        workers=1,
    )
    kth_neighbor = distances[:, -1]
    allowed_radius = base_radius + range_ratio * ranges
    keep = np.isfinite(kth_neighbor) & (kth_neighbor <= allowed_radius)
    return np.ascontiguousarray(xyz[keep])


def quaternion_rotation_matrix(quaternion: np.ndarray) -> np.ndarray:
    """Return the body-to-map rotation for an ``[x, y, z, w]`` quaternion."""
    quaternion = np.asarray(quaternion, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm <= np.finfo(np.float64).eps:
        raise ValueError('quaternion must be finite and non-zero')
    x, y, z, w = quaternion / norm
    return np.array([
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ], dtype=np.float32)


def geometry_filter(
    points: np.ndarray,
    sensor_position: np.ndarray,
    min_range: float,
    max_range: float,
    min_relative_z: float,
    max_relative_z: float,
    self_filter_radius: float,
    self_filter_position: np.ndarray = None,
    body_to_map_rotation: np.ndarray = None,
) -> np.ndarray:
    """Remove non-finite, out-of-range, height, and robot-body returns.

    Range and relative-height limits are measured from the lidar origin. The
    body exclusion is measured around the robot origin in body coordinates so
    it remains attached to a robot with non-zero roll or pitch.
    """
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    sensor_position = np.asarray(sensor_position, dtype=np.float32).reshape(3)
    sensor_delta = points[:, :3] - sensor_position
    distance_squared = np.einsum(
        'ij,ij->i', sensor_delta, sensor_delta
    )
    if self_filter_position is None:
        self_filter_position = sensor_position
    else:
        self_filter_position = np.asarray(
            self_filter_position, dtype=np.float32
        ).reshape(3)
    if body_to_map_rotation is None:
        body_to_map_rotation = np.eye(3, dtype=np.float32)
    else:
        body_to_map_rotation = np.asarray(
            body_to_map_rotation, dtype=np.float32
        ).reshape(3, 3)
    body_delta = (
        points[:, :3] - self_filter_position
    ) @ body_to_map_rotation
    body_planar_squared = body_delta[:, 0] ** 2 + body_delta[:, 1] ** 2
    mask = np.isfinite(points[:, :3]).all(axis=1)
    mask &= distance_squared >= min_range ** 2
    mask &= distance_squared <= max_range ** 2
    mask &= sensor_delta[:, 2] >= min_relative_z
    mask &= sensor_delta[:, 2] <= max_relative_z
    mask &= body_planar_squared >= self_filter_radius ** 2
    return np.ascontiguousarray(points[mask, :3])


class ElevationGrid:
    """Persistent fixed-extent 2.5D map with explicit terrain layers."""

    def __init__(
        self,
        resolution: float,
        width: int,
        height: int,
        origin_x: float,
        origin_y: float,
        limits: TerrainLimits,
    ):
        if resolution <= 0.0 or width <= 0 or height <= 0:
            raise ValueError('grid resolution and dimensions must be positive')
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.limits = limits
        shape = (self.height, self.width)
        self.elevation = np.full(shape, np.nan, dtype=np.float32)
        self.minimum = np.full(shape, np.inf, dtype=np.float32)
        self.maximum = np.full(shape, -np.inf, dtype=np.float32)
        self.point_count = np.zeros(shape, dtype=np.uint32)
        self.inferred = np.zeros(shape, dtype=bool)
        self.overhang_evidence = np.zeros(shape, dtype=np.uint8)
        self.slope = np.full(shape, np.nan, dtype=np.float32)
        self.roughness = np.full(shape, np.nan, dtype=np.float32)
        self.step = np.full(shape, np.nan, dtype=np.float32)
        self.overhang = np.zeros(shape, dtype=bool)
        self.cliff = np.zeros(shape, dtype=bool)
        self.cost = np.full(shape, UNKNOWN_COST, dtype=np.int8)

    @property
    def known(self) -> np.ndarray:
        return self.point_count >= self.limits.min_points_per_cell

    def world_to_cell(self, x, y):
        def cell_index(values, origin):
            scaled = (np.asarray(values) - origin) / self.resolution
            nearest = np.rint(scaled)
            # Registered clouds commonly use float32. A coordinate that is
            # mathematically on a cell boundary can consequently arrive a few
            # ulps below it; raw floor() then aliases adjacent scan lines into
            # one cell and leaves artificial unknown stripes in flat ground.
            scaled = np.where(
                np.isclose(scaled, nearest, rtol=0.0, atol=1e-4),
                nearest,
                scaled,
            )
            return np.floor(scaled).astype(np.int64)

        column = cell_index(x, self.origin_x)
        row = cell_index(y, self.origin_y)
        return row, column

    def cell_centers(self):
        rows, columns = np.indices((self.height, self.width))
        x = self.origin_x + (columns + 0.5) * self.resolution
        y = self.origin_y + (rows + 0.5) * self.resolution
        return x.astype(np.float32), y.astype(np.float32)

    def update(self, points: np.ndarray, recompute: bool = True):
        """Fuse a registered point cloud and recompute all derived layers."""
        points = np.asarray(points, dtype=np.float32)
        if points.size == 0:
            return 0
        rows, columns = self.world_to_cell(points[:, 0], points[:, 1])
        inside = (
            (rows >= 0) & (rows < self.height)
            & (columns >= 0) & (columns < self.width)
            & np.isfinite(points[:, 2])
        )
        if not np.any(inside):
            return 0
        rows = rows[inside]
        columns = columns[inside]
        z = points[inside, 2]
        flat = rows * self.width + columns
        size = self.width * self.height
        scan_min = np.full(size, np.inf, dtype=np.float32)
        scan_max = np.full(size, -np.inf, dtype=np.float32)
        scan_count = np.zeros(size, dtype=np.uint32)
        np.minimum.at(scan_min, flat, z)
        np.maximum.at(scan_max, flat, z)
        np.add.at(scan_count, flat, 1)
        touched = scan_count > 0

        minimum = self.minimum.ravel()
        maximum = self.maximum.ravel()
        count = self.point_count.ravel()
        elevation = self.elevation.ravel()
        first_observation = touched & (count == 0)
        repeated = touched & (count > 0)
        elevation[first_observation] = scan_min[first_observation]
        # Preserve a lower surface under walls and overhangs without making a
        # single low range outlier permanent. Nearby repeated measurements may
        # recover upward immediately; downward changes are bounded unless the
        # separation is large enough to identify a distinct lower surface.
        previous = elevation[repeated]
        observed = scan_min[repeated]
        difference = observed - previous
        max_downward_update = max(
            np.finfo(np.float32).eps,
            min(
                self.limits.max_roughness * 0.5,
                self.limits.gradient_discontinuity,
            ),
        )
        updated = np.maximum(observed, previous - max_downward_update)
        distinct_lower_surface = (
            difference <= -self.limits.overhang_min_span
        )
        updated[distinct_lower_surface] = observed[distinct_lower_surface]
        nearby_higher_surface = (
            (difference > 0.0)
            & (difference <= self.limits.gradient_discontinuity)
        )
        updated[nearby_higher_surface] = observed[nearby_higher_surface]
        updated[difference > self.limits.gradient_discontinuity] = previous[
            difference > self.limits.gradient_discontinuity
        ]
        elevation[repeated] = updated
        evidence = self.overhang_evidence.ravel()
        decay = self.limits.overhang_decay_per_cloud
        evidence[:] = np.maximum(
            evidence.astype(np.int16) - decay, 0
        ).astype(np.uint8)
        scan_span = scan_max - scan_min
        overhang_hits = touched & (
            scan_span >= self.limits.overhang_min_span
        )
        if np.any(overhang_hits):
            evidence[overhang_hits] = np.minimum(
                self.limits.overhang_evidence_max,
                evidence[overhang_hits].astype(np.int16)
                + self.limits.overhang_hit_increment,
            ).astype(np.uint8)

        # Lifetime min/max extrema turn small registration errors into
        # permanent overhangs as walls sweep across ground cells. Keep a
        # vertical envelope only while recent, repeated scans support it.
        confirmed = (
            evidence >= self.limits.overhang_evidence_threshold
        )
        unconfirmed_known = ~confirmed & np.isfinite(elevation)
        minimum[unconfirmed_known] = elevation[unconfirmed_known]
        maximum[unconfirmed_known] = elevation[unconfirmed_known]
        confirmed_hits = overhang_hits & confirmed
        minimum[confirmed_hits] = scan_min[confirmed_hits]
        maximum[confirmed_hits] = scan_max[confirmed_hits]
        count[touched] = np.minimum(
            np.iinfo(np.uint32).max,
            count[touched].astype(np.uint64) + scan_count[touched].astype(np.uint64),
        ).astype(np.uint32)
        self.inferred.ravel()[touched] = False
        if recompute:
            self.recompute_layers()
        return int(np.count_nonzero(touched))

    def fill_robot_footprint(
        self,
        x: float,
        y: float,
        radius: float,
        sample_radius: float = None,
        recompute: bool = True,
    ):
        """Repair the intentional self-filter hole under the robot footprint.

        FAST-LIO clouds commonly contain no returns beneath the body. Treating
        this hole as an enclosed negative obstacle makes the robot's own start
        cell lethal. The ground height is interpolated from a narrow annulus.
        Existing measured vertical spans are never cleared here: the robot may
        be underneath a real overhang, which must remain lethal.
        """
        if radius <= 0.0:
            return 0
        if sample_radius is None:
            sample_radius = radius + 2.5 * self.resolution
        sample_radius = max(float(sample_radius), radius + self.resolution)
        row_center, column_center = self.world_to_cell(x, y)
        row_center = int(np.asarray(row_center))
        column_center = int(np.asarray(column_center))
        extent = int(math.ceil(sample_radius / self.resolution)) + 1
        row_start = max(0, row_center - extent)
        row_end = min(self.height, row_center + extent + 1)
        column_start = max(0, column_center - extent)
        column_end = min(self.width, column_center + extent + 1)
        rows, columns = np.indices((row_end - row_start, column_end - column_start))
        rows = rows + row_start
        columns = columns + column_start
        center_x = self.origin_x + (columns + 0.5) * self.resolution
        center_y = self.origin_y + (rows + 0.5) * self.resolution
        distance = np.hypot(center_x - x, center_y - y)
        inner = distance <= radius
        annulus = (
            (distance > radius)
            & (distance <= sample_radius)
            & self.known[row_start:row_end, column_start:column_end]
        )
        samples = self.elevation[row_start:row_end, column_start:column_end][annulus]
        if samples.size == 0:
            return 0
        target = self.elevation[row_start:row_end, column_start:column_end]
        target_count = self.point_count[row_start:row_end, column_start:column_end]
        target_min = self.minimum[row_start:row_end, column_start:column_end]
        target_max = self.maximum[row_start:row_end, column_start:column_end]
        target_inferred = self.inferred[
            row_start:row_end, column_start:column_end
        ]
        fill = inner & (target_count == 0)
        height = float(np.median(samples))
        target[fill] = height
        target_count[fill] = max(1, self.limits.min_points_per_cell)
        target_min[fill] = height
        target_max[fill] = height
        target_inferred[fill] = True
        self.overhang_evidence[
            row_start:row_end, column_start:column_end
        ][fill] = 0
        changed = int(np.count_nonzero(fill))
        if changed and recompute:
            self.recompute_layers()
        return changed

    def _oriented_footprint_region(
        self,
        x: float,
        y: float,
        yaw: float,
        half_length: float,
        half_width: float,
        cell_intersection_margin: float = 0.0,
        search_radius: float = None,
    ):
        """Return a grid window and mask for an oriented rectangular footprint."""
        if half_length <= 0.0 or half_width <= 0.0:
            raise ValueError('footprint half dimensions must be positive')
        half_length += max(0.0, float(cell_intersection_margin))
        half_width += max(0.0, float(cell_intersection_margin))
        bound = math.hypot(half_length, half_width)
        if search_radius is not None:
            bound = max(bound, float(search_radius))
        row_center, column_center = self.world_to_cell(x, y)
        row_center = int(np.asarray(row_center))
        column_center = int(np.asarray(column_center))
        extent = int(math.ceil(bound / self.resolution)) + 1
        row_start = max(0, row_center - extent)
        row_end = min(self.height, row_center + extent + 1)
        column_start = max(0, column_center - extent)
        column_end = min(self.width, column_center + extent + 1)
        rows, columns = np.indices((
            row_end - row_start,
            column_end - column_start,
        ))
        rows += row_start
        columns += column_start
        center_x = self.origin_x + (columns + 0.5) * self.resolution
        center_y = self.origin_y + (rows + 0.5) * self.resolution
        dx = center_x - x
        dy = center_y - y
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        body_x = cosine * dx + sine * dy
        body_y = -sine * dx + cosine * dy
        inside = (
            (np.abs(body_x) <= half_length)
            & (np.abs(body_y) <= half_width)
        )
        return (
            np.s_[row_start:row_end, column_start:column_end],
            inside,
            np.hypot(dx, dy),
        )

    def fill_robot_footprint_box(
        self,
        x: float,
        y: float,
        yaw: float,
        half_length: float,
        half_width: float,
        sample_radius: float,
        cell_intersection_margin: float = 0.0,
        recompute: bool = True,
    ) -> int:
        """Repair the lidar blind spot over the actual oriented footprint."""
        minimum_sample_radius = math.hypot(half_length, half_width)
        sample_radius = max(
            float(sample_radius),
            minimum_sample_radius + self.resolution,
        )
        region, inside, distance = self._oriented_footprint_region(
            x,
            y,
            yaw,
            half_length,
            half_width,
            cell_intersection_margin=cell_intersection_margin,
            search_radius=sample_radius,
        )
        known = self.known[region]
        annulus = (~inside) & (distance <= sample_radius) & known
        samples = self.elevation[region][annulus]
        if samples.size == 0:
            return 0
        target = self.elevation[region]
        target_count = self.point_count[region]
        target_min = self.minimum[region]
        target_max = self.maximum[region]
        target_inferred = self.inferred[region]
        fill = inside & (target_count == 0)
        height = float(np.median(samples))
        target[fill] = height
        target_count[fill] = max(1, self.limits.min_points_per_cell)
        target_min[fill] = height
        target_max[fill] = height
        target_inferred[fill] = True
        self.overhang_evidence[region][fill] = 0
        changed = int(np.count_nonzero(fill))
        if changed and recompute:
            self.recompute_layers()
        return changed

    def _soften_slope_escape(self, region, inside, slope_margin_deg: float):
        slope = self.slope[region]
        roughness = self.roughness[region]
        step = self.step[region]
        vertical_span = self.maximum[region] - self.minimum[region]
        eligible = (
            inside
            & self.known[region]
            & (self.cost[region] == LETHAL_COST)
            & np.isfinite(slope)
            & np.isfinite(roughness)
            & np.isfinite(step)
            & (slope > self.limits.max_slope_deg)
            & (
                slope
                <= self.limits.max_slope_deg + float(slope_margin_deg)
            )
            & (roughness <= self.limits.max_roughness)
            & (step <= self.limits.max_step_height)
            & (vertical_span <= self.limits.max_step_height)
            & ~self.overhang[region]
            & ~self.cliff[region]
        )
        changed = int(np.count_nonzero(eligible))
        if not changed:
            return 0
        soft_cost = (
            45.0 * np.clip(
                slope / self.limits.max_slope_deg, 0.0, 1.0
            )
            + 30.0 * np.clip(
                roughness / self.limits.max_roughness, 0.0, 1.0
            )
            + 20.0 * np.clip(
                step / self.limits.max_step_height, 0.0, 1.0
            )
        )
        target = self.cost[region]
        target[eligible] = np.rint(
            np.clip(soft_cost[eligible], 0.0, 95.0)
        ).astype(np.int8)
        return changed

    def allow_robot_footprint_slope_escape(
        self,
        x: float,
        y: float,
        radius: float,
        slope_margin_deg: float,
    ) -> int:
        """Soften slight slope-only threshold noise under the robot.

        The robot already physically occupies this disc. A single noisy
        gradient cell there must not make Nav2 reject every plan at its start,
        but all other geometric hazards remain lethal. The normal slope limit
        is unchanged outside the current footprint.
        """
        if radius <= 0.0 or slope_margin_deg <= 0.0:
            return 0
        row_center, column_center = self.world_to_cell(x, y)
        row_center = int(np.asarray(row_center))
        column_center = int(np.asarray(column_center))
        extent = int(math.ceil(radius / self.resolution)) + 1
        row_start = max(0, row_center - extent)
        row_end = min(self.height, row_center + extent + 1)
        column_start = max(0, column_center - extent)
        column_end = min(self.width, column_center + extent + 1)
        rows, columns = np.indices((
            row_end - row_start,
            column_end - column_start,
        ))
        rows += row_start
        columns += column_start
        center_x = self.origin_x + (columns + 0.5) * self.resolution
        center_y = self.origin_y + (rows + 0.5) * self.resolution
        inside = np.hypot(center_x - x, center_y - y) <= radius
        region = np.s_[row_start:row_end, column_start:column_end]
        return self._soften_slope_escape(
            region, inside, slope_margin_deg
        )

    def allow_robot_footprint_slope_escape_box(
        self,
        x: float,
        y: float,
        yaw: float,
        half_length: float,
        half_width: float,
        slope_margin_deg: float,
        cell_intersection_margin: float = 0.0,
    ) -> int:
        """Soften slope-only noise under an oriented rectangular footprint."""
        if slope_margin_deg <= 0.0:
            return 0
        region, inside, _distance = self._oriented_footprint_region(
            x,
            y,
            yaw,
            half_length,
            half_width,
            cell_intersection_margin=cell_intersection_margin,
        )
        return self._soften_slope_escape(
            region, inside, slope_margin_deg
        )

    def interpolate_small_gaps(
        self,
        radius: float,
        recompute: bool = True,
    ):
        """Interpolate enclosed sampling gaps without expanding map coverage.

        Multi-line lidars observe flat ground as concentric scan bands. At a
        fine grid resolution, the unmeasured bands can disconnect otherwise
        continuous terrain. Binary closing identifies only gaps surrounded by
        observations; a local height-span check prevents interpolation across
        steps or cliffs.
        """
        if radius <= 0.0:
            return 0
        radius_cells = max(1, int(math.ceil(radius / self.resolution)))
        offsets = np.arange(-radius_cells, radius_cells + 1)
        dy, dx = np.meshgrid(offsets, offsets, indexing='ij')
        footprint = dx ** 2 + dy ** 2 <= radius_cells ** 2
        known = self.known & np.isfinite(self.elevation)
        observed = known & ~self.inferred
        # Use the bounded robot-footprint repair as geometric support so a
        # narrow lidar blind ring can be closed at startup. Heights and the
        # step-safety check below still come only from measured observations;
        # inferred cells therefore cannot propagate elevation into an open
        # unknown boundary.
        closed = ndimage.binary_closing(known, structure=footprint)
        candidates = closed & ~known
        if not np.any(candidates):
            return 0

        maximum = ndimage.maximum_filter(
            np.where(observed, self.elevation, -np.inf),
            footprint=footprint,
            mode='constant',
            cval=-np.inf,
        )
        minimum = -ndimage.maximum_filter(
            np.where(observed, -self.elevation, -np.inf),
            footprint=footprint,
            mode='constant',
            cval=-np.inf,
        )
        safe_span = (
            np.isfinite(maximum)
            & np.isfinite(minimum)
            & ((maximum - minimum) <= self.limits.max_step_height)
        )
        fill = candidates & safe_span
        if not np.any(fill):
            return 0

        sigma = max(1.0, radius_cells / 2.0)
        weights = ndimage.gaussian_filter(
            observed.astype(np.float32),
            sigma=sigma,
            mode='constant',
            cval=0.0,
            truncate=2.0,
        )
        weighted_height = ndimage.gaussian_filter(
            np.where(observed, self.elevation, 0.0),
            sigma=sigma,
            mode='constant',
            cval=0.0,
            truncate=2.0,
        )
        estimate = np.divide(
            weighted_height,
            weights,
            out=np.zeros_like(weighted_height),
            where=weights > np.finfo(np.float32).eps,
        )
        fill &= weights > np.finfo(np.float32).eps
        self.elevation[fill] = estimate[fill]
        self.minimum[fill] = estimate[fill]
        self.maximum[fill] = estimate[fill]
        self.point_count[fill] = max(1, self.limits.min_points_per_cell)
        self.inferred[fill] = True
        self.overhang_evidence[fill] = 0
        changed = int(np.count_nonzero(fill))
        if changed and recompute:
            self.recompute_layers()
        return changed

    def recompute_layers(self):
        known = self.known & np.isfinite(self.elevation)
        elevation = self.elevation
        shape = elevation.shape
        step = np.zeros(shape, dtype=np.float32)

        directions = (
            (-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1),
        )
        neighbor_records = []
        for dy, dx in directions:
            shifted_height, shifted_known = self._shift(elevation, known, dy, dx)
            pair = known & shifted_known
            difference = shifted_height - elevation
            step[pair] = np.maximum(step[pair], np.abs(difference[pair]))
            smooth_pair = pair & (
                np.abs(difference) <= self.limits.gradient_discontinuity
            )
            neighbor_records.append((dy, dx, shifted_height, smooth_pair))

        def axis_gradient(dy, dx):
            radius = max(1, int(self.limits.slope_window_radius_cells))
            negative_height = np.full(shape, np.nan, dtype=np.float32)
            positive_height = np.full(shape, np.nan, dtype=np.float32)
            negative_distance = np.zeros(shape, dtype=np.uint8)
            positive_distance = np.zeros(shape, dtype=np.uint8)
            negative_path_valid = known.copy()
            positive_path_valid = known.copy()
            negative_previous = elevation.copy()
            positive_previous = elevation.copy()
            for offset in range(1, radius + 1):
                shifted, valid = self._shift(
                    elevation, known, dy * offset, dx * offset
                )
                valid &= negative_path_valid & (
                    np.abs(shifted - negative_previous)
                    <= self.limits.gradient_discontinuity
                )
                negative_height[valid] = shifted[valid]
                negative_distance[valid] = offset
                negative_previous[valid] = shifted[valid]
                negative_path_valid = valid
                shifted, valid = self._shift(
                    elevation, known, -dy * offset, -dx * offset
                )
                valid &= positive_path_valid & (
                    np.abs(shifted - positive_previous)
                    <= self.limits.gradient_discontinuity
                )
                positive_height[valid] = shifted[valid]
                positive_distance[valid] = offset
                positive_previous[valid] = shifted[valid]
                positive_path_valid = valid

            both = (negative_distance > 0) & (positive_distance > 0)
            positive_only = (negative_distance == 0) & (
                positive_distance > 0
            )
            negative_only = (negative_distance > 0) & (
                positive_distance == 0
            )
            rise = np.zeros(shape, dtype=np.float32)
            distance = np.ones(shape, dtype=np.float32)
            # _shift(dy, dx) returns the neighbour in the negative axis
            # direction. Keep this sign convention for the residual model.
            rise[both] = (
                negative_height[both] - positive_height[both]
            )
            distance[both] = (
                negative_distance[both] + positive_distance[both]
            ) * self.resolution
            rise[positive_only] = (
                elevation[positive_only] - positive_height[positive_only]
            )
            distance[positive_only] = (
                positive_distance[positive_only] * self.resolution
            )
            rise[negative_only] = (
                negative_height[negative_only] - elevation[negative_only]
            )
            distance[negative_only] = (
                negative_distance[negative_only] * self.resolution
            )
            tolerance = max(
                0.0, float(self.limits.slope_height_noise_tolerance)
            )
            rise = np.copysign(
                np.maximum(0.0, np.abs(rise) - tolerance), rise
            )
            valid = known & (both | positive_only | negative_only)
            return np.divide(
                rise,
                distance,
                out=np.zeros(shape, dtype=np.float32),
                where=valid,
            )

        # A 0.4 m baseline rejects isolated cell-height noise without reducing
        # the configured 35 degree geometric limit or smoothing real steps.
        gradient_x = axis_gradient(0, 1)
        gradient_y = axis_gradient(1, 0)
        slope = np.degrees(np.arctan(np.hypot(gradient_x, gradient_y)))

        residual_sum = np.zeros(shape, dtype=np.float32)
        residual_count = np.zeros(shape, dtype=np.uint8)
        for dy, dx, shifted_height, pair in neighbor_records:
            prediction = elevation + (
                gradient_x * dx + gradient_y * dy
            ) * self.resolution
            residual = shifted_height - prediction
            residual_sum[pair] += residual[pair] ** 2
            residual_count[pair] += 1
        roughness = np.sqrt(np.divide(
            residual_sum,
            residual_count,
            out=np.zeros(shape, dtype=np.float32),
            where=residual_count > 0,
        ))

        vertical_span = self.maximum - self.minimum
        overhang = (
            known
            & (
                self.overhang_evidence
                >= self.limits.overhang_evidence_threshold
            )
            & (vertical_span >= self.limits.overhang_min_span)
        )
        cliff = np.zeros(shape, dtype=bool)
        for dy, dx in directions[:4]:
            shifted_height, shifted_known = self._shift(elevation, known, dy, dx)
            cliff |= known & shifted_known & (
                np.abs(shifted_height - elevation) > self.limits.max_step_height
            )
        # Enclosed unobserved holes are negative obstacles. First flood-fill
        # unknown cells connected to the fixed map boundary; those are simply
        # unobserved sensor coverage and must not be treated as cliffs.
        unknown = ~known
        boundary_unknown = np.zeros(shape, dtype=bool)
        boundary_unknown[0, :] = unknown[0, :]
        boundary_unknown[-1, :] |= unknown[-1, :]
        boundary_unknown[:, 0] |= unknown[:, 0]
        boundary_unknown[:, -1] |= unknown[:, -1]
        boundary_reachable = ndimage.binary_propagation(
            boundary_unknown,
            structure=np.ones((3, 3), dtype=bool),
            mask=unknown,
        )
        known_neighbor_count = np.zeros(shape, dtype=np.uint8)
        for dy, dx in directions:
            _height, shifted_known = self._shift(elevation, known, dy, dx)
            known_neighbor_count += shifted_known.astype(np.uint8)
        enclosed_hole = (
            unknown
            & ~boundary_reachable
            & (known_neighbor_count >= 6)
        )
        cliff |= enclosed_hole

        self.slope.fill(np.nan)
        self.roughness.fill(np.nan)
        self.step.fill(np.nan)
        self.slope[known] = slope[known]
        self.roughness[known] = roughness[known]
        self.step[known] = step[known]
        self.overhang = overhang
        self.cliff = cliff

        cost = np.full(shape, UNKNOWN_COST, dtype=np.int16)
        soft_cost = (
            45.0 * np.clip(slope / self.limits.max_slope_deg, 0.0, 1.0)
            + 30.0 * np.clip(roughness / self.limits.max_roughness, 0.0, 1.0)
            + 20.0 * np.clip(step / self.limits.max_step_height, 0.0, 1.0)
        )
        cost[known] = np.rint(np.clip(soft_cost[known], 0.0, 95.0)).astype(np.int16)
        lethal = known & (
            (slope > self.limits.max_slope_deg)
            | (roughness > self.limits.max_roughness)
            | (step > self.limits.max_step_height)
            | overhang
        )
        lethal |= cliff
        cost[lethal] = LETHAL_COST
        self.cost = cost.astype(np.int8)

    @staticmethod
    def _shift(values, valid, dy, dx):
        shifted = np.full(values.shape, np.nan, dtype=values.dtype)
        shifted_valid = np.zeros(values.shape, dtype=bool)
        height, width = values.shape
        source_y = slice(max(0, -dy), min(height, height - dy))
        source_x = slice(max(0, -dx), min(width, width - dx))
        target_y = slice(max(0, dy), min(height, height + dy))
        target_x = slice(max(0, dx), min(width, width + dx))
        shifted[target_y, target_x] = values[source_y, source_x]
        shifted_valid[target_y, target_x] = valid[source_y, source_x]
        return shifted, shifted_valid

    def layers(self) -> Dict[str, np.ndarray]:
        return {
            'elevation': self.elevation,
            'slope': self.slope,
            'roughness': self.roughness,
            'step': self.step,
            'overhang': self.overhang,
            'cliff': self.cliff,
            'cost': self.cost,
        }
