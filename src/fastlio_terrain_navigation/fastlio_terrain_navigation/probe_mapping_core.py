"""Pure state transitions for segmented forward probing."""

from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


class ProbeState(str, Enum):
    DISABLED = 'DISABLED'
    PROBING = 'PROBING'
    STOPPING = 'STOPPING'
    FUSING = 'FUSING'
    WAIT_REAR_CLOCK = 'WAIT_REAR_CLOCK'
    WAIT_SENSOR = 'WAIT_SENSOR'
    BLOCKED = 'BLOCKED'
    FAULT = 'FAULT'


@dataclass(frozen=True)
class ProbeDecision:
    state: ProbeState
    linear_x: float = 0.0
    fusion_required: bool = False
    reason: str = ''


class ProbeMappingController:
    """Fail-closed controller for one 10 m probe/fuse cycle."""

    def __init__(
        self,
        segment_distance_m=10.0,
        probe_speed_mps=0.10,
        obstacle_stop_m=1.50,
        stop_duration_s=2.0,
    ):
        values = (
            segment_distance_m, probe_speed_mps,
            obstacle_stop_m, stop_duration_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('probe parameters must be finite')
        if segment_distance_m <= 0.0 or probe_speed_mps <= 0.0:
            raise ValueError('segment distance and speed must be positive')
        if obstacle_stop_m <= 0.0 or stop_duration_s < 0.0:
            raise ValueError('obstacle stop and stop duration are invalid')
        self.segment_distance_m = float(segment_distance_m)
        self.probe_speed_mps = float(probe_speed_mps)
        self.obstacle_stop_m = float(obstacle_stop_m)
        self.stop_duration_s = float(stop_duration_s)
        self.state = ProbeState.DISABLED
        self.cycle = 0
        self.start_position = None
        self.stop_started_at = None
        self.last_reason = 'disabled'
        self._fusion_requested = False

    @staticmethod
    def distance(start, current):
        if start is None or current is None:
            return None
        delta = np.asarray(current, dtype=float)[:2] - np.asarray(
            start, dtype=float
        )[:2]
        return float(np.linalg.norm(delta))

    def enable(self, position):
        if position is None or not np.isfinite(position[:2]).all():
            self.state = ProbeState.FAULT
            self.last_reason = 'missing_start_pose'
            return
        self.start_position = np.asarray(position, dtype=float).copy()
        self.stop_started_at = None
        self._fusion_requested = False
        self.state = ProbeState.PROBING
        self.last_reason = 'enabled'

    def disable(self):
        self.state = ProbeState.DISABLED
        self.stop_started_at = None
        self._fusion_requested = False
        self.last_reason = 'disabled'

    def reset(self):
        self.cycle = 0
        self.start_position = None
        self.stop_started_at = None
        self._fusion_requested = False
        self.state = ProbeState.DISABLED
        self.last_reason = 'reset'

    def step(self, now, position, front_ready, front_distance):
        """Advance one tick and return a safe velocity decision."""
        if self.state == ProbeState.DISABLED:
            return ProbeDecision(self.state, reason=self.last_reason)
        if self.state in (
            ProbeState.FAULT, ProbeState.BLOCKED,
            ProbeState.WAIT_REAR_CLOCK, ProbeState.WAIT_SENSOR,
        ):
            return ProbeDecision(self.state, reason=self.last_reason)
        if position is None or not np.isfinite(position[:2]).all():
            self.state = ProbeState.FAULT
            self.last_reason = 'odometry_invalid'
            return ProbeDecision(self.state, reason=self.last_reason)
        if not front_ready:
            self.state = ProbeState.WAIT_SENSOR
            self.last_reason = 'front_lidar_stale'
            return ProbeDecision(self.state, reason=self.last_reason)
        if (
            front_distance is not None
            and math.isfinite(front_distance)
            and front_distance <= self.obstacle_stop_m
        ):
            self.state = ProbeState.BLOCKED
            self.last_reason = 'front_obstacle'
            return ProbeDecision(self.state, reason=self.last_reason)
        if self.state == ProbeState.PROBING:
            distance = self.distance(self.start_position, position)
            if distance is None:
                self.state = ProbeState.FAULT
                self.last_reason = 'missing_start_pose'
                return ProbeDecision(self.state, reason=self.last_reason)
            if distance >= self.segment_distance_m:
                self.state = ProbeState.STOPPING
                self.stop_started_at = float(now)
                self.last_reason = 'segment_reached'
                return ProbeDecision(self.state, reason=self.last_reason)
            self.last_reason = 'probing'
            return ProbeDecision(self.state, self.probe_speed_mps)
        if self.state == ProbeState.STOPPING:
            if self.stop_started_at is None:
                self.stop_started_at = float(now)
            if float(now) - self.stop_started_at >= self.stop_duration_s:
                self.state = ProbeState.FUSING
                self._fusion_requested = False
                self.last_reason = 'ready_to_fuse'
            return ProbeDecision(self.state, reason=self.last_reason)
        if self.state == ProbeState.FUSING:
            if not self._fusion_requested:
                self._fusion_requested = True
                return ProbeDecision(
                    self.state, fusion_required=True,
                    reason='fuse_front_rear_clouds',
                )
            return ProbeDecision(self.state, reason='fusion_in_progress')
        return ProbeDecision(self.state, reason='unknown_state')

    def fusion_complete(self, position):
        if self.state != ProbeState.FUSING:
            return
        self.cycle += 1
        self.start_position = np.asarray(position, dtype=float).copy()
        self.stop_started_at = None
        self._fusion_requested = False
        self.state = ProbeState.PROBING
        self.last_reason = 'fusion_complete'

    def fusion_blocked(self, reason):
        if self.state != ProbeState.FUSING:
            return
        self._fusion_requested = False
        self.state = (
            ProbeState.WAIT_REAR_CLOCK
            if reason == 'rear_clock_invalid'
            else ProbeState.WAIT_SENSOR
        )
        self.last_reason = reason

    def resume_fusion(self):
        """Retry a blocked fusion without moving the robot."""
        if self.state == ProbeState.WAIT_SENSOR:
            if self.last_reason == 'front_lidar_stale':
                self.state = ProbeState.PROBING
                self.last_reason = 'front_lidar_recovered'
            else:
                self.state = ProbeState.FUSING
                self._fusion_requested = False
                self.last_reason = 'retry_fusion'
            return
        if self.state != ProbeState.WAIT_REAR_CLOCK:
            return
        self.state = ProbeState.FUSING
        self._fusion_requested = False
        self.last_reason = 'retry_fusion'
