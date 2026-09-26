import numpy as np

from fastlio_terrain_navigation.probe_mapping_core import (
    ProbeMappingController,
    ProbeState,
)


def test_probe_stops_after_ten_metres_then_requests_one_fusion():
    controller = ProbeMappingController(
        segment_distance_m=10.0,
        probe_speed_mps=0.1,
        stop_duration_s=2.0,
    )
    controller.enable(np.array([0.0, 0.0, 0.0]))
    decision = controller.step(1.0, np.array([1.0, 0.0, 0.0]), True, 4.0)
    assert decision.state == ProbeState.PROBING
    assert decision.linear_x == 0.1
    decision = controller.step(2.0, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert decision.state == ProbeState.STOPPING
    assert decision.linear_x == 0.0
    decision = controller.step(3.9, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert decision.state == ProbeState.STOPPING
    decision = controller.step(4.1, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert decision.state == ProbeState.FUSING
    decision = controller.step(4.2, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert decision.fusion_required
    decision = controller.step(4.3, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert not decision.fusion_required


def test_fusion_completion_starts_next_ten_metre_segment():
    controller = ProbeMappingController(stop_duration_s=0.0)
    controller.enable(np.array([0.0, 0.0, 0.0]))
    controller.step(0.1, np.array([10.0, 0.0, 0.0]), True, 4.0)
    decision = controller.step(0.2, np.array([10.0, 0.0, 0.0]), True, 4.0)
    assert decision.state == ProbeState.FUSING
    controller.fusion_complete(np.array([10.0, 0.0, 0.0]))
    decision = controller.step(0.3, np.array([10.1, 0.0, 0.0]), True, 4.0)
    assert controller.cycle == 1
    assert decision.state == ProbeState.PROBING
    assert decision.linear_x == 0.1


def test_front_obstacle_and_stale_sensor_are_fail_safe():
    controller = ProbeMappingController(obstacle_stop_m=1.5)
    controller.enable(np.array([0.0, 0.0, 0.0]))
    decision = controller.step(0.1, np.array([0.1, 0.0, 0.0]), True, 1.0)
    assert decision.state == ProbeState.BLOCKED
    assert decision.linear_x == 0.0
    controller.reset()
    controller.enable(np.array([0.0, 0.0, 0.0]))
    decision = controller.step(0.1, np.array([0.1, 0.0, 0.0]), False, None)
    assert decision.state == ProbeState.WAIT_SENSOR
    assert decision.linear_x == 0.0
