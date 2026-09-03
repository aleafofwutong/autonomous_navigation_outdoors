#!/usr/bin/env python3
"""Static checks for the local-planner tuning control panel."""

from pathlib import Path
import sys


SCRIPT_DIRECTORY = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPT_DIRECTORY))

from lifecycle_msgs.msg import State, Transition

from local_planner_tuner import PARAMETERS, restart_transition_plan, sample_budget  # noqa: E402


def test_parameter_reference_ranges_include_typical_values():
    names = [spec.name for spec in PARAMETERS]
    assert len(names) == len(set(names))
    assert len(names) >= 20
    for spec in PARAMETERS:
        assert spec.minimum <= spec.typical <= spec.maximum
        assert spec.step > 0


def test_typical_mppi_budget_matches_bounded_configuration():
    typical = {spec.name: spec.typical for spec in PARAMETERS}
    assert sample_budget(typical) == 26400
    assert typical['FollowPath.time_steps'] * typical['FollowPath.model_dt'] == 2.2


def test_active_controller_restart_rebuilds_plugin_and_restores_active_state():
    assert restart_transition_plan(State.PRIMARY_STATE_ACTIVE) == (
        (Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE),
        (Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED),
        (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
        (Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE),
    )


def test_inactive_controller_restart_preserves_inactive_state():
    assert restart_transition_plan(State.PRIMARY_STATE_INACTIVE) == (
        (Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED),
        (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
    )
