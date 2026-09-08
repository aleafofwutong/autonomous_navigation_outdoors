#!/usr/bin/env python3
"""Static checks for the local-planner tuning control panel."""

from pathlib import Path
import sys


SCRIPT_DIRECTORY = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPT_DIRECTORY))

from lifecycle_msgs.msg import State, Transition

from local_planner_tuner import (  # noqa: E402
    CONTROLLER_SERVER,
    GLOBAL_PLANNERS,
    LOCAL_PLANNERS,
    PARAMETERS,
    PLANNER_SERVER,
    SERVER_PARAMETERS,
    restart_transition_plan,
    sample_budget,
)


def test_parameter_reference_ranges_include_typical_values():
    names = [spec.name for spec in PARAMETERS]
    assert len(names) == len(set(names))
    assert len(names) >= 20
    for spec in PARAMETERS:
        assert spec.minimum <= spec.typical <= spec.maximum
        assert spec.step > 0


def test_typical_mppi_budget_matches_bounded_configuration():
    typical = {spec.name: spec.typical for spec in PARAMETERS}
    assert sample_budget(typical) == 33600
    horizon = typical['FollowPath.time_steps'] * typical['FollowPath.model_dt']
    assert abs(horizon - 2.8) < 1.0e-9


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


def test_multiple_controller_and_planner_plugins_have_unique_runtime_ids():
    assert [planner.plugin_id for planner in LOCAL_PLANNERS] == ['FollowPath', 'RPP', 'DWB']
    assert [planner.plugin_id for planner in GLOBAL_PLANNERS] == ['GridBased', 'ThetaStar', 'Smac2D']
    for server in (CONTROLLER_SERVER, PLANNER_SERVER):
        names = [spec.name for spec in SERVER_PARAMETERS[server]]
        assert len(names) == len(set(names))
        assert all(spec.server == server for spec in SERVER_PARAMETERS[server])


def test_plugin_specific_parameters_are_scoped_to_their_server():
    assert PARAMETERS and all(spec.server in (CONTROLLER_SERVER, PLANNER_SERVER) for spec in PARAMETERS)
    assert all(spec.name.startswith('FollowPath.') for spec in PARAMETERS if spec.planner == 'FollowPath')
    assert all(spec.name.startswith('Smac2D.') for spec in PARAMETERS if spec.planner == 'Smac2D')
