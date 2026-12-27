"""Tests for the RK45 check and obstacle check."""

import math
from dataclasses import replace
from pathlib import Path

import pytest

from traj_to_sequence.models import FieldSpec, RobotSpec, RoutineConfig, Waypoint
from traj_to_sequence.optimizer import solve_routine
from traj_to_sequence.verifier import check_obstacles, verify_trajectory

CONFIGS = Path(__file__).resolve().parent.parent / "configs"


def test_trapezoidal_has_lower_ode_drift_than_euler():
    cfg_path = Path(__file__).resolve().parent.parent / "configs" / "figure_eight_15s.json"

    cfg_trap = RoutineConfig.from_json_file(cfg_path)
    cfg_trap.solver.integrator = "trapezoidal"
    cfg_trap.solver.print_level = 0
    feas_trap = verify_trajectory(solve_routine(cfg_trap))

    cfg_euler = RoutineConfig.from_json_file(cfg_path)
    cfg_euler.solver.integrator = "euler"
    cfg_euler.solver.print_level = 0
    feas_euler = verify_trajectory(solve_routine(cfg_euler))

    assert feas_trap.passed
    assert feas_trap.max_ode_pos_drift_in < feas_euler.max_ode_pos_drift_in
    assert feas_trap.max_ode_pos_drift_in < 0.5


@pytest.mark.parametrize("name", ["match_cross_field_15s.json", "skills_60s.json"])
def test_match_routines_only_touch_what_they_declare(name):
    config = RoutineConfig.from_json_file(CONFIGS / name)
    report = solve_routine(config)
    feasibility = verify_trajectory(report)
    assert feasibility.passed, feasibility.violations

    # The same path must fail once nothing is declared
    config.waypoints = [replace(w, contact=()) for w in config.waypoints]
    assert bool(check_obstacles(report)[2]) == (name == "skills_60s.json")


def test_wall_clearance_uses_the_rotated_body():
    robot = RobotSpec(length_in=18.0, width_in=12.0)
    config = RoutineConfig(
        "wall",
        (0.0, 0.0, math.pi / 2),
        [Waypoint(50.0, 0.0, math.pi / 2)],
        robot=robot,
        field_spec=FieldSpec(obstacles=()),
    )
    # Facing +x, the front reaches 9 in past the center
    assert verify_trajectory(solve_routine(config)).min_wall_clearance_in == pytest.approx(13.0, abs=0.01)
