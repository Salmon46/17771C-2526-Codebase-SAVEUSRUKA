"""End-to-end CasADi + IPOPT trajectory optimization tests."""

import math
from pathlib import Path

import pytest

from traj_to_sequence.models import (
    FieldSpec,
    Obstacle,
    RobotSpec,
    RoutineConfig,
    SolverOptions,
    Waypoint,
)
from traj_to_sequence.optimizer import solve_routine
from traj_to_sequence.verifier import verify_trajectory


def test_solve_simple_point_to_point_respects_bounds_and_timing():
    cfg = RoutineConfig(
        name="unit_point_to_point",
        start_pose=(-30.0, -30.0, math.radians(0.0)),
        waypoints=[
            Waypoint(x=30.0, y=30.0, theta_rad=math.radians(90.0), stop=True, delay=0.5)
        ],
        time_limit_s=15.0,
        robot=RobotSpec(v_max=60.0, omega_max=3.0, a_max=150.0, alpha_max=10.0),
        field_spec=FieldSpec(obstacles=()),
        solver=SolverOptions(integrator="trapezoidal", print_level=0),
    )
    report = solve_routine(cfg)

    assert report.converged
    assert report.within_time_limit
    assert report.motion_time_s > 0.5
    assert math.isclose(report.delay_time_s, 0.5, abs_tol=1e-6)
    assert report.max_abs_v <= cfg.robot.v_max + 0.5
    assert report.max_abs_omega <= cfg.robot.omega_max + 0.05
    assert report.max_abs_a <= cfg.robot.a_max + 1.0
    assert report.max_abs_alpha <= cfg.robot.alpha_max + 0.2

    # Endpoints match boundary conditions
    first, last = report.samples_50hz[0], report.samples_50hz[-1]
    assert math.hypot(first.x - (-30.0), first.y - (-30.0)) < 0.25
    assert math.hypot(last.x - 30.0, last.y - 30.0) < 0.25


def test_solve_obstacle_avoidance_clears_center_barrier():
    obs = Obstacle(0.0, 0.0, 10.0, 10.0, name="center_barrier", buffer_in=0.5)
    cfg = RoutineConfig(
        name="unit_obstacle_avoid",
        start_pose=(-45.0, 0.0, math.radians(90.0)),
        waypoints=[
            Waypoint(x=45.0, y=0.0, theta_rad=math.radians(90.0), stop=True, delay=0.2)
        ],
        time_limit_s=15.0,
        robot=RobotSpec(length_in=16.0, width_in=16.0),
        field_spec=FieldSpec(obstacles=(obs,)),
        solver=SolverOptions(integrator="trapezoidal", print_level=0),
    )
    report = solve_routine(cfg)

    assert report.converged
    assert report.max_obstacle_slack < 1e-2
    assert verify_trajectory(report).min_obstacle_clearance_in > 0


@pytest.mark.parametrize("integrator", ["trapezoidal", "euler"])
def test_solve_mpc_figure_eight_config(integrator: str):
    cfg_path = Path(__file__).resolve().parent.parent / "configs" / "figure_eight_15s.json"
    cfg = RoutineConfig.from_json_file(cfg_path)
    cfg.solver.integrator = integrator
    cfg.solver.print_level = 0
    report = solve_routine(cfg)

    assert report.converged
    assert report.within_time_limit
    assert report.total_time_s <= 15.0 + 1e-3
    assert len(report.segments) == 8
    assert len(report.samples_50hz) > 100
