"""A* route planning around inflated obstacles."""

import math

import numpy as np

from traj_to_sequence.astar import OccupancyGridPlanner, resample_polyline
from traj_to_sequence.models import FieldSpec, Obstacle, RobotSpec


def test_astar_routes_around_center_obstacle():
    robot = RobotSpec(length_in=14.0, width_in=14.0)
    field = FieldSpec(
        size_in=144.0,
        obstacles=(Obstacle(0.0, 0.0, 12.0, 12.0, name="center_block", buffer_in=0.5),),
    )
    planner = OccupancyGridPlanner(field, robot, grid_res_in=2.0, extra_margin_in=1.0)
    path = planner.plan((-40.0, 0.0), (40.0, 0.0))

    assert len(path) > 5
    # 12 in obstacle, 7 in robot half-size and 1.5 in of margins
    assert min(max(abs(x), abs(y)) for x, y in path) >= 20.0


def test_astar_snaps_blocked_endpoint_to_nearest_free():
    robot = RobotSpec(length_in=14.0, width_in=14.0)
    field = FieldSpec(
        size_in=144.0,
        obstacles=(Obstacle(0.0, 0.0, 10.0, 10.0, name="center"),),
    )
    planner = OccupancyGridPlanner(field, robot, grid_res_in=2.0, extra_margin_in=0.5)
    # Start directly inside the obstacle — should snap out and still find a path
    path = planner.plan((0.0, 0.0), (50.0, 50.0))
    assert len(path) >= 2
    assert math.hypot(path[-1][0] - 50.0, path[-1][1] - 50.0) < 3.0


def test_resample_polyline_uniform_spacing():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    xs, ys = resample_polyline(pts, 21)
    assert len(xs) == 21
    assert len(ys) == 21
    assert np.isclose(xs[0], 0.0) and np.isclose(ys[0], 0.0)
    assert np.isclose(xs[-1], 10.0) and np.isclose(ys[-1], 10.0)
    step_dists = np.hypot(np.diff(xs), np.diff(ys))
    # All segments except the corner-straddling step should be 1.0 in
    assert np.all(step_dists <= 1.0001)
