"""A solved route survives the trip through CSV, robot files and the plot."""

import math
from pathlib import Path

from traj_to_sequence.export import parse_trajectory_csv_text, write_trajectory_csv
from traj_to_sequence.models import FieldSpec, RoutineConfig, SolverOptions, Waypoint
from traj_to_sequence.optimizer import solve_routine
from traj_to_sequence.route import Route
from traj_to_sequence.viz import plot_report


def test_csv_bundle_and_plot_roundtrip(tmp_path: Path):
    cfg = RoutineConfig(
        name="export_roundtrip",
        start_pose=(-24.0, -24.0, 0.0),
        waypoints=[
            Waypoint(0.0, 0.0, math.radians(45.0), stop=True, delay=0.4),
            Waypoint(24.0, 24.0, math.radians(90.0), stop=True, delay=0.2),
        ],
        time_limit_s=15.0,
        field_spec=FieldSpec(obstacles=()),
        solver=SolverOptions(print_level=0),
    )
    report = solve_routine(cfg)

    csv_path = write_trajectory_csv(report.samples_50hz, tmp_path / "run.csv")
    path, segments = parse_trajectory_csv_text(csv_path.read_text(encoding="utf-8"))
    assert len(path) == len(report.samples_50hz)
    assert [s["type"] for s in segments] == ["motion", "delay", "motion", "delay"]

    route = Route.from_report(report)
    assert [round(stop.duration, 1) for stop in route.stops] == [0.4, 0.2]
    assert len(route.files()) == 5

    plot = plot_report(report, save_path=tmp_path / "plot.png", show=False)
    assert plot.stat().st_size > 10_000
