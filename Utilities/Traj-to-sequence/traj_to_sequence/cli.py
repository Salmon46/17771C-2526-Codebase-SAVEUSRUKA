"""The traj-gen command."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from traj_to_sequence.export import write_trajectory_csv
from traj_to_sequence.models import RoutineConfig
from traj_to_sequence.optimizer import solve_routine
from traj_to_sequence.route import Route
from traj_to_sequence.verifier import verify_trajectory
from traj_to_sequence.viz import launch_meshcat_replay, plot_report

CONFIGS_DIR = Path(__file__).resolve().parent.parent / "configs"


def _cmd_solve(args: argparse.Namespace) -> int:
    config = RoutineConfig.from_json_file(args.config)
    if args.integrator:
        config.solver.integrator = args.integrator
    if args.time_limit is not None:
        config.time_limit_s = args.time_limit
    if args.verbose:
        config.solver.print_level = 5

    print(
        f"Solving '{config.name}' ({len(config.waypoints)} segments, budget={config.time_limit_s:.1f}s, "
        f"integrator={config.solver.integrator})..."
    )
    report = solve_routine(config, sample_hz=args.hz)
    feas = verify_trajectory(report)

    output = {
        "summary": report.summary_dict(),
        "feasibility": feas.to_dict(),
    }
    print(json.dumps(output, indent=2))

    if args.csv_out:
        csv_path = write_trajectory_csv(report.samples_50hz, args.csv_out)
        print(f"Exported {len(report.samples_50hz)} samples ({args.hz:.0f} Hz) -> {csv_path}")

    if args.bundle_out:
        bundle_path = Route.from_report(report).write_dir(args.bundle_out)
        print(f"Exported AutonRunner bundle -> {bundle_path}")

    if args.plot_out or args.show:
        saved = plot_report(report, save_path=args.plot_out, show=args.show)
        if saved:
            print(f"Saved plot to {saved}")

    if args.meshcat:
        launch_meshcat_replay(report, field_mesh_path=args.field_mesh, loops=1)

    return 0 if feas.passed else 2


def _cmd_benchmark(_: argparse.Namespace) -> int:
    rows = []
    for cfg_path in sorted(CONFIGS_DIR.glob("*.json")):
        for integrator in ("trapezoidal", "euler"):
            cfg = RoutineConfig.from_json_file(cfg_path)
            cfg.solver.integrator = integrator
            cfg.solver.print_level = 0
            rep = solve_routine(cfg)
            feas = verify_trajectory(rep)
            rows.append(
                {
                    "config": cfg_path.name,
                    "integrator": integrator,
                    "converged": rep.converged,
                    "solve_s": round(rep.solve_wall_time_s, 3),
                    "total_s": round(rep.total_time_s, 2),
                    "ode_pos_drift_in": round(feas.max_ode_pos_drift_in, 4),
                    "ode_heading_drift_deg": round(feas.max_ode_heading_drift_deg, 3),
                    "min_wall_in": round(feas.min_wall_clearance_in, 2),
                }
            )
    print(json.dumps(rows, indent=2))
    return 0


def _cmd_validate(args: argparse.Namespace) -> int:
    config = RoutineConfig.from_json_file(args.config)
    print(f"Valid routine config: {config.name}")
    print(f"  Waypoints   : {len(config.waypoints)}")
    print(f"  Delay budget: {config.total_delay_s:.2f}s / {config.time_limit_s:.2f}s")
    print(
        f"  Robot bounds: v_max={config.robot.v_max} in/s, omega_max={config.robot.omega_max} rad/s, "
        f"a_max={config.robot.a_max} in/s^2"
    )
    if config.total_delay_s >= config.time_limit_s:
        print("error: the delays alone use up the time limit", file=sys.stderr)
        return 1
    problems = config.undeclared_contacts()
    for problem in problems:
        print(f"error: {problem} (add it to the waypoint's \"contact\" list if intended)", file=sys.stderr)
    return 1 if problems else 0


def _cmd_list_configs(_: argparse.Namespace) -> int:
    if not CONFIGS_DIR.exists():
        print("No built-in configs found.")
        return 0
    for cfg_path in sorted(CONFIGS_DIR.glob("*.json")):
        cfg = RoutineConfig.from_json_file(cfg_path)
        print(
            f"  {cfg_path.name:<28} {cfg.name:<24} ({len(cfg.waypoints):2d} segments, {cfg.time_limit_s:4.1f}s limit)"
        )
    return 0


def _cmd_annotate(args: argparse.Namespace) -> int:
    from traj_to_sequence.annotator import run  # the other commands don't need Flet

    run(args.web, args.port)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="traj-gen",
        description="Generate robot trajectories from waypoints.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_solve = sub.add_parser("solve", help="Solve a routine and save it as CSV.")
    p_solve.add_argument("config", help="Path to routine JSON configuration file.")
    p_solve.add_argument("--csv-out", default="optimal_run.csv", help="Output 50Hz CSV path.")
    p_solve.add_argument("--bundle-out", default=None, help="Optional directory to export AutonRunner bundle.")
    p_solve.add_argument("--plot-out", default=None, help="Save a plot to this path.")
    p_solve.add_argument("--show", action="store_true", help="Show the plot.")
    p_solve.add_argument("--meshcat", action="store_true", help="Launch 3D Meshcat replay after solving.")
    p_solve.add_argument("--field-mesh", default=None, help="Optional GLB/OBJ field mesh for Meshcat.")
    p_solve.add_argument("--integrator", choices=["trapezoidal", "euler"], default=None, help="Collocation scheme.")
    p_solve.add_argument("--time-limit", type=float, default=None, help="Override autonomous time budget (s).")
    p_solve.add_argument("--hz", type=float, default=50.0, help="Upsampling frequency in Hz (default: 50).")
    p_solve.add_argument("--verbose", action="store_true", help="Print IPOPT iteration logs.")
    p_solve.set_defaults(func=_cmd_solve)

    p_bench = sub.add_parser("benchmark", help="Compare trapezoidal and Euler integration on every config.")
    p_bench.set_defaults(func=_cmd_benchmark)

    p_val = sub.add_parser("validate", help="Check a config without solving it.")
    p_val.add_argument("config", help="Path to routine JSON configuration file.")
    p_val.set_defaults(func=_cmd_validate)

    p_list = sub.add_parser("list-configs", help="List the configs in configs/.")
    p_list.set_defaults(func=_cmd_list_configs)

    p_annotate = sub.add_parser("annotate", help="Open the Route Annotator.")
    p_annotate.add_argument("--web", action="store_true", help="Open in the browser, not in a window.")
    p_annotate.add_argument("--port", type=int, default=0, help="Port for --web.")
    p_annotate.set_defaults(func=_cmd_annotate)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
