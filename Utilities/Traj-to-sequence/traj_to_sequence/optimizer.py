"""Solve a routine for a fast, smooth motion within the robot, field and time limits.

State [x, y, theta, v, omega], control [a, alpha], heading 0 along +y as in LemLib:

    x' = v sin(theta),  y' = v cos(theta),  theta' = omega,  v' = a,  omega' = alpha

Each segment gets its own duration and a fixed number of nodes. The dynamics between
nodes use the trapezoidal rule (Euler is kept for comparison). Obstacles are soft
constraints with a large penalty, so a bad route still returns something to look at.
"""

from __future__ import annotations

import math
import time
from collections.abc import Sequence

import casadi as cs
import numpy as np
from scipy.interpolate import interp1d

from traj_to_sequence.astar import OccupancyGridPlanner, resample_polyline
from traj_to_sequence.models import (
    OptimizationReport,
    RoutineConfig,
    SegmentResult,
    TrajectorySample,
    unwrap_routine_headings,
)


def compute_segment_nodes(
    start_xy: tuple[float, float],
    end_xy: tuple[float, float],
    min_nodes: int = 10,
    max_nodes: int = 35,
    node_spacing_in: float = 3.5,
) -> int:
    """More nodes for longer segments."""
    dist = math.hypot(end_xy[0] - start_xy[0], end_xy[1] - start_xy[1])
    return int(max(min_nodes, min(max_nodes, dist / node_spacing_in)))


class TrajectoryOptimizer:
    """Builds and solves the nonlinear program for a RoutineConfig."""

    def __init__(self, config: RoutineConfig) -> None:
        self.config = config
        self.robot = config.robot
        self.field = config.field_spec
        self.opts = config.solver
        self.unique_obstacles = self.field.deduplicated_obstacles()
        self.unwrapped_waypoints = unwrap_routine_headings(
            config.start_pose[2], config.waypoints
        )
        self.planner = OccupancyGridPlanner(
            field_spec=self.field,
            robot=self.robot,
            grid_res_in=self.opts.astar_grid_res_in,
            extra_margin_in=self.opts.astar_extra_margin_in,
        )

    def solve(self, sample_hz: float = 50.0) -> OptimizationReport:
        """Assemble the CasADi Opti problem, solve with IPOPT, and upsample to ``sample_hz``."""
        t0 = time.perf_counter()
        opti = cs.Opti()
        waypoints = self.unwrapped_waypoints
        num_segs = len(waypoints)

        n_segs: list[int] = []
        for i in range(num_segs):
            start_pose = self.config.start_pose if i == 0 else waypoints[i - 1].pose
            end_pose = waypoints[i].pose
            n_segs.append(
                compute_segment_nodes(
                    (start_pose[0], start_pose[1]),
                    (end_pose[0], end_pose[1]),
                    min_nodes=self.opts.min_nodes_per_segment,
                    max_nodes=self.opts.max_nodes_per_segment,
                    node_spacing_in=self.opts.node_spacing_in,
                )
            )

        t_vars: list[cs.MX] = []
        x_vars: list[cs.MX] = []
        u_vars: list[cs.MX] = []
        c_vars: list[cs.MX] = []
        s_vars: list[cs.MX] = []
        slack_vars: list[cs.MX | None] = []

        for i in range(num_segs):
            n_i = n_segs[i]
            t_vars.append(opti.variable())
            x_vars.append(opti.variable(5, n_i + 1))
            u_vars.append(opti.variable(2, n_i))
            c_vars.append(opti.variable(1, n_i + 1))
            s_vars.append(opti.variable(1, n_i + 1))

        total_motion_t = sum(t_vars)
        control_cost: cs.MX | float = 0.0
        obstacle_penalty: cs.MX | float = 0.0

        wall = self.field.half_size - self.robot.wall_margin_in
        hl, hw = self.robot.half_length, self.robot.half_width
        p_exp = self.opts.superellipse_order

        for i in range(num_segs):
            t_seg = t_vars[i]
            x_seg = x_vars[i]
            u_seg = u_vars[i]
            n_i = n_segs[i]
            dt = t_seg / n_i

            px, py, th, v, omega = x_seg[0, :], x_seg[1, :], x_seg[2, :], x_seg[3, :], x_seg[4, :]
            a, alpha = u_seg[0, :], u_seg[1, :]
            c_trig, s_trig = c_vars[i], s_vars[i]

            start_pose = self.config.start_pose if i == 0 else waypoints[i - 1].pose
            wp = waypoints[i]
            end_pose = wp.pose

            contacts = self.config.contacts_for_segment(i)
            active_obs = [o for o in self.unique_obstacles if o.name not in contacts]

            s_obs = None
            if active_obs:
                s_obs = opti.variable(len(active_obs), n_i + 1)
                opti.subject_to(cs.vec(s_obs) >= 0.0)
                opti.set_initial(s_obs, 0.0)
                obstacle_penalty = obstacle_penalty + self.opts.obstacle_slack_weight * cs.sumsqr(
                    cs.vec(s_obs)
                )
            slack_vars.append(s_obs)

            control_cost = (
                control_cost
                + self.opts.control_weight_a * cs.sumsqr(a)
                + self.opts.control_weight_alpha * cs.sumsqr(alpha)
            )

            # Initial guess: the A* path, driven with a trapezoidal speed profile
            dist = math.hypot(end_pose[0] - start_pose[0], end_pose[1] - start_pose[1])
            v_seg_max = wp.v_max_override if wp.v_max_override is not None else self.robot.v_max
            t_guess = max(0.35, dist / max(10.0, v_seg_max * 0.5))
            opti.set_initial(t_seg, t_guess)

            seed_pts = self.planner.plan((start_pose[0], start_pose[1]), (end_pose[0], end_pose[1]))
            x_guess, y_guess = resample_polyline(seed_pts, n_i + 1)
            x_guess[0], y_guess[0] = start_pose[0], start_pose[1]
            x_guess[-1], y_guess[-1] = end_pose[0], end_pose[1]
            th_guess = np.linspace(start_pose[2], end_pose[2], n_i + 1)

            opti.set_initial(px, x_guess)
            opti.set_initial(py, y_guess)
            opti.set_initial(th, th_guess)
            opti.set_initial(c_trig, np.cos(th_guess))
            opti.set_initial(s_trig, np.sin(th_guess))

            t_norm = np.linspace(0.0, 1.0, n_i + 1)
            v_trap = np.where(
                t_norm < 0.2,
                t_norm / 0.2,
                np.where(t_norm > 0.8, (1.0 - t_norm) / 0.2, 1.0),
            )
            v_sign = -1.0 if wp.reverse else 1.0
            v_guess = v_sign * np.clip(v_trap * (dist / max(0.35, t_guess)), 0.0, v_seg_max)
            opti.set_initial(v, v_guess)

            # Separate variables for sin and cos keep the other constraints polynomial
            for k in range(n_i + 1):
                opti.subject_to(c_trig[0, k] == cs.cos(th[k]))
                opti.subject_to(s_trig[0, k] == cs.sin(th[k]))

            # Collocation dynamics constraints
            if self.opts.integrator == "trapezoidal":
                for k in range(n_i):
                    opti.subject_to(
                        x_seg[0, k + 1]
                        == px[k] + 0.5 * (v[k] * s_trig[0, k] + v[k + 1] * s_trig[0, k + 1]) * dt
                    )
                    opti.subject_to(
                        x_seg[1, k + 1]
                        == py[k] + 0.5 * (v[k] * c_trig[0, k] + v[k + 1] * c_trig[0, k + 1]) * dt
                    )
                    opti.subject_to(x_seg[2, k + 1] == th[k] + 0.5 * (omega[k] + omega[k + 1]) * dt)
                    opti.subject_to(x_seg[3, k + 1] == v[k] + a[k] * dt)
                    opti.subject_to(x_seg[4, k + 1] == omega[k] + alpha[k] * dt)
            else:
                for k in range(n_i):
                    opti.subject_to(x_seg[0, k + 1] == px[k] + v[k] * s_trig[0, k] * dt)
                    opti.subject_to(x_seg[1, k + 1] == py[k] + v[k] * c_trig[0, k] * dt)
                    opti.subject_to(x_seg[2, k + 1] == th[k] + omega[k] * dt)
                    opti.subject_to(x_seg[3, k + 1] == v[k] + a[k] * dt)
                    opti.subject_to(x_seg[4, k + 1] == omega[k] + alpha[k] * dt)

            # Keep the robot center outside a superellipse around each obstacle. It is sized by
            # how far the robot reaches along x and y at its current heading.
            if active_obs and s_obs is not None:
                for k in range(n_i + 1):
                    abs_s = cs.sqrt(s_trig[0, k] ** 2 + 1e-4)
                    abs_c = cs.sqrt(c_trig[0, k] ** 2 + 1e-4)
                    reach_x = hl * abs_s + hw * abs_c
                    reach_y = hl * abs_c + hw * abs_s
                    for obs_idx, obs in enumerate(active_obs):
                        dx_s = (px[k] - obs.cx) / (obs.half_width + reach_x + obs.buffer_in)
                        dy_s = (py[k] - obs.cy) / (obs.half_height + reach_y + obs.buffer_in)
                        opti.subject_to(1.0 - (dx_s**p_exp + dy_s**p_exp) <= s_obs[obs_idx, k])

            # Box constraints
            opti.subject_to(t_seg >= 1e-2)
            opti.subject_to(opti.bounded(-v_seg_max, v, v_seg_max))
            opti.subject_to(opti.bounded(-self.robot.omega_max, omega, self.robot.omega_max))
            opti.subject_to(opti.bounded(-self.robot.a_max, a, self.robot.a_max))
            opti.subject_to(opti.bounded(-self.robot.alpha_max, alpha, self.robot.alpha_max))
            for side in (-hw, hw):  # front corners; the back ones mirror them
                dx = hl * s_trig + side * c_trig
                dy = hl * c_trig - side * s_trig
                for p, d in ((px, dx), (py, dy)):
                    opti.subject_to(opti.bounded(-wall, p + d, wall))
                    opti.subject_to(opti.bounded(-wall, p - d, wall))

        # Objective & global timing budget
        opti.minimize(total_motion_t + control_cost + obstacle_penalty)
        total_delay = self.config.total_delay_s
        if self.opts.enforce_time_limit:
            opti.subject_to(total_motion_t + total_delay <= self.config.time_limit_s)

        # Initial & inter-segment boundary conditions
        opti.subject_to(x_vars[0][0:3, 0] == list(self.config.start_pose))
        opti.subject_to(x_vars[0][3:5, 0] == [0.0, 0.0])

        for i in range(num_segs):
            wp = waypoints[i]
            opti.subject_to(x_vars[i][0:3, -1] == list(wp.pose))
            if wp.stop:
                opti.subject_to(x_vars[i][3:5, -1] == [0.0, 0.0])
                if i < num_segs - 1:
                    opti.subject_to(x_vars[i + 1][3:5, 0] == [0.0, 0.0])
            else:
                if i < num_segs - 1:
                    opti.subject_to(x_vars[i + 1][3:5, 0] == x_vars[i][3:5, -1])
            if i < num_segs - 1:
                opti.subject_to(x_vars[i + 1][0:3, 0] == list(wp.pose))

        ipopt_opts = {
            "ipopt.print_level": self.opts.print_level,
            "print_time": 0,
            "ipopt.max_iter": self.opts.max_iter,
            "ipopt.tol": self.opts.tol,
            "ipopt.acceptable_tol": self.opts.acceptable_tol,
            "ipopt.acceptable_iter": self.opts.acceptable_iter,
            "ipopt.mu_strategy": "adaptive",
            "ipopt.nlp_scaling_method": "gradient-based",
            "ipopt.warm_start_init_point": "yes",
        }
        opti.solver("ipopt", ipopt_opts)

        converged = False
        status_message = "Optimal Solution Found"
        try:
            sol = opti.solve()
            src = sol
            converged = True
            stats = opti.stats()
            status_message = str(stats.get("return_status", "Solve_Succeeded"))
        except RuntimeError as exc:
            src = opti.debug
            status_message = f"Fallback (debug iterate): {exc}"

        solve_wall_time = time.perf_counter() - t0

        segments: list[SegmentResult] = []
        max_slack_global = 0.0
        for i in range(num_segs):
            t_val = float(src.value(t_vars[i]))
            x_val = np.atleast_2d(np.asarray(src.value(x_vars[i]), dtype=float))
            u_val = np.atleast_2d(np.asarray(src.value(u_vars[i]), dtype=float))
            seg_slack = 0.0
            if slack_vars[i] is not None:
                sv = np.asarray(src.value(slack_vars[i]), dtype=float)
                seg_slack = float(np.max(sv)) if sv.size else 0.0
                max_slack_global = max(max_slack_global, seg_slack)
            segments.append(
                SegmentResult(
                    index=i,
                    duration_s=t_val,
                    delay_s=waypoints[i].delay,
                    states=x_val,
                    controls=u_val,
                    max_obstacle_slack=seg_slack,
                )
            )

        motion_time_s = sum(seg.duration_s for seg in segments)
        total_time_s = motion_time_s + total_delay

        samples, controls = upsample_segments(segments, sample_hz=sample_hz)

        # Diagnostics
        max_abs_v = max((abs(s.v) for s in samples), default=0.0)
        max_abs_omega = max((abs(s.omega) for s in samples), default=0.0)
        max_abs_a = float(np.max(np.abs(controls[:, 0]))) if len(controls) else 0.0
        max_abs_alpha = float(np.max(np.abs(controls[:, 1]))) if len(controls) else 0.0

        xs = np.array([s.x for s in samples], dtype=float)
        ys = np.array([s.y for s in samples], dtype=float)
        path_length = float(np.sum(np.hypot(np.diff(xs), np.diff(ys)))) if len(samples) > 1 else 0.0

        return OptimizationReport(
            routine_name=self.config.name,
            converged=converged,
            status_message=status_message,
            solve_wall_time_s=solve_wall_time,
            motion_time_s=motion_time_s,
            delay_time_s=total_delay,
            total_time_s=total_time_s,
            time_limit_s=self.config.time_limit_s,
            within_time_limit=(total_time_s <= self.config.time_limit_s + 1e-3),
            max_abs_v=max_abs_v,
            max_abs_omega=max_abs_omega,
            max_abs_a=max_abs_a,
            max_abs_alpha=max_abs_alpha,
            max_obstacle_slack=max_slack_global,
            path_length_in=path_length,
            segments=segments,
            samples_50hz=samples,
            controls_50hz=controls,
            config=self.config,
        )


def upsample_segments(
    segments: Sequence[SegmentResult], sample_hz: float = 50.0
) -> tuple[list[TrajectorySample], np.ndarray]:
    """Cubic-spline upsample solved NLP segments + stationary delays to a uniform clock."""
    dt = 1.0 / sample_hz
    total_time = sum(seg.duration_s + seg.delay_s for seg in segments)
    t_grid = np.arange(0.0, total_time, dt)
    if len(t_grid) == 0:
        t_grid = np.array([0.0])

    # Pre-build interpolants per segment for speed
    interps: list[tuple[float, float, list[interp1d], SegmentResult]] = []
    cursor = 0.0
    for seg in segments:
        n_pts = seg.states.shape[1]
        t_local = np.linspace(0.0, seg.duration_s, n_pts)
        kind = "cubic" if n_pts >= 4 else "linear"
        row_interps = [interp1d(t_local, seg.states[r, :], kind=kind) for r in range(5)]
        interps.append((cursor, cursor + seg.duration_s, row_interps, seg))
        cursor += seg.duration_s + seg.delay_s

    samples: list[TrajectorySample] = []
    controls = np.zeros((len(t_grid), 2), dtype=float)

    for idx, t in enumerate(t_grid):
        matched = False
        for t_start, t_motion_end, row_interps, seg in interps:
            t_seg_end = t_motion_end + seg.delay_s
            if t <= t_motion_end + 1e-9:
                local_t = float(np.clip(t - t_start, 0.0, seg.duration_s))
                x_v = float(row_interps[0](local_t))
                y_v = float(row_interps[1](local_t))
                th_v = float(row_interps[2](local_t))
                v_v = float(row_interps[3](local_t))
                w_v = float(row_interps[4](local_t))
                curv = w_v / v_v if abs(v_v) > 1e-3 else 0.0
                samples.append(TrajectorySample(float(t), x_v, y_v, th_v, v_v, w_v, curv, 0.0))

                n_u = seg.controls.shape[1]
                u_idx = int(np.clip(local_t / (seg.duration_s / max(1, n_u)), 0, n_u - 1))
                controls[idx, 0] = float(seg.controls[0, u_idx])
                controls[idx, 1] = float(seg.controls[1, u_idx])
                matched = True
                break
            if t <= t_seg_end + 1e-9:
                x_v = float(seg.states[0, -1])
                y_v = float(seg.states[1, -1])
                th_v = float(seg.states[2, -1])
                samples.append(TrajectorySample(float(t), x_v, y_v, th_v, 0.0, 0.0, 0.0, 1.0))
                matched = True
                break

        if not matched:
            last = segments[-1]
            samples.append(
                TrajectorySample(
                    float(t),
                    float(last.states[0, -1]),
                    float(last.states[1, -1]),
                    float(last.states[2, -1]),
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                )
            )

    return samples, controls


def solve_routine(config: RoutineConfig, sample_hz: float = 50.0) -> OptimizationReport:
    """Convenience entrypoint for solving a RoutineConfig."""
    return TrajectoryOptimizer(config).solve(sample_hz=sample_hz)
