"""Re-simulate a solved route and check it against the robot, field and time limits."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.integrate import solve_ivp

from traj_to_sequence.models import OptimizationReport

OVERLAP_TOLERANCE_IN = 0.1
# A declared contact may go this much deeper on the way in or out than at the waypoint
CONTACT_MARGIN_IN = 1.0


@dataclass(frozen=True)
class FeasibilityReport:
    passed: bool
    converged: bool
    within_time_limit: bool
    max_ode_pos_drift_in: float
    max_ode_heading_drift_deg: float
    min_wall_clearance_in: float
    min_obstacle_clearance_in: float
    contacts_in: dict[str, float]
    v_utilization_pct: float
    omega_utilization_pct: float
    a_utilization_pct: float
    alpha_utilization_pct: float
    violations: list[str]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "converged": self.converged,
            "within_time_limit": self.within_time_limit,
            "max_ode_pos_drift_in": round(self.max_ode_pos_drift_in, 4),
            "max_ode_heading_drift_deg": round(self.max_ode_heading_drift_deg, 4),
            "min_wall_clearance_in": round(self.min_wall_clearance_in, 3),
            "min_obstacle_clearance_in": round(self.min_obstacle_clearance_in, 3),
            "contacts_in": {name: round(depth, 2) for name, depth in self.contacts_in.items()},
            "v_utilization_pct": round(self.v_utilization_pct, 1),
            "omega_utilization_pct": round(self.omega_utilization_pct, 1),
            "a_utilization_pct": round(self.a_utilization_pct, 1),
            "alpha_utilization_pct": round(self.alpha_utilization_pct, 1),
            "violations": list(self.violations),
        }


def check_obstacles(report: OptimizationReport) -> tuple[float, dict[str, float], list[str]]:
    """Test the rotated robot body against every obstacle at every sample.

    Returns the smallest gap to anything it should not touch, the deepest overlap with each
    declared contact, and a message for each overlap that was not declared.
    """
    config = report.config
    obstacles = config.field_spec.deduplicated_obstacles()
    at_waypoint: dict[str, float] = {}
    for wp in config.waypoints:
        for obs in obstacles:
            if obs.name in wp.contact:
                depth = obs.overlap(wp.x, wp.y, wp.theta_rad, config.robot)
                at_waypoint[obs.name] = max(depth, at_waypoint.get(obs.name, 0.0))

    clearance = math.inf
    contacts: dict[str, float] = {}
    worst: dict[tuple[str, int], float] = {}
    ends = np.cumsum([seg.duration_s + seg.delay_s for seg in report.segments])
    for s in report.samples_50hz:
        i = min(int(np.searchsorted(ends, s.t)), len(ends) - 1)
        allowed = config.contacts_for_segment(i)
        for obs in obstacles:
            depth = obs.overlap(s.x, s.y, s.theta, config.robot)
            limit = OVERLAP_TOLERANCE_IN
            if obs.name in allowed:
                limit = at_waypoint[obs.name] + CONTACT_MARGIN_IN
                if depth > 0:
                    contacts[obs.name] = max(depth, contacts.get(obs.name, 0.0))
            else:
                clearance = min(clearance, -depth)
            if depth > limit:
                worst[obs.name, i] = max(depth, worst.get((obs.name, i), 0.0))

    messages = [f"Segment {i} overlaps {name} by {depth:.2f} in" for (name, i), depth in worst.items()]
    return clearance, contacts, messages


def verify_trajectory(
    report: OptimizationReport,
    max_allowed_drift_in: float = 2.0,
) -> FeasibilityReport:
    """Check a solved route.

    Each segment is driven from its start with the solved controls, using RK45 in place of the
    solver's own integration. Drift is the largest gap between the two within a segment.
    """
    robot = report.config.robot
    field = report.config.field_spec
    half = field.half_size

    max_pos_drift = 0.0
    max_th_drift_rad = 0.0

    violations: list[str] = []
    for index, seg in enumerate(report.segments):
        n_u = seg.controls.shape[1]
        if seg.duration_s <= 1e-6 or n_u == 0:
            continue
        dt_u = seg.duration_s / n_u
        u_arr = seg.controls

        def _rhs(t: float, state: np.ndarray, _dt_u: float = dt_u, _n_u: int = n_u, _u: np.ndarray = u_arr) -> list[float]:
            idx = min(_n_u - 1, max(0, int(t / _dt_u)))
            a_cmd = float(_u[0, idx])
            alpha_cmd = float(_u[1, idx])
            _, _, th, v, w = state
            return [v * math.sin(th), v * math.cos(th), w, a_cmd, alpha_cmd]

        t_knots = np.linspace(0.0, seg.duration_s, seg.states.shape[1])
        sol = solve_ivp(
            _rhs,
            (0.0, seg.duration_s),
            seg.states[:, 0],
            t_eval=t_knots,
            method="RK45",
            rtol=1e-6,
            atol=1e-8,
        )
        if not sol.success:
            violations.append(f"Could not simulate segment {index}: {sol.message}")
            continue
        pos_err = np.hypot(sol.y[0, :] - seg.states[0, :], sol.y[1, :] - seg.states[1, :])
        th_err = np.abs(sol.y[2, :] - seg.states[2, :])
        max_pos_drift = max(max_pos_drift, float(np.max(pos_err)))
        max_th_drift_rad = max(max_th_drift_rad, float(np.max(th_err)))

    min_wall = math.inf
    for sample in report.samples_50hz:
        s, c = abs(math.sin(sample.theta)), abs(math.cos(sample.theta))
        reach_x = robot.half_length * s + robot.half_width * c
        reach_y = robot.half_length * c + robot.half_width * s
        min_wall = min(min_wall, half - abs(sample.x) - reach_x, half - abs(sample.y) - reach_y)

    clearance, contacts, overlaps = check_obstacles(report)

    if not report.converged:
        violations.append(f"Solver did not converge: {report.status_message}")
    if not report.within_time_limit:
        violations.append(
            f"Total time {report.total_time_s:.3f}s exceeds limit {report.time_limit_s:.3f}s"
        )
    for name, peak, limit in (
        ("v", report.max_abs_v, robot.v_max),
        ("omega", report.max_abs_omega, robot.omega_max),
        ("a", report.max_abs_a, robot.a_max),
        ("alpha", report.max_abs_alpha, robot.alpha_max),
    ):
        if peak > limit * 1.03:
            violations.append(f"Peak {name} {peak:.2f} exceeds {limit:.2f}")
    if min_wall < -0.25:
        violations.append(f"Robot reaches {-min_wall:.2f} in past the wall")
    violations += overlaps
    if max_pos_drift > max_allowed_drift_in:
        violations.append(
            f"Simulated drift {max_pos_drift:.3f} in exceeds {max_allowed_drift_in:.2f} in"
        )

    return FeasibilityReport(
        passed=len(violations) == 0,
        converged=report.converged,
        within_time_limit=report.within_time_limit,
        max_ode_pos_drift_in=max_pos_drift,
        max_ode_heading_drift_deg=math.degrees(max_th_drift_rad),
        min_wall_clearance_in=min_wall,
        min_obstacle_clearance_in=clearance,
        contacts_in=contacts,
        v_utilization_pct=(report.max_abs_v / robot.v_max) * 100.0,
        omega_utilization_pct=(report.max_abs_omega / robot.omega_max) * 100.0,
        a_utilization_pct=(report.max_abs_a / robot.a_max) * 100.0,
        alpha_utilization_pct=(report.max_abs_alpha / robot.alpha_max) * 100.0,
        violations=violations,
    )
