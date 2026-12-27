"""Core types, config loading, and heading unwrapping for trajectory optimization."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

import numpy as np


@dataclass(frozen=True)
class RobotSpec:
    length_in: float = 17.8
    width_in: float = 17.5
    height_in: float = 18.0
    v_max: float = 60.0       # in/s
    omega_max: float = 3.0    # rad/s
    a_max: float = 150.0      # in/s^2
    alpha_max: float = 10.0   # rad/s^2
    wall_margin_in: float = 0.5

    def __post_init__(self) -> None:
        for attr in ("length_in", "width_in", "v_max", "omega_max", "a_max", "alpha_max"):
            if getattr(self, attr) <= 0:
                raise ValueError(f"RobotSpec.{attr} must be > 0")
        if self.wall_margin_in < 0:
            raise ValueError("wall_margin_in must be >= 0")

    @property
    def half_length(self) -> float:
        return self.length_in / 2.0

    @property
    def half_width(self) -> float:
        return self.width_in / 2.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "length_in": self.length_in,
            "width_in": self.width_in,
            "height_in": self.height_in,
            "v_max": self.v_max,
            "omega_max": self.omega_max,
            "a_max": self.a_max,
            "alpha_max": self.alpha_max,
            "wall_margin_in": self.wall_margin_in,
        }


@dataclass(frozen=True)
class Obstacle:
    cx: float
    cy: float
    half_width: float
    half_height: float
    name: str = ""
    buffer_in: float = 0.5

    def __post_init__(self) -> None:
        if self.half_width <= 0 or self.half_height <= 0:
            raise ValueError("obstacle half dimensions must be > 0")
        if self.buffer_in < 0:
            raise ValueError("buffer_in must be >= 0")

    def key(self) -> tuple[float, float, float, float]:
        return (round(self.cx, 4), round(self.cy, 4), round(self.half_width, 4), round(self.half_height, 4))

    def overlap(self, x: float, y: float, theta: float, robot: RobotSpec) -> float:
        """How far the rotated robot body reaches into this obstacle, in inches.

        Separating axis test between the two rectangles. Zero or less means no contact.
        """
        fx, fy = math.sin(theta), math.cos(theta)  # robot forward
        rx, ry = fy, -fx  # robot right
        dx, dy = x - self.cx, y - self.cy
        depth = math.inf
        for ax, ay in ((1.0, 0.0), (0.0, 1.0), (fx, fy), (rx, ry)):
            reach = robot.half_length * abs(fx * ax + fy * ay) + robot.half_width * abs(rx * ax + ry * ay)
            reach += self.half_width * abs(ax) + self.half_height * abs(ay)
            depth = min(depth, reach - abs(dx * ax + dy * ay))
        return depth

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Obstacle:
        return cls(
            cx=float(data["cx"]),
            cy=float(data["cy"]),
            half_width=float(data["half_width"]),
            half_height=float(data["half_height"]),
            name=str(data.get("name", "")),
            buffer_in=float(data.get("buffer_in", 0.5)),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "cx": self.cx,
            "cy": self.cy,
            "half_width": self.half_width,
            "half_height": self.half_height,
            "buffer_in": self.buffer_in,
        }


DEFAULT_VEX_OBSTACLES: tuple[Obstacle, ...] = (
    Obstacle(0.0, -46.885, 24.395, 2.935, name="south_long_goal", buffer_in=0.5),
    Obstacle(0.0, 46.885, 24.395, 2.935, name="north_long_goal", buffer_in=0.5),
    Obstacle(0.0, 0.0, 11.3, 2.765, name="center_structure", buffer_in=0.5),
    Obstacle(67.397, 46.882, 2.325, 2.085, name="ne_loader", buffer_in=0.5),
    Obstacle(-67.397, 46.882, 2.325, 2.085, name="nw_loader", buffer_in=0.5),
    Obstacle(67.397, -46.882, 2.325, 2.085, name="se_loader", buffer_in=0.5),
    Obstacle(-67.397, -46.882, 2.325, 2.085, name="sw_loader", buffer_in=0.5),
    Obstacle(-61.82, 0.0, 8.43, 9.435, name="west_park_zone", buffer_in=0.0),
    Obstacle(61.82, 0.0, 8.43, 9.435, name="east_park_zone", buffer_in=0.0),
)


@dataclass(frozen=True)
class FieldSpec:
    size_in: float = 144.0
    obstacles: tuple[Obstacle, ...] = DEFAULT_VEX_OBSTACLES

    def __post_init__(self) -> None:
        if self.size_in <= 0:
            raise ValueError("size_in must be > 0")

    @property
    def half_size(self) -> float:
        return self.size_in / 2.0

    def deduplicated_obstacles(self) -> list[Obstacle]:
        seen: set[tuple[float, float, float, float]] = set()
        unique: list[Obstacle] = []
        for obs in self.obstacles:
            k = obs.key()
            if k not in seen:
                seen.add(k)
                unique.append(obs)
        return unique

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> FieldSpec:
        obs = tuple(Obstacle.from_dict(o) for o in data["obstacles"]) if "obstacles" in data else DEFAULT_VEX_OBSTACLES
        return cls(size_in=float(data.get("size_in", 144.0)), obstacles=obs)

    def to_dict(self) -> dict[str, Any]:
        return {"size_in": self.size_in, "obstacles": [o.to_dict() for o in self.obstacles]}


@dataclass(frozen=True)
class Waypoint:
    """VEX/LemLib heading convention: theta=0 faces +Y, clockwise positive."""

    x: float
    y: float
    theta_rad: float
    reverse: bool = False  # starting guess only, the solver may still choose otherwise
    stop: bool = True
    delay: float = 0.0
    label: str = ""
    v_max_override: float | None = None
    # Obstacles the robot is meant to touch here, on the way in and on the way out
    contact: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.delay < 0:
            raise ValueError(f"delay must be >= 0, got {self.delay}")
        if self.v_max_override is not None and self.v_max_override <= 0:
            raise ValueError("v_max_override must be > 0")

    @property
    def pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.theta_rad)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Waypoint:
        if "target" in data:
            tx, ty, theta_rad = data["target"]
        else:
            tx, ty = data["x"], data["y"]
            theta_rad = math.radians(float(data["theta_deg"])) if "theta_deg" in data else float(data["theta_rad"])
        return cls(
            x=float(tx),
            y=float(ty),
            theta_rad=float(theta_rad),
            reverse=bool(data.get("reverse", False)),
            stop=bool(data.get("stop", True)),
            delay=float(data.get("delay", 0.0)),
            label=str(data.get("label", "")),
            v_max_override=float(data["v_max_override"]) if data.get("v_max_override") is not None else None,
            contact=tuple(data.get("contact", ())),
        )

    def to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "x": self.x,
            "y": self.y,
            "theta_deg": round(math.degrees(self.theta_rad), 4),
            "reverse": self.reverse,
            "stop": self.stop,
            "delay": self.delay,
        }
        if self.label:
            d["label"] = self.label
        if self.v_max_override is not None:
            d["v_max_override"] = self.v_max_override
        if self.contact:
            d["contact"] = list(self.contact)
        return d


def unwrap_routine_headings(start_theta: float, waypoints: list[Waypoint]) -> list[Waypoint]:
    """Unwrap target headings along shortest arcs so IPOPT never spins 360 deg at wrap boundaries."""
    unwrapped: list[Waypoint] = []
    cur = float(start_theta)
    for wp in waypoints:
        diff = (wp.theta_rad - cur + math.pi) % (2.0 * math.pi) - math.pi
        cur += diff
        unwrapped.append(
            Waypoint(
                x=wp.x,
                y=wp.y,
                theta_rad=cur,
                reverse=wp.reverse,
                stop=wp.stop,
                delay=wp.delay,
                label=wp.label,
                v_max_override=wp.v_max_override,
                contact=wp.contact,
            )
        )
    return unwrapped


@dataclass
class SolverOptions:
    integrator: Literal["trapezoidal", "euler"] = "trapezoidal"
    min_nodes_per_segment: int = 10
    max_nodes_per_segment: int = 35
    node_spacing_in: float = 3.5
    control_weight_a: float = 1e-3
    control_weight_alpha: float = 1e-2
    obstacle_slack_weight: float = 1e6
    superellipse_order: int = 4
    astar_grid_res_in: float = 2.0
    astar_extra_margin_in: float = 1.0
    max_iter: int = 3000
    tol: float = 1e-4
    acceptable_tol: float = 1e-3
    acceptable_iter: int = 15
    print_level: int = 0
    enforce_time_limit: bool = True


@dataclass
class RoutineConfig:
    name: str
    start_pose: tuple[float, float, float]
    waypoints: list[Waypoint]
    time_limit_s: float = 15.0
    description: str = ""
    robot: RobotSpec = field(default_factory=RobotSpec)
    field_spec: FieldSpec = field(default_factory=FieldSpec)
    solver: SolverOptions = field(default_factory=SolverOptions)

    def __post_init__(self) -> None:
        if not self.waypoints:
            raise ValueError("routine needs at least one waypoint")
        if self.time_limit_s <= 0:
            raise ValueError("time_limit_s must be > 0")
        if len(self.start_pose) != 3:
            raise ValueError("start_pose must be (x, y, theta_rad)")
        names = {o.name for o in self.field_spec.obstacles}
        for wp in self.waypoints:
            if unknown := set(wp.contact) - names:
                raise ValueError(f"unknown obstacle in contact: {sorted(unknown)}")

    def contacts_for_segment(self, i: int) -> set[str]:
        """Obstacles segment ``i`` may touch: those declared at either end of it."""
        before = self.waypoints[i - 1].contact if i > 0 else ()
        return set(before) | set(self.waypoints[i].contact)

    def undeclared_contacts(self, tolerance_in: float = 0.1) -> list[str]:
        """Start pose or waypoints that sit on an obstacle without saying so in ``contact``."""
        poses = [("start pose", self.start_pose, ())]
        poses += [(w.label or f"waypoint {i}", w.pose, w.contact) for i, w in enumerate(self.waypoints)]
        found = []
        for label, (x, y, theta), contact in poses:
            for obs in self.field_spec.deduplicated_obstacles():
                depth = obs.overlap(x, y, theta, self.robot)
                if depth > tolerance_in and obs.name not in contact:
                    found.append(f"{label} overlaps {obs.name or 'an obstacle'} by {depth:.2f} in")
        return found

    @property
    def total_delay_s(self) -> float:
        return sum(wp.delay for wp in self.waypoints)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> RoutineConfig:
        sp = data["start_pose"]
        if isinstance(sp, dict):
            th = math.radians(float(sp["theta_deg"])) if "theta_deg" in sp else float(sp["theta_rad"])
            start_pose = (float(sp["x"]), float(sp["y"]), th)
        else:
            start_pose = (float(sp[0]), float(sp[1]), float(sp[2]))

        return cls(
            name=str(data.get("name", "unnamed_routine")),
            description=str(data.get("description", "")),
            start_pose=start_pose,
            waypoints=[Waypoint.from_dict(w) for w in data["waypoints"]],
            time_limit_s=float(data.get("time_limit_s", 15.0)),
            robot=RobotSpec(**data.get("robot", {})),
            field_spec=FieldSpec.from_dict(data["field"]) if "field" in data else FieldSpec(),
            solver=SolverOptions(**data.get("solver", {})),
        )

    @classmethod
    def from_json_file(cls, path: str | Path) -> RoutineConfig:
        with Path(path).open("r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "time_limit_s": self.time_limit_s,
            "start_pose": {
                "x": self.start_pose[0],
                "y": self.start_pose[1],
                "theta_deg": round(math.degrees(self.start_pose[2]), 4),
            },
            "robot": self.robot.to_dict(),
            "waypoints": [w.to_dict() for w in self.waypoints],
        }


@dataclass
class SegmentResult:
    index: int
    duration_s: float
    delay_s: float
    states: np.ndarray    # (5, N+1): x, y, theta, v, omega
    controls: np.ndarray  # (2, N): a, alpha
    max_obstacle_slack: float = 0.0


@dataclass(frozen=True)
class TrajectorySample:
    t: float
    x: float
    y: float
    theta: float
    v: float
    omega: float
    curvature: float
    is_delay: float


@dataclass
class OptimizationReport:
    routine_name: str
    converged: bool
    status_message: str
    solve_wall_time_s: float
    motion_time_s: float
    delay_time_s: float
    total_time_s: float
    time_limit_s: float
    within_time_limit: bool
    max_abs_v: float
    max_abs_omega: float
    max_abs_a: float
    max_abs_alpha: float
    max_obstacle_slack: float
    path_length_in: float
    segments: list[SegmentResult]
    samples_50hz: list[TrajectorySample]
    controls_50hz: np.ndarray
    config: RoutineConfig

    def summary_dict(self) -> dict[str, Any]:
        return {
            "routine_name": self.routine_name,
            "converged": self.converged,
            "status_message": self.status_message,
            "solve_wall_time_s": round(self.solve_wall_time_s, 3),
            "motion_time_s": round(self.motion_time_s, 3),
            "delay_time_s": round(self.delay_time_s, 3),
            "total_time_s": round(self.total_time_s, 3),
            "time_limit_s": self.time_limit_s,
            "within_time_limit": self.within_time_limit,
            "path_length_in": round(self.path_length_in, 2),
            "num_segments": len(self.segments),
            "num_samples_50hz": len(self.samples_50hz),
            "max_abs_v": round(self.max_abs_v, 3),
            "max_abs_omega": round(self.max_abs_omega, 3),
            "max_abs_a": round(self.max_abs_a, 3),
            "max_abs_alpha": round(self.max_abs_alpha, 3),
            "max_obstacle_slack": round(self.max_obstacle_slack, 6),
        }
