"""A* search for the optimizer's starting guess.

Started from a straight line, IPOPT often gets stuck on the wrong side of an obstacle.
A* on a coarse grid decides which way round to go and IPOPT smooths the result.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Sequence

import numpy as np

from traj_to_sequence.models import FieldSpec, Obstacle, RobotSpec

_DIRS_8: tuple[tuple[int, int, float], ...] = (
    (1, 0, 1.0),
    (0, 1, 1.0),
    (-1, 0, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
)


class OccupancyGridPlanner:
    """8-connected A* planner over an obstacle-inflated 2D field grid."""

    def __init__(
        self,
        field_spec: FieldSpec,
        robot: RobotSpec,
        grid_res_in: float = 2.0,
        extra_margin_in: float = 1.0,
    ) -> None:
        self.field_spec = field_spec
        self.robot = robot
        self.grid_res = float(grid_res_in)
        self.extra_margin = float(extra_margin_in)
        self.grid_n = round(field_spec.size_in / self.grid_res)
        self.grid = self._build_grid(field_spec.deduplicated_obstacles())

    def _build_grid(self, obstacles: Sequence[Obstacle]) -> np.ndarray:
        grid = np.zeros((self.grid_n, self.grid_n), dtype=bool)
        half = self.field_spec.half_size
        for obs in obstacles:
            inf_w = obs.half_width + self.robot.half_width + self.extra_margin
            inf_h = obs.half_height + self.robot.half_length + self.extra_margin
            gx_min = max(0, math.floor((obs.cx - inf_w + half) / self.grid_res))
            gx_max = min(self.grid_n, math.ceil((obs.cx + inf_w + half) / self.grid_res))
            gy_min = max(0, math.floor((obs.cy - inf_h + half) / self.grid_res))
            gy_max = min(self.grid_n, math.ceil((obs.cy + inf_h + half) / self.grid_res))
            grid[gy_min:gy_max, gx_min:gx_max] = True
        return grid

    def world_to_grid(self, wx: float, wy: float) -> tuple[int, int]:
        half = self.field_spec.half_size
        gx = int((wx + half) / self.grid_res)
        gy = int((wy + half) / self.grid_res)
        return (
            int(np.clip(gx, 0, self.grid_n - 1)),
            int(np.clip(gy, 0, self.grid_n - 1)),
        )

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        half = self.field_spec.half_size
        wx = gx * self.grid_res - half + self.grid_res / 2.0
        wy = gy * self.grid_res - half + self.grid_res / 2.0
        return (float(wx), float(wy))

    def _nearest_free_cell(self, gx: int, gy: int, max_radius: int = 30) -> tuple[int, int]:
        if not self.grid[gy, gx]:
            return (gx, gy)
        best: tuple[float, int, int] | None = None
        for r in range(1, max_radius + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx, ny = gx + dx, gy + dy
                    if 0 <= nx < self.grid_n and 0 <= ny < self.grid_n and not self.grid[ny, nx]:
                        d = math.hypot(dx, dy)
                        if best is None or d < best[0]:
                            best = (d, nx, ny)
            if best is not None:
                return (best[1], best[2])
        return (gx, gy)

    def plan(
        self,
        start_xy: tuple[float, float],
        end_xy: tuple[float, float],
    ) -> list[tuple[float, float]]:
        """Find an 8-connected minimum-distance grid path between world coordinates."""
        sx, sy = self._nearest_free_cell(*self.world_to_grid(start_xy[0], start_xy[1]))
        ex, ey = self._nearest_free_cell(*self.world_to_grid(end_xy[0], end_xy[1]))

        open_heap: list[tuple[float, int, int]] = [(0.0, sx, sy)]
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        g_score: dict[tuple[int, int], float] = {(sx, sy): 0.0}

        while open_heap:
            _, cx, cy = heapq.heappop(open_heap)
            if cx == ex and cy == ey:
                path: list[tuple[float, float]] = []
                node = (ex, ey)
                while node in came_from:
                    path.append(self.grid_to_world(node[0], node[1]))
                    node = came_from[node]
                path.append(self.grid_to_world(sx, sy))
                path.reverse()
                return path

            base_g = g_score[(cx, cy)]
            for dx, dy, step_cost in _DIRS_8:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < self.grid_n and 0 <= ny < self.grid_n and not self.grid[ny, nx]:
                    tentative_g = base_g + step_cost
                    if tentative_g < g_score.get((nx, ny), float("inf")):
                        g_score[(nx, ny)] = tentative_g
                        f_score = tentative_g + math.hypot(nx - ex, ny - ey)
                        heapq.heappush(open_heap, (f_score, nx, ny))
                        came_from[(nx, ny)] = (cx, cy)

        return [(float(start_xy[0]), float(start_xy[1])), (float(end_xy[0]), float(end_xy[1]))]


def resample_polyline(
    points: Sequence[tuple[float, float]], n_points: int
) -> tuple[np.ndarray, np.ndarray]:
    """Resample a 2D polyline to ``n_points`` uniformly spaced along arc length."""
    if n_points < 2:
        raise ValueError("n_points must be >= 2")
    if not points:
        raise ValueError("points must be non-empty")
    if len(points) == 1:
        return np.full(n_points, points[0][0], dtype=float), np.full(
            n_points, points[0][1], dtype=float
        )

    xs = np.array([p[0] for p in points], dtype=float)
    ys = np.array([p[1] for p in points], dtype=float)
    seg_lens = np.hypot(np.diff(xs), np.diff(ys))
    cum_dist = np.concatenate(([0.0], np.cumsum(seg_lens)))
    total_len = float(cum_dist[-1])

    if total_len < 1e-9:
        return np.full(n_points, xs[0], dtype=float), np.full(n_points, ys[0], dtype=float)

    target_s = np.linspace(0.0, total_len, n_points)
    return np.interp(target_s, cum_dist, xs), np.interp(target_s, cum_dist, ys)
