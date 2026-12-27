"""A trajectory with actions at its stops, saved in the format AutonRunner loads."""

from __future__ import annotations

import io
import json
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from traj_to_sequence.export import (
    SEGMENT_CSV_HEADERS,
    parse_trajectory_csv_text,
    trajectory_csv_text,
)
from traj_to_sequence.models import OptimizationReport

# Names must match src/app/auton_runner.cpp
SUBSYSTEMS: dict[str, tuple[str, ...]] = {
    "Intake": ("IDLE", "HOLDING", "SCORING", "REVERSING", "MIDDLESCORING"),
    "Wing": ("RETRACTED", "EXTENDED"),
    "Tongue": ("RETRACTED", "EXTENDED"),
    "Descore": ("RETRACTED", "EXTENDED"),
}


def default_start_state() -> dict[str, str]:
    return {"Intake": "HOLDING", "Wing": "RETRACTED", "Tongue": "RETRACTED", "Descore": "RETRACTED"}


@dataclass
class Step:
    """Subsystem changes made `t_offset` seconds after the robot stops."""

    t_offset: float = 0.0
    changes: dict[str, str] = field(default_factory=dict)


@dataclass
class Stop:
    index: int
    segment: dict[str, Any]
    steps: list[Step] = field(default_factory=lambda: [Step()])

    @property
    def x(self) -> float:
        return self.segment["x"]

    @property
    def y(self) -> float:
        return self.segment["y"]

    @property
    def time(self) -> float:
        return self.segment["ts"]

    @property
    def duration(self) -> float:
        return self.segment["dur"]

    @property
    def has_actions(self) -> bool:
        return any(step.changes for step in self.steps)

    def add_step(self) -> None:
        halfway = (self.steps[-1].t_offset + self.duration) / 2
        self.steps.append(Step(round(halfway, 2)))

    def move_step(self, step: Step, t_offset: float) -> None:
        step.t_offset = round(min(max(t_offset, 0.0), self.duration), 2)
        # The first step always fires on arrival
        self.steps[1:] = sorted(self.steps[1:], key=lambda s: s.t_offset)


class Route:
    def __init__(self, name: str, csv_text: str, source_csv: str = "optimal_run.csv") -> None:
        self.name = name
        self.source_csv = source_csv
        self.path, self.segments = parse_trajectory_csv_text(csv_text)
        self.start_state = default_start_state()
        delays = [s for s in self.segments if s["type"] == "delay"]
        self.stops = [Stop(i, s) for i, s in enumerate(delays)]

    @classmethod
    def from_report(cls, report: OptimizationReport) -> Route:
        return cls(report.routine_name, trajectory_csv_text(report.samples_50hz))

    @property
    def duration(self) -> float:
        return self.path[-1][0]

    def state_before(self, stop: Stop, step: int = 0) -> dict[str, str]:
        """Subsystem states just before a step of a stop."""
        state = dict(self.start_state)
        for earlier in self.stops[: stop.index]:
            for s in earlier.steps:
                state.update(s.changes)
        for s in stop.steps[:step]:
            state.update(s.changes)
        return state

    def state_after(self, stop: Stop) -> dict[str, str]:
        return self.state_before(stop, len(stop.steps))

    def files(self) -> dict[str, str]:
        """Everything in the robot's `autons/<name>/` folder, by relative path."""
        files: dict[str, str] = {}
        order: list[dict[str, Any]] = []
        stops = iter(self.stops)
        motions = 0
        for seg in self.segments:
            timing = {
                "t_start_global": round(seg["ts"], 4),
                "t_end_global": round(seg["te"], 4),
                "duration": round(seg["dur"], 4),
            }
            if seg["type"] == "motion":
                name = f"segments/seg_{motions:03d}.csv"
                points = self.path[seg["si"] : seg["ei"] + 1]
                files[name] = _segment_csv(points)
                entry = {"kind": "motion", "index": motions, **timing, "num_points": len(points)}
                motions += 1
            else:
                stop = next(stops)
                name = f"actions/delay_{stop.index:03d}.json"
                entry = {
                    "kind": "delay",
                    "index": stop.index,
                    **timing,
                    "pose_at_start": {k: seg[k] for k in ("x", "y", "theta")},
                    "kinematics_at_start": {k: seg[k] for k in ("v", "omega", "curvature")},
                    "state_before": self.state_before(stop),
                    "steps": [{"t_offset": s.t_offset, "changes": s.changes} for s in stop.steps],
                    "state_after": self.state_after(stop),
                }
                files[name] = json.dumps(entry, indent=2) + "\n"
            order.append({**entry, "file": name})

        manifest = {
            "routine_name": self.name,
            "source_csv": self.source_csv,
            "start_state": self.start_state,
            "order": order,
        }
        files["manifest.json"] = json.dumps(manifest, indent=2) + "\n"
        return files

    def write_dir(self, output_dir: str | Path) -> Path:
        root = Path(output_dir)
        for name, content in self.files().items():
            target = root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content, encoding="utf-8")
        return root

    def zip_bytes(self) -> bytes:
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
            for name, content in self.files().items():
                zf.writestr(name, content)
        return buf.getvalue()


def _segment_csv(points: list[list[float]]) -> str:
    """Trajectory rows with time starting at zero."""
    t0 = points[0][0]
    rows = (",".join(f"{v:.6f}" for v in (p[0] - t0, *p[1:])) for p in points)
    return "\n".join((",".join(SEGMENT_CSV_HEADERS), *rows)) + "\n"
