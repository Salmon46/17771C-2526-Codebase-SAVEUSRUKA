"""Write and read trajectories as CSV, one row per 20 ms."""

from __future__ import annotations

import csv
import io
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from traj_to_sequence.models import TrajectorySample

CSV_HEADERS = ("t", "x", "y", "theta", "v", "omega", "curvature", "is_delay")
SEGMENT_CSV_HEADERS = ("t", "x", "y", "theta", "v", "omega", "curvature")


def trajectory_csv_text(samples: Sequence[TrajectorySample]) -> str:
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(CSV_HEADERS)
    for s in samples:
        writer.writerow([s.t, s.x, s.y, s.theta, s.v, s.omega, s.curvature, s.is_delay])
    return buf.getvalue()


def write_trajectory_csv(samples: Sequence[TrajectorySample], output_path: str | Path) -> Path:
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(trajectory_csv_text(samples), encoding="utf-8")
    return path


def parse_trajectory_csv_text(text: str) -> tuple[list[list[float]], list[dict[str, Any]]]:
    """Parse a trajectory CSV into rows and alternating motion and delay segments."""
    reader = csv.DictReader(io.StringIO(text))
    if not reader.fieldnames:
        raise ValueError("Empty or invalid CSV")

    headers = [h.strip() for h in reader.fieldnames]
    reader.fieldnames = headers
    missing = [k for k in CSV_HEADERS if k not in headers]
    if missing:
        raise ValueError(f"CSV missing required columns: {', '.join(missing)}")

    rows: list[dict[str, float]] = []
    for row in reader:
        try:
            rows.append(
                {
                    "t": float(row["t"]),
                    "x": float(row["x"]),
                    "y": float(row["y"]),
                    "theta": float(row.get("theta", 0.0)),
                    "v": float(row["v"]),
                    "omega": float(row.get("omega", 0.0)),
                    "curvature": float(row.get("curvature", 0.0)),
                    "is_delay": float(row.get("is_delay", 0.0)),
                }
            )
        except (TypeError, ValueError):
            continue

    if not rows:
        raise ValueError("CSV contains no valid numeric trajectory rows")

    path_data = [
        [r["t"], r["x"], r["y"], r["theta"], r["v"], r["omega"], r["curvature"]]
        for r in rows
    ]

    labels = ["delay" if r["is_delay"] > 0.5 else "motion" for r in rows]
    segs: list[dict[str, Any]] = []
    i = 0
    while i < len(rows):
        lbl = labels[i]
        j = i
        while j < len(rows) and labels[j] == lbl:
            j += 1
        segs.append(
            {
                "type": lbl,
                "si": i,
                "ei": j - 1,
                "ts": rows[i]["t"],
                "te": rows[j - 1]["t"],
                "dur": rows[j - 1]["t"] - rows[i]["t"],
                "x": rows[i]["x"],
                "y": rows[i]["y"],
                "theta": rows[i]["theta"],
                "v": rows[i]["v"],
                "omega": rows[i]["omega"],
                "curvature": rows[i]["curvature"],
            }
        )
        i = j

    return path_data, segs
