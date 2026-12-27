"""Trajectory generator and route annotator for a differential-drive VEX robot."""

from traj_to_sequence.models import (
    FieldSpec,
    Obstacle,
    OptimizationReport,
    RobotSpec,
    RoutineConfig,
    SegmentResult,
    SolverOptions,
    TrajectorySample,
    Waypoint,
    unwrap_routine_headings,
)
from traj_to_sequence.optimizer import TrajectoryOptimizer, solve_routine

__all__ = [
    "FieldSpec",
    "Obstacle",
    "OptimizationReport",
    "RobotSpec",
    "RoutineConfig",
    "SegmentResult",
    "SolverOptions",
    "TrajectoryOptimizer",
    "TrajectorySample",
    "Waypoint",
    "solve_routine",
    "unwrap_routine_headings",
]

__version__ = "1.0.0"
