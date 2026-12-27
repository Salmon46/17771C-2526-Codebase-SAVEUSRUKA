"""Config loading, obstacle overlap and heading unwrapping."""

import math
from pathlib import Path

import pytest

from traj_to_sequence.models import (
    FieldSpec,
    Obstacle,
    RobotSpec,
    RoutineConfig,
    Waypoint,
    unwrap_routine_headings,
)


def test_headings_unwrap_the_short_way():
    # Crossing 350 deg -> 10 deg should rotate +20 deg, not -340 deg
    wps = [
        Waypoint(10.0, 0.0, math.radians(10.0)),
        Waypoint(20.0, 0.0, math.radians(350.0)),
    ]
    unwrapped = unwrap_routine_headings(math.radians(350.0), wps)
    assert math.isclose(unwrapped[0].theta_rad, math.radians(370.0), abs_tol=1e-9)
    assert math.isclose(unwrapped[1].theta_rad, math.radians(350.0), abs_tol=1e-9)


def test_overlap_uses_the_rotated_body():
    robot = RobotSpec(length_in=18.0, width_in=18.0)
    obs = Obstacle(cx=0.0, cy=0.0, half_width=5.0, half_height=5.0)
    assert math.isclose(obs.overlap(13.0, 0.0, 0.0, robot), 1.0)
    assert obs.overlap(15.0, 0.0, 0.0, robot) < 0
    # Turned 45 degrees, a corner reaches 12.7 in instead of 9
    assert math.isclose(obs.overlap(15.0, 0.0, math.pi / 4, robot), 5 + 9 * math.sqrt(2) - 15)


def test_waypoint_on_an_obstacle_must_be_declared():
    def config(contact):
        return RoutineConfig("r", (-40.0, 40.0, 0.0), [Waypoint(0.0, 0.0, 0.0, contact=contact)])

    assert "center_structure" in config(()).undeclared_contacts()[0]
    assert config(("center_structure",)).undeclared_contacts() == []
    with pytest.raises(ValueError, match="unknown obstacle"):
        config(("goal",))


def test_deduplicate_obstacles():
    obs = Obstacle(0.0, 0.0, 10.0, 2.0)
    field = FieldSpec(obstacles=(obs, Obstacle(0.0, 0.0, 10.0, 2.0), Obstacle(5.0, 5.0, 2.0, 2.0)))
    assert len(field.deduplicated_obstacles()) == 2


def test_validation_rejects_invalid_inputs():
    with pytest.raises(ValueError):
        RobotSpec(v_max=-5.0)
    with pytest.raises(ValueError):
        Waypoint(0.0, 0.0, 0.0, delay=-0.1)
    with pytest.raises(ValueError):
        RoutineConfig(name="empty", start_pose=(0.0, 0.0, 0.0), waypoints=[])


def test_bundled_configs_load_cleanly():
    cfg_dir = Path(__file__).resolve().parent.parent / "configs"
    files = sorted(cfg_dir.glob("*.json"))
    assert len(files) >= 2
    for f in files:
        cfg = RoutineConfig.from_json_file(f)
        assert cfg.total_delay_s < cfg.time_limit_s
        assert len(cfg.waypoints) >= 1
        assert cfg.undeclared_contacts() == []
