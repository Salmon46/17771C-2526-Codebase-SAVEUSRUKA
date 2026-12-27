"""Stops, actions and the files the robot loads."""

import io
import json
import zipfile

import pytest

from traj_to_sequence.route import Route, Step

CSV = """t,x,y,theta,v,omega,curvature,is_delay
0.00,0,0,0,0,0,0,0
0.02,0,0.5,0,25,0,0,0
0.04,0,1,0,0,0,0,1
0.06,0,1,0,0,0,0,1
1.04,0,1,0,0,0,0,1
1.06,0,1.5,0,25,0,0,0
1.08,0,2,0,0,0,0,1
1.10,0,2,0,0,0,0,1
"""


@pytest.fixture
def route():
    return Route("test", CSV, source_csv="test.csv")


def test_actions_carry_over_to_later_stops(route):
    first, second = route.stops
    first.steps[0].changes["Intake"] = "SCORING"
    first.steps.append(Step(0.5, {"Intake": "IDLE", "Wing": "EXTENDED"}))
    assert route.state_before(first)["Intake"] == "HOLDING"
    assert route.state_before(first, 1)["Intake"] == "SCORING"
    assert route.state_before(second) == route.state_after(first)
    assert route.state_after(second)["Wing"] == "EXTENDED"


def test_steps_stay_in_order_within_the_stop(route):
    stop = route.stops[0]
    stop.add_step()
    stop.add_step()
    late = stop.steps[2]
    stop.move_step(late, 0.1)
    assert [s.t_offset for s in stop.steps] == [0.0, 0.1, 0.5]
    stop.move_step(late, 99)
    assert stop.steps[-1] is late and late.t_offset == stop.duration


def test_robot_files(route, tmp_path):
    route.stops[0].steps[0].changes["Intake"] = "SCORING"
    root = route.write_dir(tmp_path / "auton")
    manifest = json.loads((root / "manifest.json").read_text())
    assert manifest["source_csv"] == "test.csv"
    assert [e["file"] for e in manifest["order"]] == [
        "segments/seg_000.csv",
        "actions/delay_000.json",
        "segments/seg_001.csv",
        "actions/delay_001.json",
    ]
    action = json.loads((root / "actions/delay_000.json").read_text())
    assert action["steps"] == [{"t_offset": 0.0, "changes": {"Intake": "SCORING"}}]
    assert action["state_after"]["Intake"] == "SCORING"
    # Each segment's clock starts at zero
    rows = (root / "segments/seg_001.csv").read_text().splitlines()
    assert rows[0] == "t,x,y,theta,v,omega,curvature"
    assert rows[1].startswith("0.000000,0.000000,1.500000")

    with zipfile.ZipFile(io.BytesIO(route.zip_bytes())) as zf:
        assert set(zf.namelist()) == {"manifest.json", *(e["file"] for e in manifest["order"])}


def test_rejects_other_csv_files():
    with pytest.raises(ValueError, match="missing required columns"):
        Route("bad", "foo,bar\n1,2\n")
