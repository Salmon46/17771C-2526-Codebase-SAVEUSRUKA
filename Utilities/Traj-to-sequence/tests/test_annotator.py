"""Route Annotator window, without a display."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

ft = pytest.importorskip("flet")

from test_route import CSV

from traj_to_sequence.annotator import AnnotatorApp
from traj_to_sequence.route import Route


@pytest.fixture
def app(monkeypatch):
    monkeypatch.setattr(ft.BaseControl, "update", lambda self: None)
    app = AnnotatorApp(MagicMock())
    app.field._resize(SimpleNamespace(width=600, height=600))
    app.load(Route("test", CSV))
    return app


def click(app, x, y):
    app.field._tap(SimpleNamespace(local_position=SimpleNamespace(x=x, y=y)))


def test_click_selects_the_stop_and_moves_the_robot(app):
    stop = app.route.stops[0]
    click(app, *app.field.to_canvas(stop.x, stop.y))
    assert app.selected is stop
    assert app.field.pose()[1:3] == [stop.x, stop.y]
    click(app, 5, 5)
    assert app.selected is stop


def test_clicking_again_reaches_a_stop_underneath(app):
    first, second = app.route.stops
    second.segment.update(x=first.x, y=first.y)
    spot = app.field.to_canvas(first.x, first.y)
    seen = []
    for _ in range(3):
        click(app, *spot)
        seen.append(app.selected)
    assert seen == [first, second, first]
