"""Route Annotator: set intake and pneumatic actions at the stops of a trajectory."""

from __future__ import annotations

import argparse
import asyncio
import bisect
import math
import time
from itertools import groupby
from pathlib import Path

import flet as ft
import flet.canvas as cv

from traj_to_sequence.models import DEFAULT_VEX_OBSTACLES, RobotSpec, RoutineConfig
from traj_to_sequence.optimizer import solve_routine
from traj_to_sequence.route import SUBSYSTEMS, Route, Step, Stop
from traj_to_sequence.verifier import verify_trajectory

CONFIGS_DIR = Path(__file__).resolve().parent.parent / "configs"

FIELD_IN = 144.0
FORWARD = "#4FC3F7"
REVERSE = "#FF8A65"
STOP = "#ECEFF1"
ANNOTATED = "#81C784"
SELECTED = "#FFD54F"
SHADES = 5

STATE_LABELS = {"MIDDLESCORING": "Middle"}


def label(state: str) -> str:
    return STATE_LABELS.get(state, state.capitalize())


class FieldMap:
    """Top view of the field with the path, the stops and the robot."""

    def __init__(self, on_stop_click) -> None:
        self.on_stop_click = on_stop_click
        self.route: Route | None = None
        self.selected: Stop | None = None
        self.t = 0.0
        self.times: list[float] = []
        self.width = self.height = 0.0
        # The path has thousands of points, so it is redrawn only when the route or size changes
        self.background = cv.Canvas(on_resize=self._resize)
        self.foreground = cv.Canvas()
        self.control = ft.GestureDetector(
            content=ft.Stack([self.background, self.foreground], fit=ft.StackFit.EXPAND),
            on_tap_up=self._tap,
            expand=True,
        )

    def load(self, route: Route) -> None:
        self.route = route
        self.times = [p[0] for p in route.path]
        self.selected = None
        self.t = 0.0
        self.draw_background()
        self.draw_foreground()

    def pose(self) -> list[float]:
        i = bisect.bisect_right(self.times, self.t) - 1
        return self.route.path[max(i, 0)]

    @property
    def scale(self) -> float:
        return min(self.width, self.height) / (FIELD_IN + 6)

    def to_canvas(self, x: float, y: float) -> tuple[float, float]:
        return self.width / 2 + x * self.scale, self.height / 2 - y * self.scale

    def draw_background(self) -> None:
        half = FIELD_IN / 2
        shapes: list[cv.Shape] = [
            self._rect(0, 0, half, half, ft.Paint(color="#1B2126")),
        ]
        grid = ft.Paint(color="#2A3238", stroke_width=1)
        for i in range(1, 6):
            at = i * 24 - half
            shapes.append(cv.Line(*self.to_canvas(at, -half), *self.to_canvas(at, half), paint=grid))
            shapes.append(cv.Line(*self.to_canvas(-half, at), *self.to_canvas(half, at), paint=grid))
        for ob in DEFAULT_VEX_OBSTACLES:
            paint = ft.Paint(color="#455A64")
            shapes.append(self._rect(ob.cx, ob.cy, ob.half_width, ob.half_height, paint, 3))
        if self.route:
            shapes += self._path_shapes()
        self.background.shapes = shapes
        self.background.update()

    def _path_shapes(self) -> list[cv.Shape]:
        path = self.route.path
        v_max = max(abs(p[4]) for p in path) or 1.0

        def shade(i: int) -> tuple[bool, int]:
            v = path[i][4]
            return v < 0, min(int(abs(v) / v_max * SHADES), SHADES - 1)

        shapes = []
        for (reverse, level), group in groupby(range(len(path) - 1), key=shade):
            points = list(group)
            points.append(points[-1] + 1)
            xy = [self.to_canvas(path[i][1], path[i][2]) for i in points]
            opacity = 0.35 + 0.65 * level / (SHADES - 1)
            shapes.append(
                cv.Path(
                    [cv.Path.MoveTo(*xy[0]), *(cv.Path.LineTo(*p) for p in xy[1:])],
                    paint=ft.Paint(
                        color=ft.Colors.with_opacity(opacity, REVERSE if reverse else FORWARD),
                        stroke_width=3,
                        style=ft.PaintingStyle.STROKE,
                        stroke_join=ft.StrokeJoin.ROUND,
                    ),
                )
            )
        return shapes

    def draw_foreground(self) -> None:
        shapes: list[cv.Shape] = []
        if self.route:
            shapes += self._robot_shapes()
            # Stops can share a location, so the selected one goes on top
            for stop in sorted(self.route.stops, key=lambda s: s is self.selected):
                x, y = self.to_canvas(stop.x, stop.y)
                color = ANNOTATED if stop.has_actions else STOP
                if stop is self.selected:
                    color = SELECTED
                shapes.append(cv.Circle(x, y, 11, paint=ft.Paint(color="#101417")))
                shapes.append(cv.Circle(x, y, 9.5, paint=ft.Paint(color=color)))
                shapes.append(
                    cv.Text(
                        x,
                        y,
                        str(stop.index + 1),
                        style=ft.TextStyle(size=11, weight=ft.FontWeight.BOLD, color="#101417"),
                        alignment=ft.Alignment.CENTER,
                    )
                )
        self.foreground.shapes = shapes
        self.foreground.update()

    def _robot_shapes(self) -> list[cv.Shape]:
        _, x, y, theta, *_ = self.pose()
        robot = RobotSpec()
        # Heading 0 points along +y and grows clockwise
        fx, fy = math.sin(theta), math.cos(theta)

        def corner(forward: float, right: float) -> tuple[float, float]:
            return self.to_canvas(x + forward * fx + right * fy, y + forward * fy - right * fx)

        a, b = robot.half_length, robot.half_width
        corners = [corner(a, b), corner(-a, b), corner(-a, -b), corner(a, -b)]
        outline = [cv.Path.MoveTo(*corners[0]), *(cv.Path.LineTo(*c) for c in corners[1:])]
        front = ft.Paint(color=SELECTED, stroke_width=3)
        return [
            cv.Path([*outline, cv.Path.Close()], paint=ft.Paint(color="#40FFFFFF")),
            cv.Line(*corners[3], *corners[0], paint=front),
        ]

    def _rect(self, cx, cy, half_w, half_h, paint, radius=0) -> cv.Rect:
        x, y = self.to_canvas(cx - half_w, cy + half_h)
        w, h = 2 * half_w * self.scale, 2 * half_h * self.scale
        return cv.Rect(x, y, width=w, height=h, paint=paint, border_radius=radius)

    def _resize(self, e: cv.CanvasResizeEvent) -> None:
        self.width, self.height = e.width, e.height
        self.draw_background()
        self.draw_foreground()

    def _tap(self, e: ft.TapEvent) -> None:
        if not self.route or not self.route.stops:
            return

        def distance(stop: Stop) -> float:
            x, y = self.to_canvas(stop.x, stop.y)
            return math.hypot(x - e.local_position.x, y - e.local_position.y)

        nearest = min(map(distance, self.route.stops))
        if nearest > 16:
            return
        # Clicking again steps through stops at the same location
        here = [s for s in self.route.stops if distance(s) - nearest < 2]
        i = here.index(self.selected) + 1 if self.selected in here else 0
        self.on_stop_click(here[i % len(here)])


class AnnotatorApp:
    def __init__(self, page: ft.Page) -> None:
        self.page = page
        self.route: Route | None = None
        self.selected: Stop | None = None
        self.playing = False

        page.title = "Route Annotator"
        page.theme_mode = ft.ThemeMode.DARK
        page.theme = page.dark_theme = ft.Theme(color_scheme_seed="#4FC3F7")
        page.padding = 0

        self.files = ft.FilePicker()
        page.services.append(self.files)

        configs = sorted(CONFIGS_DIR.glob("*.json"))
        self.routine = ft.Dropdown(
            value=configs[0].name if configs else None,
            options=[ft.DropdownOption(key=p.name, text=p.stem) for p in configs],
            width=250,
            dense=True,
        )
        self.solve_button = ft.FilledTonalButton("Solve", ft.Icons.ROUTE, on_click=self.solve)
        self.export_button = ft.FilledButton(
            "Export", ft.Icons.DOWNLOAD, on_click=self.export, disabled=True
        )
        self.title = ft.Text("No route loaded", size=13, color=ft.Colors.ON_SURFACE_VARIANT)

        self.field = FieldMap(self.select)
        self.play_button = ft.IconButton(ft.Icons.PLAY_ARROW, on_click=self.play, disabled=True)
        self.slider = ft.Slider(value=0, min=0, max=1, on_change=self.seek, expand=True, disabled=True)
        self.readout = ft.Text(size=13, width=210)

        self.stops_view = ft.Column(spacing=6, scroll=ft.ScrollMode.AUTO, expand=True)
        self.states_view = ft.Column(scroll=ft.ScrollMode.AUTO, expand=True)

        page.appbar = ft.AppBar(
            title=ft.Row([ft.Text("Route Annotator", size=18, weight=ft.FontWeight.W_600), self.title], spacing=20),
            bgcolor=ft.Colors.SURFACE_CONTAINER,
            actions=[
                ft.Row(
                    [
                        self.routine,
                        self.solve_button,
                        ft.OutlinedButton("Open CSV", ft.Icons.FOLDER_OPEN, on_click=self.open_csv),
                        self.export_button,
                    ],
                    spacing=10,
                ),
                ft.Container(width=16),
            ],
        )
        page.add(
            ft.Row(
                [
                    ft.Column(
                        [
                            ft.Container(self.field.control, padding=12, expand=True),
                            ft.Container(
                                ft.Row([self.play_button, self.slider, self.readout]),
                                padding=ft.Padding.only(left=12, right=12, bottom=8),
                            ),
                        ],
                        spacing=0,
                        expand=True,
                    ),
                    ft.Container(self._tabs(), width=500, bgcolor=ft.Colors.SURFACE_CONTAINER_LOW),
                ],
                spacing=0,
                expand=True,
            )
        )
        self.refresh()

    def _tabs(self) -> ft.Tabs:
        return ft.Tabs(
            length=2,
            expand=True,
            content=ft.Column(
                [
                    ft.TabBar([ft.Tab("Stops"), ft.Tab("States")]),
                    ft.TabBarView(
                        [
                            ft.Container(self.stops_view, padding=12),
                            ft.Container(self.states_view, padding=12),
                        ],
                        expand=True,
                    ),
                ],
                expand=True,
            ),
        )

    # Loading and saving

    def load(self, route: Route, note: str = "") -> None:
        self.route = route
        self.selected = None
        self.playing = False
        self.title.value = " · ".join(
            filter(None, [route.name, f"{route.duration:.2f} s", f"{len(route.stops)} stops", note])
        )
        self.slider.max = route.duration
        for control in (self.slider, self.play_button, self.export_button):
            control.disabled = False
        self.field.load(route)
        self.show_time(0.0)
        self.refresh()

    async def solve(self) -> None:
        self.solve_button.disabled = True
        self.solve_button.content = "Solving"
        self.page.update()
        try:
            config = RoutineConfig.from_json_file(CONFIGS_DIR / self.routine.value)
            report = await asyncio.to_thread(solve_routine, config)
            check = await asyncio.to_thread(verify_trajectory, report)
            self.load(Route.from_report(report), "" if check.passed else "failed verification")
        except (OSError, TypeError, ValueError, RuntimeError) as exc:
            self.message(f"Could not solve {self.routine.value}: {exc}")
        finally:
            self.solve_button.disabled = False
            self.solve_button.content = "Solve"
            self.page.update()

    async def open_csv(self) -> None:
        picked = await self.files.pick_files(
            file_type=ft.FilePickerFileType.CUSTOM, allowed_extensions=["csv"], with_data=True
        )
        if not picked:
            return
        name = picked[0].name
        try:
            self.load(Route(Path(name).stem, picked[0].bytes.decode("utf-8"), source_csv=name))
        except ValueError as exc:
            self.message(f"Could not open {name}: {exc}")

    async def export(self) -> None:
        saved = await self.files.save_file(
            file_name=f"{self.route.name}.zip", src_bytes=self.route.zip_bytes()
        )
        if saved:
            self.message(f"Saved {saved}")

    def message(self, text: str) -> None:
        self.page.show_dialog(ft.SnackBar(ft.Text(text)))

    # Playback

    def show_time(self, t: float) -> None:
        self.field.t = self.slider.value = t
        self.field.draw_foreground()
        _, x, y, _, v, *_ = self.field.pose()
        self.readout.value = f"{t:.2f} s   ({x:.1f}, {y:.1f})   {v:.0f} in/s"
        self.slider.update()
        self.readout.update()

    def seek(self) -> None:
        self.show_time(self.slider.value)

    async def play(self) -> None:
        self.playing = not self.playing
        if not self.playing:
            return
        self.play_button.icon = ft.Icons.PAUSE
        self.play_button.update()
        if self.field.t >= self.route.duration:
            self.show_time(0.0)
        last = time.monotonic()
        while self.playing and self.field.t < self.route.duration:
            await asyncio.sleep(0.04)
            now = time.monotonic()
            self.show_time(min(self.field.t + now - last, self.route.duration))
            last = now
        self.playing = False
        self.play_button.icon = ft.Icons.PLAY_ARROW
        self.play_button.update()

    # Stops panel

    def select(self, stop: Stop) -> None:
        self.selected = None if stop is self.selected else stop
        self.field.selected = self.selected
        if self.selected:
            self.playing = False
            self.show_time(stop.time)
        self.refresh()

    def refresh(self) -> None:
        """Rebuild the side panel after a change to the route."""
        if self.route is None:
            self.stops_view.controls = [
                ft.Text("Solve a routine or open a CSV to start.", color=ft.Colors.ON_SURFACE_VARIANT)
            ]
        else:
            self.stops_view.controls = [self._start_card(), *map(self._stop_card, self.route.stops)]
            self.states_view.controls = [self._states_table()]
            self.field.draw_foreground()
        self.page.update()

    def _start_card(self) -> ft.Control:
        def set_state(subsystem: str, state: str | None) -> None:
            self.route.start_state[subsystem] = state
            self.refresh()

        rows = [self._picker(s, self.route.start_state[s], None, set_state) for s in SUBSYSTEMS]
        return self._card([ft.Text("Start of routine", weight=ft.FontWeight.W_600), *rows])

    def _stop_card(self, stop: Stop) -> ft.Control:
        is_open = stop is self.selected
        color = SELECTED if is_open else ANNOTATED if stop.has_actions else STOP
        changes = [f"{k} {label(v).lower()}" for step in stop.steps for k, v in step.changes.items()]
        header = ft.ListTile(
            leading=ft.CircleAvatar(
                content=ft.Text(str(stop.index + 1), weight=ft.FontWeight.BOLD, color="#101417"),
                bgcolor=color,
                radius=14,
            ),
            title=f"{stop.time:.2f} s at ({stop.x:.1f}, {stop.y:.1f})",
            subtitle=f"Waits {stop.duration:.2f} s" + (f" · {', '.join(changes)}" if changes else ""),
            trailing=ft.Icons.EXPAND_LESS if is_open else ft.Icons.EXPAND_MORE,
            dense=True,
            on_click=lambda: self.select(stop),
        )
        if not is_open:
            return self._card([header], padding=0)

        def add_step() -> None:
            stop.add_step()
            self.refresh()

        steps = [self._step(stop, i, step) for i, step in enumerate(stop.steps)]
        add = ft.TextButton("Add step", ft.Icons.ADD, on_click=add_step)
        return self._card([header, ft.Container(ft.Column([*steps, add]), padding=12)], padding=0)

    def _step(self, stop: Stop, index: int, step: Step) -> ft.Control:
        def set_state(subsystem: str, state: str | None) -> None:
            if state is None:
                step.changes.pop(subsystem, None)
            else:
                step.changes[subsystem] = state
            self.refresh()

        def set_time(e: ft.Event[ft.TextField]) -> None:
            try:
                stop.move_step(step, float(e.control.value))
            except ValueError:
                self.message("Enter the time in seconds.")
            self.refresh()

        def delete() -> None:
            stop.steps.remove(step)
            self.refresh()

        if index == 0:
            heading = ft.Text("On arrival", weight=ft.FontWeight.W_600)
        else:
            heading = ft.Row(
                [
                    ft.Text("After", weight=ft.FontWeight.W_600),
                    ft.TextField(
                        value=f"{step.t_offset:.2f}",
                        suffix="s",
                        width=90,
                        dense=True,
                        on_submit=set_time,
                        on_blur=set_time,
                    ),
                    ft.IconButton(ft.Icons.DELETE_OUTLINE, tooltip="Remove step", on_click=delete),
                ]
            )
        before = self.route.state_before(stop, index)
        rows = [self._picker(s, step.changes.get(s), before[s], set_state) for s in SUBSYSTEMS]
        return ft.Column([heading, *rows], spacing=6)

    def _picker(self, subsystem: str, state: str | None, inherited: str | None, on_change) -> ft.Control:
        """One subsystem's states. With `inherited`, no selection means it keeps that state."""

        def changed(e: ft.Event[ft.SegmentedButton]) -> None:
            on_change(subsystem, next(iter(e.control.selected), None))

        def segment(name: str) -> ft.Segment:
            color = SELECTED if state is None and name == inherited else None
            return ft.Segment(name, label=ft.Text(label(name), size=11, color=color, no_wrap=True))

        return ft.Row(
            [
                ft.Text(subsystem, size=12, width=58),
                ft.SegmentedButton(
                    segments=[segment(name) for name in SUBSYSTEMS[subsystem]],
                    selected={state} if state else set(),
                    allow_empty_selection=inherited is not None,
                    show_selected_icon=False,
                    on_change=changed,
                    style=ft.ButtonStyle(
                        padding=ft.Padding.symmetric(horizontal=8),
                        visual_density=ft.VisualDensity.COMPACT,
                    ),
                ),
            ],
            spacing=6,
        )

    def _states_table(self) -> ft.Control:
        """Subsystem states when leaving each stop, with the changes highlighted."""

        def row(name: str, state: dict[str, str], previous: dict[str, str]) -> ft.DataRow:
            cells = [ft.DataCell(ft.Text(name, size=12))]
            for s in SUBSYSTEMS:
                changed = state[s] != previous[s]
                color = ANNOTATED if changed else ft.Colors.ON_SURFACE_VARIANT
                cells.append(ft.DataCell(ft.Text(label(state[s]), size=12, color=color)))
            return ft.DataRow(cells)

        previous = self.route.start_state
        rows = [row("Start", previous, previous)]
        for stop in self.route.stops:
            state = self.route.state_after(stop)
            rows.append(row(f"Stop {stop.index + 1}", state, previous))
            previous = state
        return ft.DataTable(
            columns=[ft.DataColumn(ft.Text(n, size=12)) for n in ("", *SUBSYSTEMS)],
            rows=rows,
            column_spacing=22,
            data_row_min_height=32,
            data_row_max_height=32,
        )

    @staticmethod
    def _card(controls: list[ft.Control], padding: int = 12) -> ft.Control:
        return ft.Container(
            ft.Column(controls, spacing=6),
            padding=padding,
            border_radius=10,
            bgcolor=ft.Colors.SURFACE_CONTAINER_HIGH,
        )


def run(web: bool = False, port: int = 0) -> None:
    ft.run(AnnotatorApp, view=ft.AppView.WEB_BROWSER if web else ft.AppView.FLET_APP, port=port)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="route-annotator", description="Set actions at the stops of a trajectory."
    )
    parser.add_argument("--web", action="store_true", help="Open in the browser, not in a window.")
    parser.add_argument("--port", type=int, default=0, help="Port for --web (default: any free one).")
    args = parser.parse_args(argv)
    run(args.web, args.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
