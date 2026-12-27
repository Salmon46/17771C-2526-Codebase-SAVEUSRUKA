"""Matplotlib summary figure and optional Meshcat replay."""

from __future__ import annotations

import math
import time
from pathlib import Path

import matplotlib
import numpy as np

from traj_to_sequence.models import OptimizationReport


def plot_report(
    report: OptimizationReport,
    save_path: str | Path | None = None,
    show: bool = False,
) -> Path | None:
    """Plot the path on the field next to its velocity and acceleration profiles."""
    if not show:
        matplotlib.use("Agg", force=False)
    import matplotlib.pyplot as plt
    from matplotlib import patches

    config, robot = report.config, report.config.robot
    samples = report.samples_50hz
    t, x, y, v, w = (np.array([getattr(s, k) for s in samples]) for k in ("t", "x", "y", "v", "omega"))
    a, alpha = report.controls_50hz[:, 0], report.controls_50hz[:, 1]

    fig = plt.figure(figsize=(14, 6.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], hspace=0.3, wspace=0.2)

    ax = fig.add_subplot(gs[:, 0])
    half = config.field_spec.half_size
    ax.set(xlim=(-half, half), ylim=(-half, half), aspect="equal", xlabel="x (in)", ylabel="y (in)")
    ax.set_xticks(np.arange(-half, half + 1, 24))
    ax.set_yticks(np.arange(-half, half + 1, 24))
    ax.grid(True, alpha=0.4)
    for obs in config.field_spec.deduplicated_obstacles():
        ax.add_patch(
            patches.Rectangle(
                (obs.cx - obs.half_width, obs.cy - obs.half_height),
                2 * obs.half_width,
                2 * obs.half_height,
                color="0.7",
            )
        )
    # Robot outline at every stop
    for wx, wy, theta in [config.start_pose, *(p.pose for p in config.waypoints if p.stop)]:
        ax.add_patch(
            patches.Rectangle(
                (wx - robot.half_width, wy - robot.half_length),
                robot.width_in,
                robot.length_in,
                angle=-math.degrees(theta),
                rotation_point="center",
                fill=False,
                edgecolor="0.4",
                linewidth=0.8,
            )
        )
    path = ax.scatter(x, y, c=np.abs(v), s=8, vmin=0, vmax=robot.v_max, zorder=3)
    fig.colorbar(path, ax=ax, label="speed (in/s)", fraction=0.045, pad=0.02)
    ax.plot(*config.start_pose[:2], "go", zorder=4, label="start")
    ax.plot(config.waypoints[-1].x, config.waypoints[-1].y, "rx", zorder=4, label="end")
    ax.legend(loc="upper right")
    ax.set_title(
        f"{report.routine_name}: {report.motion_time_s:.2f} s moving + {report.delay_time_s:.2f} s stopped "
        f"(limit {report.time_limit_s:.0f} s)",
        fontsize=10,
    )

    ax_v = fig.add_subplot(gs[0, 1])
    ax_v.plot(t, v, label="v (in/s)")
    ax_v.plot(t, w * 10, label="omega x10 (rad/s)")
    ax_v.set_title("Velocity", fontsize=10)

    ax_a = fig.add_subplot(gs[1, 1], sharex=ax_v)
    ax_a.plot(t, a, label="a (in/s^2)")
    ax_a.plot(t, alpha * 10, label="alpha x10 (rad/s^2)")
    ax_a.set_title("Acceleration", fontsize=10)
    ax_a.set_xlabel("time (s)")
    for axis in (ax_v, ax_a):
        axis.grid(True, alpha=0.4)
        axis.legend(loc="upper right", fontsize=8)

    saved: Path | None = None
    if save_path is not None:
        saved = Path(save_path)
        saved.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(saved, dpi=130, bbox_inches="tight")
    if show:
        plt.show()
    else:
        plt.close(fig)
    return saved


def launch_meshcat_replay(
    report: OptimizationReport,
    field_mesh_path: str | Path | None = None,
    loops: int = 1,
) -> None:
    """Optional real-time 3D trajectory replay in Meshcat."""
    import meshcat
    import meshcat.geometry as g
    import meshcat.transformations as tf

    vis = meshcat.Visualizer()
    vis.delete()
    in_to_m = 1.0 / 39.3701
    field_material = g.MeshLambertMaterial(color=0xCCCCCC, opacity=1.0)
    loaded = False

    if field_mesh_path and Path(field_mesh_path).exists():
        import trimesh

        scene = trimesh.load(str(Path(field_mesh_path).resolve()), force="scene")
        # The two field models use different units, so fit them to the field size
        scene.apply_scale(report.config.field_spec.size_in * in_to_m / max(scene.extents[:2]))
        for idx, mesh in enumerate(scene.dump(concatenate=False)):
            color_int, opacity = 0xCCCCCC, 1.0
            if hasattr(mesh.visual, "material") and hasattr(mesh.visual.material, "main_color"):
                c = mesh.visual.material.main_color
                color_int = (int(c[0]) << 16) | (int(c[1]) << 8) | int(c[2])
                opacity = float(c[3]) / 255.0
            mat = g.MeshLambertMaterial(color=color_int, opacity=opacity)
            vis["field"][f"mesh_{idx}"].set_object(
                g.TriangularMeshGeometry(vertices=mesh.vertices, faces=mesh.faces), mat
            )
        vis["field"].set_transform(
            tf.concatenate_matrices(
                tf.translation_matrix([0, 0, -0.01]), tf.euler_matrix(0, 0, math.pi)
            )
        )
        loaded = True

    if not loaded:
        size_m = report.config.field_spec.size_in * in_to_m
        vis["field"].set_object(g.Box([size_m, size_m, 0.05]), field_material)
        vis["field"].set_transform(tf.translation_matrix([0.0, 0.0, -0.025]))

    robot = report.config.robot
    vis["robot/body"].set_object(
        g.Box([robot.length_in * in_to_m, robot.width_in * in_to_m, robot.height_in * in_to_m]),
        g.MeshLambertMaterial(color=0x3399FF, opacity=1.0),
    )
    vis["robot/nose"].set_object(
        g.Box([0.08, 0.08, 0.08]), g.MeshLambertMaterial(color=0xFF3333, opacity=1.0)
    )
    vis["robot/nose"].set_transform(
        tf.translation_matrix([(robot.length_in * in_to_m) / 2.0, 0.0, (robot.height_in * in_to_m) / 2.0])
    )
    # Camera above the near wall. This path uses y as up.
    vis["/Cameras/default/rotated/<object>"].set_property("position", [0.0, 3.4, 3.2])
    vis.open()
    print(f"3D replay: {vis.url()}")

    for _ in range(loops):
        t_start = time.perf_counter()
        for sample in report.samples_50hz:
            wait = (t_start + sample.t) - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            render_theta = math.pi / 2.0 - sample.theta
            vis["robot"].set_transform(
                tf.concatenate_matrices(
                    tf.translation_matrix([sample.x * in_to_m, sample.y * in_to_m, (robot.height_in / 2.0) * in_to_m]),
                    tf.euler_matrix(0, 0, render_theta),
                )
            )
