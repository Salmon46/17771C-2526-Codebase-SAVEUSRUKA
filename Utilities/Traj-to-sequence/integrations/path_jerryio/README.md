# path.jerryio exporter

A format for [path.jerryio](https://path.jerryio.com/) that exports waypoints drawn in the editor. It writes the Python list used by the first version of the planner. For `traj-gen`, copy the numbers into a JSON config by hand and add the start pose.

To use it, copy `TrajGenPythonFormatV0_1/` into `src/format/` of a path.jerryio checkout and register it in `src/format/Format.tsx`. Only straight segments are allowed, since the solver works out the curves.

It is based on the formats in [Jerrylum/path.jerryio](https://github.com/Jerrylum/path.jerryio), so this folder is under the same GPL-3.0 license (see `LICENSE`).
