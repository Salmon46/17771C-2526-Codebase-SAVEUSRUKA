# Where to change things

| To change | Edit |
| :--- | :--- |
| Motor, sensor and pneumatic ports, wheel and gear sizes, tracking wheel offsets | [`include/hal/ports.hpp`](include/hal/ports.hpp). A negative motor port reverses it. Use `NOT_CONNECTED` for anything unplugged. The build fails if a port is used twice. |
| Odometry sensors | [`src/estimation/localization.cpp`](src/estimation/localization.cpp) |
| Distance sensor positions for the particle filter | The sensor list in `localization.cpp`. `Utilities/MCL/visualize_offsets.py` draws a copy of it on the robot. |
| Field map for the particle filter | Run `Utilities/MCL/voxel_generator.py` on a field model. It writes `include/estimation/mcl_voxel_map.h`. |
| Controller gains and speed limits | [`include/control/tunables.hpp`](include/control/tunables.hpp), explained in the [tuning guide](tuning_guide.md) |
| Path tracker | `ACTIVE_MPC_STACK` and `ACTIVE_MPC_HORIZON` in [`include/control/mpc_config.hpp`](include/control/mpc_config.hpp), and the matching `MPC_SELECTED_*` in the [`Makefile`](Makefile) |
| Intake and pneumatic states | [`src/subsystems/`](src/subsystems) |
| Driver controls | [`src/main.cpp`](src/main.cpp) |
| Autonomous routines | `autons/<name>/`, exported from [Traj-to-sequence](Utilities/Traj-to-sequence/README.md) |

After changing anything in `autons/`, run `python Utilities/generate_asset_map.py` from the repo root. It rewrites `auton_assets.hpp` and `auton_assets.cpp`, which embed the routines in the program.
