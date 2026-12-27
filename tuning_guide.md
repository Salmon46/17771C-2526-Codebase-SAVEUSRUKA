# Tuning

The constants are in [`include/control/tunables.hpp`](include/control/tunables.hpp). Tune the wheel controller first, then the path tracker. `Utilities/control_tuner/` plots the logs of both.

## Wheel controller (ADRC, 100 Hz)

Each side of the drive has an active disturbance rejection controller that turns a target speed into a voltage. It estimates everything it can't explain, such as friction or a sagging battery, and cancels it.

- `adrc_b0` is how much the wheels accelerate per unit of voltage. Measure it once, from a log of voltage against acceleration, and leave it unless the weight or gearing changes.
- `adrc_w_c` is how hard the controller chases the target. This is the one to tune. Raise it until the drive shakes when stopping or holding speed, then back off.
- `adrc_w_o` is how fast the disturbance estimate reacts. Keep it at 3 to 5 times `adrc_w_c`.

## Path tracker (LTV, 50 Hz)

The default build uses the LTV controller (`ACTIVE_MPC_STACK 10`). Its gains come from two sets of tolerances in `src/control/mpc_runner.cpp`, set in both places that create an `LTVUnicycleController`:

- `Qelems` is the error you accept in x (in), y (in) and heading (rad). A smaller number corrects harder.
- `Relems` is the correction you accept in linear (in/s) and angular (rad/s) speed. A smaller number drives more gently.

`mpc_v_max` and `mpc_w_max` in `tunables.hpp` cap the final commands. Nothing else with an `mpc_` prefix affects this controller.

## Path tracker (MPC stacks)

These apply only when `mpc_config.hpp` and the `Makefile` select stack 3, 4 or 6.

- `mpc_Q_x`, `mpc_Q_y` and `mpc_Q_theta` weigh position and heading error along the horizon, and `mpc_QN_*` weighs them at its end. Higher values track more tightly and turn more sharply.
- `mpc_R_v` and `mpc_R_w` weigh the commands. Raise them if the robot jerks or the wheels slip.
- `mpc_Q_v`, `mpc_Q_w` and their `QN` versions only do something in stack 6.
