# 17771C robot code, 2025-26

[![Planner tests](https://github.com/Salmon46/17771C-2526-Codebase-SAVEUSRUKA/actions/workflows/traj-ci.yml/badge.svg)](https://github.com/Salmon46/17771C-2526-Codebase-SAVEUSRUKA/actions/workflows/traj-ci.yml)

Robot firmware and desktop tools for VEX Robotics Team 17771C at the 2026 World Championship.

Autonomous routines are planned on a computer and replayed on the robot. The planner in [`Utilities/Traj-to-sequence`](Utilities/Traj-to-sequence/README.md) turns a list of waypoints into a timed path.

![Skills routine](Utilities/Traj-to-sequence/docs/assets/skills_60s.png)

```mermaid
flowchart LR
    P["planner (computer)"] -->|path + actions| R["AutonRunner"]
    R -->|target pose, 50 Hz| T["path tracker (LTV or MPC)"]
    L["odometry + distance sensors"] -->|where the robot is| T
    T -->|wheel speeds| A["ADRC wheel control, 100 Hz"]
    R -->|at each stop| M["intake and pneumatics"]
```

## What is where

- `src/app`, `include/app`: loads routines and runs them. Also the brain screen.
- `src/control`: path tracking and wheel speed control. [docs/control_architecture.md](docs/control_architecture.md) lists the available solver versions.
- `src/estimation`: tracking wheel odometry, corrected by a particle filter that compares distance sensor readings with a 3D map of the field.
- `src/subsystems`, `include/hal`: intake, pneumatics, ports and dimensions.
- `autons`: the routines. `Utilities/generate_asset_map.py` embeds them in the program.
- `Utilities`: the planner, MPC solver generator, field map generator and log plots.

## Build

```bash
pros make
pros upload
```

`MPC_SELECTED_STACK` and `MPC_SELECTED_HORIZON` in the `Makefile` have to match `include/control/mpc_config.hpp`. Setup is covered in the [configuration guide](configuration_guide.md) and the [tuning guide](tuning_guide.md).

## Credits

- [LemLib](https://github.com/LemLib/LemLib) for odometry, [PROS](https://github.com/purduesigbots/pros), [Robodash](https://github.com/unwieldycat/robodash) and [RapidJSON](https://github.com/Tencent/rapidjson).
- The LTV controller is ported from [WPILib](https://github.com/wpilibsuite/allwpilib).
- [ATTICUS_TERMINAL](https://github.com/Ozzymcg/ATTICUS_TERMINAL) by Ozzymcg (15800A), used to tune the particle filter and replay its logs.
- [CasADi](https://web.casadi.org/), [IPOPT](https://github.com/coin-or/Ipopt) and [OpEn](https://alphaville.github.io/optimization-engine/) for the solvers.

Released under the MIT license, except where [THIRD_PARTY.md](THIRD_PARTY.md) says otherwise.
