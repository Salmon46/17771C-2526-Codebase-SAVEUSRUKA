# Traj-to-sequence

Trajectory generator for differential-drive robots, written for VEX Robotics Team 17771C. You list where the robot has to be, which way it faces and how long it stops there. The solver finds a fast, smooth path that fits the robot's speed limits, stays clear of the field obstacles and finishes inside the 15 or 60 second period. The Route Annotator then adds the intake and pneumatic actions at each stop and exports the files the robot loads.

![Skills routine](docs/assets/skills_60s.png)

Gray blocks are obstacles and outlines show the robot at each stop. `configs/skills_60s.json` has the same stops as `autons/99-skills` on the robot.

## Run it

```bash
cd Utilities/Traj-to-sequence
pip install -e .
traj-gen list-configs
traj-gen solve configs/skills_60s.json --csv-out skills.csv --plot-out skills.png
route-annotator            # solve a routine or open the CSV, set actions, export
```

`traj-gen solve ... --bundle-out DIR` writes the robot files directly, without actions.

`traj-gen solve ... --meshcat --field-mesh Field-NO-BALLS.glb` plays the route on a 3D model of the field. It needs `pip install -e ".[viz3d]"`.

![Route Annotator with stop 3 open](docs/assets/route_annotator.png)

The slider moves the robot along the route. Yellow states are carried over from earlier stops. `route-annotator --web` runs it in the browser.

## How it works

1. **Starting guess** (`astar.py`). IPOPT only improves the path it is given, so a straight line through a goal usually fails. A* on a 2 inch grid picks a way around first.
2. **Optimization** (`optimizer.py`). The path is cut into nodes, and CasADi and IPOPT solve for position, heading, speed and acceleration at every node plus the duration of each segment. The cost is total time plus a penalty on acceleration. Lower `control_weight_a` and `control_weight_alpha` in the config's `solver` section for faster, harsher routes.
3. **Check** (`verifier.py`). Each segment is driven again with a separate RK45 simulation to see how far it drifts. The rotated robot rectangle is then tested against every obstacle at 50 Hz. `traj-gen solve` returns an error if anything fails.

Two details that matter:

- Headings are unwrapped before solving. Otherwise going from 350° to 10° makes the robot spin 340° the wrong way.
- The time steps use the trapezoidal rule. Euler steps are simpler, but the robot ends up inches away from where the solver thinks it is.

| Routine | Drift, trapezoidal | Drift, Euler |
| :--- | ---: | ---: |
| `skills_60s` | 0.52 in | 10.4 in |
| `match_cross_field_15s` | 0.57 in | 9.2 in |
| `figure_eight_15s` | 0.18 in | 5.8 in |

`traj-gen benchmark` reproduces this table. The drift is from simulation without feedback. It says how well the solver's math holds up, not how accurately the real robot drives.

## Config files

```json
{"x": 32.22, "y": 47.24, "theta_deg": 270, "stop": true, "delay": 2.0, "contact": ["north_long_goal"]}
```

Units are inches and degrees, with heading 0 pointing along +y. `contact` lists obstacles the robot is supposed to touch at that waypoint, such as the goal it scores on. Anything else it touches is an error. `"reverse": true` starts the solver with a backward guess, but it may still pick forward if that is faster. `traj-gen validate` checks a config without solving it.

## Limits

- Obstacles are upright rectangles with sizes entered by hand. Game pieces and other robots are not modeled.
- On the way in and out of a declared contact, only the depth is checked, not the angle.
- There is no wheel slip or motor model, only fixed speed and acceleration limits.
- A solve takes a few seconds, so routines are generated beforehand and not on the robot.

`integrations/path_jerryio/` is an exporter for the path.jerryio editor. It is based on that project's code and is licensed under GPL-3.0, unlike the rest of this folder.
