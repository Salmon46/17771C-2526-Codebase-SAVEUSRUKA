# Desktop tools

- [`Traj-to-sequence/`](Traj-to-sequence/README.md): generates autonomous routines and attaches actions to them.
- `OpEn-Solver-Gen/`: `main.py` writes the MPC problems in CasADi and turns them into Rust solvers with OpEn. `cross_compile_all.py` builds those for the V5 brain and copies them into `firmware/`. Read `READ_THESE_PROJECT_NOTES.md` first, the linking is fragile.
- `MCL/`: `voxel_generator.py` turns the field model into the distance map used by the particle filter. The `visualize_*.py` scripts plot its logs and sensor offsets.
- `control_tuner/`: plots ADRC and MPC logs.
- `generate_asset_map.py`: embeds everything in `autons/` into the program.
