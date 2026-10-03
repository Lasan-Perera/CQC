# Ten joint-space trajectory methods on a simulated Yaskawa GP7

Self-contained ROS 2 / Gazebo workspace reproducing the two experiments in the
AROB 2027 paper. Clone it, build it, run it — nothing outside this repository
is required beyond a stock ROS 2 Jazzy install.

![GP7 with 2F-85 gripper: joint frames in RViz, pick-and-place world in Gazebo](experiments/data/verification/img_model.png)

The measurement platform. Left: the GP7 in RViz with the per-joint pivot axes
drawn — the same frames `raw_fk.py` builds and `phase5a_check.py` validates the
gravity model against. Right: the same arm in Gazebo with the 2F-85 attached
and the box in its resting pose, which is the scene both experiments run in.

Ten joint-space trajectory-generation methods are compared under one fixed
protocol on one simulated Yaskawa Motoman GP7 with a Robotiq 2F-85 gripper:

| # | Method | Family | Jerk | Via-point handling |
|---|--------|--------|------|--------------------|
| 1 | LSPB (trapezoidal) | trapezoidal | impulsive | stitched only |
| 2 | Cubic | polynomial | impulsive at ends | stitched only |
| 3 | Quintic | polynomial | bounded | stitched only |
| 4 | Septic | polynomial | bounded, zero at ends | stitched only |
| 5 | Cycloidal | trigonometric | bounded | stitched only |
| 6 | Modified sine | cam | bounded | stitched only |
| 7 | Modified trapezoid | cam | bounded | stitched only |
| 8 | Double-S | jerk-limited trapezoidal | bounded by `j_max` | stitched only |
| 9 | Clamped cubic B-spline | spline | bounded | non-stopping |
| 10 | LSPB with via-point blends | trapezoidal | impulsive | non-stopping |

TOPP-RA and Ruckig are **not** among the ten. They are used only as
independent cross-checks and as the time-optimal floor.

The normalised shape functions behind the eight point-to-point methods —
`s`, `s'`, `s''` and `s'''` against `τ ∈ [0,1]`, grouped by family:

![Normalised shape functions s, s', s'' and s''' against tau for the eight point-to-point methods, grouped into polynomial, trigonometric/cam, and trapezoidal/jerk-limited families](experiments/data/verification/gen_shapes.png)

(vector original:
**[`gen_shapes.pdf`](experiments/data/verification/gen_shapes.pdf)**.) It is the
visual form of the Jerk column above: cubic holds a nonzero constant `s'''`
that steps at the endpoints, double-S holds a piecewise-constant `s'''` inside
`±j_max`, and trapezoidal has no trace in the `s'''` row at all — its jerk is
impulsive, so there is nothing finite to draw. These are the curves
`shape_functions.py` implements and `phase1_check.py` checks against their
closed-form peaks.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy (`ros-jazzy-desktop`)
- Gazebo Sim 8 with `ros_gz` and `gz_ros2_control`
- Python 3.12

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz \
                 ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
                 ros-jazzy-ros2-controllers ros-jazzy-xacro
pip install -r requirements.txt
```

The physics engine is pinned to `bullet-featherstone` in the launch file. The
2F-85's mimic-joint linkage does not resolve correctly under the default DART
engine, so this is not an optional detail.

## Build

```bash
./build.sh                      # or: colcon build
source install/setup.bash
```

`build.sh` is plain `colcon build` with the system interpreter pinned. If a
conda or pyenv python sits earlier on your `PATH`, ament's
`package_xml_2_cmake` step fails with `No module named 'catkin_pkg'`; the
wrapper avoids that.

**If you use conda, run `conda deactivate` first, in every terminal.** An
activated conda environment puts its own python ahead of the system one, and
`rclpy` is only importable from the system python that ROS 2 was built
against. The symptom is `ModuleNotFoundError: No module named 'rclpy'` from
the run drivers. Check with `python3 -c "import rclpy"` before starting a
batch.

## Layout

```
.
├── build.sh
├── requirements.txt
├── src/
│   ├── gp7_description/        GP7 URDF/xacro, meshes, pick-place world,
│   │                           ros2_control config, gazebo.launch.py
│   └── robotiq_description/    Robotiq 2F-85 gripper description
└── experiments/                the measurement harness (run from here)
    ├── kinematics.py           GP7 D-H forward kinematics + analytic IK
    ├── trajectory.py           baseline LSPB segment generator
    ├── shape_functions.py      normalised s(tau) for the fixed-shape methods
    ├── shape_trajectories.py   timing rule + six-joint profiles
    ├── double_s.py, double_s_trajectory.py
    ├── bspline_trajectory.py, lspb_blend_trajectory.py
    ├── stitched_trajectory.py  forced-stop stitching for the 8 p2p methods
    ├── gp7_links.py, raw_fk.py, gripper_links.py, gripper_fk.py
    ├── gravity_model.py, gravity_model_full.py, tau_dyn.py
    ├── toppra_floor.py         time-optimal floor (TOPP-RA)
    ├── phase*_check.py         verification suite (see below)
    ├── run_all_experiment1.py  Experiment 1 driver
    ├── run_experiment2.sh      Experiment 2 orchestration
    ├── run_one_experiment2.py  Experiment 2 single run
    ├── deterministic_columns.py
    └── data/verification/
        ├── via_point.json      Experiment 2 via-points (generated)
        ├── gen_shapes.pdf      shape functions s..s''' for the 8 p2p methods
        ├── gen_shapes.png      same figure rasterised, for the README
        └── img_model.png       RViz joint frames / Gazebo pick-place scene
```

## Reproducing the results

All commands are run from `experiments/`, with the workspace built and
`install/setup.bash` sourced.

### Deterministic columns — no Gazebo needed

`T`, `% opt.`, `j_max` and `∫j²dt` for all 18 method × experiment
combinations are computed from the generators alone. `deterministic_columns`
is a module, not a script — it exposes one function per experiment, each
returning a list of row dicts:

```bash
python3 -c "
import deterministic_columns as dc
for name, fn in [('Experiment 1', dc.experiment1_table),
                 ('Experiment 2', dc.experiment2_table)]:
    print(f'=== {name} ===')
    for r in fn():
        print(r)
"
```

### Verification suite

Each phase check is self-contained and prints `PASS`/`FAIL` per assertion.
These validate the generators against closed forms, finite differences and
each other before any simulation is run:

```bash
python3 phase1_check.py          # analytic shapes vs closed-form peaks
python3 phase2_check.py          # double-S phase structure and regimes
python3 phase3_check.py          # LSPB via-point blends
python3 phase4_check.py          # stitching, all 8 point-to-point methods
python3 phase5a_check.py         # arm gravity model vs FD potential energy
python3 phase5b_check.py         # full model incl. gripper and payload
python3 phase6a_toppra_check.py  # TOPP-RA time-optimal floor
python3 phase6b_taudyn_check.py  # tau_dyn estimator
```

Independent cross-checks of the LSPB timing against two external libraries:

```bash
python3 crosscheck_toppra.py
python3 crosscheck_ruckig.py
```

### Waypoints

The joint-space endpoints and via-points are derived from the measured Cartesian
poses through `kinematics.py`, not retyped:

```bash
python3 export_trajectory_waypoints.py   # writes lspb.json, data/verification/via_point.json
```

### Experiment 1 — point-to-point, 8 methods

One Gazebo session for the whole batch; no box is involved, so no restart is
needed between runs. Appends one row per run to `results_table4.csv`.

```bash
# terminal 1
ros2 launch gp7_description gazebo.launch.py
# terminal 2, from experiments/
python3 run_all_experiment1.py 30
```

### Experiment 2 — via-point stretch, all 10 methods

Every run drops the box at the platform, so Gazebo is restarted before each
single (method, repeat) pair. The script handles launching and killing Gazebo
itself — do not start Gazebo separately. Appends one row per run to
`results_table5.csv`.

```bash
./run_experiment2.sh 30
```

A run that fails transiently (e.g. `/joint_states` never arrives) is retried
once with a fresh restart, then skipped with a warning and recorded in
`failed_runs.txt`; the batch continues. Partial batches can be resumed:

```bash
METHODS_OVERRIDE="cycloidal modsine modtrap doubles bspline lspbblend" \
  START_REP=10 ./run_experiment2.sh 30
```

### Included result files

`results_table4.csv` (240 rows) and `results_table5.csv` (302 rows) are the
measured data behind the paper's Tables 4 and 5. `results_experiment1.csv` and
`results_experiment2.csv` are from the earlier four-method study and are kept
for reference only. The run drivers **append**, so move or delete the CSVs
first if you want a clean batch.

## Notes and known issues

- **`phase1_check.py` needs numpy ≥ 2.0.** It calls `np.trapezoid`, which was
  added in numpy 2.0. `requirements.txt` pins numpy 1.26.4, the version the
  published results were produced with, so this one check fails with
  `AttributeError: module 'numpy' has no attribute 'trapezoid'` on a
  requirements-pinned install. Every other check passes on 1.26.4. Use
  `np.trapz` or numpy ≥ 2.0 to run it.
- **Gazebo GUI on snap-heavy systems.** If `gz sim gui` dies with
  `symbol lookup error: /snap/core20/.../libpthread.so.0`, snap libraries are
  shadowing the system ones. The server and controllers come up fine; only the
  GUI is affected.
- **`PROTOCOL.md` is referenced in several module docstrings but is not
  included in this repository.** It is the pre-registered measurement protocol
  (fixed limits, metric definitions, phase changelog) from the authors'
  working repository.
- The paths in the launch files are quoted so the workspace can be cloned to a
  directory containing spaces. The two standalone gripper-viewer launches in
  `robotiq_description` are upstream Robotiq code, are not used by either
  experiment, and are not space-safe.

## Provenance

`kinematics.py` and `trajectory.py` are carried over verbatim from the
baseline pick-and-place controller this study builds on, so the trajectory
comparison is measured against the same kinematics that work used.
`robotiq_description` is from <https://github.com/robotiq/ros> (BSD-3-Clause).
`gp7_description` is ported from ROS-Industrial's Motoman GP7 description.

## License

BSD 3-Clause — see [`LICENSE`](LICENSE). Copyright (c) 2026, Lasan Perera.

This covers the original work in this repository, principally `experiments/`
and the workspace build files. The two bundled description packages under
`src/` stay under their own upstream BSD terms, which `LICENSE` records and
which must be retained on redistribution.

If you use this workspace in academic work, please cite the AROB 2027 paper
rather than the repository alone.
