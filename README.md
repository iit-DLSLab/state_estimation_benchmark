<h1 align="center"> A Proprioceptive-Only Benchmark for Quadruped State Estimation: ATE, RPE, and Runtime Trade-offs Between Filters and Smoothers </h1>
<h3 align="center"> Ylenia Nisticò, João Carlos Virgolino Soares, Joan Solà, Claudio Semini</h3>
<h4 align="center"> Paper available on ArXiv (https://arxiv.org/abs/2605.11674) </h4>

##

This repository provides an offline benchmarking pipeline for quadruped state estimation using CSV datasets (proprioceptive measurements and ground truth). It provides the data and the code to replicate the results presented in the paper. 

The CSV datasets are generated from the [ANYmal GrandTour dataset](https://grand-tour.leggedrobotics.com/dataset). Two sequences are supported, each in its own folder under `data/anymalD_grandtour/`:

| sequence | folder | recording | duration |
|---|---|---|---|
| **CYN-1** (Grindelwald canyon, used in the paper) | `data/anymalD_grandtour/CYN-1` | 2024-11-04-12-55-59 | 520 s |
| **ARC-3** | `data/anymalD_grandtour/ARC-3` | 2024-11-18-13-48-19 | 729 s |

Every step below works on one sequence folder; any other GrandTour sequence can be converted and run the same way.

<img width="4122" height="737" alt="github_benchmark" src="https://github.com/user-attachments/assets/bbe08f4d-3704-4e91-8683-a350daa78ea2" />




## Dependencies
We recommend using conda-forge to ensure C++ and Python dependencies across machines.
Create and activate the environment:
```
conda env create -f environment.yml
conda activate state_est_bench
```

If you prefer to install manually, the full list of dependencies is:

**Build tools**
- [CMake >= 3.22](https://github.com/Kitware/CMake)
- [Ninja](https://github.com/ninja-build/ninja)
- C/C++ compiler (gcc/clang)

**C++ libraries**
- [Eigen](https://gitlab.com/libeigen/eigen)
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio)
- [fmt](https://github.com/fmtlib/fmt)
- [yaml-cpp](https://github.com/jbeder/yaml-cpp)

**Python packages**
- [numpy](https://github.com/numpy/numpy)
- [pandas](https://github.com/pandas-dev/pandas)
- [matplotlib](https://github.com/matplotlib/matplotlib)
- [scipy](https://github.com/scipy/scipy)
- [pyproj](https://github.com/pyproj4/pyproj) + [PROJ](https://github.com/OSGeo/PROJ) (for GNSS georeferencing)
- [contextily](https://github.com/geopandas/contextily) (for map tile backgrounds in plots)
- [evo](https://github.com/MichaelGrupp/evo) (for trajectory metrics)

## Data

### Folder layout
Each sequence has the same structure (inputs on top, results written by the steps below):
```
data/anymalD_grandtour/<SEQ>/          SEQ = CYN-1 or ARC-3
├── sensor_data.csv          proprioceptive measurements (input)
├── groundtruth.csv          ground truth (input)
├── groundtruth_vel.csv      ground truth with the velocity in the estimators' axes (input, Step 7)
├── feet_kinematics.csv      precomputed foot kinematics (Step 2)
├── conversion_info.yaml     source bags, topics, message counts, time ranges
├── muse/  iekf/  invariant_smoother/     estimator outputs (Steps 3-5)
├── tum/                     TUM trajectories (Step 7), gt_navsatfix.csv (GNSS)
└── plots/                   figures (Step 6)
```

### Data format
`sensor_data.csv` is a CSV file containing proprioceptive measurements. Its format is:
```
timestamp, imu_wx, imu_wy, imu_wz, imu_ax, imu_ay, imu_az, js, contacts
```
`groundtruth.csv` is a CSV file containing ground-truth data:
```
timestamp, px, py, pz, qx, qy, qz, qw, vx, vy, vz
```
The joint states (`js`) are a 24-element vector `[q, dq]`, where `q` (positions) and `dq` (velocities) both follow this joint order:
`LF_HAA, LF_HFE, LF_KFE, RF_HAA, RF_HFE, RF_KFE, LH_HAA, LH_HFE, LH_KFE, RH_HAA, RH_HFE, RH_KFE`
For `contacts`, 1 means foot in contact, 0 means foot in swing. The order is:
LF | RF | LH | RH |
---------------------|---------------------|---------------------|---------------------|
0 or 1 | 0 or 1 | 0 or 1 | 0 or 1 |

`groundtruth_vel.csv` is `groundtruth.csv` with the velocity expressed in the estimators' axes,
`(vx, vy, vz) -> (vy, vx, -vz)`; the velocity errors are computed against it (Step 7).

### Getting the data
**CYN-1 (paper results).** Download `sensor_data.csv` and `groundtruth.csv` from this
[link](https://drive.google.com/drive/folders/13FPdESYe10gAHfvmjsgJCjq7s2pjQzI-?usp=sharing) and copy them
into `data/anymalD_grandtour/CYN-1`, or generate them from the rosbags as below.

**Any sequence from the GrandTour rosbags (e.g. ARC-3).** Download from the
[GrandTour dataset](https://grand-tour.leggedrobotics.com/dataset) the bags `*_anymal_imu.bag`,
`*_anymal_state.bag` and `*_cpt7_ie_rt.bag` of the sequence into one folder, then run (ROS 1 bags are
read with the pure-Python `rosbags` package; no ROS installation is needed):
```
python3 data_process/scripts/grandtour_bags_to_csv.py /path/to/ARC-3_bags data/anymalD_grandtour/ARC-3
```
It writes `sensor_data.csv`, `groundtruth.csv`, `groundtruth_vel.csv`, `tum/gt_navsatfix.csv` and
`conversion_info.yaml`, and creates the result folders. The recipe is the one used for CYN-1:
- **timestamps:** bag record time of each message [s];
- **`sensor_data.csv`:** on the IMU timeline (`/anymal/imu`, 400 Hz), with joint positions/velocities and contacts of
  the nearest `/anymal/state_estimator/anymal_state` message within 2 ms (forward-filled); a contact is 1 when the
  foot state is closed or slipping;
- **`groundtruth.csv`:** `/boxi/inertial_explorer/rt/odometry` (200 Hz) as recorded, in the CPT7 frame;
- **`tum/gt_navsatfix.csv`:** `/boxi/inertial_explorer/rt/navsatfix`.

Applied to the CYN-1 bags, the converter reproduces the distributed CYN-1 files (identical except 4 of
208084 `sensor_data.csv` rows, where an IMU sample is exactly halfway between two state messages). The static
transforms (IMU, CPT7 mounting) are identical in CYN-1 and ARC-3, so the frame conventions are the same.

## Running the benchmark on a sequence
All commands below use the sequence folder; set it once:
```
SEQ=CYN-1        # or ARC-3
```

## Step 1 - Dataset sanity check
From the root directory, build and run the dataset inspection tool:
```
cd data_process
mkdir -p build && cd build
cmake ..
make -j$(nproc)

./inspect_dataset ../../data/anymalD_grandtour/$SEQ
```
This verifies:
- CSV parsing
- timestamps
- number of samples

## Step 2 - Precompute Foot Kinematics (Pinocchio)
This step computes, offline, all kinematics required by leg-based estimators:
- Foot positions (base frame)
- Foot Jacobians
- Foot velocities

From `data_process/build`:
```
./precompute_feet_kinematics ../../data/anymalD_grandtour/$SEQ/sensor_data.csv \
    ../../models/anymalD/anymal.urdf ../../data/anymalD_grandtour/$SEQ/feet_kinematics.csv
```
Output: `data/anymalD_grandtour/$SEQ/feet_kinematics.csv`

## Step 3 - Run MUSE
From the root directory, build and run MUSE on the sequence:
```
cd muse
mkdir -p build && cd build
cmake ..
make -j$(nproc)
./main_muse ../../data/anymalD_grandtour/$SEQ
```
<!-- or, since MUSE is a modular state estimator, we provide executables for each single modules. They can be run also separately:
```
./main_attitude
./main_leg_odometry
./main_sensor_fusion
``` -->

Generated output:
- `data/anymalD_grandtour/$SEQ/muse/fused_state.csv`
- `data/anymalD_grandtour/$SEQ/muse/attitude_estimate.csv`
- `data/anymalD_grandtour/$SEQ/muse/leg_odometry.csv`
- `data/anymalD_grandtour/$SEQ/muse/runtime.csv` (per-step runtime, see Step 6)

## Step 4 - Run IEKF
From the root directory, build and run IEKF:
```
cd iekf
mkdir -p build && cd build
cmake ..
make -j$(nproc)
./main_iekf ../../data/anymalD_grandtour/$SEQ
```
Generated output:
- `data/anymalD_grandtour/$SEQ/iekf/fused_state.csv`
- `data/anymalD_grandtour/$SEQ/iekf/runtime.csv` (per-step runtime, see Step 6)

## Step 5 - Run Invariant Smoother
From the root directory, build and run the invariant smoother:
```
cd invariant_smoother
mkdir -p build && cd build
cmake ..
make -j$(nproc)
./main_invariant_smoother ../../data/anymalD_grandtour/$SEQ
```
Generated output:
- `data/anymalD_grandtour/$SEQ/invariant_smoother/fused_state.csv`
- `data/anymalD_grandtour/$SEQ/invariant_smoother/runtime.csv` (per-step runtime, see Step 6)

The window size can be set from the terminal as a second argument: `ws` is the number of IMU propagation
intervals in the sliding window, i.e. the window holds `ws + 1` consecutive samples (without the argument,
`WINDOW_SIZE` of `Estimator_Parameters.hpp` is used). The output is then named after it, e.g. for a sweep:
```
for ws in 1 2 3 4 5; do ./main_invariant_smoother ../../data/anymalD_grandtour/$SEQ $ws; done
```
which writes `invariant_smoother/fused_state_ws1.csv` ... `fused_state_ws5.csv` and the runtimes
`runtime_ws1.csv` ... `runtime_ws5.csv`. A non-integer or a value
below 1 is rejected. Steps 6 and 7 read `fused_state.csv` (the run without the second argument).

The executables take the sequence folder as first argument (without it they fall back to
`data/anymalD_grandtour`, which holds no data); only the smoother takes the optional window size. Run the
estimators one after another, not in parallel: MUSE and the IEKF take seconds, the invariant smoother about
18 min on ARC-3 (291k samples) with the default window, longer with larger windows.

## Step 6 - Plot and compare results
To plot and compare fused trajectories: GT vs MUSE vs IEKF vs Invariant Smoother, from the repository root, run:
```
python3 data_process/scripts/plots.py data/anymalD_grandtour/$SEQ
```
The figures (PDF) are written to `data/anymalD_grandtour/$SEQ/plots/` (`--out <dir>` to change it).
The estimates are brought into the ground-truth frame with the Umeyama alignment (rotation and translation,
no scale, as `evo_ape -a`) of the sequence's TUM trajectories, so run the TUM conversion of Step 7 first.
The alignment depends on the initial heading, i.e. on the sequence; `--paper-alignment` uses the fixed CYN-1
alignment of the paper. The ground-truth velocity is taken from `groundtruth_vel.csv`, which is in the same
world frame as the ground-truth positions (`groundtruth.csv` keeps the raw CPT7 velocity axes).

The runtime figure (`runtime_comparison.pdf`) is a boxplot of the per-step runtime of each estimator update
(box 25-75 %, median, whiskers 1-99 %), read from the `runtime*.csv` files of the sequence: `muse/runtime.csv`,
`iekf/runtime.csv` and, for the smoother, `invariant_smoother/runtime_ws<N>.csv` (one box per window size)
or `runtime.csv`. Each file has one row per step, `t_abs,step_us`, timed with `std::chrono` around the
estimator update only (no file writing). Estimators without a runtime file are skipped. `--paper-runtime`
draws instead the fixed averages of the paper (CYN-1; those MUSE values also included the writing of its
output files).

## Step 7 - Convert trajectories to TUM format and evaluate
First, convert local-frame GT and estimator trajectories to TUM format (`t x y z qx qy qz qw`).
Run from the sequence folder:
```
cd data/anymalD_grandtour/$SEQ
python3 ../../../data_process/scripts/convert_to_tum.py
```

Generated files:
- `data/anymalD_grandtour/$SEQ/tum/groundtruth_traj_tum.csv`
- `data/anymalD_grandtour/$SEQ/tum/muse_traj_tum.csv`
- `data/anymalD_grandtour/$SEQ/tum/iekf_traj_tum.csv`
- `data/anymalD_grandtour/$SEQ/tum/is_traj_tum.csv`

The script `convert_to_tum.py` also prints the `evo` commands that compute ATE and RPE on the estimated
trajectories (run them from the same folder).

Velocity RMSE, from the repository root:
```
python3 data_process/scripts/compute_vel_rmse.py data/anymalD_grandtour/$SEQ
```
The estimated velocities are rotated into the ground-truth frame with the Umeyama alignment of the
sequence's TUM trajectories (as `evo_ape -a`, no scale), so the TUM files must exist. They are compared with
`groundtruth_vel.csv` (`--gt groundtruth.csv` to use the raw CPT7 axes instead). To reproduce the CYN-1 numbers
of the paper with its fixed alignment rotations, add `--paper-rotations`.

Optionally, you can also georeference TUM trajectories to UTM using GNSS with `data/anymalD_grandtour/tum/georef_from_gnss.py`.

From repository root:
```
python3 data/anymalD_grandtour/tum/georef_from_gnss.py \
  --gnss data/anymalD_grandtour/$SEQ/tum/gt_navsatfix.csv \
  --gt data/anymalD_grandtour/$SEQ/tum/groundtruth_traj_tum.csv \
  --traj data/anymalD_grandtour/$SEQ/tum/muse_traj_tum.csv data/anymalD_grandtour/$SEQ/tum/iekf_traj_tum.csv data/anymalD_grandtour/$SEQ/tum/is_traj_tum.csv \
  --out_dir data/anymalD_grandtour/$SEQ/tum/georef_out \
  --fit_seconds 60 \
  --use_gnss_z
```

Outputs are written in `data/anymalD_grandtour/$SEQ/tum/georef_out/` as `gt_georef.tum`
and one `*_georef.tum` per trajectory.

## Online ROS 2 benchmark (Unitree Go2)

The colcon workspace [`ros2_ws/`](ros2_ws) contains an online version of the benchmark for the
Unitree Go2: the same three estimators run on `unitree_go/LowState`, with concurrent
Pinocchio kinematics and foot-force contact detection, exact sample-id
synchronisation, one selected estimator per run, and per-sample runtime logging.
It is monitoring-only (no actuation). Architecture, time-stamp semantics, build,
launch, replay, profiling, tests and the current validation status are described in
[`docs/ROS2_ONLINE.md`](docs/ROS2_ONLINE.md).

<p align="center">
  <img src="docs/media/go2_closed_loop_trials.gif" alt="Closed-loop trials on the Unitree Go2" width="100%"/>
</p>
<p align="center"><em>Closed-loop trials on the Unitree Go2: each estimator (columns) is the only state feedback of the
controller, three trials each (rows). Videos sped up 8x.</em></p>

```
conda activate state_est_bench
cd ros2_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE=$CONDA_PREFIX/bin/python3
source install/setup.bash
ros2 launch seb_online go2_online.launch.py estimator:=muse        # or iekf, invariant_smoother
ros2 launch seb_online go2_bag_replay.launch.py bag:=/path/to/bag estimator:=iekf
```
