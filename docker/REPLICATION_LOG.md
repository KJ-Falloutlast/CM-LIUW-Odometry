---
venue: IROS
year: 2025
repo: KJ-Falloutlast__CM-LIUW-Odometry
url: https://github.com/KJ-Falloutlast/CM-LIUW-Odometry
commit: f38bc2f
paper: "CM-LIUW-Odometry: Robust and High-Precision LiDAR-Inertial-UWB-Wheel Odometry for Extreme Degradation Coal Mine Tunnels"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/sim_tunnel_bag.py, docker/synthetic_tunnel.yaml, docker/demo.launch, docker/record_odometry.py, docker/evaluate.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: synthetic (120 m box-tunnel bag generated in the container, about 400 MB; 32-ring LiDAR, 200 Hz IMU, 50 Hz wheel, 10 Hz UWB to 4 anchors; the paper's coal-mine bag is only on Baidu Netdisk)
demo: synthetic feature-poor tunnel bag -> cm_liuw_slam in LIO, LIU, LIW and LIUW modes (rosbag play, headless) -> absolute position error against simulated ground truth
run_command: docker build --progress=plain -t osrr/kj-falloutlast__cm-liuw-odometry:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_cmliuw osrr/kj-falloutlast__cm-liuw-odometry:demo
result: partial
result_detail: "Synthetic 120 m degenerate tunnel (UWB for the first 36 m), all 4 modes tracked 856/856 scans at ~4.6 ms/scan; absolute RMSE / final error: LIO 1.61/3.17 m, LIU 11.54/31.03 m, LIW 0.37/0.72 m, LIUW 0.70/1.65 m. LIUW beats LIO, but LIW (wheel only) beats the full LIUW system; the paper's coal-mine bag and total-station points were not available"
fixes: "base image apt source snapshots.ros.org/noetic/final answers 403 for the package index (switched to packages.ros.org with the current ros.key); added ros-noetic-sophus (undeclared, included by eigen_types.h); built Livox-SDK v2.3.0 and cloned the pinned livox_ros_driver submodule commit in the image; headless launch without RViz/PALoc; demo config disables the detached runtime-log thread (data race) and PCD saving"
image_size: 4.21 GB
build_minutes: 4
work_minutes: 55
date: "2026-12-18"
---

## Summary

CM-LIUW-Odometry is a FAST-LIO2-based iterated error-state Kalman filter that adds UWB
range residuals (to known anchors, with Ceres initialisation of the global position),
wheel forward-speed residuals with non-holonomic constraints and lever arm, and a
covariance/observability analysis for degenerate tunnels. The ROS Noetic workspace builds
in Docker after three fixes: an apt source change, a missing Sophus dependency, and the Livox
SDK/driver for the submodule. The authors' only dataset, the coal-mine bag, is hosted on Baidu
Netdisk, which needs an account and client. It was not used. The demo instead generates a
synthetic 120 m feature-poor tunnel bag with all four sensors and ground truth. It runs the
unmodified estimator in four sensor configurations (LIO, LIU, LIW, LIUW) and measures absolute
position error.

All four modes ran to the end of the bag. The full system (LIUW) halved LIO's error (RMSE
0.70 m vs 1.61 m), but the wheel-only variant (LIW, 0.37 m) was better than LIUW, and UWB
without wheel (LIU) diverged after leaving UWB coverage (31 m final error). So the paper's
headline ordering (LIUW best) was not reproduced on this synthetic data. The paper's metrics
(total-station checkpoints in a real coal mine) could not be checked. Result: partial.

## Repository

- Catkin workspace: `src/cm_liuw_odometry` (estimator `cm_liuw_slam`, optional PALoc node
  behind `-DBUILD_PGO=ON`), `src/common_msgs` (UWB messages), `src/livox_ros_driver`
  (submodule, pinned at 3d240d5).
- Main code: `src/laserMapping.cpp` (callbacks, `h_share_model` with GNSS/wheel/UWB/LiDAR
  models, main loop), `src/IMU_Processing.hpp` (wheel and UWB updates applied between IMU
  samples during propagation), `src/uwb_localization/` (Ceres triangulation, anchor map).
- Configs per sensor; `config/geode_alpha_mid360.yaml` is the coal-mine one (its
  `pcd_name` matches the released bag name; `use_wheel`/`use_uwb` true, 4 anchors).
- The README lists a single sequence `cm-liuw-odometry-underground-dataset-2025-01-13-16-10-36-zhefan-continuous-go.bag`
  on Baidu Netdisk (extraction code given); calibration and total-station files are "not yet included".

## Steps

1. Read README, CMakeLists, configs and the estimator. The mode logic in the code is:
   LiDAR update every scan; wheel update (one per scan) if `use_wheel`; UWB update for every
   UWB message while the robot is within `N_distance` x (largest anchor spacing) of its
   UWB-initialised start. The degeneracy matrix `A_p` is only published (`/observability_vector`).
   It does not switch modes in this release.
2. Dataset: Baidu Netdisk only (needs an account and the Baidu client), so it was not used.
   No public LiDAR+IMU+UWB+wheel tunnel sequence was available. Wrote
   `docker/sim_tunnel_bag.py`, which generates:
   - a 4.4 m x 3.6 m box tunnel, 120 m drive at 1.5 m/s with a gentle +-0.4 m weave, 3 s standstill;
   - 32-ring spinning LiDAR (-25..15 deg, 600 columns, 10 Hz, per-point time, 2 cm noise, 40 m range).
     The tunnel walls are featureless, so the LiDAR cannot observe the along-tunnel axis once
     the start wall is out of range;
   - 200 Hz IMU (white noise + constant biases), 50 Hz wheel speed of a wheel frame with
     lever arm (`R^T v + w x t`), 10 Hz `UWB_FullNeighborDatabase` with 5 cm range noise to
     4 anchors, published only while >= 3 anchors are within 38 m (coverage up to x = 35.9 m).
   - `docker/synthetic_tunnel.yaml` is derived from the coal-mine config (same noise,
     `laser_point_cov`, `Q_scale`/`R_scale` = 30, `N_distance` = 2); topics, LiDAR type,
     extrinsics and anchors changed.
3. Dockerfile (`ros:noetic-perception-focal`).
   - Build 1: `apt-get update` failed with
     `E: Failed to fetch http://snapshots.ros.org/noetic/final/.../Packages 403 Forbidden`.
     Switched the ROS source to packages.ros.org.
   - Build 2: `NO_PUBKEY F42ED6FBAB17C654`, because apt did not accept the armored key under
     `signed-by`. Fixed with `gpg --dearmor`.
   - Build 3: `fatal error: sophus/se2.hpp: No such file or directory`, because the README
     does not list Sophus. Added `ros-noetic-sophus`.
   - Build 4: OK, about 4 min with `catkin build -j3 -p1`, `MAKEFLAGS=-j3`, `--cpu-quota=300000`.
     Livox-SDK v2.3.0 was built from source, and `livox_ros_driver` was cloned at the
     submodule commit.
4. Demo (`docker/run_demo.sh`, default CMD, user `liuw`): generates the bag (~36 s), starts
   roscore, and runs `docker/demo.launch` (headless, no RViz/PALoc) once per mode. Each
   run records `/Odometry_ori` and plays the bag at 1x. `docker/evaluate.py` then computes
   absolute errors without alignment, because the estimator's world frame is the anchor
   frame, which is also the ground-truth frame. PASS criterion (fixed before the run): every
   mode tracks the whole bag and LIUW RMSE < LIO RMSE.
5. Runs used `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=98`. The GPU was
   neither needed nor used.

## Result

```
[demo]   LIO: 856 poses, 0 UWB updates, 0 wheel updates, 0 UWB updates gated by distance; average time usage: 4.60981 ms
[demo]   LIU: 856 poses, 278 UWB updates, 0 wheel updates, 0 UWB updates gated by distance; average time usage: 4.6764 ms
[demo]   LIW: 856 poses, 0 UWB updates, 857 wheel updates, 0 UWB updates gated by distance; average time usage: 4.55023 ms
[demo]   LIUW: 856 poses, 278 UWB updates, 857 wheel updates, 0 UWB updates gated by distance; average time usage: 4.75117 ms
[eval] path 120.1 m, UWB coverage up to x = 35.9 m (absolute errors, metres)
[eval] mode   frames     RMSE RMSE_UWB RMSE_after      max    final  final_dx  final_%
[eval] LIO       856    1.607    0.041      1.952    3.169    3.169    -3.169     2.64
[eval] LIU       856   11.537    0.144     14.016   31.029   31.029   -31.028    25.83
[eval] LIW       856    0.372    0.099      0.447    0.717    0.717    -0.421     0.60
[eval] LIUW      856    0.699    0.165      0.841    1.649    1.649    -1.587     1.37
[demo] all modes tracked the whole bag: True; LIUW RMSE < LIO RMSE: True
[demo] RESULT: PASS
```

Error along the run (x/y/z error at t = 30, 50, 80 s):
- LIO: x drifts once the start wall leaves LiDAR range (-0.13, -1.42, -2.64 m).
- LIU: UWB holds the position inside coverage, then x error grows quadratically: -0.32, -5.86, -24.9 m.
  This points to an accelerometer-bias or velocity state corrupted during the UWB phase.
- LIW: -0.01, -0.13, -0.19 m in x, and z slowly drifts to -0.59 m.
- LIUW: -0.12, -0.58, -1.12 m. The +0.11 m y offset comes from the one-shot Ceres UWB
  initialisation and is kept by the LiDAR map.

The paper reports that the full LIUW system beats its LIO/LIW/LIU ablations in the coal
mine. In this synthetic test, LIUW beats LIO and LIU but not LIW.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KJ-Falloutlast__CM-LIUW-Odometry.git
cd KJ-Falloutlast__CM-LIUW-Odometry
docker build --progress=plain -t cm-liuw-odometry .
docker run --rm --cpus=3 -v "$PWD/out:/out" -e DEMO_OUT=/out cm-liuw-odometry   # ~7 min
# only two modes:
docker run --rm -e DEMO_MODES="LIO:false:false LIUW:true:true" cm-liuw-odometry
# the authors' bag (downloaded from Baidu Netdisk to <data>), coal-mine config, headless:
docker run --rm -it -v <data>:/bags cm-liuw-odometry bash
#   source /ws/devel/setup.bash
#   roslaunch /ws/docker/demo.launch config:=/ws/src/cm_liuw_odometry/config/geode_alpha_mid360.yaml &
#   rosbag play /bags/<sequence>.bag
```

(On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`.)

## Limitations / notes

- Synthetic data only. The geometry is an idealised box tunnel with Gaussian sensor noise.
  No dust, multipath, NLOS UWB, wheel slip or scale error. The results say nothing about the
  paper's numbers, which use the coal-mine bag and 15 total-station points that were not
  available. The parameters were not tuned for the synthetic data.
- The adaptive LIU/LIO/LIW mode switching described in the paper is, in this release, a
  distance gate on UWB plus unconditional wheel/LiDAR updates. The covariance/observability
  decomposition is only visualised.
- Code observations:
  - `UWB_Mobile_ESKF::m_least_anchor_num` is never initialised, but it is compared in
    `uwb_cbk`. It worked here (heap memory was zero).
  - `runtime_pos_log_output()` runs in a detached thread that reads vectors the main loop
    appends to. The demo config sets `uwb/is_runtime_output: false`.
  - The README omits Sophus as a dependency.
  - `geode_alpha_mid360.launch` always starts RViz and has no `rviz` argument.
- Initialisation contains fixed `sleep(3)` calls, at node start and at the first UWB update.
  The demo waits accordingly.

## Reviewer note (2026-12-18)
Verified: out1/metrics.csv matches the summary (RMSE LIO 1.6071, LIU 11.5375, LIW 0.3718, LIUW 0.6988 m; 856 frames each). The demo stdout with the `[demo] RESULT: PASS` line was not saved to out1, so only the metrics file supports the numbers. `m_least_anchor_num` is declared at uwb_eskf.h:271 and read at laserMapping.cpp:746, with no assignment anywhere in the tree (grep). Partial stands: synthetic data only, and the PASS criterion (LIUW < LIO) is weaker than the paper's claim; on this synthetic tunnel the wheel-only LIW ablation beats full LIUW, which may reflect the synthetic UWB/wheel models rather than the method.
