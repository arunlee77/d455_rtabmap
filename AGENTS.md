# AGENTS.md — OpenVINS Workspace (ROS 2 focus)

This workspace builds **OpenVINS** v2.7 (GPLv3): a research platform for visual-inertial
odometry (VIO) built around a filter-based **Multi-State Constraint Kalman Filter (MSCKF)**.
IMU measurements are fused with sparse visual feature tracks in an EKF sliding window, with
optional in-state SLAM landmarks (points and ArUco tags), online sensor calibration, static
and dynamic initialization, and zero-velocity updates.

This document is written for agents modifying the code. **ROS 2 is the primary target here**;
ROS 1 and ROS-free builds exist but are secondary. Section references:

1. Workspace layout
2. Dependency graph
3. ROS 2 quickstart (build / run / inspect / record / evaluate)
4. Build system
5. Package responsibilities
6. End-to-end runtime architecture (block diagrams)
7. State & covariance layout
8. Propagation
9. Per-frame update pipeline
10. Initialization
11. Tracking & feature management
12. Camera models & IMU preintegration
13. Simulation
14. Configuration system
15. ROS 2 interface reference (topics / TF / parameters)
16. Evaluation (`ov_eval`)
17. Conventions & invariants
18. Pitfalls & extension points
19. Key file map

---

## 1. Workspace layout

The workspace root is a colcon workspace; source lives under `src/`.

```
/home/nestai/work/vio
├── src/open_vins/            # git repo (origin rpng/open_vins, branch master)
│   ├── ov_core/              # shared lib: types, tracking, cameras, CPI, sim, utils
│   ├── ov_init/              # inertial initialization (static + dynamic/MLE)
│   ├── ov_msckf/             # the EKF estimator + ROS 2 node + simulator
│   ├── ov_eval/              # offline trajectory/timing evaluation tools
│   ├── ov_data/              # dataset groundtruth / sim trajectories (data only)
│   ├── config/<dataset>/     # per-dataset YAML (estimator + Kalibr chains)
│   ├── docs/                 # Doxygen + m.css documentation (.dox pages)
│   └── Dockerfile_*          # CI images (ROS1 + ROS2)
├── build/  install/  log/    # colcon artifacts (generated; do not edit)
```

All edits go under `src/open_vins`. Never hand-edit `build/`, `install/`, `log/`.

---

## 2. Dependency graph

```
                         ┌──────────────────────────────────────────────┐
                         │                  ov_msckf                     │
                         │  VioManager  (orchestrator, no scheduler)     │
                         │   ├─ State + StateHelper   (EKF/covariance)   │
                         │   ├─ Propagator            (IMU integrate)    │
                         │   ├─ UpdaterMSCKF/SLAM/ZUPT                   │
                         │   ├─ Simulator             (synthetic data)   │
                         │   └─ ROS2Visualizer        (ROS 2 I/O + viz)  │
                         └───────────┬───────────────────────┬──────────┘
                                     │ links                 │ links
                       ┌─────────────▼──────────┐   ┌─────────▼───────────┐
                       │        ov_init         │   │       ov_core       │
                       │ InertialInitializer    │   │ YamlParser, types,  │
                       │ Static + Dynamic(MLE)  │   │ tracking, cameras,  │
                       │ Ceres factors          │   │ CPI, BsplineSE3     │
                       └────────────────────────┘   └─────────────────────┘

   ov_eval  (offline: alignment/labels/metrics/timing)   ov_data (data only)
```

Library targets: `ov_core_lib`, `ov_init_lib`, `ov_msckf_lib`, `ov_eval_lib`. `ov_data`
compiles nothing.

---

## 3. ROS 2 quickstart

All commands assume a ROS 2 distro is installed (Humble/Iron/Jazzy) and you run from the
workspace root `/home/nestai/work/vio`.

### 3.1 Build

```bash
cd /home/nestai/work/vio
source /opt/ros/humble/setup.bash          # match your installed distro
rosdep install --from-paths src --ignore-src -r -y   # first time only
colcon build --symlink-install             # builds ov_core, ov_init, ov_msckf, ov_eval, ov_data
source install/setup.bash
```

Build only the estimator chain (faster iteration):

```bash
colcon build --symlink-install --packages-up-to ov_msckf
```

ROS-free (library-only) build, useful for quick compile checks of core code:

```bash
cd src/open_vins && mkdir -p build && cd build
cmake ../ov_msckf/ -DENABLE_ROS=OFF && make -j"$(nproc)"
```

Key options: `ENABLE_ROS` (ON; OFF = pure library), `ENABLE_ARUCO_TAGS` (ON; needs OpenCV
contrib), `DISABLE_MATPLOTLIB` (OFF; plotting in `ov_eval`). C++14 required. Dependencies:
Eigen3, OpenCV 3/4 (must match `cv_bridge`), Boost (system/filesystem/thread/date_time),
Ceres (`ov_init`).

### 3.2 Simulation (no bag needed)

`run_simulation` drives the synthetic `Simulator` + estimator + ROS 2 visualizer. The recommended
entry point is the ROS 2 launch file, which resolves the config and the `ov_data` trajectory for
you (when `ov_data` is not installed it falls back to the source tree `src/open_vins/ov_data/sim`):

```bash
source install/setup.bash
ros2 launch ov_msckf simulation.launch.py
```

It mirrors the ROS 1 `simulation.launch`: `config`/`config_path`, `verbosity`, `seed`, `fej`,
`feat_rep`, `num_clones`, `num_slam`, `num_pts`, `max_cameras`, `use_stereo`,
`feat_dist_min/max`, `freq_cam/freq_imu`, `dataset`, `sim_traj_path`, `sim_do_perturbation`,
`sim_do_calibration`, `sim_do_calib_imu_intrinsics`, `sim_do_calib_g_sensitivity`,
`dosave_state` + `path_state_est/std/gt`, and `rviz_enable` (toggle RViz2). Example:

```bash
ros2 launch ov_msckf simulation.launch.py \
  seed:=7 sim_do_perturbation:=true num_pts:=250 max_cameras:=2 rviz_enable:=true
```

Pick another baked-in trajectory with `dataset:=<file in ov_data/sim>` (e.g. `udel_gore.txt`) or
an absolute path with `sim_traj_path:=<abs path>`. Equivalent manual invocation (all keys are
plain ROS params; `config_path` is required):

```bash
ros2 run ov_msckf run_simulation --ros-args \
  -p config_path:="$(ros2 pkg prefix ov_msckf)/share/ov_msckf/config/rpng_sim/estimator_config.yaml" \
  -p sim_traj_path:="$(pwd)/src/open_vins/ov_data/sim/tum_corridor1_512_16_okvis.txt" \
  -p sim_seed_measurements:=7 -p sim_do_perturbation:=true \
  -p use_fej:=true -p num_pts:=250 -p max_cameras:=2
```

For deterministic runs `run_simulation` forces `num_opencv_threads = 0` and single-threaded
publish/subscribe internally. The ROS 1 trajectory-recorder nodes (`pose_to_file`) are not built
for ROS 2; use `dosave_state:=true` for total-state files or `ros2 bag record` instead.

### 3.3 Live / bag playback (EuRoC etc.)

```bash
# terminal 1: estimator + RViz2 (config selects the dataset folder)
ros2 launch ov_msckf subscribe.launch.py config:=euroc_mav rviz_enable:=true

# terminal 2: play a rosbag (uses message timestamps; no /clock required)
ros2 bag play /path/to/V1_01_easy.bag
```

Launch arguments (`subscribe.launch.py`): `namespace` (default `ov_msckf`), `ov_enable`,
`rviz_enable`, `config` (default `euroc_mav`), `config_path` (explicit YAML, wins over
`config`), `verbosity`, `use_stereo`, `max_cameras` (1/2/>2), `save_total_state`.

Run the node directly (no launch file) when you need full control of params/remaps:

```bash
ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -r __ns:=/ov_msckf \
  -p config_path:="$(ros2 pkg prefix ov_msckf)/share/ov_msckf/config/euroc_mav/estimator_config.yaml" \
  -p verbosity:=INFO -p use_stereo:=true -p max_cameras:=2
```

Override input topics. **Important:** topics ultimately come from the Kalibr chain YAML
`rostopic` fields. The correct ROS 2 override keys are `<sensor>_rostopic` (see §15.3), e.g.:

```bash
... -p imu0_rostopic:=/my/imu -p cam0_rostopic:=/my/cam0 -p cam1_rostopic:=/my/cam1
```

Use a custom config folder (YAML + its Kalibr chains) with `-p config_path:=/abs/estimator_config.yaml`.

### 3.3.1 Monocular camera (live)

OpenVINS is monocular-capable: `max_cameras: 1`, `use_stereo: false`, and a Kalibr chain with
**only `cam0`**. An **IMU is still required** (initialization is inertial; there is no
vision-only init). `config/mono_camera/` is a ready-to-run template — its calibration values are
**placeholders** and must be replaced with your own Kalibr (mono + IMU) result.

`mono_camera.launch.py` starts a V4L2 mono camera driver + the estimator (+ optional RViz2):

```bash
sudo apt install ros-humble-v4l2-camera   # once; or use your own image driver
source install/setup.bash
ros2 launch ov_msckf mono_camera.launch.py \
  video_device:=/dev/video0 image_width:=848 image_height:=480 \
  pixel_format:=GREY output_encoding:=mono8 \
  camera_topic:=/cam0/image_raw imu_topic:=/imu0 \
  config:=mono_camera rviz_enable:=true
```

- Set `camera_driver_enable:=false` if you already publish images (then only `camera_topic`/
  `imu_topic` matter).
- The launch forwards `cam0_rostopic`/`imu0_rostopic` (which override the chain `rostopic`) and
  forces `max_cameras:=1`, `use_stereo:=false`.
- Any encoding is converted to `MONO8` by the node, so a color camera also works (a true mono
  sensor is preferable). If `pixel_format:=GREY` is rejected, use `YUYV` and keep `mono8` output.
- Calibrate with Kalibr (mono + IMU); replace the placeholders in
  `config/mono_camera/kalibr_imucam_chain.yaml` and `kalibr_imu_chain.yaml`.
- WSL2: attach a USB camera first (e.g. `usbipd-win`), otherwise `/dev/video0` won't appear.

### 3.3.2 RealSense D4xx (live, mono)

Intel RealSense **D435i/D455** provide color + a hardware IMU, so they can drive the monocular
estimator directly (`config/rs_d455` is calibrated for **D455 color @ 848×480**). The **D435 (no
"i") has no IMU** and cannot be used alone. A RealSense IMU is *not* a V4L2 device, so use the
librealsense ROS 2 driver — not `mono_camera.launch.py`.

```bash
sudo apt install ros-humble-realsense2-camera   # once
source install/setup.bash
ros2 launch ov_msckf realsense_mono.launch.py \
  camera_namespace:=d455 camera_stream:=color config:=rs_d455 rviz_enable:=false
```

- Starts `realsense2_camera` (color + gyro/accel united into `/<ns>/imu`) + `run_subscribe_msckf`
  (forced `max_cameras:=1`, `use_stereo:=false`, `cam0_rostopic=/<ns>/color/image_raw`,
  `imu0_rostopic=/<ns>/imu`).
- `driver_enable:=false` if the driver already runs; then set `camera_namespace` (or edit the chain
  `rostopic`) to match your topics.
- `camera_stream:=infra1` uses the IR camera (true mono, `/<ns>/infra1/image_rect_raw`), but
  `rs_d455` is a **color** calibration — recalibrate the IR camera before trusting output.
- `color_profile:=848x480x30` must match the calibration. On a **USB2** link the color sensor does
  not expose 848×480 at all (UVC lists only 424×240/640×480/1280×720/1920×1080); the driver falls
  back to `640x480x15`. Use a USB3 port/cable for 848×480 + `config/rs_d455`, or use
  **`config/rs_d455_640`** which has the D455 factory 640×480 intrinsics.
- **USB2 color-stall workaround**: if color opens but no frames arrive (`Frames didn't arrived
  within 5 seconds`), start the driver with `enable_gyro:=false enable_accel:=false`, confirm color
  streams, then `ros2 param set /d455 enable_accel true` and `enable_gyro true`. If it stalls on
  that, toggle the motion module off/on (`enable_gyro/accel false`, sleep 2, `true`). This is
  librealsense issue #12645.
- The driver publishes under `/<camera_name>/...`. The launch sets `camera_name:=<camera_namespace>`
  with an **empty** namespace, so topics are `/d455/color/image_raw` + `/d455/imu` (matching
  `rs_d455`). Running `rs_launch.py` with only `camera_namespace:=d455` yields `/d455/camera/...`.
- V4L2 split fallback (no librealsense color): on a D455, `/dev/video2`=depth, `/dev/video4`=IR,
  **`/dev/video6`=color (YUYV)**. Run `v4l2_camera` on `video6` for `cam0` and the realsense driver
  with `enable_color:=false` for `imu0`; give OpenVINS `cam0_rostopic`/`imu0_rostopic`. `v4l2_camera`
  converts the kernel timestamp to ROS system time, same domain as the IMU with
  `global_time_enabled:=true` (default).
- **IMU needs librealsense udev rules.** Without them the D455 motion module is root-only and the
  driver logs `... scan_elements/in_anglvel_x_en ... Permission denied` / `Hid device is busy!`
  then reconnects in a loop. Once:
  `sudo curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules | sudo tee /etc/udev/rules.d/99-realsense-libusb.rules`,
  `sudo udevadm control --reload-rules && sudo udevadm trigger`, `sudo usermod -aG plugdev "$USER"`
  (re-login), then replug the camera.
- `unite_imu_method:=2` (linear interpolation; `integer`). Some realsense-ros versions expect the
  string `linear_interpolation` — check `ros2 launch realsense2_camera rs_launch.py --show-args`.
  The "re-enable gyro/accel stream" warning on param update is benign.
- The pointcloud filter param is `pointcloud.enable` (not `pointcloud`); irrelevant here since
  `enable_depth:=false`.
- Hold the camera still ~2 s to initialize, then move it.

### 3.4 Inspect, record, TF

```bash
ros2 node list
ros2 param list /ov_msckf/run_subscribe_msckf
ros2 topic list
ros2 topic hz /ov_msckf/poseimu
ros2 topic echo /ov_msckf/odomimu --once
ros2 run tf2_ros tf2_echo global imu
ros2 bag record -o run1 /ov_msckf/poseimu /ov_msckf/odomimu \
                       /ov_msckf/points_msckf /ov_msckf/points_slam /ov_msckf/trackhist
```

### 3.5 Evaluate (offline)

```bash
# single run: <align_mode> <gt.txt> <est.txt>   (align: posyaw | se3 | sim3 | none | ...single)
ros2 run ov_eval error_singlerun posyaw gt.txt est.txt
ros2 run ov_eval plot_trajectories posyaw gt.txt est.txt
ros2 run ov_eval format_converter /path/to/folder_with_csv/   # EuRoC/Kalibr CSV -> txt
# simulated full-state error plots:  <est> <std> <gt>
ros2 run ov_eval error_simulation state_estimate.txt state_deviation.txt state_groundtruth.txt
```

Trajectory file format is `time(s) px py pz qx qy qz qw`. EuRoC/Kalibr CSV is
`timestamp(ns) tx ty tz qw qx qy qz` (convert with `format_converter`).

### 3.6 Simulation regression tools

```bash
ros2 run ov_msckf test_sim_meas      # measurement/simulation sanity
ros2 run ov_msckf test_sim_repeat    # determinism/repeatability
```

There is **no conventional unit-test suite**; verification is via the simulator + `ov_eval`.

### 3.7 Style / copyright (run before finishing changes)

```bash
cd src/open_vins
./run_format.sh       # clang-format -style=file, ColumnLimit 140 (LLVM-based)
./run_copyright.sh    # normalize GPL headers (skips cpi/, CLI11, matplotlibcpp)
```

---

## 4. Build system

- Each package supports ROS 2 (ament), ROS 1 (catkin), and ROS-free via
  `cmake/ROS1.cmake` / `cmake/ROS2.cmake`. The top-level `CMakeLists.txt` picks ROS 1 > ROS 2 >
  no-ROS (`ROS_AVAILABLE` = 1 / 2 / 0).
- ROS 2 package deps (`ov_msckf`): `rclcpp, tf2_ros, tf2_geometry_msgs, std_msgs,
  geometry_msgs, sensor_msgs, nav_msgs, cv_bridge, image_transport, ov_core, ov_init`.
- `ov_msckf` ROS 2 targets: `ov_msckf_lib` (shared), `run_subscribe_msckf`, `run_simulation`,
  `test_sim_meas`, `test_sim_repeat`. Adds `src/ros/ROS2Visualizer.cpp` +
  `ROSVisualizerHelper.cpp`; ROS 1 adds `ROS1Visualizer.cpp` instead.
- `ov_init` ROS 2 targets: `ov_init_lib`, `test_simulation`, `test_dynamic_init`,
  `test_dynamic_mle`.
- `ov_eval` ROS 2 targets: `ov_eval_lib`, plus executables `format_converter`,
  `error_comparison`, `error_dataset`, `error_singlerun`, `error_simulation`,
  `timing_comparison`, `timing_flamegraph`, `timing_histogram`, `timing_percentages`,
  `plot_trajectories`. ROS-only tools `pose_to_file` / `live_align_trajectory` are **not built
  for ROS 2** (see the `TODO` block in `ov_eval/cmake/ROS2.cmake`).
- Install layout: config is installed to `share/ov_msckf/config/`, launch to
  `share/ov_msckf/launch/`. Executables land in `lib/<pkg>/` (use `ros2 run`).

---

## 5. Package responsibilities

| Package | Responsibility | Main target |
|---|---|---|
| `ov_core` | `ov_type` state types (JPL quats, poses, IMU, landmarks), feature tracking (KLT/ORB/ArUco/SIM), camera models, CPI preintegration, SE(3) B-spline sim, YAML/logging utils | `ov_core_lib` |
| `ov_init` | Stationary and batch/dynamic inertial initialization + Ceres MLE | `ov_init_lib` |
| `ov_msckf` | EKF state/covariance, propagation, MSCKF/SLAM/ZUPT updates, ROS 2 node, simulator | `ov_msckf_lib` |
| `ov_eval` | ATE/RPE/NEES, Umeyama alignment, plotting, timing analysis | tools only |
| `ov_data` | Groundtruth + sim trajectories, no code | — |

---

## 6. End-to-end runtime architecture

### 6.1 Top-level data flow

```
                         ┌──────────────────────── VioManager ────────────────────────┐
 IMU msg ──► feed_measurement_imu ─► Propagator.propagate  ─► State (q,p,v,bg,ba) + P │
                                    ├─► InertialInitializer (while !initialized)       │
                                    └─► UpdaterZeroVelocity (if enabled)               │
                                                                                        │
 Image msgs ─► feed_measurement_camera ─► TrackKLT/Descriptor/Aruco/SIM ─► FeatureDB   │
                                    ├─► InertialInitializer (while !initialized)       │
                                    └─► do_feature_propagate_update                     │
                                           ├─ propagate_and_clone(t_cam)               │
                                           ├─ UpdaterMSCKF.update                      │
                                           ├─ UpdaterSLAM.update + delayed_init        │
                                           ├─ marginalize_old_clone                    │
                                           └─ clean FeatureDB                          │
                         └────────────────────────────────────────────────────────────┘
```

`VioManager` (`ov_msckf/src/core/VioManager.{h,cpp}`, helpers in `VioManagerHelper.cpp`) owns
all subsystems and is driven exclusively by `feed_measurement_*` calls. The core library has
no internal scheduler/thread; threading lives in the ROS visualizer and the init path.

### 6.2 ROS 2 node (`run_subscribe_msckf`) threading

```
 /imu0 ─► callback_inertial
            ├─ feed_measurement_imu()           # propagate state every IMU sample
            ├─ visualize_odometry(imu_t)        # fast_state_propagate -> odomimu + TF
            └─ if !thread_update_running:
                 spawn update thread (camera_queue_mtx)
                   wait until we have 1 of each required camera stream
                   while camera_queue.front.ts < imu_t_on_camera_clock:
                       feed_measurement_camera(msg)   # full EKF update
                       visualize()                    # poseimu/pathimu/points_*/trackhist
                       camera_queue.pop_front()
                 (join if !use_multi_threading_subs, else detach)

 /cam0/image_raw ─► callback_monocular(ts, cam0) ─┐
 /cam1/image_raw ─►                              ├─► downrate to track_frequency,
   (stereo) ─► callback_stereo(ts, cam0, cam1) ──┘   build CameraData, push sorted camera_queue
```

Key points:
- Images are **queued**, not processed in the image callback. The IMU callback drives updates.
- A frame is processed only once an IMU sample newer than the frame exists (camera→IMU offset
  applied), so propagation always brackets the image.
- `use_multi_threading_subs` (true for the live node) lets the update run detached; for
  simulation it is forced false for determinism.
- Visualization is synchronous with each update by default; image publishing can run on a
  separate 20 Hz thread when `use_multi_threading_pubs` is true.

### 6.3 Initialization threading

Initialization runs in a background thread from `VioManager::try_to_initialize`, guarded by
`thread_init_running` / `thread_init_success` atomics and the `camera_queue_init` mutex. On
success the filter sets initial covariance, drops pre-init features, replays queued camera
timestamps through propagation, and resets ZUPT state.

---

## 7. State & covariance layout

The filter state is an ordered set of typed variables plus one covariance matrix. **Order is
part of the ABI of the EKF** and must stay contiguous for `EKFPropagation`.

```
 index:  0 ─────────────────────────────────────────────────────────────────────────────►
 ┌────────┬──────────────────┬────────────┬────────────────────┬──────────────────┬──────────┬─────────┐
 │  IMU   │  IMU intrinsics  │ dt_cam_imu │  cam extrinsics    │  cam intrinsics  │ clones[] │ SLAM/N  │
 │ 15 DOF │  0 | 15 | 24     │   0 | 1    │  per cam (PoseJPL) │  per cam (Vec8)  │ 6 DOF ea │ Landm.  │
 └────────┴──────────────────┴────────────┴────────────────────┴──────────────────┴──────────┴─────────┘
    q,p,v,bg,ba     Tw/Ta/Tg...   timeoffset   R_ItoC,p_CinI        fu fv cu cv d1..d4
```

- IMU state: orientation (JPL), position, velocity, gyro bias, accel bias (15 DOF).
- IMU intrinsics sit **immediately after** the IMU state because they evolve during propagation
  (`imu_intrinsic_size()` = 0/15/24 depending on calibration flags).
- `_timestamp` is in the **camera** clock; IMU-clock time = `_timestamp + _calib_dt_CAMtoIMU`.
- Clones are `PoseJPL` keyed by camera timestamp, marginalized oldest-first
  (default `max_clones = 11`).
- SLAM landmarks are `ov_type::Landmark` keyed by feature id; ArUco tags share the map with
  IDs `tag_id + n*max_tag_id`.
- `_Cov` / `_variables` are private to `State`; `StateHelper` is the only intended mutator.
- FEJ is on by default (`do_fej = true`) and strongly affects SLAM consistency.

EKF primitives (`ov_msckf/src/state/StateHelper.cpp`): `EKFPropagation` (requires contiguous
ordering), `EKFUpdate`, `augment_clone`, `marginalize_old_clone`, `marginalize_slam`,
`marginalize`, `initialize`/`initialize_invertible` (Givens + chi-squared delayed init),
`get_marginal_covariance`, `set_initial_covariance`.

---

## 8. Propagation (`ov_msckf/src/state/Propagator`)

```
propagate_and_clone(state, t_cam)
  ├─ reject t <= current (fatal)
  ├─ select/interpolate IMU readings covering the interval
  ├─ mean predict  ── DISCRETE | RK4 (default) | ANALYTICAL
  ├─ build F (state transition) and G (noise Jacobian)
  ├─ apply IMU intrinsics: Dw, Da, Tg, R_IMUtoGYRO, R_IMUtoACC
  ├─ StateHelper::EKFPropagation(order_NEW, order_OLD, Phi=F, Q=G Qc Gᵀ)
  └─ StateHelper::augment_clone(t_cam)   # append PoseJPL, extend covariance
```

- `fast_state_propagate` returns a high-rate pose/covariance without a full covariance update
  (used by `visualize_odometry` for `odomimu`/TF).
- Noise from `NoiseManager` (`sigma_w, sigma_a, sigma_wb, sigma_ab`).
- Propagating to the same or an earlier timestamp is treated as fatal.

---

## 9. Per-frame update pipeline (`do_feature_propagate_update`)

```
(1) propagate_and_clone(t_cam)
(2) wait until >= min(max_clones, 5) clones exist
(3) classify features:
      lost      = features with no newer measurements
      marginal  = features whose anchor clone is leaving the window
      long-track= candidates to promote into state as SLAM landmarks
(4) UpdaterSLAM: update existing SLAM landmarks (+ ArUco)
(5) UpdaterMSCKF: update(lost + marginal)
      └─ triangulate -> per-feature Jacobian H -> nullspace projection -> EKFUpdate
      └─ capped at max_msckf_in_update
(6) UpdaterSLAM::delayed_init(new SLAM features), in chunks of max_slam_in_update
(7) clean FeatureDatabase; change SLAM anchor clones before they are marginalized
(8) StateHelper::marginalize_old_clone()  # drop oldest pose
```

- MSCKF features are **not** state variables; they are projected out and deleted after use.
- Long tracks become SLAM landmarks when capacity (`max_slam`, minus ArUco) and
  `dt_slam_delay` allow.
- SLAM anchors must be re-anchored **before** their anchor clone is marginalized.
- Update chunking (`max_msckf_in_update`, `max_slam_in_update`) bounds per-update cost.

Updaters (`ov_msckf/src/update/`):
- `UpdaterHelper` — triangulation, feature→state Jacobians, representation handling.
- `UpdaterMSCKF` — nullspace MSCKF update.
- `UpdaterSLAM` — delayed init + in-state landmark updates, SLAM/ArUco options.
- `UpdaterZeroVelocity` — stationary detection (velocity/disparity/IMU history); applies a
  zero-velocity update before the normal pipeline and shares IMU-history cleanup with the
  propagator.

Feature representations (`ov_type::LandmarkRepresentation`): `GLOBAL_3D`,
`GLOBAL_FULL_INVERSE_DEPTH`, `ANCHORED_3D`, `ANCHORED_FULL_INVERSE_DEPTH`,
`ANCHORED_MSCKF_INVERSE_DEPTH`, `ANCHORED_INVERSE_DEPTH_SINGLE`.

---

## 10. Initialization (`ov_init`)

```
InertialInitializer
  ├─ StaticInitializer   : stationary window -> roll/pitch + biases, wait for "jerk"
  └─ DynamicInitializer  : (init_dyn_use=true)
        1. CpiV1 preintegration over a window of poses
        2. linear system on velocities with |g| constraint
           (InitializerHelper::compute_dongsi_coeff)
        3. Ceres batch MLE refinement of pose/vel/bias/gravity/calib
           factors: Factor_ImuCPIv1, Factor_ImageReprojCalib,
                    Factor_GenericPrior, State_JPLQuatLocal
```

- `wait_for_jerk` is true when ZUPT is disabled; otherwise static init may start immediately.
- `init_dyn_mle_*` controls the Ceres refinement (iterations/time/threads); MLE calibration
  optimization is off by default.
- `initialize_with_gt(...)` lets the simulator start from groundtruth.

---

## 11. Tracking & feature management (`ov_core/src/track`, `src/feat`)

```
CameraData(images,masks,timestamp,sensor_ids)
   └─ TrackBase subclass (per-camera CamBase models, atomic currid)
        ├─ TrackKLT        : grid FAST + pyramidal KLT (5 lvl, 15x15), HIST/CLAHE, mono/stereo/binocular
        ├─ TrackDescriptor : ORB + kNN(2)+Lowe ratio+symmetry+fundamental RANSAC
        ├─ TrackAruco      : DICT_6X6_1000, 4 corners, id = tag_id + n*max_tag_id
        └─ TrackSIM        : inject simulator (id, uv) directly
   └─ FeatureDatabase (mutex-protected map<featid, shared_ptr<Feature>>)
        ├─ Feature.uvs       : raw distorted pixels per camera
        ├─ Feature.uvs_norm  : undistorted normalized coords
        ├─ timestamps, anchor_cam_id, anchor_clone_timestamp
        └─ p_FinA / p_FinG   : triangulated anchor/global position
   └─ FeatureInitializer: linear 3D or 1D triangulation + inverse-depth GN/LM refine
        (validated by min/max distance, baseline, condition number)
```

Concurrency: `FeatureDatabase` has its own mutex; `TrackBase::currid` is atomic so normal
feature IDs never collide with ArUco/SIM IDs. A `shared_ptr<Feature>` returned from the DB is
**not safe to mutate** unless removed from the DB or cloned first. The same camera must never
be fed concurrently.

---

## 12. Camera models & IMU preintegration (`ov_core/src/cam`, `src/cpi`)

- `CamBase` (header-only) with `CamRadtan` (Brown–Conrady) and `CamEqui` (fisheye/equidistant);
  provides `distort`/`undistort`, projection, and analytic Jacobians.
- `CpiV1`: piecewise-constant measurement assumption (used by `Factor_ImuCPIv1`).
- `CpiV2`: piecewise-constant local acceleration; carries a 21×21 gravity/orientation-augmented
  covariance marginalized to 15×15 `P_meas`.
- Both expose means (`alpha_tau`, `beta_tau`, `q_k2tau`), bias Jacobians, and `P_meas`; usage is
  `setLinearizationPoints()` → `feed_IMU()` per interval → read results.

---

## 13. Simulation

```
BsplineSE3 (ov_core)  ── continuous SE(3) trajectory: pose/velocity/acceleration
        │
Simulator (ov_msckf)  ── samples IMU (freq, noise) + camera features projected via CamBase
        │
run_simulation        ── loop: feed IMU -> visualize_odometry; buffer one camera frame so
                         IMU brackets it -> feed_measurement_simulation -> visualize
```

- `run_simulation` forces OpenCV threading off and single-threaded pub/sub for repeatability.
- Seed control: `sim_seed_state_init`, `sim_seed_measurements`, `sim_seed_preturb`,
  `sim_do_perturbation`; feature depth range: `sim_min_feature_gen_dist`,
  `sim_max_feature_gen_dist`; rates: `sim_freq_cam`, `sim_freq_imu`; trajectory:
  `sim_traj_path`.
- `feed_measurement_simulation` swaps in `TrackSIM` and rebuilds initializer/ZUPT against the
  new feature DB.

---

## 14. Configuration system

### 14.1 Files (`src/open_vins/config/<dataset>/`)

- `estimator_config.yaml` — flat `%YAML:1.0` estimator settings: `verbosity`, `use_fej`,
  `integration` (discrete/rk4/analytical), `use_stereo`, `max_cameras`, calibration toggles,
  `max_clones`, `max_slam*`, `max_msckf_in_update`, `dt_slam_delay`, `gravity_mag`,
  `feat_rep_*`, ZUPT and init settings, tracker params, and (for `rpng_sim`) `sim_*` params.
- `kalibr_imucam_chain.yaml` — per camera: `T_imu_cam` (R_CtoI + p_CinI), `cam_overlaps`,
  `camera_model`, `distortion_model`, `intrinsics`, `distortion_coeffs`, `resolution`,
  `rostopic`.
- `kalibr_imu_chain.yaml` — `imu0.T_i_b`, noise densities/random walks, `rostopic`,
  `time_offset`, `update_rate`, `model` (`kalibr`/`calibrated`/`rpng`), and intrinsic matrices
  `Tw`, `R_IMUtoGYRO`, `Ta`, `R_IMUtoACC`, `Tg`.
- `config/mono_camera/` — monocular+IMU **template** (`max_cameras: 1`, `use_stereo: false`, chain
  with only `cam0`). Calibration values are placeholders; replace with a Kalibr mono+IMU result.

### 14.2 Parsing (`ov_core/src/utils/opencv_yaml_parse.h`)

- `parse_config(name, val)` — flat estimator keys; **ROS param of the same name wins**, else
  YAML root.
- `parse_external(file_key, sensor, name, val)` — opens the file referenced by `file_key`
  (e.g. `relative_config_imu`), reads under `sensor` (`imu0`, `cam0`); **ROS override key is
  `<sensor>_<name>`** (e.g. `imu0_rostopic`, `cam0_distortion`).
- `Eigen::Matrix4d` parsing auto-flips `T_cam_imu` ↔ `T_imu_cam` via `Inv_se3`.
- `VioManagerOptions::print_and_load` loads estimator → tracker → noise → **state options last**
  (state options depend on camera count + calibration flags).
- Any `estimator_config.yaml` key can therefore be overridden at runtime with a ROS 2 parameter
  of the same name (`-p use_fej:=false`, `-p max_clones:=15`, ...).

---

## 15. ROS 2 interface reference

Node names: `run_subscribe_msckf` (live) and `run_simulation` (sim). The launch file places the
live node under namespace `ov_msckf`; relative names below assume that namespace.

### 15.1 Subscribed topics (defaults; from Kalibr `rostopic`)

| Topic | Type | Notes |
|---|---|---|
| `/imu0` | `sensor_msgs/msg/Imu` | Override with `-p imu0_rostopic:=...` |
| `/cam0/image_raw` | `sensor_msgs/msg/Image` | Override with `-p cam0_rostopic:=...` |
| `/cam1/image_raw` | `sensor_msgs/msg/Image` | Stereo/binary; override with `-p cam1_rostopic:=...` |

Stereo uses `message_filters` approximate-time sync; mono/binocular use per-camera subscribers.

### 15.2 Published topics (relative names → `/ov_msckf/<name>`)

| Topic | Type | Content |
|---|---|---|
| `poseimu` | `PoseWithCovarianceStamped` | IMU pose + 6×6 covariance |
| `odomimu` | `Odometry` | Fast-propagated pose + velocity (high rate) |
| `pathimu` | `nav_msgs/Path` | Estimated trajectory (downsampled) |
| `points_msckf` | `PointCloud2` | Current MSCKF feature positions |
| `points_slam` | `PointCloud2` | Current SLAM landmarks |
| `points_aruco` | `PointCloud2` | Current ArUco landmarks |
| `points_sim` | `PointCloud2` | Simulator map (sim only) |
| `trackhist` | `sensor_msgs/Image` | Track-history visualization image |
| `posegt` / `pathgt` | `PoseStamped` / `Path` | Groundtruth (if provided / sim) |
| `loop_pose` | `Odometry` | Current pose for loop-closure consumers |
| `loop_feats` | `sensor_msgs/PointCloud` | Active track info for loop closure |
| `loop_extrinsic` | `Odometry` | First-camera extrinsic for loop closure |
| `loop_intrinsics` | `CameraInfo` | First-camera intrinsics for loop closure |
| `loop_depth` / `loop_depth_colored` | `sensor_msgs/Image` | Map depth images |

### 15.3 TF frames

- `global` → `imu` (toggle `publish_global_to_imu_tf`, default true).
- `imu` → `cam<i>` for each camera (toggle `publish_calibration_tf`, default true).
- JPL→Hamilton conversion happens here: a `GtoI` JPL quaternion has the same `xyzw` as an
  `ItoG` Hamilton quaternion.

### 15.4 Parameters (ROS 2)

| Parameter | Type | Default / source | Effect |
|---|---|---|---|
| `config_path` | string | required (launch sets it) | Path to `estimator_config.yaml` |
| `verbosity` | string | YAML `verbosity` | ALL/DEBUG/INFO/WARNING/ERROR/SILENT |
| `use_stereo`, `max_cameras` | bool,int | YAML (launch passes) | Tracking configuration |
| `save_total_state` | bool | `false` | Also write est/std/gt state files |
| `filepath_est/std/gt` | string | `/tmp/ov_*` | Total-state output paths |
| `path_gt` | string | none | EuRoC/ASL GT file for live RMSE/NEES |
| `publish_global_to_imu_tf` | bool | `true` | Publish `global`→`imu` TF |
| `publish_calibration_tf` | bool | `true` | Publish `imu`→`cam<i>` TF |
| `imu0_rostopic` / `cam{i}_rostopic` | string | YAML `rostopic` | Override input topics (wins over YAML) |
| any estimator key | same type | YAML | e.g. `use_fej`, `max_clones`, `num_pts`, ... |

Also simulation-only params: `sim_traj_path`, `sim_seed_*`, `sim_do_perturbation`,
`sim_freq_cam`, `sim_freq_imu`, `sim_min_feature_gen_dist`, `sim_max_feature_gen_dist`.

Notes:
- `topic_imu` / `topic_camera{i}` are declared as fallbacks, but `parse_external` then overrides
  them from the Kalibr YAML or `<sensor>_rostopic`; prefer `<sensor>_rostopic` for remapping.
- ROS params always beat YAML values for the same key.

---

## 16. Evaluation (`ov_eval`)

- `AlignTrajectory` / `AlignUtils` — timestamp association (0.02 s) then Umeyama alignment.
  Align modes: `posyaw` (default in scripts), `posyawsingle`, `se3`, `se3single`, `sim3`,
  `none`. Follows rpg_trajectory_evaluation (Zhang & Scaramuzza, IROS 2018).
- `ResultTrajectory` — single-run ATE (pos/ori), RPE (trans/rot), NEES.
- `ResultSimulation` — full-state (and calibration) error plots via matplotlib.
- `Loader` — `load_data` (txt), `load_data_csv` (EuRoC/Kalibr), timing loaders.
- Tools: `error_comparison` (gt folder vs algorithm folders), `error_dataset`
  (one GT vs many algorithms), `error_singlerun`, `error_simulation`, `plot_trajectories`,
  `format_converter`, `timing_{comparison,percentages,histogram,flamegraph}`.
- ROS 1 only (not built for ROS 2): `pose_to_file`, `live_align_trajectory`, `Recorder`.

---

## 17. Conventions & invariants

- Quaternions are **JPL**, stored `[x, y, z, w]` (scalar last), 3-DOF left-multiplicative error
  state. Opposite of typical ROS/Hamilton — convert at boundaries.
- Frame-tagged naming: `R_GtoI`, `p_IinG`, `q_ItoC`, `p_FinA`. Estimator members prefixed `_`.
- Units: seconds, meters, rad/s, m/s². Image masks use `>127` to mark pixels to ignore.
- IMU state must stay first; IMU intrinsics must stay adjacent to it; keep variables
  contiguous for `EKFPropagation`.
- Never mutate `State::_Cov` / `State::_variables` outside `StateHelper`.
- Clones are keyed by camera timestamp and marginalized oldest-first; a minimum of 5 clones is
  required before the first feature update.
- Re-anchor SLAM landmarks before their anchor clone is marginalized.
- Propagating to the same/earlier timestamp is fatal; out-of-order camera frames are ignored.

---

## 18. Pitfalls & extension points

Pitfalls:
- FEJ is on by default; changing state ordering or covariance blocks can silently break
  consistency. Prefer the existing `StateHelper` paths.
- Topic remaps via `topic_imu` can be ignored because the Kalibr YAML/`*_rostopic` override
  wins — use `<sensor>_rostopic`.
- `run_simulation` intentionally disables multithreading; do not assume parallel tracking there.
- ZUPT short-circuits the normal update and must clean both propagator and ZUPT IMU histories.
- Shared `Feature` pointers are not concurrency-safe without removal/cloning.
- `ov_eval` ROS-only tools are not available in a ROS 2 build.

Extension points:
- New state variable → add to `State` and `StateHelper` covariance bookkeeping.
- New integration method → `StateOptions` + `Propagator` dispatch.
- New feature representation → `UpdaterHelper` + `LandmarkRepresentation`.
- New camera model → derive from `CamBase`, wire into `VioManagerOptions`.
- New updater → implement and call from `do_feature_propagate_update`.
- New output → `ROSVisualizerHelper` + `ROS2Visualizer`.
- New config key → parse in the appropriate `print_and_load_*` (state options last).

---

## 19. Key file map (relative to `src/open_vins`)

```
ov_core/src/cam/            CamBase.h, CamRadtan.h, CamEqui.h
ov_core/src/track/          TrackBase/KLT/Descriptor/Aruco/SIM, Grider_FAST.h, Grider_GRID.h
ov_core/src/feat/           Feature.h, FeatureDatabase.h/.cpp, FeatureInitializer.*
ov_core/src/types/          Type.h, Vec.h, JPLQuat.h, PoseJPL.h, IMU.h, Landmark.h,
                            LandmarkRepresentation.h
ov_core/src/cpi/            CpiBase.h, CpiV1.cpp, CpiV2.cpp
ov_core/src/sim/            BsplineSE3.h/.cpp
ov_core/src/utils/          opencv_yaml_parse.h, quat_ops.h, print.h, colors.h,
                            sensor_data.h, dataset_reader.h
ov_init/src/init/           InertialInitializer.*, InertialInitializerOptions.h
ov_init/src/static/         StaticInitializer.*
ov_init/src/dynamic/        DynamicInitializer.*
ov_init/src/ceres/          Factor_ImuCPIv1, Factor_ImageReprojCalib,
                            Factor_GenericPrior, State_JPLQuatLocal
ov_msckf/src/core/          VioManager.*, VioManagerHelper.cpp, VioManagerOptions.h
ov_msckf/src/state/         State.*, StateHelper.*, Propagator.*, StateOptions.h
ov_msckf/src/update/        UpdaterHelper/MSCKF/SLAM/ZeroVelocity.*, UpdaterOptions.h
ov_msckf/src/ros/           ROS2Visualizer.*, ROS1Visualizer.*, ROSVisualizerHelper.*
ov_msckf/src/sim/           Simulator.*
ov_msckf/src/               run_subscribe_msckf.cpp, run_simulation.cpp, test_sim_*.cpp
ov_msckf/launch/            subscribe.launch.py, simulation.launch.py, mono_camera.launch.py,
                            realsense_mono.launch.py (ROS2), *.launch (ROS1), display_ros2.rviz
ov_msckf/cmake/             ROS1.cmake, ROS2.cmake
ov_eval/src/                error_*, plot_trajectories, format_converter, timing_*
ov_eval/src/alignment/      AlignTrajectory.*, AlignUtils.*
ov_eval/src/calc/           ResultTrajectory.*, ResultSimulation.*
ov_eval/src/utils/          Loader.*, Recorder.h, Statistics.h
config/<dataset>/           estimator_config.yaml, kalibr_imucam_chain.yaml,
                            kalibr_imu_chain.yaml
config/rs_d455/             D455 color @ 848×480 (USB3)
config/rs_d455_640/         D455 color @ 640×480 (factory intrinsics, USB2)
docs/                       *.dox (getting started, propagation, FEJ, update, eval, ...)
.github/workflows/          build.yml (ROS-free), build_ros1.yml, build_ros2.yml
```

## Development
  # Conditions
    * Never run colcon build or other build commands. Provide the commands only to execute.
  # Phase1
    * Create a laucnh file for ros2 to run a sample as explained in https://docs.openvins.com/gs-tutorial.html
  # Phase2
    * Investigate How can i connect a monochrome camera and use open_vins?
  # Phase3
    * Delete open_vins from the workspace 
    * set up an RTAB-Map launch/config for the D455.
  # Phase4 (done — static/handheld VIO validated on laptop)
    * `src/open_vins` retained (HEAD `81017a5`, local changes only as they occur); OpenVINS provides VIO odom for D455 + RTAB-Map.
    * D455 OpenVINS launch: `src/open_vins/ov_msckf/launch/d455.launch.py` (runs `run_subscribe_msckf`, `config:=rs_d455`, optional `imu_filter_madgwick`, publishes `/mavros/odometry` + `/mavros/pose`).
    * D455 RTAB-Map/VIO package: `src/d455_rtabmap/` (`launch/d455_vio.launch.py` full stack, `launch/d455_rtabmap.launch.py` RTAB-Map-only, `config/d455_rtabmap.ini`, `rviz/d455_simple.rviz`).
    * `d455_vio.launch.py` wires RealSense driver (`/d455/*`) + optional IMU filter + `ov_msckf` odom (`/mavros/odometry`) into RTAB-Map (`visual_odometry:=false` when `ov_enable:=true`).
    * Findings / fixes that made VIO work (laptop, D455 FW 5.12.15.50, realsense-ros 4.59.2, USB3):
      - `UpdaterZeroVelocity.{h,cpp}` reverted to upstream (`git checkout 6948812 -- ...`); the custom ZUPT
        edits (pos-correction hack, extra vel update, mandatory disparity) are preserved in commit `81017a5`.
      - ZUPT must be ON for a static mono camera (`try_zupt:=true`). Without it: jerk-only init, IMU dead
        reckoning, metres of drift. Check the log for `zero_velocity_update: 1` and `[ZUPT]: accepted`.
      - Config in use: `config/rs_d455_factory/` — factory intrinsics from `/d455/color/camera_info`
        (5-coef plumb_bob refit to 4-coef radtan), `T_cam_imu` from
        `tf2_echo d455_color_optical_frame d455_imu_optical_frame`, **`timeshift_cam_imu: -0.0087`**
        (estimated online with `calib_cam_timeoffset:=true`, converged to −8.7 ms).
      - With `timeshift 0.0` almost all features failed the MSCKF/SLAM chi2 gate (0 feats/frame) → drift.
        Diagnostic: raise `up_msckf_chi2_multipler`/`up_slam_chi2_multipler` in YAML (startup-only; a
        runtime `ros2 param set` has no effect). Final gate value to keep: 1 if feature counts hold, else 3.
      - Launch args added: `calib_cam_timeoffset` (default false) in `d455_vio.launch.py` and
        `ov_msckf/launch/d455.launch.py`; `d455.launch.py` `try_zupt` default changed to true.
      - Result: returns within ~1–14 cm of start after 1–4 m handheld paths. Accel bias settles ~0.1 m/s²
        per axis (D455 IMU not calibrated; consider `rs-imu-calibration`).
  # Phase5 (current) — PX4 + MAVROS integration
    * Goal: feed OpenVINS VIO to PX4 EKF2 via MAVROS; camera will be mounted **downward** on the drone.
      Status: plan only. Bridge node / mount TF / MAVROS include below are **to be created** in
      `src/d455_rtabmap/` (follow the Conditions: provide build commands, do not run them).
    * Key facts (why a bridge is needed):
      - `/mavros/odometry` (current remap target) is **not a MAVROS input**. MAVROS inputs:
        `/mavros/odometry/out` (`nav_msgs/Odometry` → MAVLink `ODOMETRY`, odometry plugin, preferred) or
        `/mavros/vision_pose/pose_cov` (pose only → `VISION_POSITION_ESTIMATE`). `/mavros/odometry/in`
        is MAVROS's *output* of the FCU estimate.
      - `odomimu` = pose of the **IMU** (`d455_imu_optical_frame`: x right, y down, z out of lens) in
        `global` (gravity-aligned z-up, arbitrary yaw), twist = `v_IinI` in the IMU frame, at IMU rate
        (200–400 Hz). MAVROS needs `base_link` (FLU) pose/twist in a z-up odom frame at 30–50 Hz.
      - OpenVINS config is **mount-independent** (calibration is internal to the D455). Only the static
        TF `base_link → d455_link` changes with mounting:
        forward = identity rotation; **downward (camera top toward nose) = pitch +π/2**; plus the D455
        offset from the CG (`mount_xyz`, metres, FLU). Verify: `ros2 run tf2_ros tf2_echo base_link d455_imu_optical_frame`.
      - Bridge math: `T_odom_base = T_global_imu · T_imu_base`; `v_base = R_base_imu·v_imu − ω×r` (lever arm).
    * Step A — Inspect the existing PX4 + MAVROS setup (record results here before changing anything):
      ```bash
      # A1. MAVROS installed / version
      ros2 pkg list | grep -E "^mavros"; ros2 pkg xml mavros | grep "<version>"
      ls /opt/ros/$ROS_DISTRO/share/mavros/launch/          # px4.launch, node.launch, *_config.yaml
      # A2. Existing launch / config used for the drone (fcu_url, gcs_url, tgt_system, plugin lists)
      cat /opt/ros/$ROS_DISTRO/share/mavros/launch/px4.launch
      cat /opt/ros/$ROS_DISTRO/share/mavros/launch/px4_config.yaml | grep -nA6 -E "odometry:|vision_pose:|local_position:|frame_id|timesync"
      cat /opt/ros/$ROS_DISTRO/share/mavros/launch/px4_pluginlists.yaml
      # A3. Connect (adjust port/baud) and check link health
      ros2 launch mavros px4.launch fcu_url:=/dev/ttyACM0:57600     # USB; or serial:///dev/ttyTHS1:921600
      ros2 topic echo /mavros/state --once                          # connected: true
      ros2 topic hz /mavros/imu/data                                 # FCU stream rate
      ros2 topic echo /mavros/timesync_status --once                 # RTT / offset sane
      # A4. Which plugins are loaded (need odometry or vision_pose) and their frame params
      ros2 node list | grep mavros
      ros2 topic list | grep -E "odometry|vision_pose|local_position"
      ros2 param list /mavros/odometry ; ros2 param dump /mavros/odometry   # odom_parent_id_des / odom_child_id_des (names vary by release)
      # A5. PX4 side (QGC Parameters, or via MAVROS)
      ros2 param get /mavros/param EKF2_EV_CTRL        # also: EKF2_HGT_REF EKF2_GPS_CTRL EKF2_MAG_TYPE
                                                       # EKF2_EV_DELAY EKF2_EV_NOISE_MD EKF2_EV_POS_X/Y/Z
                                                       # MAV_1_CONFIG MAV_1_MODE SER_TEL2_BAUD UXRCE_DDS_CFG
      ```
      Check: PX4 version (QGC → About, or nsh `ver all`; ≥1.14 uses `EKF2_EV_CTRL`, older uses
      `EKF2_AID_MASK`); MAVLink companion port is not also used by `uxrce_dds_client` (PX4 ≥1.14 default on
      TELEM2); `MAV_x_MODE` = Onboard; baud ≥ 921600 for serial.
    * Step B — Introduce VIO (props OFF throughout):
      1. Mount TF: add launch args `mount:=forward|down`, `mount_xyz:="x y z"` to `d455_vio.launch.py`,
         publishing static `base_link → d455_link` (down = pitch +π/2). Remove the `global→d455` /
         `d455→d455_link` static TFs.
      2. Bridge node `ov_px4_bridge` (Python, installed via `d455_rtabmap` CMake `install(PROGRAMS ...)`):
         sub `/ov_msckf/odomimu`; TF lookup `base_link → d455_imu_optical_frame` once; apply mount +
         lever arm; rename frames to `odom`/`base_link`; throttle to 30 Hz (param `rate`); publish
         `/mavros/odometry/out` and TF `odom → base_link`; optional `/mavros/vision_pose/pose_cov`.
      3. Remove the `/ov_msckf/odomimu → /mavros/odometry` and `poseimu → /mavros/pose` remaps.
      4. RTAB-Map: `frame_id:=base_link`, `odom_frame_id:=odom`, `odom_topic` = bridge output,
         `publish_tf_odom:=false`. PX4 gets the smooth OpenVINS odom only, not the map pose (loop-closure
         jumps upset EKF2).
      5. MAVROS: optional include (`mavros_enable`, `fcu_url`); set odometry plugin target frames to
         `odom` / `base_link` (verify param names from A4).
      6. OpenVINS for flight: `zupt_only_at_beginning: true` (hovering gives <1 px disparity and the
         disparity override would clamp velocity); keep `try_zupt:=true` for ground init.
      7. PX4 (≥1.14, indoor): `EKF2_EV_CTRL=15` (or 7 if magnetometer yaw is kept), `EKF2_HGT_REF=3`
         (Vision) or baro, `EKF2_GPS_CTRL=0`, `EKF2_MAG_TYPE=None` when vision yaw is fused,
         `EKF2_EV_DELAY≈30` ms (tune from logs), `EKF2_EV_NOISE_MD=1` with `EKF2_EVP_NOISE≈0.05`,
         `EKF2_EVV_NOISE≈0.1`, `EKF2_EVA_NOISE≈0.05`; `EKF2_EV_POS_X/Y/Z=0` if the bridge outputs the CG pose.
         Reboot FCU after changes.
      Build (provide only): `colcon build --symlink-install --packages-select d455_rtabmap ov_msckf`.
    * Step C — Verify, in order (record results here):
      1. Bench, forward mount: `tf2_echo base_link d455_imu_optical_frame` matches the mount;
         `ros2 topic hz /mavros/odometry/out` ≈ 30 Hz; level camera → roll/pitch ≈ 0.
      2. MAVLink reaches PX4: QGC MAVLink Inspector shows `ODOMETRY`; uORB `vehicle_visual_odometry`
         updates (nsh `listener vehicle_visual_odometry`).
      3. EKF2 fuses: `/mavros/local_position/pose` follows hand motion (same direction, ~same scale);
         `estimator_status` / log shows no EV innovation rejections; tilt the frame → QGC attitude and
         vision attitude agree.
      4. Downward mount: change only `mount:=down`, repeat 1–3; hold level → roll/pitch ≈ 0, nose-down
         pitch reported as nose-down.
      5. Flight: initialize still on the ground, Position mode, tethered/low first; textured floor,
         soft-mounted camera (vibration), expect better tracking above ~0.5 m. Consider a downward
         rangefinder (`EKF2_RNG_CTRL`) for height.

## D455 VIO (run)
All commands run on the target machine from `~/work/vio` after `source install/setup.bash`.
Validated config: `CFG=$HOME/work/vio/src/open_vins/config/rs_d455_factory/estimator_config.yaml`.

### Build (provide only — do not run from the agent)
```bash
cd ~/work/vio
find src/d455_rtabmap src/open_vins/ov_msckf/launch -name __pycache__ -exec rm -rf {} +
colcon build --symlink-install --packages-select ov_msckf d455_rtabmap
source install/setup.bash
CFG=$HOME/work/vio/src/open_vins/config/rs_d455_factory/estimator_config.yaml
```

### VIO (validated, Phase4) — hold the camera still ~3 s at start
```bash
# OpenVINS only (driver + OpenVINS), DEBUG log for analysis
ros2 launch d455_rtabmap d455_vio.launch.py ov_enable:=true rtabmap_enable:=false try_zupt:=true \
  config_path:=$CFG verbosity:=DEBUG 2>&1 | tee ov_run.log
# Same via the ov_msckf launch
ros2 launch ov_msckf d455.launch.py config_path:=$CFG try_zupt:=true rviz_enable:=true

# Full stack: OpenVINS odom + RTAB-Map + RViz
ros2 launch d455_rtabmap d455_vio.launch.py ov_enable:=true rtabmap_enable:=true try_zupt:=true \
  config_path:=$CFG rviz_enable:=true
# Headless (add delete_db:=true to reset the RTAB-Map database)
ros2 launch d455_rtabmap d455_vio.launch.py ov_enable:=true rtabmap_enable:=true try_zupt:=true \
  config_path:=$CFG rviz_enable:=false > /tmp/d455_vio.log 2>&1

# RTAB-Map only (its own visual odometry, no OpenVINS)
ros2 launch d455_rtabmap d455_rtabmap.launch.py frame_id:=d455 use_imu:=true \
  imu_filter_enable:=true rviz_enable:=true
```
Note: OpenVINS odom is currently remapped to `/mavros/odometry` (RTAB-Map consumes it). This is
**not** a MAVROS input — PX4 receives nothing until the Phase5 bridge exists.

### Recalibrate the camera–IMU time offset (after FW/driver/resolution change)
```bash
ros2 launch d455_rtabmap d455_vio.launch.py ov_enable:=true rtabmap_enable:=false try_zupt:=true \
  calib_cam_timeoffset:=true config_path:=$CFG verbosity:=DEBUG 2>&1 | tee ov_dt.log
# move slowly with rotation 20–30 s, then:
grep "camera-imu timeoffset" ov_dt.log | tail -5     # write the settled value to
                                                    # rs_d455_factory/kalibr_imucam_chain.yaml timeshift_cam_imu
```

### Log checks (run against any `ov_*.log`)
```bash
L=ov_run.log; s(){ sed 's/\x1b\[[0-9;]*m//g' $L; }
s | grep -m1 zero_velocity_update                        # must be 1
s | grep -m1 calib_camimu_dt                             # -0.0087
s | grep chi2_multipler | sort | uniq -c                 # gate values actually loaded
echo "ZUPT acc $(s|grep -c 'ZUPT.*accepted') rej $(s|grep -c 'ZUPT.*reject')"
s | grep -o "MSCKF update ([0-9]* feats)" | sort | uniq -c | sort -rn | head
s | grep -o "SLAM update ([0-9]* feats)"  | grep -o "[0-9]*" | awk '{t+=$1;n++} END{print "SLAM mean",t/n}'
s | grep p_IinG | tail -1; s | grep "bg = " | tail -1    # end position (back near 0?) and biases
```

### Runtime checks
```bash
ros2 node list
ros2 param get /ov_msckf/run_subscribe_msckf try_zupt     # True
ros2 topic hz /d455/color/image_raw ; ros2 topic hz /d455/imu
ros2 topic hz /mavros/odometry                            # OpenVINS odom (current remap)
ros2 run tf2_ros tf2_echo d455_color_optical_frame d455_imu_optical_frame   # source of T_cam_imu
```

### PX4 + MAVROS (Phase5)
```bash
# Step A — inspect existing MAVROS/PX4 (see Phase5 for the full checklist)
ros2 launch mavros px4.launch fcu_url:=/dev/ttyACM0:57600       # or serial:///dev/ttyTHS1:921600
ros2 topic echo /mavros/state --once                             # connected: true
ros2 topic echo /mavros/timesync_status --once
ros2 topic list | grep -E "odometry|vision_pose|local_position"
ros2 param dump /mavros/odometry
ros2 param get /mavros/param EKF2_EV_CTRL

# Step B/C — PLANNED, after the bridge/mount args are created (args/names may change on implementation)
ros2 launch d455_rtabmap d455_vio.launch.py ov_enable:=true rtabmap_enable:=true try_zupt:=true \
  config_path:=$CFG mount:=forward mount_xyz:="0.10 0.0 0.0" \
  mavros_enable:=true fcu_url:=/dev/ttyACM0:57600
ros2 run tf2_ros tf2_echo base_link d455_imu_optical_frame       # matches the mount
ros2 topic hz /mavros/odometry/out                               # ~30 Hz to PX4
ros2 topic echo /mavros/local_position/pose                      # follows hand motion (EKF2 fusing)
# downward mount: same command with mount:=down
```
