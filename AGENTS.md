# AGENTS.md

ORB-SLAM3 for fisheye monocular / USB-camera SLAM with a ROS Noetic catkin
wrapper. Build and run inside the Docker container (Ubuntu 20.04 + ROS Noetic);
global memory covers environment defaults (CPU-only builds, `-j4`, C++ style,
absolute paths in ROS configs, `${PROJECT_SOURCE_DIR}` in CMake).

## Layout

- `my_cameras/` holds all user customizations, separated from upstream sources:
  - `src/` — customized ROS nodes (`ros_mono.cc`, `ros_mono_inertial.cc`) and
    `mono_usb_camera.cc`. The catkin build compiles `Mono` / `Mono_Inertial`
    from here via `Examples_old/ROS/src/ORB_SLAM3/CMakeLists.txt`.
  - `config/` — `fisheye/` (`cam1_fisheye.yaml`, `cam1_fisheye_imu.yaml`,
    `cam5_fisheye.yaml`) and `usb/usb_camera.yaml`.
  - `launch/` — one-click scripts `run_mono.sh`, `run_mono_inertial.sh`,
    `run_usb_camera.sh`.
  - `bin/` — `mono_usb_camera` build output.
- Upstream sources stay untouched in place (e.g.
  `Examples_old/ROS/src/ORB_SLAM3/src/`); edits to ROS nodes belong in
  `my_cameras/src/`.

## Build

- Full library + examples: `./build.sh` (also unpacks the vocabulary).
- ROS nodes:
  ```bash
  source /opt/ros/noetic/setup.bash
  cd Examples_old/ROS && catkin build -j4
  ```
  Binaries land in `Examples_old/ROS/devel/lib/ORB_SLAM3/`.
- `Examples_old/ROS/ORB_SLAM3/` is a rosbuild backup — never build it.
- Catkin sources keep `#include "System.h"` (relative-include fix required by
  the `src/` nesting).
- `Examples_old/ROS/logs/` build logs are tracked in git and churned by every
  `catkin build`; restore them with `git restore Examples_old/ROS/logs` when
  worktree noise matters.

## Run

- One-click (recommended), from the repo root:
  ```bash
  ./my_cameras/launch/run_mono.sh            # fisheye mono + rosbag
  ./my_cameras/launch/run_mono_inertial.sh   # needs a bag that has IMU
  ./my_cameras/launch/run_usb_camera.sh        # live USB camera (usb_camera)
  ```
- The Mono node subscribes to `/camera/image_raw` (hardcoded); remap the bag
  topic at playback, e.g. `/camera/cam1/image_raw:=/camera/image_raw`. The new
  bag `cam_odom_scan_2026-08-05-14-23-42.bag` has **no IMU topic**.
- Node names `Mono` / `Mono_Inertial` are fixed in source: run only one
  instance at a time (a second registration shuts the older node down).
- After playback the SLAM process stays alive — Pangolin map and current-frame
  windows remain open — and Ctrl+C ends it.
- Trajectory saving is native and YAML-driven: `System.SaveTrajectory` in the
  config (`1` = write `KeyFrameTrajectory.txt` to the run directory, `0` =
  skip; default `0`). Read by `my_cameras/src/ros_mono.cc`; changing the key
  needs no rebuild.

## Configuration

- YAML configs start with `File.version: "1.0"` and use `Camera1.*` keys;
  fisheye uses `Camera.type: "KannalaBrandt8"` (ROS calls the model
  `equidistant`).
- Keys the library does not know (e.g. `System.SaveTrajectory`) are ignored by
  `Settings` but read by the custom Mono node.
- `cam1_fisheye_imu.yaml` IMU parameters (noise, random walk, `IMU.Frequency`,
  `IMU.T_b_c1`) are placeholders — replace with real calibration before
  inertial runs.

## Gotchas

- `System::SaveTrajectoryTUM` refuses `MONOCULAR` (prints an error), so Mono
  only produces `KeyFrameTrajectory.txt`; the original `Mono_Inertial` node
  saves nothing.
- `src/Tracking.cc` carries a local fisheye tweak (match search radius `th`
  15→25) — core-library change, keep it.
- Monocular initialization needs lateral translation (pure rotation never
  initializes); scale is arbitrary without IMU/stereo.
- Evaluation uses `python3 evaluation/evaluate_ate_scale.py groundtruth.txt
  CameraTrajectory.txt --verbose` (`python` is not installed).
