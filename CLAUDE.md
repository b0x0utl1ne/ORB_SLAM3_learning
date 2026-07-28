# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

### Full build (library + examples)
```bash
./build.sh
```
This builds Thirdparty libraries (DBoW2, g2o, Sophus) then ORB-SLAM3 itself. Produces `lib/libORB_SLAM3.so` and executables in `Examples/*/`.

### Build just the ORB-SLAM3 library (after Thirdparty libs exist)
```bash
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j4
```

### Build with ROS nodes

**Original rosbuild package** (kept as backup) at `Examples_old/ROS/ORB_SLAM3/` — uses `manifest.xml` + rosbuild macros, do NOT attempt `catkin build` on it directly.

**Catkin workspace** (active version) at `Examples_old/ROS/`:
```bash
source /opt/ros/noetic/setup.bash
cd Examples_old/ROS
catkin build
```
The catkin package is at `Examples_old/ROS/src/ORB_SLAM3/`. Built nodes (`Mono`, `Stereo`, `RGBD`, `Mono_Inertial`, `Stereo_Inertial`) land in `Examples_old/ROS/devel/lib/ORB_SLAM3/`. Source files fix the relative include path: `#include "System.h"` instead of `#include "../../../include/System.h"` (the original 3-level relative path breaks due to the `src/` nesting in the catkin layout).

Node topics:
| Node | Subscribed topic |
|---|---|
| `Mono` | `/camera/image_raw` |
| `Stereo` | `/camera/left/image_raw`, `/camera/right/image_raw` |
| `RGBD` | `/camera/rgb/image_raw`, `/camera/depth/image` |

### Build third-party libs individually
Each in its own directory under `Thirdparty/`:
```bash
cd Thirdparty/DBoW2 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
cd Thirdparty/g2o && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
cd Thirdparty/Sophus && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
```

### Uncompress vocabulary (required before running)
```bash
cd Vocabulary && tar -xf ORBvoc.txt.tar.gz
```
Note: `build.sh` does this automatically.

## Dependencies

- **OpenCV** ≥ 4.4 (required by CMakeLists.txt; the README says ≥ 3.0 but CMake enforces 4.4)
- **Eigen3** ≥ 3.1.0
- **Pangolin** (visualization)
- **boost-serialization** (for atlas save/load)
- **libcrypto** (OpenSSL)
- **Python 3 + NumPy** (evaluation scripts; `python3` command, `python` not available)
- **librealsense2** (optional — RealSense camera support, NOT installed)
- **ROS Noetic** (installed at `/opt/ros/noetic/`; catkin workspace at `Examples_old/ROS/`)

## Architecture

ORB-SLAM3 is a real-time visual and visual-inertial SLAM library supporting monocular, stereo, and RGB-D cameras with pinhole and fisheye models. Everything lives in the `ORB_SLAM3` namespace.

### Threading Model (4 threads)

The system uses a multi-threaded design where **Tracking runs synchronously in the caller's thread** (main thread) and three other threads run asynchronously:

1. **Tracking** (`src/Tracking.cc`, main thread) — Processes every frame: ORB extraction, pose prediction (motion model or IMU preintegration), map tracking, relocalization, keyframe decisions. `System::TrackMonocular/Stereo/RGBD()` block until the frame is processed. IMU measurements are queued via `GrabImuData()`.

2. **LocalMapping** (`src/LocalMapping.cc`, `mptLocalMapping` thread) — Consumes keyframes from a queue. Runs local bundle adjustment, creates new map points via triangulation of nearby keyframes, culls redundant keyframes and bad map points. For inertial modes, performs IMU initialization (estimates biases, gravity direction, scale).

3. **LoopClosing** (`src/LoopClosing.cc`, `mptLoopClosing` thread) — Detects loops and map merges via BoW place recognition. Computes Sim(3) transformations, corrects the map, and spawns a 4th thread for global bundle adjustment. Uses the "atlas" multi-map system to handle disjoint map sessions.

4. **Viewer** (`src/Viewer.cc`, `mptViewer` thread) — Pangolin-based 3D visualization showing the current frame, tracked keypoints, keyframes, map points, and camera trajectory.

### Key Classes and Data Flow

```
System                          ← User-facing API (Track*, Shutdown, SaveTrajectory*)
├── Tracking                    ← Frame-by-frame odometry (runs in caller thread)
│   ├── ORBextractor            ← ORB feature extraction (modified from OpenCV)
│   ├── ORBmatcher              ← Feature matching (projection, BoW)
│   ├── GeometricCamera         ← Abstract camera model
│   │   ├── Pinhole             ← Standard pinhole projection
│   │   └── KannalaBrandt8      ← Fisheye camera model
│   └── Frame                   ← Per-frame data (features, pose, IMU preintegration)
├── LocalMapping                ← Local map maintenance (own thread)
│   ├── Optimizer               ← g2o optimization wrappers (pose opt, local BA, global BA)
│   └── KeyFrame                ← Selected frames with features, pose, covisibility graph
├── LoopClosing                 ← Loop/map-merge detection and correction (own thread)
├── Atlas                       ← Multi-map container (manages active map + past maps)
│   └── Map                     ← Container for KeyFrames + MapPoints of one session
│       ├── KeyFrame            ← Permanent frame with BoW, pose, covisibility links
│       └── MapPoint            ← 3D point triangulated from ≥2 keyframe observations
├── KeyFrameDatabase            ← BoW index for fast keyframe retrieval
├── Viewer                      ← Pangolin visualization (own thread)
│   ├── FrameDrawer             ← Draws current frame + overlays
│   └── MapDrawer               ← Draws 3D map points, keyframes, graph edges
├── Settings                    ← YAML config parser (camera, ORB, IMU, viewer params)
└── Converter                   ← Type conversion utilities (Eigen ↔ OpenCV ↔ g2o)
```

### Sensor Modes

Defined in `System::eSensor`: `MONOCULAR=0`, `STEREO=1`, `RGBD=2`, `IMU_MONOCULAR=3`, `IMU_STEREO=4`, `IMU_RGBD=5`.

The sensor type is set once at construction and determines initialization strategy (stereo/RGB-D initialize from first frame; monocular needs two-frame initialization + map creation), IMU preintegration flow, and which `Track*()` methods accept IMU data.

### Monocular SLAM Practical Notes

- **Initialization requires translation**: monocular cannot initialize from pure rotation. Move the camera laterally 10–20 cm during startup. Point at a textured scene (bookshelf, cluttered desk) — blank walls and floors cause initialization failure. The Pangolin viewer shows "SLAM MODE" in green when initialized.
- **Scale ambiguity**: monocular SLAM has no absolute scale — all distances are in arbitrary units. A properly calibrated `Camera1.fx` (in pixels) helps but does not fully resolve scale.
- **Tracking loss**: common causes are fast motion, motion blur, textureless scenes, or pure rotation. When lost, slowly move the camera back to a previously mapped area to trigger relocalization.
- **Feature tuning**: for low-texture indoor scenes, increase `ORBextractor.nFeatures` to 1200–1500 and lower `ORBextractor.iniThFAST`/`minThFAST` (e.g. 10/5) to extract more ORB corners.

### Configuration System

YAML files (e.g. `Examples/Monocular-Inertial/EuRoC.yaml`) contain all parameters. The `Settings` class (`include/Settings.h`) parses these into typed accessors. Parameters are grouped into: camera calibration, IMU noise/bias, ORB extraction, viewer display, and RGB-D depth factor.

**Critical: YAML file must include `File.version: "1.0"`** to use the new `Settings` parser (which reads `Camera1.fx`, `Camera1.fy`, etc.). Without this field, the system falls back to the old `Tracking::ParseCamParamFile()` path which reads `Camera.fx`, `Camera.fy`, etc. — a different set of key names that will cause "parameter doesn't exist" errors and abort. All modern YAML configs should include `File.version`.

The `REGISTER_TIMES` macro in `include/Settings.h` (commented out by default) enables per-stage timing instrumentation. The `REGISTER_LOOP` macro (also commented out) enables loop-closing debug output.

### Atlas Multi-Map System

A key ORB-SLAM3 innovation: the Atlas manages multiple `Map` instances. When tracking is lost, the system starts a new map in the Atlas. If loop closing later detects overlap with a previous map, the maps are merged. This enables recovery from tracking loss without losing previously built maps.

### Thirdparty Libraries (bundled)

- **DBoW2** (`Thirdparty/DBoW2/`) — Bag of binary words for place recognition. Produces `libDBoW2.so`.
- **g2o** (`Thirdparty/g2o/`) — Graph optimization framework for bundle adjustment and pose graph optimization. Produces `libg2o.so`.
- **Sophus** (`Thirdparty/Sophus/`) — Lie algebra library providing `SE3f` for rigid-body transforms. Header-only (no separate `.so` needed by ORB-SLAM3, though built as a lib).

### ORB Vocabulary (ORBvoc.txt)

Pre-trained BoW vocabulary for DBoW2 — **read-only**, loaded at startup, never modified. Maps 256-bit ORB descriptors to "visual words" via hierarchical K-means clustering. Used for:
- **Loop closing**: recognize when the camera revisits a previously seen location
- **Relocalization**: recover tracking after loss by matching current frame to historical keyframes
- **Keyframe retrieval**: fast similarity search among keyframes

The vocabulary is scene-agnostic — it classifies ORB feature appearance (corner, edge, blob), not scene content. The same vocabulary works across all environments.

### Example Executables

Each subdirectory under `Examples/` and `Examples_old/` contains standalone executables that link against `libORB_SLAM3.so`. They follow a consistent pattern: load vocabulary, load settings, create `ORB_SLAM3::System`, loop over dataset images calling `Track*()` methods, then save trajectory. `Examples_old/` contains an older API variant of the same examples.

## Running ORB-SLAM3

General pattern:
```
./Examples/<SensorMode>/<executable> Vocabulary/ORBvoc.txt <path_to_settings.yaml> [dataset_path] [optional_args]
```

### Live camera (DroidCam / generic webcam)
```bash
# After build.sh, the mono_droidcam executable is at:
./Examples/Monocular/mono_droidcam Vocabulary/ORBvoc.txt Examples/Monocular/DroidCam.yaml
```
Uses `cv::VideoCapture(0)` to capture from a V4L2 device (including DroidCam virtual camera on `/dev/video*`). Converts frames to grayscale and feeds `SLAM.TrackMonocular()` in real time. Closes cleanly when the Pangolin viewer window is closed. Saves `CameraTrajectory.txt` and `KeyFrameTrajectory.txt` on exit.

### KITTI dataset

KITTI odometry has 11 sequences (00–10). Directory structure:
```
KITTI/dataset/sequences/00/
├── image_0/   ← left grayscale (monocular use this)
├── image_1/   ← right grayscale (stereo only)
├── image_2/   ← left color
├── image_3/   ← right color
├── calib.txt
└── times.txt
```

YAML configs map to sequence groups:
- `KITTI00-02.yaml` → sequences 00, 01, 02
- `KITTI03.yaml` → sequence 03
- `KITTI04-12.yaml` → sequences 04–12

```bash
# Monocular
./Examples/Monocular/mono_kitti Vocabulary/ORBvoc.txt \
    Examples/Monocular/KITTI04-12.yaml /path/to/dataset/sequences/04

# Stereo (recommended — KITTI is stereo by design, recovers true scale)
./Examples/Stereo/stereo_kitti Vocabulary/ORBvoc.txt \
    Examples/Stereo/KITTI04-12.yaml /path/to/dataset/sequences/04
```

KITTI provides ground truth poses (`poses/04.txt`), so evaluation is possible:
```bash
python3 evaluation/evaluate_ate_scale.py /path/to/poses/04.txt CameraTrajectory.txt --verbose
```

### Rosbag replay (ROS Noetic)

The catkin workspace is at `Examples_old/ROS/`. After build, nodes are in `Examples_old/ROS/devel/lib/ORB_SLAM3/`.

**Recording:**
```bash
# Terminal 1: publish webcam frames
rosrun cv_camera cv_camera_node _device_id:=0 _rate:=30 _image_width:=640 _image_height:=480
# Terminal 2: record
rosbag record -O droidcam_test.bag /cv_camera/image_raw
```

**Replay + SLAM:**
```bash
source /opt/ros/noetic/setup.bash
source Examples_old/ROS/devel/setup.bash

# Terminal 1: play bag with topic remap
rosbag play droidcam_test.bag /cv_camera/image_raw:=/camera/image_raw

# Terminal 2: run SLAM
rosrun ORB_SLAM3 Mono Vocabulary/ORBvoc.txt Examples/Monocular/DroidCam.yaml
```

The ROS Mono node subscribes to `/camera/image_raw` (hardcoded in `ros_mono.cc:62`). The `cv_camera` node publishes to `/cv_camera/image_raw`, hence the remap `:=` at playback.

If tracking can't keep up, slow playback: `rosbag play -r 0.5 xxx.bag`.

### Evaluation

Trajectory evaluation scripts are in `evaluation/`:
```bash
python3 evaluation/evaluate_ate_scale.py groundtruth.txt estimated_trajectory.txt --verbose
```
This computes RMSE ATE (Absolute Trajectory Error) with automatic scale alignment for monocular. Use `python3` (the `python` command does not exist on this system; Python 2 is not installed). A ground truth file is needed (e.g. from TUM/EuRoC/KITTI datasets); custom recordings have no ground truth.

## Key Source-Header Pairing Notes

- `G2oTypes.cc` / `G2oTypes.h` — Custom g2o edges (SE3, Sim3, inertial edges) for the optimizer. When modifying optimization residuals or adding new constraints, this is where the g2o edge implementations live.
- `ImuTypes.cc` / `ImuTypes.h` — IMU preintegration types (`Preintegrated`, `Bias`, `Calib`). The IMU preintegration follows the Forster/Mur-Artal on-manifold formulation.
- `ORBmatcher.cc` — Contains all feature matching strategies: projection-based, BoW-based, Sim(3)-guided, and stereo matching. This is the central matching hub; tracking, local mapping, and loop closing all route their matching through methods here.
- `Optimizer.cc` — All bundle adjustment variants: global BA, local BA, pose optimization, Sim(3) optimization, and inertial BA. When debugging optimization convergence, look here.
- `SerializationUtils.h` — Boost serialization helpers for Eigen/Sophus types. Required by the atlas save/load functionality.
