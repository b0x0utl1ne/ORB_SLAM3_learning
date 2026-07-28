# my_cameras — 自定义相机代码（与 ORB-SLAM3 原始代码分离）

本目录集中存放本仓库中与**鱼眼相机（单目 / 单目-惯性）**和**USB 相机（usb_camera）**
相关的自定义文件。ORB-SLAM3 项目原始代码保持原位不变：两个 ROS 节点源码
（`Examples_old/ROS/src/ORB_SLAM3/src/ros_mono.cc`、`ros_mono_inertial.cc`）
已恢复为上游原始版本，编译时改从本目录的 `src/` 读取定制版（见
`Examples_old/ROS/src/ORB_SLAM3/CMakeLists.txt`）。

## 目录结构

```
my_cameras/
├── README.md
├── bin/                       # mono_usb_camera 可执行文件（编译产物）
├── launch/
│   ├── run_mono.sh          # 单目鱼眼 + rosbag 一键启动
│   ├── run_mono_inertial.sh # 单目-惯性鱼眼 + rosbag 一键启动
│   └── run_usb_camera.sh      # USB 相机(usb_camera) 实时一键启动
├── config/
│   ├── fisheye/
│   │   ├── cam1_fisheye.yaml       # 单目鱼眼 (来自 /camera/cam1/camera_info)
│   │   ├── cam1_fisheye_imu.yaml   # 单目-惯性鱼眼 (IMU 参数为占位值)
│   │   └── cam5_fisheye.yaml       # 旧版鱼眼配置 (来自 /camera/cam5/camera_info，参数与 cam1 相同)
│   └── usb/
│       └── usb_camera.yaml           # USB 相机近似标定 (PinHole 640x480)
└── src/
    ├── ros_mono.cc            # 定制版 Mono 节点（System.SaveTrajectory 控制是否保存轨迹）
    ├── ros_mono_inertial.cc   # 原版 Mono_Inertial 节点（未修改，不保存轨迹）
    └── mono_usb_camera.cc       # USB 相机实时 SLAM 程序
```

## 启动方式（在容器内，仓库根目录下执行）

```bash
# 单目鱼眼 + 新 bag
./my_cameras/launch/run_mono.sh

# 单目-惯性（需要带 IMU 的 bag）
BAG_PATH=/path/to/x.bag IMU_TOPIC_BAG=/imu/data ./my_cameras/launch/run_mono_inertial.sh

# USB 相机（需先运行 usb_camera，默认 /dev/video4）
./my_cameras/launch/run_usb_camera.sh
```

> bag 回放结束后 SLAM **保持运行**，Pangolin 地图窗口与当前帧图像窗口
> **不会自动关闭**，可继续查看地图；按 **Ctrl+C** 结束。是否保存轨迹/位姿
> 由配置文件 `System.SaveTrajectory` 决定（`1`=保存到仓库根目录，`0`=不保存）。

## 文件来源说明

| 文件 | 来源 |
|---|---|
| `src/ros_mono.cc` | 原项目 Mono 节点 + 原生 YAML 控制：读取 `System.SaveTrajectory` 决定是否保存轨迹/位姿 |
| `src/ros_mono_inertial.cc` | 原项目节点源码（未修改，不保存轨迹） |
| `src/mono_usb_camera.cc` | 自写（USB 相机实时 SLAM，OpenCV VideoCapture） |
| `config/fisheye/cam1_fisheye.yaml` | 从新 bag `/camera/cam1/camera_info` 提取（KannalaBrandt8，1280x1024） |
| `config/fisheye/cam1_fisheye_imu.yaml` | 相机参数同上 + IMU 占位参数（噪声/外参需按实际标定修改） |
| `config/fisheye/cam5_fisheye.yaml` | 旧鱼眼配置（与 cam1 参数一致） |
| `config/usb/usb_camera.yaml` | 自写（近似标定，建议重新标定） |

## 注意事项

1. 新 bag `cam_odom_scan_2026-08-05-14-23-42.bag` **没有 IMU 话题**，
   单目-惯性模式无法初始化，需使用带 IMU 的 bag 并设置 `IMU_TOPIC_BAG`。
2. `Mono` 节点退出时是否保存 `KeyFrameTrajectory.txt` 由配置文件
   `System.SaveTrajectory` 控制（`1`=保存，`0`=不保存，缺省保存）；
   `Mono_Inertial` 原版不保存轨迹文件。
3. 核心库修改 `src/Tracking.cc`（鱼眼旋转搜索半径 `th` 15→25）属于
   ORB-SLAM3 库本身，无法移出本目录，改动保留在原位。
4. `Examples_old/ROS/ORB_SLAM3/` 是 rosbuild 备份包（不使用、不编译），
   其中的 `ros_mono.cc` 保留了早期加入的 `SaveTrajectoryTUM` 调用（对单目无效）。
5. 修改配置文件中的 `System.SaveTrajectory`（`1`=保存，`0`=不保存）后，
   下次运行即生效，无需重新编译。
