# BinGo: Autonomous Omnidirectional Projectile Interceptor

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![PlatformIO](https://img.shields.io/badge/Firmware-Teensy_4.1_%7C_micro--ROS-FF7F00?logo=platformio&logoColor=white)](https://platformio.org/)
[![Vision](https://img.shields.io/badge/Vision-YOLOv8_%7C_CUDA_%7C_OpenCV-76B900?logo=nvidia&logoColor=white)](https://ultralytics.com/)
[![Docker](https://img.shields.io/badge/Edge-Raspberry_Pi_4B_%7C_Docker-2496ED?logo=docker&logoColor=white)](https://www.docker.com/)

**BinGo** is an autonomous four-wheel mecanum mobile robot that detects a tossed object in mid-air, predicts its 3D landing coordinate in real time using offboard stereo vision, sprints underneath to catch it, and autonomously returns to home using 2D LiDAR SLAM.

<p align="center">
  <img src="docs/media/hero_catch.gif" alt="BinGo live closed-loop catch with RViz2" width="85%" />
</p>
---

## Key Performance Metrics

| Subsystem | Metric | Measured Result |
| :--- | :--- | :--- |
| **Stereo Vision** | Tracking throughput & latency | **30.0 FPS** (0% dropped), **16 ms** inference (17 ms P95) |
| **Stereo Calibration** | Floor localization accuracy | **1.6 cm** horizontal RMS (1.26 px stereo reprojection) |
| **Ballistic Prediction** | Live landing agreement | **~5 cm** vs. ground-truth impact; **480 ms** live catch |
| **Wheel Odometry** | Straight-line floor accuracy (0.90 m) | **0.05%** error (**0.48 mm**), 0.21° yaw drift |
| **Closed-Loop Control** | 50 Hz FF+PI bench velocity tracking | **-0.6%** linear (0.50 m/s), **-1.9%** yaw (1.00 rad/s) |
| **SLAM & Safety** | Return-to-home repeatability & safety stop | **±2.0 cm** (`slam_toolbox`), **0.35 m** directional LiDAR stop |

---

## System Architecture

BinGo uses a **three-tier split-compute architecture** on `ROS_DOMAIN_ID=0` to decouple GPU-heavy computer vision from deterministic 50 Hz motor control:

<p align="center">
  <img src="docs/media/architecture.png" alt="BinGo Three-Tier Split-Compute Architecture" width="80%" />
</p>

1. **Tier 1 — Remote Workstation (Ubuntu Linux, NVIDIA CUDA, ROS 2 Lyrical):** Runs batched YOLOv8 detection on a dual-iPhone OBS Virtual Camera feed (`2560×720`), stereo triangulation, 6-state Kalman filtering, RK2 ballistic prediction, 2D LiDAR SLAM (`slam_toolbox`), 2D EKF sensor fusion (`robot_localization`), goal tracking (`goto_goal_node`), and a custom Qt6 RViz2 dashboard (`BingoControlPanel`).
2. **Tier 2 — Onboard Edge Computer (Raspberry Pi 4B, Debian Trixie, Docker):** Bridges 5 GHz Wi-Fi ROS 2 traffic to the Teensy over USB serial (`/dev/ttyACM0`, 115200 baud) via a custom Lyrical micro-ROS agent container (`bingo-lyrical-agent:auto`) and hosts the RPLIDAR A1M8 driver container (`bingo-lidar:auto`) on `/dev/ttyUSB0`.
3. **Tier 3 — Real-Time Microcontroller (Teensy 4.1, PlatformIO / micro-ROS):** Runs inverse mecanum kinematics with proportional desaturation, a Stage 1 asymmetric trapezoidal velocity profiler (`56 rad/s²` accel, `84 rad/s²` decel), Stage 2 50 Hz per-wheel FF+PI velocity control, 4× hardware-interrupt quadrature decoding (`979.0 ticks/rev`), 20 kHz sign-magnitude PWM, a 500 ms command watchdog, and an instant `/estop` bypass.

---

## Hardware & Mechanical Design

<p align="center">
  <img src="docs/media/cad_render.png" alt="SolidWorks CAD Render" width="46%" />
  &nbsp;&nbsp;
  <img src="docs/media/assembled_robot.png" alt="Assembled BinGo Robot" width="46%" />
</p>

| Component | Specification | Role |
| :--- | :--- | :--- |
| **Drive Motors (×4)** | Bemonoc TS-25GA370 (12 V, 300 RPM, Hall encoders) | Mecanum drive (979.0 ticks/rev, 0.212 mm/tick) |
| **Wheels & Chassis** | 66 mm mecanum (top-down X-pattern), 177.5 × 254.0 mm | Omnidirectional base (`max_lin_vel = 0.92 m/s`) |
| **Motor Drivers (×2)** | Cytron MDD10A (dual-channel H-bridge) | 20 kHz sign-magnitude PWM @ 11.1 V |
| **Sensors** | RPLIDAR A1M8 (`z = 111.9 mm`), GY-521 MPU-6050 (`z = 85 mm`) | 2D SLAM, directional safety stop, yaw-rate EKF |
| **Power** | Zeee 3S 11.1 V LiPo, inline fuse, 20 A switch, DROK 5 V buck | Isolated high-current motor bus + 5 V Pi rail |
| **Stereo Cameras (×2)** | Tripod-mounted iPhones via LensLink → OBS Virtual Cam | `2560×720` side-by-side stereo feed (`/dev/video2`) |

> **Electrical Note:** All four Hall-effect encoders are powered directly from the Teensy 4.1 regulated **3.3 V** rail and wired straight to digital pins `0–7` (the TXS0108E level shifter in early schematic revisions was removed after isolating MHz phantom-tick oscillation). See [`docs/BINgo-ElectricSchematic-v2.pdf`](docs/BINgo-ElectricSchematic-v2.pdf) for full wiring details.

---

## Perception, Localization, & Control

### Stereo Vision & Ballistic Prediction (`bingo_vision`)

<p align="center">
  <img src="docs/media/arena_setup.png" alt="Stereo Arena Setup" width="45%" />
  &nbsp;&nbsp;
  <img src="docs/media/vision_pipeline.png" alt="Vision Pipeline" width="48%" />
</p>

* **Calibration:** `12×8` ChArUco board (44 mm squares) solves per-camera intrinsics, stereo extrinsics, and floor-frame PnP alignment (`X, Y, H`).
* **Detection & Triangulation:** Batched `640×640` YOLOv8 inference selects the stereo pair minimizing reprojection error (`≤ 15 px`).
* **Kalman Filter & RK2 Predictor:** A 6-state linear Kalman filter with velocity- and reprojection-scaled noise inflation confirms active throws (`≥ 5 pts`, `≥ 2.0 m/s`, `≥ 12 cm`) and integrates gravity via 4 ms RK2 steps to publish the catch point at bin height (`h = 0.14 m`) to `/target_point`.

<p align="center">
  <img src="docs/media/trajectory_3d.png" alt="3D Ball Trajectory" width="48%" />
  &nbsp;&nbsp;
  <img src="docs/media/interception_sequence.png" alt="Closed-Loop Interception Sequence" width="46%" />
</p>

### SLAM Drift Correction & Directional Safety (`bingo_control`)

* **Drift-Free Return to Home:** `slam_toolbox` (`src/bingo_bringup/config/slam_params.yaml`) runs online asynchronous scan-matching tuned for short sprints (`0.10 m` / `0.10 rad` triggers, 50 Hz `map → odom` broadcast). `goto_goal_node` tracks `map → base_link` with automatic fallback to `/wheel_odom`.
* **Non-Trapping LiDAR Safety:** `goto_goal_node` monitors `/scan` rays inside a `±45°` cone aligned with the commanded travel vector `atan2(vy, vx)` and halts motion if an obstacle is within `0.35 m`, while remaining free to move away into open space.

---

## Repository Structure

```text
BINgo/
├── docs/                           # Datasheets, schematics, handbook, and final report
│   ├── media/                      # README images and demo GIFs
│   ├── BINgo-ElectricSchematic-v2.pdf
│   ├── BINgo-Flowchart-v2.pdf
│   └── A1M8.pdf
├── firmware/                       # Teensy 4.1 PlatformIO micro-ROS firmware
│   ├── platformio.ini
│   └── src/main.cpp                # 50 Hz IK, trapezoidal profiler, FF+PI, IMU, encoders
├── pi/                             # Raspberry Pi 4B Docker setup & auto-start scripts
│   ├── Dockerfile                  # Native ROS 2 Lyrical micro-ROS agent
│   ├── Dockerfile.lidar            # sllidar_ros2 patched for ROS 2 Lyrical
│   ├── run_agent.sh                # Auto-restart micro-ROS agent (/dev/ttyACM0)
│   ├── run_lidar.sh                # Auto-restart RPLIDAR A1M8 (/dev/ttyUSB0)
│   └── setup_pi.sh                 # One-shot Pi provisioning script
├── src/
│   ├── bingo_bringup/              # URDF, STL meshes, RViz2 config, Qt6 panel, EKF & SLAM configs
│   ├── bingo_control/              # wheel_odom_node (RK2 FK) & goto_goal_node (50 Hz catch + safety)
│   └── bingo_vision/               # Stereo calibration, CUDA YOLOv8 tracker, vision_tracker_node
└── run_bingo.sh                    # Unified 4-stage workstation launch script
```

---

## Quick Start

### 1. Onboard Raspberry Pi 4B (Docker)

Copy `pi/` to the Raspberry Pi with both the Teensy 4.1 and RPLIDAR A1M8 connected, then build and launch the auto-restarting containers:

```bash
cd ~/bingo-pi
chmod +x setup_pi.sh run_agent.sh run_lidar.sh
./setup_pi.sh
```

### 2. Teensy 4.1 Firmware (PlatformIO)

Connect the Teensy 4.1 to the workstation via USB and flash:

```bash
cd ~/BINgo/firmware
pio run --target upload
```

### 3. Workstation Build & Python Vision Environment

```bash
# Build ROS 2 workspace (ROS 2 Lyrical, ROS_DOMAIN_ID=0)
cd ~/BINgo
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install

# Create ROS 2-compatible Python venv for CUDA YOLOv8 & OpenCV ArUco
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
pip install opencv-contrib-python numpy scipy ultralytics
```

Place your trained YOLOv8 weights at `src/bingo_vision/weights/best.pt` (excluded from git) and ensure OBS Virtual Camera is streaming the side-by-side `2560×720` feed on `/dev/video2`. See `src/bingo_vision/config/RUN_SHEET.md` for the full ChArUco calibration workflow.

### 4. Launch the Full Autonomous Stack

```bash
./run_bingo.sh
```

This orchestrates all four stages with clean `Ctrl+C` teardown:

1. `bingo_bringup/dashboard.launch.py` (URDF/TF, Madgwick IMU filter, `wheel_odom_node`, `ekf_filter_node`, RViz2 + `BingoControlPanel`)
2. `slam_toolbox` (`online_async_launch.py` with `slam_params.yaml`)
3. `bingo_control/goto_goal_node` (`use_tf_pose:=true`, `kp_lin:=4.5`, `max_lin_vel:=0.92`, `enable_lidar_safety:=true`)
4. `bingo_vision/vision_tracker_node.py` (CUDA stereo tracking & `/target_point` publishing)

---

## Key ROS 2 Interfaces

| Topic / Service | Type | Rate | Description |
| :--- | :--- | :--- | :--- |
| `/target_point` | `geometry_msgs/Point` | Event | Predicted catch coordinates `(x, y)` in robot FLU frame |
| `/cmd_vel` | `geometry_msgs/Twist` | 50 Hz | Chassis velocity commands `(vx, vy, wz)` to Teensy |
| `/wheel_ticks` | `std_msgs/Int32MultiArray` | 50 Hz | Calibrated cumulative 4× encoder counts `[FL, FR, RR, RL]` |
| `/imu/data_raw` | `sensor_msgs/Imu` | 50 Hz | Gyro-calibrated 6-DOF IMU stream from GY-521 |
| `/wheel_odom` | `nav_msgs/Odometry` | 50 Hz | Forward mecanum kinematics with RK2 integration |
| `/odometry/filtered` | `nav_msgs/Odometry` | 50 Hz | 2D EKF fusion (`wheel_odom` vx, vy + IMU wz) |
| `/scan` | `sensor_msgs/LaserScan` | ~10 Hz | RPLIDAR A1M8 2D scan for SLAM & directional safety stop |
| `/estop` | `std_msgs/Bool` | Event | Instant firmware hard-stop bypassing velocity profiler |
| `/reset_odom`, `/set_pose` | `Trigger` / `PoseWithCov` | Service | Zeroes raw wheel odometry and EKF state from RViz2 |
| `/start_motor`, `/stop_motor` | `std_srvs/Empty` | Service | On-demand RPLIDAR A1 turret standby control |
