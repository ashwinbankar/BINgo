#!/usr/bin/env bash
set -e

source /opt/ros/lyrical/setup.bash
source ~/BINgo/install/setup.bash

PIDS=()
cleanup() {
    echo -e "\nStopping BINgo laptop stack..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[1/4] Starting dashboard (URDF, wheel_odom, RViz)..."
ros2 launch bingo_bringup dashboard.launch.py &
PIDS+=($!)
sleep 2

echo "[2/4] Starting slam_toolbox (LiDAR drift correction)..."
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=$HOME/BINgo/src/bingo_bringup/config/slam_params.yaml \
    use_sim_time:=false &
PIDS+=($!)
sleep 2

echo "[3/4] Starting goto_goal_node (0.92 m/s, kp=4.5, map TF, auto_return=true)..."
ros2 run bingo_control goto_goal_node --ros-args \
    -p max_lin_vel:=0.92 \
    -p max_yaw_vel:=3.0 \
    -p kp_lin:=4.5 \
    -p goal_alpha:=0.85 \
    -p auto_return_home:=true \
    -p return_delay_s:=2.5 \
    -p use_tf_pose:=true \
    -p global_frame:=map &
PIDS+=($!)
sleep 1

echo "[4/4] Starting vision_tracker_node (CUDA + RViz markers)..."
source ~/BINgo/.venv/bin/activate
cd ~/BINgo/src/bingo_vision
python3 bingo_vision/vision_tracker_node.py \
    --cam 2 \
    --device cuda \
    --model weights/best.pt \
    --calib stereo_charuco_calibration_split.npz \
    --world bingo_world_frame_split.npz \
    --robot-start 0,0,-90 \
    --bounds -0.30,0.90,-0.90,0.30 \
    "$@"
