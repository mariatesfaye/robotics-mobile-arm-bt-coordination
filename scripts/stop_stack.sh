#!/usr/bin/env bash
# Stop the full sim_cell stack inside Docker (avoids duplicate action servers / bridges).
set -o pipefail
echo "stopping robotics stack ..."
pkill -f 'ros2 launch sim_cell system.launch.py' 2>/dev/null || true
pkill -f 'ign gazebo' 2>/dev/null || true
pkill -f 'ruby.*gazebo' 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 2
# ros2 launch often leaves child nodes alive — kill workspace executables (narrow patterns).
for pkg in sim_cell mobile_bringup mission_bt mission_order_queue arm_bringup part_perception fault_injection; do
  pkill -f "/ws/install/${pkg}/" 2>/dev/null || true
done
pkill -f '/ws/install/robot_localization/' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_' 2>/dev/null || true
pkill -f 'parameter_bridge' 2>/dev/null || true
pkill -f 'ros_gz_bridge' 2>/dev/null || true
for _ in $(seq 1 10); do
  if pgrep -f '/ws/install/sim_cell/' >/dev/null 2>&1; then
    sleep 1
    continue
  fi
  break
done
sleep 1
echo "stack stop done"