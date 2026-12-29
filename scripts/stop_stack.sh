#!/usr/bin/env bash
# Stop the full sim_cell stack inside Docker (avoids duplicate action servers / bridges).
set -o pipefail
echo "stopping robotics stack ..."
pkill -INT -f 'ros2 launch sim_cell' 2>/dev/null || true
for _ in $(seq 1 10); do
  pgrep -f 'ros2 launch sim_cell' >/dev/null 2>&1 || break
  sleep 1
done
# ros2 launch can leave child nodes behind; clean up what this project starts.
for pat in 'ros2 launch sim_cell' 'ign gazebo' 'ruby.*gazebo' \
  "$(cd "$(dirname "$0")/.." && pwd)/install/" /opt/ros/humble/lib/nav2_ \
  /opt/ros/humble/lib/moveit_ros_move_group /opt/ros/humble/lib/robot_localization \
  /opt/ros/humble/lib/robot_state_publisher /opt/ros/humble/lib/ros_gz_bridge \
  /opt/ros/humble/lib/topic_tools /opt/ros/humble/lib/controller_manager; do
  pkill -9 -f "$pat" 2>/dev/null || true
done
sleep 1
# Killed nodes leave shared-memory files behind that disturb the next start. This removes
# only the ones no running program uses.
[ -x /opt/ros/humble/bin/fastdds ] && timeout 20 /opt/ros/humble/bin/fastdds shm clean >/dev/null 2>&1
echo "stack stop done"
