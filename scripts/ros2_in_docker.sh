#!/usr/bin/env bash
# Run ros2 on the host by forwarding into robotics-eval (ROS is not on Ubuntu 24.04 host).
set -euo pipefail
export MSYS_NO_PATHCONV=1  # Git Bash on Windows would rewrite /ws
CONTAINER="${ROBOTICS_EVAL_CONTAINER:-robotics-eval}"
docker exec -w /ws "$CONTAINER" bash -lc \
  "source /opt/ros/humble/setup.bash && source install/setup.bash && exec ros2 $(printf '%q ' "$@")"
