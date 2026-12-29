#!/usr/bin/env bash
# Start the whole system (inside the container). Takes the same options as the launch file:
#   ./scripts/start_system.sh rviz:=true obstacles:=true
# Now and then the simulator's arm plugin loses a message while starting and the arm stays
# dead. The launch file then stops everything; this script simply starts it again.
set -o pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash
trap 'exit 130' INT
LOG="$(mktemp)"
for attempt in 1 2 3; do
  ./scripts/stop_stack.sh >/dev/null
  ros2 launch sim_cell system.launch.py use_ground_truth:=false "$@" 2>&1 | tee "$LOG"
  grep -q 'arm controllers did not start' "$LOG" || exit 0
  echo "=== start $attempt failed, starting again ==="
done
echo "The system did not start three times. Close other programs and try again."
exit 1
