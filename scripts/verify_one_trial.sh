#!/usr/bin/env bash
# Prove one protocol trial after mission fix (do not run full matrix).
set -euo pipefail
export MSYS_NO_PATHCONV=1  # Git Bash on Windows would rewrite /ws
cd "$(dirname "$0")/.."
./scripts/submit_from_host.sh launch
docker exec -w /ws "${ROBOTICS_EVAL_CONTAINER:-robotics-eval}" bash -lc \
  'source /opt/ros/humble/setup.bash && source install/setup.bash && \
   ros2 launch evaluation_runner protocol.launch.py condition:=nominal mode:=system batch_start:=0 batch_count:=1'
echo "--- last trial row ---"
tail -1 eval_results/trials.csv
