#!/usr/bin/env bash
# Durable submission steps: logs under eval_results/ so work survives IDE disconnects.
# Run from host: docker compose run --rm dev bash -lc './scripts/resume_eval.sh [step]'
# Steps: smoke | prove | e2e | matrix | all (default: print status)
set -o pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
mkdir -p eval_results/e2e

source /opt/ros/humble/setup.bash
source install/setup.bash

STEP="${1:-status}"

launch_if_needed() {
  if [[ "${FORCE_LAUNCH:-0}" != "1" ]] && ros2 service list 2>/dev/null | grep -q '/mission/submit_order$'; then
    echo "system already up (submit_order present); FORCE_LAUNCH=1 to restart"
    return 0
  fi
  if [[ "${FORCE_LAUNCH:-0}" == "1" ]]; then
    echo "FORCE_LAUNCH=1: stopping previous stack ..."
  fi
  echo "starting headless system.launch.py ..."
  local log=eval_results/launch_headless.log pid
  for attempt in 1 2 3; do
    "$(dirname "$0")/stop_stack.sh"
    ros2 launch sim_cell system.launch.py headless:=true rviz:=false use_ground_truth:=false \
      > "$log" 2>&1 &
    pid=$!
    echo "attempt $attempt: waiting for Nav2 and MoveIt (up to 4 min) ..."
    for _ in $(seq 1 120); do
      if grep -q 'Managed nodes are active' "$log" && grep -q 'You can start planning now' "$log"; then
        echo "system ready"
        return 0
      fi
      kill -0 "$pid" 2>/dev/null || break
      sleep 2
    done
  done
  echo "FAIL: the system did not start; see $log"
  return 1
}

wait_pose_stream() {
  for _ in $(seq 1 45); do
    if timeout 5 ros2 topic echo /world/cell/pose/info --once --qos-reliability reliable >/dev/null 2>&1; then
      return 0
    fi
    sleep 2
  done
  return 1
}

case "$STEP" in
  launch) launch_if_needed ;;
  smoke)
    launch_if_needed || exit 1
    wait_pose_stream || echo "WARN: pose stream slow"
    ./scripts/run_smoke.sh 2>&1 | tee eval_results/smoke.log
    ;;
  prove)
    ros2 run bt_xml_loader load_tree --prove-attempts 2>&1 | tee eval_results/prove_attempts.log
    ;;
  e2e)
    launch_if_needed || exit 1
    wait_pose_stream || true
    ros2 run mission_order_queue submit_order --part box --slot slot_1 --wait 2>&1 | tee eval_results/e2e/submit_order.log
    ;;
  matrix)
    ./scripts/run_matrix.sh 2>&1 | tee eval_results/matrix.log
    ;;
  all)
    launch_if_needed || exit 1
    wait_pose_stream || true
    ./scripts/run_smoke.sh 2>&1 | tee eval_results/smoke.log || exit 1
    ros2 run bt_xml_loader load_tree --prove-attempts 2>&1 | tee eval_results/prove_attempts.log
    ros2 run mission_order_queue submit_order --part box --slot slot_1 --wait 2>&1 | tee eval_results/e2e/submit_order.log
    echo "the matrix starts its own stacks and will replace the running one"
    nohup ./scripts/run_matrix.sh >> eval_results/matrix.log 2>&1 &
    echo "matrix running in background; tail -f eval_results/matrix.log"
    ;;
  status)
    echo "logs: eval_results/smoke.log prove_attempts.log launch_headless.log matrix.log"
    echo "services: $(ros2 service list 2>/dev/null | grep submit_order || echo submit_order=down)"
    test -f eval_results/smoke.log && tail -3 eval_results/smoke.log || true
    test -f eval_results/trials.csv && wc -l eval_results/trials.csv || echo "trials.csv: none"
    ;;
  *)
    echo "Usage: $0 [launch|smoke|prove|e2e|matrix|all|status]"
    exit 2
    ;;
esac
