#!/usr/bin/env bash
# Full submission pipeline with progress on disk (survives Cursor/agent disconnects).
set -o pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
mkdir -p eval_results/e2e
PROG=eval_results/progress.log
log() { echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) $*" | tee -a "$PROG"; }

source /opt/ros/humble/setup.bash
source install/setup.bash

log "daemon start"

if ! ./scripts/resume_eval.sh launch >> "$PROG" 2>&1; then
  log "FAIL launch"
  exit 1
fi
log "waiting for sim streams (pose + clock)"
for i in $(seq 1 90); do
  if timeout 6 ros2 topic echo /clock --once >/dev/null 2>&1 \
    && timeout 6 ros2 topic echo /world/cell/pose/info --once --qos-reliability reliable >/dev/null 2>&1; then
    log "sim streams ready after ${i} tries"
    break
  fi
  sleep 2
done

if ./scripts/run_smoke.sh 2>&1 | tee eval_results/smoke.log | grep -q 'ALL SMOKE CHECKS PASSED'; then
  log "smoke PASS"
else
  log "smoke FAIL (see eval_results/smoke.log)"
  exit 1
fi

if ros2 run bt_xml_loader load_tree --prove-attempts 2>&1 | tee eval_results/prove_attempts.log | grep -q 'PASS Retry'; then
  log "prove-attempts PASS"
else
  log "prove-attempts FAIL"
  exit 1
fi

if ros2 run mission_order_queue submit_order --part box --slot slot_1 --wait 2>&1 | tee eval_results/e2e/submit_order.log; then
  log "e2e submit_order ok"
else
  log "e2e submit_order FAIL"
  exit 1
fi

log "starting matrix (300 trials; resumable)"
./scripts/run_matrix.sh 2>&1 | tee -a eval_results/matrix.log
log "matrix finished exit=$?"
if test -f eval_results/trials.csv; then
  python3 -m evaluation_runner.summarize eval_results/trials.csv > eval_results/summary.json 2>>"$PROG" || true
  log "wrote eval_results/summary.json"
fi
log "daemon done"
