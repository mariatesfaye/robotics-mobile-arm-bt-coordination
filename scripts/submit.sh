#!/usr/bin/env bash
# Single submission driver — run INSIDE Docker (or via scripts/submit_from_host.sh).
# Writes eval_results/* so progress survives Cursor/agent disconnects.
set -o pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
mkdir -p eval_results/e2e

log() {
  echo "$*"
  echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) $*" >> eval_results/progress.log
}

source /opt/ros/humble/setup.bash
[[ -f install/setup.bash ]] && source install/setup.bash

STEP="${1:-help}"
case "$STEP" in
  build | help) ;;
  *) [[ -f install/setup.bash ]] || { echo "Not built yet. Run: ./scripts/submit_from_host.sh build"; exit 1; } ;;
esac

case "$STEP" in
  build)
    log "colcon build"
    colcon build
    ;;
  gates)
    log "pytest"
    python3 -m pytest -q | tee eval_results/pytest.log
    log "prove-attempts"
    ros2 run bt_xml_loader load_tree --prove-attempts | tee eval_results/prove_attempts.log
    ;;
  launch)
    exec ./scripts/resume_eval.sh launch
    ;;
  smoke)
    ./scripts/resume_eval.sh smoke
    grep -q 'ALL SMOKE CHECKS PASSED' eval_results/smoke.log && log 'smoke: PASS' || { log 'smoke: FAIL'; exit 1; }
    ;;
  e2e)
    ./scripts/resume_eval.sh e2e || { log 'e2e: FAIL'; exit 1; }
    log 'e2e: logged to eval_results/e2e/submit_order.log'
    ;;
  matrix)
    log 'matrix: starting (resumable, takes hours)'
    ./scripts/run_matrix.sh 2>&1 | tee -a eval_results/matrix.log
    ;;
  matrix-bg)
    log 'matrix: background via nohup'
    nohup ./scripts/run_matrix.sh >> eval_results/matrix.log 2>&1 &
    echo $! > eval_results/matrix.pid
    log "matrix pid=$(cat eval_results/matrix.pid); tail -f eval_results/matrix.log"
    ;;
  results)
    if [[ ! -f eval_results/trials.csv ]]; then
      echo "eval_results/trials.csv missing — run ./scripts/submit.sh matrix first"
      exit 1
    fi
    python3 scripts/fill_results_from_csv.py
    python3 -m evaluation_runner.summarize eval_results/trials.csv > eval_results/summary.json
    log 'results: updated docs/results.md from CSV'
    ;;
  quick)
    # Smoke + gates + one order (no matrix). ~5–10 min.
    ./scripts/resume_eval.sh launch || exit 1
    sleep 5
    ./scripts/run_smoke.sh 2>&1 | tee eval_results/smoke.log || exit 1
    ros2 run bt_xml_loader load_tree --prove-attempts | tee eval_results/prove_attempts.log
    ros2 run mission_order_queue submit_order --part box --slot slot_1 --wait | tee eval_results/e2e/submit_order.log || { log 'quick: order FAILED'; exit 1; }
    log 'quick: done (run matrix-bg separately for 300 trials)'
    ;;
  status)
    ./scripts/resume_eval.sh status
    [[ -f eval_results/matrix.pid ]] && ps -p "$(cat eval_results/matrix.pid)" -o pid,cmd 2>/dev/null || echo 'matrix not running'
    ;;
  help|*)
    cat <<'EOF'
Usage (inside Docker, from /ws):

  colcon build && source install/setup.bash   # once per code change
  ./scripts/submit.sh quick          # launch + smoke + prove + one order (~10 min)
  ./scripts/submit.sh matrix-bg      # 300 trials in background (hours, resumable)
  tail -f eval_results/matrix.log
  ./scripts/submit.sh results        # fill docs/results.md from trials.csv

From host (stable — survives IDE agent disconnect):

  ./scripts/submit_from_host.sh quick
  ./scripts/submit_from_host.sh matrix-bg

Artifacts: eval_results/smoke.log, prove_attempts.log, e2e/, trials.csv, flakes.csv
EOF
    ;;
esac
