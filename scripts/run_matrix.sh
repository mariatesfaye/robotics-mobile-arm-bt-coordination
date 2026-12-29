#!/usr/bin/env bash
# 5 conditions x 2 modes x 30 trials. Resumable: skips non-flake rows already
# in eval_results/trials.csv. Does not launch Gazebo in --dry-run.
# Starts the stack itself: baseline cells run with the true part pose, system cells
# with the depth camera; the obstacles condition gets a stack with obstacles. A stack that hangs or crashes is restarted and the trial re-run.
# Do not invent results: this script only writes rows the live system produces.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RESULTS="${RESULTS_DIR:-$ROOT/eval_results}"
DRY=0
CHUNK="${CHUNK:-30}"
TRIALS="${TRIALS:-30}"   # trials per cell; the pre-registered protocol uses 30

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY=1; shift ;;
    --results) RESULTS="$2"; shift 2 ;;
    --chunk) CHUNK="$2"; shift 2 ;;
    --trials) TRIALS="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: $0 [--dry-run] [--results DIR] [--chunk N] [--trials N]"
      echo "  Executes the protocol in cells of 30. Safe to stop and restart."
      exit 0
      ;;
    *) echo "unknown arg $1"; exit 2 ;;
  esac
done

export PYTHONPATH="$ROOT/src/evaluation_runner:${PYTHONPATH:-}"
mkdir -p "$RESULTS"

python3 - "$DRY" "$RESULTS" "$CHUNK" "$ROOT" "$TRIALS" <<'PY'
import os, sys, subprocess
sys.path.insert(0, os.path.join(sys.argv[4], 'src', 'evaluation_runner'))
from evaluation_runner.protocol import (
    CELL_SIZE, CONDITIONS, MODES, OBSTACLES, TRIAL_FIELDS, matrix, load_completed,
)

dry = sys.argv[1] == '1'
results = sys.argv[2]
chunk = int(sys.argv[3])
root = sys.argv[4]
per_cell = int(sys.argv[5])
csv_path = os.path.join(results, 'trials.csv')
done = load_completed(csv_path)
planned = [r for r in matrix() if r['trial_index'] < per_cell]
print(f'protocol cells {len(CONDITIONS)}x{len(MODES)}x{min(CELL_SIZE, per_cell)} = {len(planned)}')
print(f'already scored (non-flake) in {csv_path}: {len(done)}')

remaining = []
for spec in planned:
    key = (spec['condition'], spec['mode'], spec['trial_index'])
    if key in done:
        continue
    remaining.append(spec)

print(f'remaining: {len(remaining)}')
if dry:
    print('--- dry-run (no Gazebo, no ROS) ---')
    print('trial_index,seed,condition,mode,part_id,shelf_slot,offset_x,offset_y,offset_yaw,inject_fault')
    for spec in planned:
        print(
            '{trial_index},{seed},{condition},{mode},{part_id},{shelf_slot},'
            '{offset_x:.4f},{offset_y:.4f},{offset_yaw:.4f},{inject_fault}'.format(**spec)
        )
    print(f'TOTAL {len(planned)} (skip {len(done)} already scored, would run {len(remaining)})')
    sys.exit(0)

if not remaining:
    print('nothing to run')
    sys.exit(0)

# Group remaining into (condition, mode) cells, then chunks of trial_index.
from collections import defaultdict
groups = defaultdict(list)
for spec in remaining:
    groups[(spec['condition'], spec['mode'])].append(spec)

import time

# Inside the container: reading a log while it is written on a mounted Windows folder fails.
LOG = '/tmp/robotics_launch.log'


def start_stack(mode, obstacles):
    truth = 'true' if mode == 'baseline' else 'false'
    for attempt in range(3):
        subprocess.call([os.path.join(root, 'scripts', 'stop_stack.sh')])
        print(f'START stack in {mode} mode, obstacles={obstacles}', flush=True)
        with open(LOG, 'w') as log:
            proc = subprocess.Popen(
                ['ros2', 'launch', 'sim_cell', 'system.launch.py', 'headless:=true', 'rviz:=false',
                 f'use_ground_truth:={truth}', f'obstacles:={str(obstacles).lower()}'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        end = time.time() + 240
        while time.time() < end and proc.poll() is None:
            with open(LOG, errors='replace') as f:
                text = f.read()
            if 'Managed nodes are active' in text and 'You can start planning now' in text:
                time.sleep(5)
                return
            time.sleep(2)
        print(f'WARN stack did not start (attempt {attempt + 1}), see {LOG}', flush=True)
    sys.exit('FAIL the stack does not start')


# One stack per mode, and one more per mode for the cells with obstacles.
restarts = 0
rc = 0
for mode, obstacles in [(m, o) for m in MODES for o in (False, True)]:
    cells = [
        (c, specs)
        for (c, m), specs in groups.items()
        if m == mode and (c == OBSTACLES) == obstacles
    ]
    if not cells:
        continue
    start_stack(mode, obstacles)
    for cond, specs in cells:
        while True:
            done = load_completed(csv_path)
            todo = sorted(s['trial_index'] for s in specs if (cond, mode, s['trial_index']) not in done)
            if not todo:
                break
            start = todo[0]
            count = min(chunk, per_cell - start)
            print(f'RUN {cond}/{mode} from trial {start}, {len(todo)} left', flush=True)
            rc = subprocess.call(
                ['ros2', 'run', 'evaluation_runner', 'run_protocol', '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', f'condition:={cond}', '-p', f'mode:={mode}',
                 '-p', f'batch_start:={start}', '-p', f'batch_count:={count}',
                 '-p', f'results_dir:={results}'])
            if rc == 0:
                continue
            restarts += 1
            if rc != 3 or restarts > 40:
                print(f'FAIL run_protocol rc={rc} for {cond}/{mode}, restarts={restarts}')
                subprocess.call([os.path.join(root, 'scripts', 'stop_stack.sh')])
                sys.exit(rc)
            start_stack(mode, obstacles)
subprocess.call([os.path.join(root, 'scripts', 'stop_stack.sh')])

# Summary from CSV only — no invented numbers.
from evaluation_runner.protocol import summarize
import csv
if os.path.isfile(csv_path):
    with open(csv_path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    print('--- summary (from CSV; TBD cells omitted) ---')
    import json
    print(json.dumps(summarize(rows), indent=2, default=str))
    print(f'trials.csv rows={len(rows)} scored_nonflake={len(load_completed(csv_path))}')
    flake = os.path.join(results, 'flakes.csv')
    if os.path.isfile(flake):
        with open(flake, newline='', encoding='utf-8') as f:
            print(f'flakes.csv rows={sum(1 for _ in csv.DictReader(f))}')
PY
