#!/usr/bin/env bash
# 4 conditions x 2 modes x 30 trials. Resumable: skips non-flake rows already
# in eval_results/trials.csv. Does not launch Gazebo in --dry-run.
# Do not invent results: this script only writes rows the live system produces.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RESULTS="${RESULTS_DIR:-$ROOT/eval_results}"
DRY=0
CHUNK="${CHUNK:-30}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY=1; shift ;;
    --results) RESULTS="$2"; shift 2 ;;
    --chunk) CHUNK="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: $0 [--dry-run] [--results DIR] [--chunk N]"
      echo "  Executes the protocol in cells of 30. Safe to stop and restart."
      exit 0
      ;;
    *) echo "unknown arg $1"; exit 2 ;;
  esac
done

export PYTHONPATH="$ROOT/src/evaluation_runner:${PYTHONPATH:-}"
mkdir -p "$RESULTS"

python3 - "$DRY" "$RESULTS" "$CHUNK" "$ROOT" <<'PY'
import os, sys, subprocess
sys.path.insert(0, os.path.join(sys.argv[4], 'src', 'evaluation_runner'))
from evaluation_runner.protocol import (
    CELL_SIZE, CONDITIONS, MODES, TRIAL_FIELDS, matrix, load_completed,
)

dry = sys.argv[1] == '1'
results = sys.argv[2]
chunk = int(sys.argv[3])
csv_path = os.path.join(results, 'trials.csv')
done = load_completed(csv_path)
planned = matrix()
print(f'protocol cells {len(CONDITIONS)}x{len(MODES)}x{CELL_SIZE} = {len(planned)}')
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

env = os.environ.copy()
for (cond, mode), specs in groups.items():
    specs.sort(key=lambda s: s['trial_index'])
    i = 0
    while i < len(specs):
        batch = specs[i : i + chunk]
        start = batch[0]['trial_index']
        count = batch[-1]['trial_index'] - start + 1
        print(f'RUN {cond}/{mode} trial_index {start}..{batch[-1]["trial_index"]} n={len(batch)}')
        cmd = [
            'ros2', 'launch', 'evaluation_runner', 'protocol.launch.py',
            f'condition:={cond}',
            f'mode:={mode}',
            f'batch_start:={start}',
            f'batch_count:={count}',
            f'results_dir:={results}',
        ]
        rc = subprocess.call(cmd, env=env)
        if rc != 0:
            print(f'FAIL launch rc={rc} for {cond}/{mode} start={start}')
            sys.exit(rc)
        i += chunk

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
