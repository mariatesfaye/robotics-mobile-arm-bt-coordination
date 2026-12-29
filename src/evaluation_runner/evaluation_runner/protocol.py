"""Paired 300-trial matrix. No ROS imports so host pytest can import it."""

from __future__ import annotations

import csv
import io
import math
import os
import random
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Iterable, List, Optional, Sequence

CONDITIONS = ('nominal', 'offset_dock', 'unseen_part', 'injected_fault', 'obstacles')
# Same trials as nominal, with a crate and a walking person that are not on the map.
# The simulator has to be started with obstacles:=true for these.
OBSTACLES = 'obstacles'
MODES = ('baseline', 'system')
CELL_SIZE = 30
WATCHDOG_SEC = 600.0  # simulation time
PLACEMENT_TOLERANCE_M = 0.05
EXPECTED_CYCLE_SEC = 180.0
INFRA_CODES = (
    'sim_crash',
    'bridge_dead',
    'controller_inactive',
    'moveit_empty_scene',
    'action_server_crash',
    'watchdog',
)
SYSTEM_CODES = (
    'grasp_slip',
    'planning_failure',
    'dock_error',
    'dock_blocked',
    'retry_budget',
    'estimate_failed',
    'tree_failure',
    'injected_dock_fail',
    'misplaced',
    'unreachable',
    'navigate_failed',
    'load_failed',
)

TUNING_PARTS = ('box', 'cylinder')
UNSEEN_PART = 'l_bracket'


def seed_for(trial_index: int) -> int:
    return 1000 + int(trial_index)


def part_for(trial_index: int, condition: str) -> str:
    if condition == 'unseen_part':
        return UNSEEN_PART
    return TUNING_PARTS[trial_index % len(TUNING_PARTS)]


def slot_for(trial_index: int) -> str:
    return f'slot_{(trial_index % 3) + 1}'


def offset_for(trial_index: int, condition: str):
    if condition != 'offset_dock':
        return 0.0, 0.0, 0.0
    # Deterministic sample in ±0.10–0.15 m and a few degrees, paired across modes.
    rng_u = ((seed_for(trial_index) * 1103515245 + 12345) & 0x7FFFFFFF) / 0x7FFFFFFF
    sign_x = 1.0 if trial_index % 2 == 0 else -1.0
    sign_y = 1.0 if (trial_index // 2) % 2 == 0 else -1.0
    dx = sign_x * (0.10 + 0.05 * rng_u)
    dy = sign_y * (0.10 + 0.05 * (1.0 - rng_u))
    yaw = (0.05 if trial_index % 2 == 0 else -0.05)  # ~3 deg
    return dx, dy, yaw


def load_for(trial_index: int):
    """Where the part lands on the tray (dx, dy, dyaw). Paired across modes."""
    rng = random.Random(seed_for(trial_index))
    return rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), rng.uniform(-0.5, 0.5)


def yaw_error(part_id: str, raw: float) -> float:
    """Absolute yaw error, respecting the part's symmetry."""
    if 'cylinder' in part_id:
        return 0.0
    period = math.pi if 'box' in part_id else 2.0 * math.pi
    return abs((raw + period / 2) % period - period / 2)


def delivered(robot_success: bool, placement_error: Optional[float], height: Optional[float]) -> bool:
    """An order counts only if the part really rests on the board at its slot."""
    return (
        bool(robot_success)
        and placement_error is not None
        and placement_error <= PLACEMENT_TOLERANCE_M
        and -0.01 < height < 0.10
    )


def matrix() -> List[dict]:
    rows = []
    for condition in CONDITIONS:
        for mode in MODES:
            for i in range(CELL_SIZE):
                dx, dy, yaw = offset_for(i, condition)
                rows.append(
                    {
                        'trial_index': i,
                        'seed': seed_for(i),
                        'condition': condition,
                        'mode': mode,
                        'part_id': part_for(i, condition),
                        'shelf_slot': slot_for(i),
                        'offset_x': dx,
                        'offset_y': dy,
                        'offset_yaw': yaw,
                        'inject_fault': condition == 'injected_fault',
                    }
                )
    return rows


def is_flake(failure_code: str, timed_out: bool) -> bool:
    if timed_out and not failure_code:
        return True
    return failure_code in INFRA_CODES


def actual_frame(part_id: str) -> str:
    base = part_id if str(part_id).startswith('part_') else f'part_{part_id}'
    return f'{base}_actual'


def scored_rows_key(row: dict) -> tuple:
    return (str(row.get('condition')), str(row.get('mode')), int(row.get('trial_index')))


def load_completed(path: str) -> set:
    """Non-flake rows already in trials.csv (resumable matrix)."""
    done = set()
    if not os.path.isfile(path):
        return done
    with open(path, newline='', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            if r.get('flake') in (True, 'True', 'true', '1'):
                continue
            try:
                done.add(scored_rows_key(r))
            except (TypeError, ValueError):
                continue
    return done


def recovered(success: bool, dock_attempts: int, grasp_attempts: int) -> bool:
    return bool(success) and dock_attempts <= 2 and grasp_attempts <= 3


@dataclass
class TrialRecord:
    trial_index: int
    seed: int
    order_id: str
    part_id: str
    shelf_slot: str
    mode: str
    condition: str
    start: str
    end: str
    success: bool
    failure_code: str
    placement_error_m: float
    yaw_error_rad: float
    dock_error_m: float
    grasp_attempts: int
    dock_attempts: int
    flake: bool
    cycle_time: float = 0.0
    person_min_m: float = math.nan


def append_csv(path: str, row: dict, fieldnames: Sequence[str]) -> None:
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    text = io.StringIO()
    w = csv.DictWriter(text, fieldnames=fieldnames)
    if not os.path.isfile(path):
        w.writeheader()
    w.writerow({k: row.get(k, '') for k in fieldnames})
    for attempt in range(5):
        try:  # opening a file on a mounted Windows folder can fail for a moment
            f = open(path, 'a', newline='', encoding='utf-8')
            break
        except OSError:
            if attempt == 4:
                raise
            time.sleep(1.0)
    with f:
        f.write(text.getvalue())


TRIAL_FIELDS = [
    'trial_index',
    'seed',
    'order_id',
    'part_id',
    'shelf_slot',
    'mode',
    'condition',
    'start',
    'end',
    'success',
    'failure_code',
    'placement_error_m',
    'yaw_error_rad',
    'dock_error_m',
    'grasp_attempts',
    'dock_attempts',
    'flake',
    'cycle_time',
    'person_min_m',  # closest the robot came to the person, centre to centre
]

FLAKE_FIELDS = ['seed', 'condition', 'mode', 'reason', 'timestamp']


def summarize(records: Iterable[dict]) -> dict:
    cells = {}
    for r in records:
        if r.get('flake') in (True, 'True', 'true', '1'):
            continue
        key = (r['condition'], r['mode'])
        cells.setdefault(key, []).append(r)

    def _f(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return 0.0

    out = {}
    for key, rows in cells.items():
        n_scored = len(rows)
        n_reg = CELL_SIZE
        succ = [r for r in rows if str(r.get('success')).lower() in ('true', '1')]
        times = sorted(_f(r.get('cycle_time')) for r in succ)
        err = [_f(r.get('placement_error_m')) for r in succ]
        median = times[len(times) // 2] if times else math.nan
        q1 = times[len(times) // 4] if times else math.nan
        q3 = times[(3 * len(times)) // 4] if times else math.nan
        out[f'{key[0]}/{key[1]}'] = {
            'n_scored': n_scored,
            'n_registered': n_reg,
            'completion_rate': (len(succ) / n_reg) if n_reg else 0.0,
            'cycle_median': median,
            'cycle_iqr': (q3 - q1) if times else math.nan,
            'placement_mean': (sum(err) / len(err)) if err else math.nan,
        }
    return out
