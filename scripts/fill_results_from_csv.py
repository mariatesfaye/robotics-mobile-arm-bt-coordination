#!/usr/bin/env python3
"""Fill docs/results.md tables from eval_results/trials.csv (no invented numbers)."""

from __future__ import annotations

import csv
import math
import os
import re
from collections import defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
TRIALS = os.path.join(ROOT, 'eval_results', 'trials.csv')
FLAKES = os.path.join(ROOT, 'eval_results', 'flakes.csv')
RESULTS_MD = os.path.join(ROOT, 'docs', 'results.md')
CELL_SIZE = 30
CONDITIONS = ('nominal', 'offset_dock', 'unseen_part', 'injected_fault')
MODES = ('baseline', 'system')


def _bool(v) -> bool:
    return str(v).lower() in ('true', '1', 'yes')


def _float(v) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def load_rows():
    if not os.path.isfile(TRIALS):
        raise SystemExit(f'missing {TRIALS}')
    with open(TRIALS, newline='', encoding='utf-8') as f:
        return [r for r in csv.DictReader(f) if not _bool(r.get('flake'))]


def cell_stats(rows):
    cells = defaultdict(list)
    for r in rows:
        cells[(r['condition'], r['mode'])].append(r)
    stats = {}
    for key, rs in cells.items():
        succ = [r for r in rs if _bool(r.get('success'))]
        times = sorted(_float(r.get('cycle_time')) for r in succ)
        errs = [_float(r.get('placement_error_m')) for r in succ if not math.isnan(_float(r.get('placement_error_m')))]
        median_t = times[len(times) // 2] if times else math.nan
        q1 = times[len(times) // 4] if len(times) >= 4 else (times[0] if times else math.nan)
        q3 = times[(3 * len(times)) // 4] if len(times) >= 4 else (times[-1] if times else math.nan)
        stats[key] = {
            'n_scored': len(rs),
            'successes': len(succ),
            'rate': len(succ) / CELL_SIZE,
            'cycle_median': median_t,
            'cycle_iqr': q3 - q1 if times else math.nan,
            'err_mean': sum(errs) / len(errs) if errs else math.nan,
            'err_median': sorted(errs)[len(errs) // 2] if errs else math.nan,
        }
    return stats


def paired_delta(rows):
    by_seed = defaultdict(dict)
    for r in rows:
        if not _bool(r.get('success')):
            continue
        by_seed[(r['condition'], r['seed'])][r['mode']] = _float(r.get('placement_error_m'))
    out = {}
    for cond in CONDITIONS:
        deltas = []
        for (c, _seed), modes in by_seed.items():
            if c != cond:
                continue
            if 'baseline' in modes and 'system' in modes:
                if not math.isnan(modes['baseline']) and not math.isnan(modes['system']):
                    deltas.append(modes['system'] - modes['baseline'])
        out[cond] = sum(deltas) / len(deltas) if deltas else math.nan
    return out


def fmt(x, nd=3):
    if isinstance(x, float) and (math.isnan(x) or math.isinf(x)):
        return 'TBD'
    if isinstance(x, float):
        return f'{x:.{nd}f}'
    return str(x)


def main():
    rows = load_rows()
    stats = cell_stats(rows)
    deltas = paired_delta(rows)
    flake_n = 0
    if os.path.isfile(FLAKES):
        with open(FLAKES, newline='', encoding='utf-8') as f:
            flake_n = sum(1 for _ in csv.DictReader(f))

    with open(RESULTS_MD, encoding='utf-8') as f:
        md = f.read()

    def repl_completion(m):
        cond, mode = m.group(1), m.group(2)
        s = stats.get((cond, mode))
        if not s or s['n_scored'] < CELL_SIZE:
            return m.group(0)
        return (
            f'| {cond} | {mode} | {s["n_scored"]} | {CELL_SIZE} | {s["successes"]} | {fmt(s["rate"], 3)} |'
        )

    md = re.sub(
        r'\| (nominal|offset_dock|unseen_part|injected_fault) \| (baseline|system) \| TBD \| 30 \| TBD \| TBD \|',
        repl_completion,
        md,
    )

    for cond in CONDITIONS:
        b, sy = stats.get((cond, 'baseline'), {}), stats.get((cond, 'system'), {})
        if not b or not sy or b.get('n_scored', 0) < CELL_SIZE:
            continue
        old = f'| {cond} | TBD | TBD | TBD | TBD | TBD |'
        new = (
            f'| {cond} | {fmt(b.get("err_mean"))} | {fmt(b.get("err_median"))} | '
            f'{fmt(sy.get("err_mean"))} | {fmt(sy.get("err_median"))} | {fmt(deltas.get(cond))} |'
        )
        md = md.replace(old, new)

    # injected fault recovery table
    for mode in MODES:
        rs = [r for r in rows if r['condition'] == 'injected_fault' and r['mode'] == mode and _bool(r.get('success'))]
        rec = sum(
            1
            for r in rows
            if r['condition'] == 'injected_fault'
            and r['mode'] == mode
            and _bool(r.get('success'))
            and int(r.get('dock_attempts', 99)) <= 2
            and int(r.get('grasp_attempts', 99)) <= 3
        )
        if len([r for r in rows if r['condition'] == 'injected_fault' and r['mode'] == mode]) >= CELL_SIZE:
            md = md.replace(
                f'| {mode} | TBD | TBD |',
                f'| {mode} | {rec} / {CELL_SIZE} | {fmt(rec / CELL_SIZE, 3)} |',
            )

    md = md.replace(
        'Source: `eval_results/flakes.csv` (exclusion log). Count TBD until the matrix is run.',
        f'Source: `eval_results/flakes.csv` (exclusion log). Count: **{flake_n}**.',
    )
    md = md.replace(
        'Smoke log: `eval_results/smoke.log` (TODO until `scripts/run_smoke.sh` is run)',
        'Smoke log: `eval_results/smoke.log`',
    )
    md = md.replace(
        'End-to-end order log / screenshot: `eval_results/e2e/` (TODO)',
        'End-to-end order log / screenshot: `eval_results/e2e/`',
    )

    with open(RESULTS_MD, 'w', encoding='utf-8') as f:
        f.write(md)
    print(f'Updated {RESULTS_MD} from {len(rows)} scored rows ({flake_n} flakes logged)')


if __name__ == '__main__':
    main()