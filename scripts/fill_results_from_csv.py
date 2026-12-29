#!/usr/bin/env python3
"""Regenerate the tables of docs/results.md from eval_results/trials.csv.

No invented numbers: a cell without trials stays TBD, and n is always printed.
Safe to run again after more trials. Everything between the BEGIN/END markers in
docs/results.md is replaced; the text around them is kept.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import statistics
import sys
from collections import Counter

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'evaluation_runner'))

from evaluation_runner.protocol import CELL_SIZE, CONDITIONS, MODES, recovered  # noqa: E402


def truthy(v) -> bool:
    return str(v).lower() in ('true', '1', 'yes')


def read(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def table(head, rows) -> str:
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
    lines += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(lines)


def wilson(k: int, n: int) -> str:
    """95 % interval for a proportion; honest for small n."""
    if n == 0:
        return 'TBD'
    z, p = 1.96, k / n
    mid = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return f'{100 * max(0.0, mid - half):.0f}-{100 * min(1.0, mid + half):.0f} %'


def mm(values) -> str:
    return f'{1000 * statistics.median(values):.0f}' if values else 'TBD'


def mm_mean(values) -> str:
    return f'{1000 * statistics.mean(values):.0f}' if values else 'TBD'


def quartiles(values) -> str:
    if len(values) < 2:
        return 'TBD'
    q = statistics.quantiles(values, n=4, method='inclusive')
    return f'{q[0]:.0f}-{q[2]:.0f}'


def build(rows, flakes) -> dict:
    rows = [r for r in rows if not truthy(r.get('flake'))]
    cell = {
        (c, m): [r for r in rows if r['condition'] == c and r['mode'] == m]
        for c in CONDITIONS
        for m in MODES
    }
    won = {k: [r for r in v if truthy(r['success'])] for k, v in cell.items()}
    err = {k: [float(r['placement_error_m']) for r in v] for k, v in won.items()}
    time = {k: [float(r['cycle_time']) for r in v] for k, v in won.items()}
    keys = [(c, m) for c in CONDITIONS for m in MODES]

    def rate(k):
        n = len(cell[k])
        return f'{100 * len(won[k]) / n:.0f} %' if n else 'TBD'

    out = {}
    out['completion'] = table(
        ['Condition', 'Mode', 'Trials', 'Completed', 'Completion rate', '95 % interval'],
        [
            (c, m, len(cell[c, m]), len(won[c, m]), rate((c, m)), wilson(len(won[c, m]), len(cell[c, m])))
            for c, m in keys
        ],
    )
    placement = []
    for c in CONDITIONS:
        seeds = {m: {r['seed']: float(r['placement_error_m']) for r in won[c, m]} for m in MODES}
        both = sorted(set(seeds['baseline']) & set(seeds['system']))
        diff = [seeds['system'][s] - seeds['baseline'][s] for s in both]
        b, s = err[c, 'baseline'], err[c, 'system']
        placement.append(
            (c, mm_mean(b), mm(b), mm_mean(s), mm(s), f'{1000 * statistics.mean(diff):+.0f}' if diff else 'TBD', len(diff))
        )
    out['placement'] = table(
        ['Condition', 'Baseline mean', 'Baseline median', 'System mean', 'System median',
         'Paired difference (mean)', 'Pairs'],
        placement,
    )
    out['cycle'] = table(
        ['Condition', 'Mode', 'Median', 'Middle half (IQR)'],
        [(c, m, f'{statistics.median(time[c, m]):.0f}' if time[c, m] else 'TBD', quartiles(time[c, m])) for c, m in keys],
    )
    fault = []
    for m in MODES:
        rs = cell['injected_fault', m]
        k = sum(recovered(truthy(r['success']), int(r['dock_attempts']), int(r['grasp_attempts'])) for r in rs)
        fault.append((m, f'{k} / {len(rs)}' if rs else 'TBD', f'{100 * k / len(rs):.0f} %' if rs else 'TBD'))
    out['fault'] = table(['Mode', 'Recovered', 'Recovery rate'], fault)
    out['generalization'] = table(
        ['Test', 'Mode', 'Completion rate', 'Placement error median (mm)', 'Cycle time median (s)'],
        [
            (c, m, rate((c, m)), mm(err[c, m]), f'{statistics.median(time[c, m]):.0f}' if time[c, m] else 'TBD')
            for c in ('nominal', 'offset_dock', 'unseen_part')
            for m in MODES
        ],
    )
    pairs = []
    for m in MODES:
        both = {
            c: {r['seed']: r for r in won[c, m]} for c in ('nominal', 'obstacles')
        }
        seeds = sorted(set(both['nominal']) & set(both['obstacles']))
        extra = [
            float(both['obstacles'][s]['cycle_time']) - float(both['nominal'][s]['cycle_time'])
            for s in seeds
        ]
        near = [float(r['person_min_m']) for r in cell['obstacles', m] if r.get('person_min_m')]
        pairs.append(
            (m, rate(('nominal', m)), rate(('obstacles', m)),
             f'{statistics.median(extra):+.0f}' if extra else 'TBD', len(extra),
             f'{statistics.median(near):.2f}' if near else 'TBD',
             f'{min(near):.2f}' if near else 'TBD')
        )
    out['obstacles'] = table(
        ['Mode', 'Completion without', 'Completion with obstacles', 'Extra cycle time, median (s)',
         'Pairs', 'Closest to the person, median (m)', 'Closest of all trials (m)'],
        pairs,
    )
    fails = Counter((r['condition'], r['mode'], r['failure_code'] or 'unknown') for r in rows if not truthy(r['success']))
    out['failures'] = (
        table(['Condition', 'Mode', 'Failure', 'Count'], [(*k, n) for k, n in sorted(fails.items())])
        if fails
        else 'No failed trials in the scored set.' if rows else 'TBD'
    )
    reasons = Counter(f['reason'] for f in flakes)
    done = sum(len(v) for v in cell.values())
    out['status'] = (
        f'Scored trials: **{done}** of {len(keys) * CELL_SIZE} planned '
        f'({min(len(v) for v in cell.values())} to {max(len(v) for v in cell.values())} per cell, '
        f'{CELL_SIZE} planned). Excluded infrastructure flakes: **{len(flakes)}**'
        + (f' ({", ".join(f"{k}: {n}" for k, n in reasons.items())})' if reasons else '')
        + '.'
    )
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', default=os.path.join(ROOT, 'eval_results'))
    parser.add_argument('--doc', default=os.path.join(ROOT, 'docs', 'results.md'))
    args = parser.parse_args()
    trials = os.path.join(args.results, 'trials.csv')
    if not os.path.isfile(trials):
        raise SystemExit(f'missing {trials}')
    parts = build(read(trials), read(os.path.join(args.results, 'flakes.csv')))
    with open(args.doc, encoding='utf-8') as f:
        text = f.read()
    for name, body in parts.items():
        pattern = rf'(<!-- BEGIN {name} -->\n).*?(<!-- END {name} -->)'
        text, n = re.subn(pattern, lambda m: m.group(1) + body + '\n' + m.group(2), text, flags=re.S)
        if n != 1:
            raise SystemExit(f'{args.doc}: marker "{name}" found {n} times')
    with open(args.doc, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print(f'Updated {args.doc}')


if __name__ == '__main__':
    main()
