"""The slam_toolbox map must agree with the simulated cell."""

import math
import os
import re

from sim_cell.cell_layout import NAMED_POSES, OCCUPIED

MAPS = os.path.join(os.path.dirname(__file__), '..', 'maps')


def _load():
    with open(os.path.join(MAPS, 'cell.yaml'), encoding='utf-8') as f:
        text = f.read()
    res = float(re.search(r'resolution: (\S+)', text).group(1))
    ox, oy = (float(v) for v in re.search(r'origin: \[([^,]+), ([^,]+),', text).groups())
    with open(os.path.join(MAPS, 'cell.pgm'), 'rb') as f:
        data = f.read()
    head = re.match(rb'P5\s+(?:#.*\n)?(\d+)\s+(\d+)\s+(\d+)\s', data)
    w, h = int(head.group(1)), int(head.group(2))
    pix = data[head.end():]
    return [
        (ox + (c + 0.5) * res, oy + (h - r - 0.5) * res)
        for r in range(h)
        for c in range(w)
        if pix[r * w + c] < 50
    ]


def _distance(x, y, rect):
    x0, x1, y0, y1 = rect
    return math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))


def test_mapped_obstacles_are_real():
    walls = _load()
    assert len(walls) > 300
    off = [min(_distance(x, y, r) for r in OCCUPIED) for x, y in walls]
    assert sum(d > 0.12 for d in off) / len(off) < 0.02


def test_every_obstacle_is_mapped():
    walls = _load()
    for rect in OCCUPIED:
        assert any(_distance(x, y, rect) < 0.08 for x, y in walls), rect


def test_named_poses_are_free():
    walls = _load()
    for name, p in NAMED_POSES.items():
        assert min(math.hypot(x - p['x'], y - p['y']) for x, y in walls) > 0.27, name
