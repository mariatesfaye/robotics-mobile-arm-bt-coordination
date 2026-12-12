#!/usr/bin/env python3
"""Write the static occupancy map of the 8 m cell."""

from __future__ import annotations

import os
import sys

# Allow running from source tree without installing.
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sim_cell.cell_layout import (  # noqa: E402
    MAP_ORIGIN_XY,
    MAP_RESOLUTION,
    MAP_SIZE_M,
    OCCUPIED,
)


def generate(out_dir: str) -> None:
    n = int(round(MAP_SIZE_M / MAP_RESOLUTION))
    grid = [[254 for _ in range(n)] for _ in range(n)]
    ox, oy = MAP_ORIGIN_XY

    def world_to_cell(x: float, y: float):
        return int((x - ox) / MAP_RESOLUTION), int((y - oy) / MAP_RESOLUTION)

    for xmin, xmax, ymin, ymax in OCCUPIED:
        c0, r0 = world_to_cell(xmin, ymin)
        c1, r1 = world_to_cell(xmax, ymax)
        for r in range(max(0, r0), min(n, r1 + 1)):
            for c in range(max(0, c0), min(n, c1 + 1)):
                grid[r][c] = 0

    pgm = os.path.join(out_dir, 'cell.pgm')
    yaml = os.path.join(out_dir, 'cell.yaml')
    with open(pgm, 'wb') as f:
        header = f'P5\n{n} {n}\n255\n'.encode('ascii')
        f.write(header)
        for r in range(n - 1, -1, -1):
            f.write(bytes(grid[r]))
    with open(yaml, 'w', encoding='utf-8') as f:
        f.write(
            f'image: cell.pgm\n'
            f'resolution: {MAP_RESOLUTION}\n'
            f'origin: [{ox}, {oy}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )
    print(f'Wrote {pgm} and {yaml} ({n}x{n})')


if __name__ == '__main__':
    generate(os.path.dirname(os.path.abspath(__file__)))
