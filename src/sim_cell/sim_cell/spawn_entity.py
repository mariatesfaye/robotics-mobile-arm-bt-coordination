"""Spawn an SDF model into a live Fortress world.

ros_gz_sim `create` logs a timeout ERROR and then 'OK creation of entity'
even when Gazebo never answered. This node waits for /world/<world>/create,
calls it, and exits non-zero if Gazebo does not respond.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time


def _run(cmd: list[str], timeout: float | None = None) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)


def _ign_bin() -> str:
    for name in ('ign', 'gz'):
        if _run(['bash', '-lc', f'command -v {name}']).returncode == 0:
            return name
    return 'ign'


def wait_for_create_service(world: str, timeout_sec: float) -> str:
    service = f'/world/{world}/create'
    ign = _ign_bin()
    deadline = time.monotonic() + timeout_sec
    last = ''
    while time.monotonic() < deadline:
        try:
            proc = _run([ign, 'service', '-l'], timeout=8.0)
        except subprocess.TimeoutExpired:
            time.sleep(0.5)
            continue
        last = (proc.stdout or '') + (proc.stderr or '')
        if service in last:
            return service
        time.sleep(0.5)
    print(
        f'ERROR spawn: Gazebo not responding; service {service} '
        f'not listed after {timeout_sec:.0f}s',
        file=sys.stderr,
    )
    if last.strip():
        print(last.strip(), file=sys.stderr)
    sys.exit(1)


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def spawn(world: str, name: str, sdf: str, x: float, y: float, z: float, yaw: float) -> None:
    service = wait_for_create_service(world, timeout_sec=60.0)
    qx, qy, qz, qw = yaw_to_quat(yaw)
    req = (
        f'sdf_filename: "{sdf}"\n'
        f'name: "{name}"\n'
        f'allow_renaming: false\n'
        f'pose {{\n'
        f'  position {{ x: {x} y: {y} z: {z} }}\n'
        f'  orientation {{ x: {qx} y: {qy} z: {qz} w: {qw} }}\n'
        f'}}\n'
    )
    ign = _ign_bin()
    cmd = [
        ign,
        'service',
        '-s',
        service,
        '--reqtype',
        'ignition.msgs.EntityFactory',
        '--reptype',
        'ignition.msgs.Boolean',
        '--timeout',
        '20000',
        '--req',
        req,
    ]
    proc = _run(cmd, timeout=25.0)
    out = ((proc.stdout or '') + (proc.stderr or '')).strip()
    if proc.returncode != 0:
        print(
            f'ERROR spawn: {name} create service failed rc={proc.returncode}\n{out}',
            file=sys.stderr,
        )
        sys.exit(1)
    lowered = out.lower()
    if 'timed out' in lowered or 'timeout' in lowered:
        print(
            f'ERROR spawn: Gazebo create timed out for {name}\n{out}',
            file=sys.stderr,
        )
        sys.exit(1)
    if 'data: false' in lowered or 'false' == lowered.strip():
        print(f'ERROR spawn: Gazebo rejected entity {name}\n{out}', file=sys.stderr)
        sys.exit(1)
    print(f'INFO spawn: created {name} from {sdf}')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('-world', default='cell')
    parser.add_argument('-name', required=True)
    parser.add_argument('-file', required=True)
    parser.add_argument('-x', type=float, default=0.0)
    parser.add_argument('-y', type=float, default=0.0)
    parser.add_argument('-z', type=float, default=0.0)
    parser.add_argument('-Y', dest='yaw', type=float, default=0.0)
    args, _unknown = parser.parse_known_args(argv)
    spawn(args.world, args.name, args.file, args.x, args.y, args.z, args.yaw)
    return 0


if __name__ == '__main__':
    sys.exit(main())
