#!/usr/bin/env bash
# Point the Gazebo camera at something: overview, bin, station, or follow the cart.
set -euo pipefail
export MSYS_NO_PATHCONV=1  # Git Bash on Windows would rewrite /ws
CONTAINER="${ROBOTICS_EVAL_CONTAINER:-robotics-eval}"
call() {
  docker exec "$CONTAINER" ign service -s "$1" --reqtype "ignition.msgs.$2" \
    --reptype ignition.msgs.Boolean --timeout 5000 --req "$3"
}
look() {  # x y z and orientation qx qy qz qw
  call /gui/follow StringMsg 'data: ""' >/dev/null
  call /gui/move_to/pose GUICamera \
    "pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: $4, y: $5, z: $6, w: $7}}"
}
case "${1:-}" in
  overview) look 0.1 -3.0 3.3  -0.2706 0.2706 0.6533 0.6533 ;;
  bin)      look -2.0 0.8 1.3   -0.2706 0.2706 0.6533 0.6533 ;;
  station)  look 1.7 -1.0 1.5   -0.1000 0.2203 0.4006 0.8838 ;;
  cart)
    call /gui/follow/offset Vector3d 'x: -0.9, y: 0, z: 0.9' >/dev/null
    call /gui/follow StringMsg "data: \"${2:-mobile}\"" ;;
  *) echo "usage: $0 overview|bin|station|cart [mobile2]"; exit 1 ;;
esac
