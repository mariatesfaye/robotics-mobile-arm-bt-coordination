#!/usr/bin/env bash
# Phase 0.5 probes. Does not run the matrix or require the BT to tick an order.
# Default: system.launch.py must already be running.
#   ./scripts/run_smoke.sh --launch   starts it headless, then probes.
set -o pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LAUNCH=0
TIMEOUT_HZ=25
failed=0

pass() { echo "PASS $1"; }
fail() { echo "FAIL $1"; echo "  $2"; failed=1; }

# With use_sim_time, ros2 topic hz often reports 0 while messages still flow; require two --once samples.
stream_ok() {
  local topic="$1"
  timeout "$TIMEOUT_HZ" ros2 topic echo "$topic" --once --qos-reliability reliable >/dev/null 2>&1 \
    && timeout "$TIMEOUT_HZ" ros2 topic echo "$topic" --once --qos-reliability reliable >/dev/null 2>&1 \
    || { timeout "$TIMEOUT_HZ" ros2 topic echo "$topic" --once >/dev/null 2>&1 \
      && timeout "$TIMEOUT_HZ" ros2 topic echo "$topic" --once >/dev/null 2>&1; }
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --launch) LAUNCH=1; shift ;;
    --timeout) TIMEOUT_HZ="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: $0 [--launch] [--timeout SEC]"
      exit 0
      ;;
    *) echo "unknown arg $1"; exit 2 ;;
  esac
done

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f "$ROOT/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/install/setup.bash"
fi

if ! command -v ros2 >/dev/null 2>&1; then
  echo "FAIL ros2 not on PATH (run inside the Humble Docker image)"
  exit 1
fi

LAUNCH_PID=""
cleanup() {
  if [[ -n "${LAUNCH_PID}" ]]; then
    kill "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

if [[ "$LAUNCH" -eq 1 ]]; then
  echo "Starting ros2 launch sim_cell system.launch.py headless:=true rviz:=false"
  ros2 launch sim_cell system.launch.py headless:=true rviz:=false use_ground_truth:=true &
  LAUNCH_PID=$!
  echo "Waiting for /world/cell/pose/info to publish (not just exist) ..."
  for _ in $(seq 1 90); do
    if timeout 4 ros2 topic echo /world/cell/pose/info --once --qos-reliability reliable >/dev/null 2>&1 \
      || timeout 4 ros2 topic echo /world/cell/pose/info --once >/dev/null 2>&1; then
      break
    fi
    sleep 2
  done
fi

# --- (a) ---
# Static: oracle consumer name == bridge.yaml Pose_V ros_topic_name (no ROS required).
if ! PYTHONPATH="$ROOT/src/sim_cell${PYTHONPATH:+:$PYTHONPATH}" python3 - <<'PY'
import sys
from sim_cell.oracle_frames import POSE_INFO_ROS_TOPIC, assert_consumer_matches_bridge
mapped = assert_consumer_matches_bridge()
print(f"oracle_frames.POSE_INFO_ROS_TOPIC={POSE_INFO_ROS_TOPIC} bridge.yaml ros_topic_name={mapped}")
if mapped != POSE_INFO_ROS_TOPIC:
    sys.exit(1)
PY
then
  fail "(a) oracle subscription name != bridge.yaml Pose_V ros_topic_name" \
    "src/sim_cell/sim_cell/oracle_frames.py POSE_INFO_ROS_TOPIC vs src/sim_cell/config/bridge.yaml"
  exit 1
fi
pass "(a) oracle_frames.py topic == bridge.yaml Pose_V ros_topic_name"

A_TOPIC="/world/cell/pose/info"
INFO="$(ros2 topic info "$A_TOPIC" --verbose 2>/dev/null || true)"
if echo "$INFO" | grep -q 'tf2_msgs/msg/TFMessage'; then
  if stream_ok "$A_TOPIC"; then
    pass "(a) bridged $A_TOPIC is tf2_msgs/TFMessage (gz.msgs.Pose_V) and publishing"
  else
    fail "(a) topic type ok but no messages" "check src/sim_cell/config/bridge.yaml, Fortress world cell, and /clock"
  fi
else
  fail "(a) $A_TOPIC missing or not tf2_msgs/msg/TFMessage" "check src/sim_cell/config/bridge.yaml (gz.msgs.Pose_V -> tf2_msgs/msg/TFMessage)"
fi
if [[ "$failed" -eq 1 ]]; then exit 1; fi

# --- (b) ---
ECHO="$(timeout 12 ros2 run tf2_ros tf2_echo world part_box 2>/dev/null | head -n 40 || true)"
if echo "$ECHO" | grep -qi 'Translation'; then
  pass "(b) tf2_echo world part_box printed a Translation (expect ~ -2, 2, 0.28 m at spawn)"
else
  fail "(b) no world -> part_box" "check src/sim_cell/sim_cell/oracle_tf_publisher.py (use_ground_truth:=true). Actual pose is world -> part_box_actual"
  exit 1
fi

# --- (c) ---
BAD="$(python3 - <<'PY'
import subprocess, sys
bad=[]
try:
    nodes=subprocess.check_output(['ros2','node','list'], text=True, stderr=subprocess.DEVNULL).split()
except Exception as e:
    print('cannot list nodes:', e)
    sys.exit(2)
for n in nodes:
    if n.startswith('/_') or 'ros2cli' in n:
        continue
    try:
        p=subprocess.run(['ros2','param','get',n,'use_sim_time'], capture_output=True, text=True, timeout=2)
    except subprocess.TimeoutExpired:
        continue
    out=(p.stdout or '') + (p.stderr or '')
    if p.returncode != 0:
        continue
    if 'False' in out.split('use_sim_time')[-1] or out.strip().endswith('false'):
        # param get prints "Boolean value is: False"
        if 'False' in out or 'false' in out.split()[-1:]:
            if 'Boolean value is: False' in out or out.strip().endswith('False'):
                bad.append(n)
print('\n'.join(bad))
sys.exit(1 if bad else 0)
PY
)"
C_RC=$?
if [[ $C_RC -eq 0 ]]; then
  pass "(c) no node reports use_sim_time False"
else
  fail "(c) wall-clock node(s)" "$BAD"
  echo "  check system.launch.py / demo_cell.launch.py and /clock in src/sim_cell/config/bridge.yaml"
  exit 1
fi

# --- (d) ---
NODES="$(ros2 node list 2>/dev/null || true)"
ACTIONS="$(ros2 action list 2>/dev/null || true)"
if echo "$NODES" | grep -qE 'move_group|pick_place_server' \
  || echo "$ACTIONS" | grep -Eq 'move_action|move_group|pick_and_place'; then
  pass "(d) arm motion interface is up (move_group and/or /arm/pick_and_place)"
else
  fail "(d) move_group / pick_and_place not running (RViz MotionPlanning cannot execute a UR5e goal)" \
    "check MoveIt package ur_moveit_config and src/arm_bringup/srdf/ur5e_station.srdf, src/arm_bringup/config/kinematics.yaml; controllers: src/arm_bringup/config/ros2_control.yaml and src/arm_bringup/config/gz_ros2_control.yaml; live action /arm/pick_and_place"
  exit 1
fi

# --- (e) ---
E_TOPIC="/arm/camera/depth_image"
EINFO="$(ros2 topic info "$E_TOPIC" 2>/dev/null || true)"
if echo "$EINFO" | grep -q 'sensor_msgs/msg/Image'; then
  if stream_ok "$E_TOPIC"; then
    pass "(e) $E_TOPIC is sensor_msgs/Image and publishing — RViz Image display should show depth"
  else
    fail "(e) topic exists but no depth frames" "check src/sim_cell/config/bridge.yaml (/arm/camera/depth_image <- /rgbd/depth_image) and station rgbd_camera in src/sim_cell/models/station/model.sdf"
    exit 1
  fi
else
  fail "(e) $E_TOPIC missing" "check src/sim_cell/config/bridge.yaml and src/sim_cell/models/station/model.sdf rgbd_camera"
  exit 1
fi

echo "ALL SMOKE CHECKS PASSED"
exit 0
