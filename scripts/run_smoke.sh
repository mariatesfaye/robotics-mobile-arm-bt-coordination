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

# A freshly started ros2 daemon needs a few seconds before it knows all topics.
topic_info() {
  local info=""
  for _ in $(seq 1 10); do
    info="$(ros2 topic info "$@" 2>/dev/null || true)"
    if echo "$info" | grep -q '^Type:'; then break; fi
    sleep 1
  done
  echo "$info"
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
  ros2 launch sim_cell system.launch.py headless:=true rviz:=false use_ground_truth:=false &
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
INFO="$(topic_info "$A_TOPIC" --verbose)"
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
# The true pose is published in both modes; world -> part_box exists in baseline mode only.
ECHO="$(timeout 12 ros2 run tf2_ros tf2_echo world part_box_actual 2>/dev/null | head -n 40 || true)"
if echo "$ECHO" | grep -qi 'Translation'; then
  pass "(b) true part pose in TF (world -> part_box_actual), used for scoring"
else
  fail "(b) no world -> part_box_actual" "check src/sim_cell/sim_cell/oracle_tf_publisher.py"
  exit 1
fi

# --- (c) ---
BAD="$(timeout 90 python3 - <<'PY'
import sys
import time

import rclpy
from rcl_interfaces.srv import GetParameters

rclpy.init()
me = rclpy.create_node('smoke_sim_time')
end = time.time() + 4.0
while time.time() < end:  # discover the running nodes
    rclpy.spin_once(me, timeout_sec=0.1)
asked = {}
for name, ns in me.get_node_names_and_namespaces():
    full = f"{ns.rstrip('/')}/{name}"
    if name.startswith('_') or 'ros2cli' in name or name == 'smoke_sim_time':
        continue
    client = me.create_client(GetParameters, f'{full}/get_parameters')
    if client.wait_for_service(timeout_sec=0.5):
        asked[full] = client.call_async(GetParameters.Request(names=['use_sim_time']))
end = time.time() + 20.0
while time.time() < end and not all(f.done() for f in asked.values()):
    rclpy.spin_once(me, timeout_sec=0.1)
answers = {n: f.result().values for n, f in asked.items() if f.done() and f.result()}
# clock_throttle produces /clock; gz_ros2_control is stepped by the simulator itself.
exempt = ('/clock_throttle', '/arm/gz_ros2_control')
bad = [n for n, v in answers.items() if v and not v[0].bool_value and n not in exempt]
print('\n'.join(bad))
print(f'{len(answers)} nodes answered', file=sys.stderr)
sys.exit(1 if bad or len(answers) < 10 else 0)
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
if echo "$NODES" | grep -q '/arm/move_group' && echo "$NODES" | grep -q '/arm/pick_place_server'; then
  pass "(d) MoveIt move_group and the pick-and-place server are running"
else
  fail "(d) MoveIt move_group or pick_place_server is not running" "check src/arm_bringup/launch/arm.launch.py and the launch log"
  exit 1
fi
PROBE="$(timeout 80 python3 - <<'PY'
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState

rclpy.init()
node = rclpy.create_node('smoke_probe')


def ask(kind, name):
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=20.0):
        return None
    future = client.call_async(kind.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    return future.result()


res = ask(ListControllers, '/arm/controller_manager/list_controllers')
print('controllers', sum(c.state == 'active' for c in res.controller) if res else 0)
res = ask(GetState, '/mobile/bt_navigator/get_state')
print('nav2', res.current_state.label if res else 'no_answer')
# AMCL and both costmaps must listen, otherwise the robot drives without seeing obstacles.
# A new node learns about the others over a few seconds, so give it time.
end = time.time() + 15
while node.count_subscribers('/mobile/scan') < 3 and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.2)
print('scan', node.count_subscribers('/mobile/scan'))
PY
)"
if echo "$PROBE" | grep -q '^controllers 3$'; then
  pass "(d) arm controllers active: joint states, arm trajectory, gripper"
else
  fail "(d) arm controllers not all active: $PROBE" "check src/arm_bringup/config/ros2_controllers.yaml and the gz_ros2_control plugin in ur5e_station.urdf.xacro"
  exit 1
fi
if echo "$PROBE" | grep -q '^nav2 active$'; then
  pass "(d) Nav2 is active on /mobile"
else
  fail "(d) Nav2 is not active on /mobile: $PROBE" "check src/mobile_bringup/launch/mobile.launch.py and nav2_params.yaml"
  exit 1
fi
if echo "$PROBE" | grep -qE '^scan ([3-9]|[1-9][0-9])'; then
  pass "(d) the lidar reaches AMCL and both costmaps"
else
  fail "(d) a costmap does not receive /mobile/scan: $PROBE" "check the obstacle_layer topics in src/mobile_bringup/config/nav2_params.yaml"
  exit 1
fi

# --- (e) ---
E_TOPIC="/arm/camera/depth_image"
EINFO="$(topic_info "$E_TOPIC")"
if echo "$EINFO" | grep -q 'sensor_msgs/msg/Image'; then
  if stream_ok "$E_TOPIC"; then
    pass "(e) $E_TOPIC is sensor_msgs/Image and publishing — RViz Image display should show depth"
  else
    fail "(e) topic exists but no depth frames" "check src/sim_cell/config/bridge.yaml and the camera in src/robot_descriptions/urdf/ur5e_station.urdf.xacro"
    exit 1
  fi
else
  fail "(e) $E_TOPIC missing" "check src/sim_cell/config/bridge.yaml and the camera in src/robot_descriptions/urdf/ur5e_station.urdf.xacro"
  exit 1
fi

echo "ALL SMOKE CHECKS PASSED"
exit 0
