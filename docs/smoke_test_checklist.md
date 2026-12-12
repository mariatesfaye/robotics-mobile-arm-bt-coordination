# Smoke test checklist (Phase 0.5)

Run after `ros2 launch sim_cell system.launch.py` (default `use_ground_truth:=true`, RViz on). Do not start the 240-trial matrix. Exit the scripted version with `scripts/run_smoke.sh`.

Bridged pose topic (ROS name): **`/world/cell/pose/info`**
Type: **`tf2_msgs/msg/TFMessage`**
Gazebo type: **`gz.msgs.Pose_V`**
Mapping: [`src/sim_cell/config/bridge.yaml`](../src/sim_cell/config/bridge.yaml)

## (a) Bridged Fortress pose stream alive

```bash
# Consumer name == bridge.yaml Pose_V ros_topic_name (fail this before hz):
PYTHONPATH=src/sim_cell python3 -c "
from sim_cell.oracle_frames import POSE_INFO_ROS_TOPIC, assert_consumer_matches_bridge
print(POSE_INFO_ROS_TOPIC, assert_consumer_matches_bridge())
"
ros2 topic info /world/cell/pose/info --verbose
timeout 8 ros2 topic hz /world/cell/pose/info --window 5
# Startup log from oracle_tf_publisher must contain:
#   resolved Pose_V subscription ROS topic=/world/cell/pose/info
```

**Pass:** `Type: tf2_msgs/msg/TFMessage` (the `gz.msgs.Pose_V` mapping). `average rate` is greater than 0. `ros2 topic echo /world/cell/pose/info --once` shows `child_frame_id` values that include the spawned models (look for `part_box`).

**Consumer name:** confirm the oracle subscription equals the ROS name in `bridge.yaml`'s Pose_V mapping. Constant `POSE_INFO_ROS_TOPIC` in [`src/sim_cell/sim_cell/oracle_frames.py`](../src/sim_cell/sim_cell/oracle_frames.py) must equal `ros_topic_name` for `gz.msgs.Pose_V` in [`src/sim_cell/config/bridge.yaml`](../src/sim_cell/config/bridge.yaml). `oracle_tf_publisher` logs `resolved Pose_V subscription ROS topic=...` at startup — that string must be `/world/cell/pose/info`. If smoke (a) hz passes but TF (b) is empty, the bridge and the subscriber are on different names.

**If (a) fails, check** [`src/sim_cell/config/bridge.yaml`](../src/sim_cell/config/bridge.yaml) (`ros_type_name: tf2_msgs/msg/TFMessage`, `gz_type_name: gz.msgs.Pose_V`, `gz_topic_name: /world/cell/pose/info`), that Fortress is the world named `cell`, and that `ros_gz_bridge` node `gz_bridge` is alive.

## (b) Oracle TF present

```bash
ros2 run tf2_ros tf2_echo world part_box
```

**Pass:** a repeating transform. Translation is near the bin spawn: about **(-2.0, 2.0, 0.28)** m (within ~0.2 m). This is `world → part_box` in baseline mode only (`use_ground_truth:=true`). The actual Gazebo pose is always on **`world → part_box_actual`**.

**If (b) fails, check** [`src/sim_cell/sim_cell/oracle_tf_publisher.py`](../src/sim_cell/sim_cell/oracle_tf_publisher.py) and that (a) is passing. If you launched `use_ground_truth:=false`, `part_box` is suppressed on purpose — echo `world part_box_actual` instead.

## (c) `use_sim_time` true on every node

```bash
python3 - <<'PY'
import subprocess
bad=[]
nodes=subprocess.check_output(['ros2','node','list'], text=True).split()
for n in nodes:
    p=subprocess.run(['ros2','param','get',n,'use_sim_time'], capture_output=True, text=True)
    line=(p.stdout or p.stderr).strip()
    if p.returncode!=0:
        continue
    if 'False' in line or line.endswith('false'):
        bad.append(n+' '+line)
print('\n'.join(bad) if bad else 'OK all use_sim_time true')
raise SystemExit(1 if bad else 0)
PY
```

**Pass:** prints `OK all use_sim_time true`. Any wall-clock node corrupts cycle time.

**If (c) fails, check** the launch file that starts that node (`use_sim_time` launch argument in [`src/sim_cell/launch/system.launch.py`](../src/sim_cell/launch/system.launch.py) / [`demo_cell.launch.py`](../src/sim_cell/launch/demo_cell.launch.py)) and that `/clock` is bridged in [`src/sim_cell/config/bridge.yaml`](../src/sim_cell/config/bridge.yaml).

## (d) One MoveIt goal in RViz for the UR5e

1. In RViz: **MotionPlanning** panel (Displays → add **MotionPlanning** if missing).
2. Planning Group: **manipulator** (or `ur_manipulator` if using `ur_moveit_config`).
3. Drag the interactive marker to a nearby pose (or set a random valid goal).
4. **Plan** then **Execute**.

**Pass:** RViz shows a planned path, Execute finishes without “Failed to find a solution” / “controller is taking too long”, and the UR5e in the scene moves (sim joint states change).

**If (d) fails, check** the MoveIt config package **`ur_moveit_config`** (apt, Humble) plus this workspace’s [`src/arm_bringup/srdf/ur5e_station.srdf`](../src/arm_bringup/srdf/ur5e_station.srdf) and [`src/arm_bringup/config/kinematics.yaml`](../src/arm_bringup/config/kinematics.yaml); then the ros2_control / gz_ros2_control configs [`src/arm_bringup/config/ros2_control.yaml`](../src/arm_bringup/config/ros2_control.yaml) and [`src/arm_bringup/config/gz_ros2_control.yaml`](../src/arm_bringup/config/gz_ros2_control.yaml) (Fortress joint command topics in [`src/sim_cell/models/station/model.sdf`](../src/sim_cell/models/station/model.sdf)).

## (e) Station RGB-D depth image in RViz

Exact topic: **`/arm/camera/depth_image`** (`sensor_msgs/msg/Image`)

In RViz: Displays → Image (already in [`src/sim_cell/rviz/cell.rviz`](../src/sim_cell/rviz/cell.rviz)) → Topic `/arm/camera/depth_image`.

```bash
timeout 8 ros2 topic hz /arm/camera/depth_image --window 5
ros2 topic info /arm/camera/depth_image
```

**Pass:** a depth image in RViz, `Type: sensor_msgs/msg/Image`, average rate > 0.

**If (e) fails, check** [`src/sim_cell/config/bridge.yaml`](../src/sim_cell/config/bridge.yaml) (`/arm/camera/depth_image` ← `/rgbd/depth_image`) and that the station SDF includes `rgbd_camera` ([`src/sim_cell/models/station/model.sdf`](../src/sim_cell/models/station/model.sdf)).
