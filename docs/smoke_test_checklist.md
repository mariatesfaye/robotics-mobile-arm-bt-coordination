# Smoke test checklist (Phase 0.5)

Checks that every part of the system is up before running orders. Takes about a minute.

```bash
ros2 launch sim_cell system.launch.py headless:=true use_ground_truth:=false    # terminal 1
./scripts/run_smoke.sh                                  # terminal 2
```

or both at once: `./scripts/run_smoke.sh --launch`. The script stops at the first failure and names the file to look at.

| Check | Pass means | If it fails, look at |
|-------|------------|----------------------|
| (a) Pose stream | `/world/cell/pose/info` is a `tf2_msgs/msg/TFMessage`, is publishing, and has the same name in [`oracle_frames.py`](../src/sim_cell/sim_cell/oracle_frames.py) and [`bridge.yaml`](../src/sim_cell/config/bridge.yaml) | the bridge node `gz_bridge` |
| (b) Scoring frame | `world` → `part_box_actual` exists. The frame `part_box` exists in baseline mode only | [`oracle_tf_publisher.py`](../src/sim_cell/sim_cell/oracle_tf_publisher.py) |
| (c) Simulation time | no node runs on wall-clock time, which would spoil the cycle times | the launch file of that node |
| (d) Arm | MoveIt `move_group` and the pick-and-place server run; three controllers are active | [`arm.launch.py`](../src/arm_bringup/launch/arm.launch.py), [`ros2_controllers.yaml`](../src/arm_bringup/config/ros2_controllers.yaml) |
| (d) Navigation | Nav2 `bt_navigator` is active on `/mobile`; AMCL and both costmaps receive the lidar | [`mobile.launch.py`](../src/mobile_bringup/launch/mobile.launch.py), [`nav2_params.yaml`](../src/mobile_bringup/config/nav2_params.yaml) |
| (e) Depth camera | `/arm/camera/depth_image` publishes images | [`bridge.yaml`](../src/sim_cell/config/bridge.yaml), the camera in [`ur5e_station.urdf.xacro`](../src/robot_descriptions/urdf/ur5e_station.urdf.xacro) |

## By eye, with the GUI

1. Gazebo: the robot, the bins, the arm on its pedestal and the shelf stand still.
2. RViz: the robot models sit where Gazebo shows them, and the depth image shows the dock area.
3. Submit an order and watch it: `ros2 run mission_order_queue submit_order --part box --slot slot_1`.

## Camera check

With `use_ground_truth:=false` and the box on a docked robot:

```bash
ros2 run arm_bringup calibrate_camera
```

It prints `EXTRINSIC OK` when the camera estimate is within 1 cm and 2° of the true pose.
