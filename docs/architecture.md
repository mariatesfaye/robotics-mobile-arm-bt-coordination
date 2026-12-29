# Architecture

One ROS 2 Humble system. Three namespaces. The behaviour tree is the only cross-robot coordinator.

## Namespaces

| Namespace | Owns |
|-----------|------|
| `/mobile` (and `/mobile2` in the extension) | diff-drive base, lidar, IMU, EKF, AMCL, Nav2, named-pose and dock action servers |
| `/arm` | UR5e, parallel gripper, MoveIt 2, station RGB-D camera, pose estimate, pick-and-place |
| `/mission` | order queue, BT executor, metrics, station mutex |

Fault-injection proxies sit in front of the public action names. `mission_bt` depends only on `mission_interfaces`.

## Actions the tree calls

- `/mobile/navigate_to_named_pose` — `part_bin_A`, `approach_dock`, `staging` (Nav2)
- `/mobile/dock_at_station` — fine alignment to `dock_frame`; checks the final error and backs out for another try when it is too large
- `/arm/estimate_part_pose` — same name in baseline (simulator truth) and system (depth camera) modes. Returns the part pose and a grasp pose.
- `/arm/pick_and_place` — pick at the grasp pose, place on `shelf/slot_*`

Internal servers (proxied): `/mobile/_internal/dock_at_station`, `/arm/_internal/pick_and_place`.

## One order

1. Drive to the part bin (Nav2). The part is put on the tray by a simulated loader (`/sim/load_part`).
2. Drive to the approach pose, then dock beside the arm.
3. The station camera looks at the tray. The arm estimates the part pose and a grasp.
4. The arm picks the part with friction only and places it in the shelf slot.
5. The mobile robot leaves for its staging place, also when the order failed.

A failed grasp repeats from step 3 with a new image, at most 3 times. A bad docking repeats step 2, at most 2 times.

## Mobile base

- **Localization:** wheel odometry and IMU are fused by `robot_localization` (`odom` → `base_link`); AMCL matches the lidar to the map (`map` → `odom`). No node reads the simulator pose for driving.
- **Map:** `src/sim_cell/maps/cell.pgm` was recorded with `slam_toolbox` while driving the cell. Record it again with `ros2 launch mobile_bringup mapping.launch.py`.
- **Navigation:** Nav2 with NavFn and DWB. `nav2_starter` brings the Nav2 nodes up. It replaces Nav2's lifecycle manager, which waits forever if a service reply gets lost during startup. The Dockerfile requires `tf2` 0.25.24 or newer: older versions can freeze Nav2 while it processes laser scans.
- **Two robots:** the lidar plane lies between the low base and the tray, so the robots see each other only as four thin posts. `peer_obstacles` marks the AMCL position of the other robot in each costmap. It runs only with more than one robot.
- **Docking:** a separate low-speed controller, because Nav2's goal tolerance is wider than the arm needs. It checks the lidar while driving to or from the dock and stands still as long as something is within 35 cm in its way.

## Arm

- **Motion:** MoveIt 2. OMPL RRT-Connect between dock and shelf, straight Cartesian lines for approach, lift and release. The planning scene contains the shelf, the docked robot and the held part. The held part is a generic cylinder that needs no part model; its lower face follows from the height of the grasp above the tray, plus 15 mm of clearance while the arm swings over the shelf edge.
- **Control:** `gz_ros2_control` with trajectory controllers for the arm and the gripper.
- **Grasp:** contact friction in the physics engine. The part is never attached to the gripper by software. The left finger holds its position and the right one squeezes with 40 N, which stands in for the mechanical coupling of a real parallel gripper; with two equal fingers the part wandered between them. The fingers touch the part with six round pads each: with flat fingers the simulated contact flickered between face and edge and the part jumped sideways in about 1 of 10 movements (13 of 140), with round pads in none of 120 (all three parts). If a part that lay at an angle turns flush between the fingers, the gripper follows it before it judges the grip. The gripper reads its own opening after closing, after lifting and before release, so an empty or slipped grasp is reported as `grasp_slip`.

## Part pose from depth

`src/part_perception/part_perception/pca_pose.py`: back-project the depth image, move it to the world frame, keep what stands on the tray, take the largest cluster, fit position and yaw with PCA, then search for two opposite edges the gripper can close on. There is no model of any part in it. A part resting on the tray has z up, so roll and pitch are fixed by the tray and x, y, z and yaw are measured.

## Frames

- `world` = `map` — cell frame
- `mobile/odom` → `mobile/base_link` → `mobile/base_footprint`, sensors, tray. The second robot has the same tree under `mobile2/`.
- `dock_frame` — fixed in the world
- `arm/station_base`, `arm/camera_link`, `arm/grasp_tcp` — from the station URDF
- `part_<id>_actual` — true pose from the simulator, used only for scoring
- `part_<id>` — baseline mode only (`use_ground_truth:=true`), so system mode cannot read the truth by mistake
- `shelf/slot_1` … `shelf/slot_3`

## Behaviour tree

`src/mission_bt/trees/process_order.xml`. Grasp recovery is `Retry(3)` around a `Fallback` whose recovery branch ends in `AlwaysFailure`, so pick-and-place really runs again. The dock budget is `Retry(2)`.

The tree is executed by the project's own Python engine, `src/mission_bt/mission_bt/engine.py`, which follows BehaviorTree.CPP v4 semantics for the nodes used here. The same XML is also loaded by the real BehaviorTree.CPP v4 (`ros2 run bt_xml_loader load_tree`), and `--prove-attempts` checks that both budgets mean the same there: a stub that always fails is entered exactly 3 times under `Retry(3)` and 2 times under `Retry(2)`. BehaviorTree.CPP does not run the mission.

Background: Colledanchise and Ögren, *Behavior Trees in Robotics and AI*; Colledanchise et al., ICRA 2019, on trees that extend themselves to recover from failure. Our recovery branches are written by hand.

## Two mobile robots (extension)

`process_order_multi.xml` wraps the station part of the order in `AcquireStation` / `ReleaseStation`. The lock is served first come, first served, is released only after the robot has left the dock, and is also released when an order fails. In the taxonomy of Gerkey and Matarić (IJRR 2004) this is single-task robots, single-robot tasks, assigned as orders arrive.

## Obstacles that are not on the map

`obstacles:=true` adds a crate on the direct way from bin to dock and a person who walks across the route. The robots get no information about them except their lidar. Nav2 plans around both; near the dock, where Nav2 is not used, the robot waits. The lidar sees legs rather than the whole body, so in this mode Nav2 keeps 0.40 m instead of 0.25 m. The person stops when a robot is right in front of them and otherwise pays it no attention.

It is a scored condition of its own (`obstacles`); the other conditions run without it.

## What is simulated and what is not

- Real in simulation: wheel drive, lidar, IMU and camera data, localization, planning, arm dynamics, contact friction.
- The markers for parts, bins and obstacles in RViz come from the simulator. They are for watching only; no robot node reads them.
- Simplified: loading a part at the bin is done by the simulator, since the title gives the arm to the station and not to the bin.
- The camera position is taken from the URDF. `ros2 run arm_bringup calibrate_camera` compares a camera estimate with the truth (limits 1 cm, 2°). That checks the chain of frames; real hardware would still need its own calibration.

## Lab reuse

EKF, SLAM and Nav2 configuration follow Lab 2, and the UR5e, MoveIt and friction gripper follow Lab 3. This project adds the behaviour-tree coordination, the part pose from depth, the action interfaces and the fault recovery.
