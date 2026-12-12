# Architecture

One ROS 2 Humble system. Three namespaces. Behaviour tree is the only cross-robot coordinator.

## Namespaces

| Namespace | Owns |
|-----------|------|
| `/mobile` (and `/mobile2` in the extension) | diff-drive, lidar, Nav2, named-pose and dock action servers |
| `/arm` | UR5e, gripper, station RGB-D, pose estimate, pick-and-place |
| `/mission` | order queue, BT executor, metrics, station mutex |

Fault-injection proxies sit in front of the public action names. `mission_bt` depends only on `mission_interfaces`.

## Actions the tree calls

- `/mobile/navigate_to_named_pose` — `part_bin_A`, `approach_dock`, `dock_pose`, `staging`
- `/mobile/dock_at_station` — fine alignment to `dock_frame`
- `/arm/estimate_part_pose` — same name in baseline (oracle TF) and system (depth) modes
- `/arm/pick_and_place` — pick at the estimated pose, place on `shelf/slot_*`

Internal servers (proxied): `/mobile/_internal/dock_at_station`, `/arm/_internal/pick_and_place`.

## Frames

- `world` / `map` — cell frame (static identity)
- `mobile/base_link` — Nav2, EKF if enabled
- `dock_frame` — static in world
- `arm/station_base` — pedestal
- `arm/camera_link` — station RGB-D; static calibrated TF to `arm/station_base`
- `world` → `part_<id>_actual` — Fortress `/world/cell/pose/info` (`gz.msgs.Pose_V`) via `ros_gz_bridge` (placement scoring in every mode)
- `world` → `part_<id>` — baseline estimate TF only (`use_ground_truth:=true`). Suppressed in system mode so scoring cannot read the oracle estimate.
- `shelf/slot_1` … `shelf/slot_3`

## Lab reuse

EKF and SLAM configuration follow Lab 2 (`robot_localization`, optional `slam_toolbox`). They are not re-derived. This project contributes BT coordination, depth-based 6-DOF pose, camera-to-arm calibration, and fault recovery.

## Behaviour tree

See `src/mission_bt/trees/process_order.xml`. Grasp recovery is `Retry(3)` around a `Fallback` whose recovery branch ends in `AlwaysFailure`, so BehaviorTree.CPP (and this workspace’s interpreter) re-runs pick-and-place. Dock budget is `Retry(2)`.

engine.py is a test double for BT.CPP v4 semantics; the real tree is validated by loading process_order.xml in the pinned BT.CPP v4 at first launch (Phase 3 gate). XML id `Retry` is a factory registration of `BT::RetryNode` (`num_attempts`); a stub that always fails is entered exactly 3 times under `Retry(3)` and exactly 2 times under `Retry(2)` (fault-metric budgets). That is not a substitution of `KeepRunningUntilFailure`.

## Calibration

Static TF `arm/camera_link` → `arm/station_base` from the station URDF. In sim the camera→arm extrinsic is authored from the URDF; the 1 cm / 2° check is a frame regression test, not an estimate. Hardware calibration is a separate step.
