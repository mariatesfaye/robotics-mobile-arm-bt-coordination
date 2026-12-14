# Mobile Robot + Arm Teamwork (Behaviour Trees)

MSc Artificial Intelligence — Robotics and Intelligent Systems, 2026/2027.

A mobile robot carries parts to a UR5e station. The arm estimates each part’s pose from a **fixed station RGB-D camera** and places it on a shelf. A behaviour tree coordinates both robots through ROS 2 actions (namespaces `/mobile`, `/arm`, `/mission`) and recovers from a failed grasp or a bad dock.

**Pinned stack:** ROS 2 Humble + Gazebo Fortress. This host is Ubuntu 24.04; Humble is 22.04-only, so run inside the provided Docker image. Do not switch to Gazebo Harmonic (that is a Jazzy distro jump the labs do not support).

## What this repo contributes vs Lab 2

EKF (`robot_localization`) and SLAM/Nav2 patterns are reused from Lab 2, not re-derived. The contribution is BT coordination, depth-based 6-DOF pose, camera→arm calibration, and fault recovery.

## One-command bringup (in Docker)

```bash
xhost +local:docker   # GUI
docker compose build
docker compose run --rm dev bash
# inside the container:
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch sim_cell system.launch.py
```

Phase 0.5 smoke (launch already running, or pass `--launch`):

```bash
./scripts/run_smoke.sh
python3 -m mission_bt.load_tree_v4   # Phase 3: BT.CPP v4 XML parse gate
```

Headless evaluation cell:

```bash
ros2 launch sim_cell system.launch.py headless:=true use_ground_truth:=true
```

Submit an order:

```bash
ros2 run mission_order_queue submit_order --part box --slot slot_1
```

Baseline vs system pose (same tree, different `/arm/estimate_part_pose` server):

```bash
ros2 launch sim_cell system.launch.py use_ground_truth:=true    # oracle TF
ros2 launch sim_cell system.launch.py use_ground_truth:=false   # depth PCA
```

Generalization / extension:

```bash
# offset dock (test config only)
ros2 launch sim_cell system.launch.py dock_offset_x:=0.12 dock_offset_yaw:=0.05
# unseen L-bracket (never used in Phase 4 tuning)
ros2 launch sim_cell system.launch.py spawn_unseen:=true use_ground_truth:=false
# second mobile + station mutex
ros2 launch sim_cell system.launch.py num_mobiles:=2
```

**Submission (run locally — survives IDE/agent disconnect):** see [`docs/submission_runbook.md`](docs/submission_runbook.md).

```bash
chmod +x scripts/submit_from_host.sh scripts/submit.sh
./scripts/submit_from_host.sh quick       # ~10 min: launch + smoke + prove + one order
./scripts/submit_from_host.sh matrix-bg # ~12–18 h: 240 trials, resumable
./scripts/submit_from_host.sh results   # fill docs/results.md from CSV only
```

Evaluation batch (cell already running). `--dry-run` prints all 240 trials without Gazebo. Do not invent results; fill [`docs/results.md`](docs/results.md) from the CSVs.

```bash
./scripts/run_matrix.sh --dry-run
./scripts/run_matrix.sh
python3 -m evaluation_runner.summarize eval_results/trials.csv
```

Camera extrinsic check (Phase 1b):

```bash
ros2 run arm_bringup calibrate_camera --ros-args -p part_frame:=part_box
```

## Layout

See `docs/architecture.md` and `docs/evaluation_protocol.md`.

| Package | Role |
|---------|------|
| `mission_interfaces` | Actions/services (`NavigateToNamedPose`, `DockAtStation`, `EstimatePartPose`, `PickAndPlace`, `InjectFault`) |
| `sim_cell` | Fortress world, models, RGB-D bridge, oracle TF from `/world/cell/pose/info` |
| `robot_descriptions` | Generic diff-drive URDF; UR5e station URDF (manufacturer DH) |
| `mobile_bringup` | Nav2, static map, EKF, named-pose + internal dock servers |
| `arm_bringup` | UR5e commander, pick-and-place, camera calibration |
| `part_perception` | Oracle vs depth pose on the **same** action name |
| `mission_order_queue` | FIFO + station mutex; Phase 2 `orchestrator` kept for debug |
| `mission_bt` | XML trees + executor. **Does not depend on `fault_injection`.** |
| `fault_injection` | Transparent proxies in front of public action names |
| `evaluation_runner` | 240 paired trials, flake log |

Vendor UR5e description (official meshes / MoveIt config) is pinned in `robotics.repos`. The station SDF uses the same UR5e DH table so Fortress can run without downloading meshes.

## Behaviour tree (core)

`src/mission_bt/trees/process_order.xml`

- Dock budget: `Retry(2)` on `GoToStation`
- Grasp budget: `Retry(3)` around `Fallback`; recovery ends in `AlwaysFailure` so pick-and-place actually re-runs
- Injected-fault trials: proxy fails the first dock attempt and the first grasp attempt; success requires `dock_attempts ≤ 2` and `grasp_attempts ≤ 3`

## Evaluation

4 conditions × 2 modes × 30 trials = **240** scored trials, paired by seed. See `docs/evaluation_protocol.md`.

## Tests (no ROS required)

```bash
python3 -m pytest -q
```
