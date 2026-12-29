# Mobile Robot + Arm Teamwork (Behaviour Trees)

MSc Artificial Intelligence — Robotics and Intelligent Systems, 2026/2027. Project 9.

A mobile robot carries parts to a UR5e station. The arm estimates each part's pose from a fixed station depth camera, picks the part with a friction gripper and places it on a shelf. A behaviour tree coordinates both robots through ROS 2 actions (namespaces `/mobile`, `/arm`, `/mission`) and recovers from a failed grasp or a bad docking. As an extension, a second mobile robot shares the station.

| Part | Built with |
|------|-----------|
| Simulator | Gazebo Fortress, ROS 2 Humble, in Docker |
| Mobile robot | wheel drive, lidar, IMU; `slam_toolbox` map, EKF, AMCL, Nav2, own docking controller |
| Arm | UR5e with parallel gripper, MoveIt 2, `gz_ros2_control` |
| Part pose | depth image, segmentation, PCA, grasp search; no part models |
| Coordination | behaviour tree, order queue, station lock |
| Evaluation | 5 conditions × 2 modes × 30 paired trials |

## Quick start

You need Docker (Docker Desktop on Windows). Nothing else is installed on your computer. On Windows use **Git Bash**, and run this line first in every new terminal:

```bash
export COMPOSE_FILE="docker-compose.yml;docker-compose.windows.yml"   # Windows only
```

Check that everything works, with one real order at the end (about 3 minutes after the build):

```bash
docker compose build                        # once, downloads several GB
./scripts/submit_from_host.sh build
./scripts/submit_from_host.sh quick
```

### Watch it

This opens the Gazebo and RViz windows. On Linux run `xhost +local:docker` first.

```bash
./scripts/submit_from_host.sh stop          # stop the simulator from the check above
./scripts/submit_from_host.sh shell
# inside the container:
./scripts/start_system.sh rviz:=true
```

The script runs `ros2 launch sim_cell system.launch.py use_ground_truth:=false` with the options you add, and starts again by itself if the simulated arm did not come up.

Send an order from a second terminal:

```bash
./scripts/ros2_in_docker.sh run mission_order_queue submit_order --part box --slot slot_1 --wait
```

Parts are only a few centimetres large. Move the Gazebo camera to see them (or scroll to zoom); RViz shows them too:

```bash
./scripts/view.sh cart        # follow the robot, the part lies on its tray
./scripts/view.sh station     # arm and shelf
./scripts/view.sh bin         # where the parts start
./scripts/view.sh overview
```

One order takes about 60 to 65 seconds of simulation time. Parts are `box`, `cylinder` and `l_bracket`; slots are `slot_1` to `slot_3`. On Windows the PC's graphics chip draws the windows. The simulated sensors are drawn by the processor, so other busy programs slow everything down. In RViz, `Colour` and `Depth` are off because showing the arm camera makes the simulator draw it all the time; tick them when you want to see the pictures. Cycle times stay comparable, because they are measured in simulation time.

More commands, including the evaluation: [runbook](docs/submission_runbook.md).

## Options

Add these to the `start_system.sh` or `ros2 launch` line:

```bash
use_ground_truth:=true      # baseline: grasp with the true part pose instead of the camera
num_mobiles:=2              # extension: second mobile robot, shared station
obstacles:=true             # a crate and a walking person that are not on the map
dock_offset_x:=0.12 dock_offset_yaw:=0.05    # generalization: dock in an offset pose
headless:=true rviz:=false  # no windows, much faster
```

With `obstacles:=true`, make the person stand on the docking spot. The robot waits until they leave (`data: false`):

```bash
./scripts/ros2_in_docker.sh service call /sim/block_dock std_srvs/srv/SetBool "{data: true}"
```

Make the next docking and grasp fail, to see the recovery:

```bash
./scripts/ros2_in_docker.sh service call /mission/inject_fault mission_interfaces/srv/InjectFault "{action_name: dock_at_station, fail_count: 1, failure_code: injected_dock_fail}"
./scripts/ros2_in_docker.sh service call /mission/inject_fault mission_interfaces/srv/InjectFault "{action_name: pick_and_place, fail_count: 1, failure_code: grasp_slip}"
```

## Packages

| Package | Role |
|---------|------|
| `mission_interfaces` | Actions, services and messages |
| `sim_cell` | World, models, bridge, launch files, simulated loader, true poses for scoring |
| `robot_descriptions` | Mobile robot URDF; UR5e station (official UR model, gripper, camera) |
| `mobile_bringup` | EKF, AMCL, Nav2, mapping, named poses, docking |
| `arm_bringup` | MoveIt configuration, controllers, pick-and-place, camera check |
| `part_perception` | True-pose and depth-pose servers behind the same action |
| `mission_order_queue` | Order queue and station lock |
| `mission_bt` | Behaviour trees and their engine. Does not depend on `fault_injection` |
| `bt_xml_loader` | Loads the same trees in the real BehaviorTree.CPP v4 as a check |
| `fault_injection` | Proxies in front of the public actions that can force a failure |
| `evaluation_runner` | Paired trials, scoring, flake log |

## Behaviour tree

`src/mission_bt/trees/process_order.xml`

- Docking: `Retry(2)` around approach and dock
- Grasp: `Retry(3)` around a `Fallback`. The recovery branch takes a new image or docks again, then ends in `AlwaysFailure` so the pick runs again

## Evaluation

5 conditions (nominal, offset docking, unseen part shape, injected fault, obstacles) × 2 modes (true pose, camera pose) × 30 trials, paired by seed.

```bash
./scripts/run_matrix.sh --dry-run    # list the trials
./scripts/run_matrix.sh --trials 5   # a smaller run
./scripts/run_matrix.sh              # everything, resumable
```

Results: [`docs/results.md`](docs/results.md). Method: [`docs/evaluation_protocol.md`](docs/evaluation_protocol.md). Design: [`docs/architecture.md`](docs/architecture.md).

## Tests without a simulator

```bash
python3 -m pytest -q
ros2 run bt_xml_loader load_tree --prove-attempts
```

## Why Gazebo Fortress

The course labs use Gazebo Harmonic. We measured both on this scene without a GPU, alternating runs:

| | Speed relative to real time (three measurements) |
|---|---|
| Fortress | 1.00, 1.27, 1.05 |
| Harmonic | 1.05, 1.17, 1.27 |

The difference is within the noise. Fortress is the version that ROS 2 Humble supports directly, with ready-made packages for the bridge and `gz_ros2_control`, so it was kept.

## References

- M. Colledanchise, P. Ögren, *Behavior Trees in Robotics and AI: An Introduction*, CRC Press, 2018.
- M. Colledanchise, D. Almeida, P. Ögren, "Towards Blended Reactive Planning and Acting using Behavior Trees", ICRA 2019.
- B. P. Gerkey, M. J. Matarić, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems", IJRR 23(9), 2004.
