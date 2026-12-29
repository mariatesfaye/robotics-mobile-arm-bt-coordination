# Evaluation protocol

Write results before claiming generalization.

## Conditions and modes

| Condition | What changes |
|-----------|----------------|
| `nominal` | Default dock pose, `box` or `cylinder` part |
| `offset_dock` | The robot docks ±0.10–0.15 m away in x and y and about 3° turned, same offset for both modes of a pair |
| `unseen_part` | `l_bracket` only. Same estimator and parameters. |
| `injected_fault` | Proxy fails the first dock attempt and the first grasp attempt |
| `obstacles` | The `nominal` trials again, with a crate and a walking person that are not on the map |

Modes:

- `baseline` — `/arm/estimate_part_pose` served from the true part pose
- `system` — same action, pose from the station depth pipeline

The behaviour tree XML is identical in every cell.

In every condition the part lands on the tray up to 3 cm off centre and up to 0.5 rad turned. The amount depends only on the seed, so both modes of a pair get the same.

## Unseen part (operational)

- Estimator parameters were set on `box` and `cylinder`.
- The test shape is `l_bracket`, an L made of two boxes, a different class from both.
- The same estimator node and parameters are used for all parts. It holds no part model.

**Limit of this claim.** The bracket was used while the gripper was being debugged, and the grasp search was changed from 15° to 5° yaw steps after seeing a skewed grasp on it. The change applies to every part, but the bracket is therefore an unseen *shape class* for the pose estimate and not a fully blind test. To make a blind test, add a new part model and run it without changing any code.

## Trial matrix

- Cell size: **30** trials per (condition, mode)
- Total scored trials: 5 × 2 × 30 = **300**
- Pairing: trial index `i` shares seed `s_i`, order (`part_id`, `shelf_slot`), part spawn pose, and (on `offset_dock`) the same offset sample. The pair differs only by mode.
- Report paired placement-error difference (system − baseline) on matched seeds.
- `obstacles` shares seeds, parts and slots with `nominal`, so the two are compared trial by trial. Two things differ: the crate and the person, and the wider safety distances Nav2 uses with `obstacles:=true` (see `architecture.md`). The person's position at the start of a trial is not controlled by the seed.
- Completion rate is successes / 30 in that cell.

Seeds are `1000 + trial_index` unless overridden in `evaluation_runner/config/protocol.yaml`.

## Duration

Measured on a 12-thread laptop without a usable graphics card, simulator without windows:

- One successful order usually takes 55 to 80 s of simulation time.
- One trial takes about 70 to 120 s of real time, including reset and scoring. All 300 trials take about 7 to 8 hours; 5 per cell (50 trials) take a little over an hour.
- Watchdog: 600 s of simulation time. If it fires without a failure code, the trial is a flake and is repeated.
- The run can be stopped and continued at any time.

## Success and placement error

An order is **completed** only if the robots report success *and* the simulator shows the part resting on the shelf board within **5 cm** of its slot. A robot that believes it succeeded but dropped the part is scored `misplaced`.

- Placement error is the horizontal distance from the true part pose (`part_<id>_actual`) to `shelf/slot_*`.
- Yaw error respects symmetry: half a turn for the box, any turn for the cylinder.
- For the bracket the camera sees the centre of the visible area, which lies about 23 mm from the origin of the 3D model. That offset is part of its placement error in system mode. Its yaw is measured along the longest direction of the visible area, not along a leg, so it stands about 35 to 40° turned on the shelf in system mode. Without a model of the part there is no other reference; yaw is logged but is not a success criterion.
- Dock error is measured against the pose the robot was told to dock at, so an offset docking is not counted as an error by itself. The limit is 8 cm.
- The true pose is used for scoring only. In system mode the baseline estimate frame `part_<id>` is not published.
- Report the paired placement-error difference (system − baseline) on matched seeds.

## Flake policy

`flakes.csv` is the exclusion log. The completion-rate denominator is the pre-registered N (30, or a pre-registered reduced N). Infrastructure flakes are recorded in `flakes.csv` and excluded from that denominator (re-run the same seed to fill N). System failures stay in the denominator.

Log a row in `flakes.csv` (`seed`, `condition`, `mode`, `reason`, `timestamp`). Exclude flakes from cycle-time statistics as well.

Infrastructure (flake):

- Fortress or `ros_gz_bridge` process died
- `controller_manager` inactive
- MoveIt planning scene empty or not answering
- Action server crash
- Watchdog with no system `failure_code`

System failures (count in the denominator):

- Grasp slip
- Planning failure with a live scene, or a pose out of reach
- Navigation failure
- Part not on its slot at the end (`misplaced`)
- Dock error beyond tolerance
- Retry budget exhausted (`dock_attempts` > 2 or `grasp_attempts` > 3)

## Fault metric

On `injected_fault` only:

- The proxy forces the first dock attempt and the first grasp attempt to fail.
- Success requires `dock_attempts` ≤ 2 and `grasp_attempts` ≤ 3 and a completed order.
- Completion after fault = successes / 30 in that cell.

## Per-trial log (`trials.csv`)

`trial_index`, `seed`, `order_id`, `part_id`, `shelf_slot`, `mode`, `condition`, `start`, `end`, `success`, `failure_code`, `placement_error_m`, `yaw_error_rad`, `dock_error_m`, `grasp_attempts`, `dock_attempts`, `flake`, `cycle_time`, `person_min_m`

`person_min_m` is the smallest distance between the centres of robot and person during the order, from the simulator (`obstacles` only). It is reported, not scored: the person's radius is 0.20 m and the robot reaches 0.19 to 0.29 m from its centre, so below about 0.49 m a touch is possible and below 0.39 m it is certain.

Cycle time: median and IQR over successes in the cell.

## How to run

```bash
./scripts/run_matrix.sh --dry-run      # list all trials, no simulator
./scripts/run_matrix.sh --trials 5     # first 5 trials of every cell
./scripts/run_matrix.sh                # all 30 per cell; continues where it stopped
python3 scripts/fill_results_from_csv.py
```

The script starts and stops the simulator itself, once per mode with and once without obstacles, and restarts it after an infrastructure flake. Results go to `eval_results/trials.csv` and `eval_results/flakes.csv`. A run with fewer than 30 trials per cell is a smaller experiment: `docs/results.md` states the real count and a 95 % interval.

## Known limit of the simulated grip

The gripper holds parts by simulated friction only; nothing is glued to it. In roughly 40 % of the measured grasps the part turned by more than 5° between the fingers, sometimes by up to 85° for the bracket, which is held far from its centre of mass. The part normally settles flat on the shelf, but the placement error can grow: the largest value measured was 47 mm, just inside the 50 mm limit. A stronger grip, higher friction, fewer finger pads, another contact solver setting and another collision detector setting were tried and did not remove it.

## Development history of the results

Earlier evaluation runs and the checks after them found faults in the software. Each time the fault was fixed and **all** trials were run again; `results.md` contains only the last run. The earlier rows are kept in `eval_results/`.

| Run | Delivered | What it showed |
|---|---|---|
| `before_shelf_fix/` | 23 of 24 | The held part could touch the shelf edge during the swing. MoveIt was told the part ended 4 mm higher than it does, and checked the path too coarsely. |
| `before_recovery_fix/` | 38 of 40 | A bracket lying at an angle was reported as lost although it was held, and the arm did not move away after a failed grasp. |
| `before_lidar_fix/` | 40 of 40 | The lidar did not reach the Nav2 costmaps, so the robot could not avoid obstacles missing from the map. None stood in the way during these trials. |
| `before_tf2_fix/` | 0 of 1, stopped | Nav2 froze for good in the first trial. The installed `tf2` 0.25.22 can deadlock when a laser scan and a transform arrive together (ros2/geometry2 #982). The thread dump is in the folder. The Dockerfile now installs 0.25.24 or newer. |
| `before_speedup/` | 40 of 40 | No failed trials, but the arm and the cart were slow, and time limits measured in real time could give up on a working robot when the computer was busy. Both were changed, and `obstacles` became a condition. |
| `before_grip_fix/` | 47 of 48, stopped | A box was reported as lost while it was still held. Only the limit for "lost" was changed, which was not enough. |
| `before_grip_fix/second/` | 41 of 42, stopped | The same with a cylinder. Measurement showed the cause: since the speed-up the part slid 3 to 12 mm between the fingers while the arm swung to the shelf. A loaded arm now accelerates at 0.4 instead of 0.8 of the limit (slide about 2 to 5 mm, swing 0.6 s longer), and "lost" means a finger gap below 0.5 mm (a held part shows 4 to 6 mm, an empty gripper 0 mm). |
| final (`trials.csv`) | 300 of 300 | No failed trials and no flakes, first complete run with 30 trials per cell. The run was paused once after trial 103 and continued later. |

The same seeds were used in every run. Trials 0 to 4 of each cell were seen many times during development. Trials 5 to 29 had been run before only for `nominal` and `offset_dock` in baseline mode, in the two stopped runs. All camera-mode trials from 5 on, and all of those with the bracket or injected faults, were new to the software. Nothing was changed after the final run.
