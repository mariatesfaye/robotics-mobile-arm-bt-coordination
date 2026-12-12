# Evaluation protocol

Write results before claiming generalization. Do not tune on the unseen part.

## Conditions and modes

| Condition | What changes |
|-----------|----------------|
| `nominal` | Default dock pose, `box` or `cylinder` part |
| `offset_dock` | `dock_pose_offset` ±0.10–0.15 m and a few degrees, same seed as the pair |
| `unseen_part` | Mesh `l_bracket` only. Estimator frozen from Phase 4. |
| `injected_fault` | Proxy fails the first dock attempt and the first grasp attempt |

Modes:

- `baseline` — `/arm/estimate_part_pose` served from TF `world` → `part_<id>`
- `system` — same action, pose from the station depth pipeline

The behaviour tree XML is identical in every cell.

## Unseen part (operational)

A mesh whose shape class never appears in Phase 4 pose-estimator tuning.

- Tuning set: `box`, `cylinder` only. Do not load `l_bracket` during Phase 4.
- Test mesh: `l_bracket` (two-box L, a different class from box and cylinder).
- Same estimator node and parameters. No re-tuning. No extra ICP model fit on `l_bracket` beyond the generic PCA pipeline frozen in Phase 4.

## Trial matrix

- Cell size: **30** trials per (condition, mode)
- Total scored trials: 4 × 2 × 30 = **240**
- Pairing: trial index `i` shares seed `s_i`, order (`part_id`, `shelf_slot`), part spawn pose, and (on `offset_dock`) the same offset sample. The pair differs only by mode.
- Report paired placement-error difference (system − baseline) on matched seeds.
- Completion rate is successes / 30 in that cell.

Seeds are `1000 + trial_index` unless overridden in `evaluation_runner/config/protocol.yaml`.

## Duration

- Expected successful cycle at real-time factor ≈ 1: **3 minutes** wall clock (bin, dock, perceive, pick, place, stage).
- Watchdog: **6 minutes** wall clock. If it fires and the failure is not a recorded system result code, the trial is a flake.
- Expected scored runtime: 240 × 3 min ≈ **12 hours**.
- Budget: **18 hours** wall clock (scored set + ~15% flake re-runs and bringup). Run in batches. Do not shrink a cell below 30.

## Placement error

After release, compare the **actual** part pose to the target shelf slot (`shelf/slot_*`).

- Actual pose frame: `world` → `part_<id>_actual`, always published from the Fortress pose stream (`/world/cell/pose/info`, `gz.msgs.Pose_V` → `tf2_msgs/TFMessage`).
- Baseline estimate TF `world` → `part_<id>` is published only when `use_ground_truth:=true`. In system mode that estimate TF is **suppressed**, so placement error cannot silently read the oracle estimate.
- `evaluation_runner` overwrites `placement_error_m` / `yaw_error_rad` from `part_<id>_actual` vs the shelf frame. Pick-and-place uses the same `_actual` lookup.
- Report paired placement-error difference (system − baseline) on matched seeds.

## Flake policy

`flakes.csv` is the exclusion log. The completion-rate denominator is the pre-registered N (30, or a pre-registered reduced N). Infrastructure flakes are recorded in `flakes.csv` and excluded from that denominator (re-run the same seed to fill N). System failures stay in the denominator.

Log a row in `flakes.csv` (`seed`, `condition`, `mode`, `reason`, `timestamp`). Exclude flakes from cycle-time statistics as well.

Infrastructure (flake):

- Fortress or `ros_gz_bridge` process died
- `controller_manager` inactive
- MoveIt timeout or failure while the planning scene or robot state is empty/stale
- Action server crash
- Watchdog with no system `failure_code`

System failures (count in the denominator):

- Grasp slip
- Planning failure with a live scene
- Dock error beyond tolerance
- Retry budget exhausted (`dock_attempts` > 2 or `grasp_attempts` > 3)

## Fault metric

On `injected_fault` only:

- The proxy forces the first dock attempt and the first grasp attempt to fail.
- Success requires `dock_attempts` ≤ 2 and `grasp_attempts` ≤ 3 and a completed order.
- Completion after fault = successes / 30 in that cell.

## Per-trial log (`trials.csv`)

`trial_index`, `seed`, `order_id`, `part_id`, `shelf_slot`, `mode`, `condition`, `start`, `end`, `success`, `failure_code`, `placement_error_m`, `yaw_error_rad`, `dock_error_m`, `grasp_attempts`, `dock_attempts`, `flake`

Cycle time: median and IQR over successes in the cell.

## How to run

```bash
ros2 launch evaluation_runner protocol.launch.py \
  condition:=nominal mode:=baseline batch:=0
```

`evaluation_runner` writes `eval_results/trials.csv` and `eval_results/flakes.csv`.
