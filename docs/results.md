# Results

Fill **only** from `eval_results/trials.csv` and `eval_results/flakes.csv` after `scripts/run_matrix.sh`. Do not estimate or invent numbers. Cells that have not been run stay **TBD**.

Definitions match [`evaluation_protocol.md`](evaluation_protocol.md):

- **Completion rate** = successes / pre-registered N (N = 30 unless a reduced N is pre-registered). Infrastructure flakes are excluded from the denominator (`flakes.csv`); system failures stay in.
- **Placement error** = \(\|p_{\text{part\_actual}} - p_{\text{shelf slot}}\|\) in metres, from TF `part_<id>_actual` (not the oracle estimate). Paired difference is system − baseline on the same seed.
- **Cycle time** = median and IQR over **successes** in the cell (seconds).
- **Injected-fault recovery rate** = successes / 30 on `injected_fault`, with `dock_attempts` ≤ 2 and `grasp_attempts` ≤ 3.

N (pre-registered): **30** per condition × mode. Total scored trials: **240**.

## Completion rate (successes / 30)

| Condition | Mode | n_scored | n_registered | Successes | Completion rate |
|-----------|------|----------|--------------|-----------|-----------------|
| nominal | baseline | TBD | 30 | TBD | TBD |
| nominal | system | TBD | 30 | TBD | TBD |
| offset_dock | baseline | TBD | 30 | TBD | TBD |
| offset_dock | system | TBD | 30 | TBD | TBD |
| unseen_part | baseline | TBD | 30 | TBD | TBD |
| unseen_part | system | TBD | 30 | TBD | TBD |
| injected_fault | baseline | TBD | 30 | TBD | TBD |
| injected_fault | system | TBD | 30 | TBD | TBD |

## Placement error (m)

Mean and median over successes. Paired Δ = system − baseline on matched `seed`.

| Condition | Baseline mean | Baseline median | System mean | System median | Paired Δ mean (system − baseline) |
|-----------|---------------|-----------------|-------------|---------------|-----------------------------------|
| nominal | TBD | TBD | TBD | TBD | TBD |
| offset_dock | TBD | TBD | TBD | TBD | TBD |
| unseen_part | TBD | TBD | TBD | TBD | TBD |
| injected_fault | TBD | TBD | TBD | TBD | TBD |

## Cycle time (s)

Median and IQR over successes only.

| Condition | Mode | Median | IQR |
|-----------|------|--------|-----|
| nominal | baseline | TBD | TBD |
| nominal | system | TBD | TBD |
| offset_dock | baseline | TBD | TBD |
| offset_dock | system | TBD | TBD |
| unseen_part | baseline | TBD | TBD |
| unseen_part | system | TBD | TBD |
| injected_fault | baseline | TBD | TBD |
| injected_fault | system | TBD | TBD |

## Injected-fault recovery rate

Proxy fails the first dock attempt and the first grasp attempt. Recovered = success with `dock_attempts` ≤ 2 and `grasp_attempts` ≤ 3.

| Mode | Recovered / 30 | Recovery rate |
|------|----------------|---------------|
| baseline | TBD | TBD |
| system | TBD | TBD |

## Generalization

Estimator frozen in Phase 4 on `box` and `cylinder` only. `l_bracket` was not used during that tuning. Same estimator node and parameters; no re-tuning.

| Cell | Mode | Completion rate | Placement error median (m) | Cycle time median (s) |
|------|------|-----------------|----------------------------|------------------------|
| offset_dock | baseline | TBD | TBD | TBD |
| offset_dock | system | TBD | TBD | TBD |
| unseen_part (`l_bracket`) | baseline | TBD | TBD | TBD |
| unseen_part (`l_bracket`) | system | TBD | TBD | TBD |

## Flake log

Source: `eval_results/flakes.csv` (exclusion log). Count TBD until the matrix is run.

## Source files

- `eval_results/trials.csv`
- `eval_results/flakes.csv`
- Smoke log: `eval_results/smoke.log` (TODO until `scripts/run_smoke.sh` is run)
- End-to-end order log / screenshot: `eval_results/e2e/` (TODO)
