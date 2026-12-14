# Submission runbook (run on your machine, not in Cursor agent)

Cursor agents time out on long Docker/Gazebo work. **You** run these commands in a normal terminal; everything logs to `eval_results/` so you can resume after disconnects.

## One-time setup

```bash
cd /path/to/robotics
docker compose build
docker compose run -d --name robotics-eval dev bash -c 'sleep infinity'
docker update --restart=unless-stopped robotics-eval
docker exec -w /ws robotics-eval bash -lc \
  'source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash'
```

Do **not** use GUI Gazebo in Docker without `xhost` — always use **headless** via the scripts below.

## Fast path (~10 minutes): code gates + smoke + one order

From the **host**:

```bash
./scripts/submit_from_host.sh quick
```

Check:

- `grep ALL_SMOKE eval_results/smoke.log` → `ALL SMOKE CHECKS PASSED`
- `cat eval_results/prove_attempts.log` → `PASS Retry(3)` and `PASS Retry(2)`
- `cat eval_results/e2e/submit_order.log` → should not say `submit_order not available`

Unit tests (no ROS):

```bash
docker exec -w /ws robotics-eval bash -lc 'source install/setup.bash && python3 -m pytest -q'
```

## Evaluation matrix (~12–18 hours)

System must stay up. Start the matrix in the **background**:

```bash
./scripts/submit_from_host.sh launch    # if not already running
./scripts/submit_from_host.sh matrix-bg
tail -f eval_results/matrix.log
```

Resumable: stop anytime; restart `matrix-bg` — it skips non-flake rows already in `eval_results/trials.csv`.

## After the matrix

```bash
./scripts/submit_from_host.sh results
```

This updates `docs/results.md` **only** from `eval_results/trials.csv` and `flakes.csv` (no invented numbers).

Then tick items in [`submission_checklist.md`](submission_checklist.md).

## Status without the agent

```bash
./scripts/submit_from_host.sh status
wc -l eval_results/trials.csv 2>/dev/null
```

## What is “submission-ready”?

| Layer | Requirement |
|-------|-------------|
| **Code** | `colcon build` + `pytest` + BT prove-attempts |
| **Bring-up** | `eval_results/smoke.log` all five checks PASS (headless) |
| **Demo** | `eval_results/e2e/submit_order.log` for `box` → `slot_1` |
| **Marks / protocol** | `eval_results/trials.csv` (240 non-flake rows) + filled `docs/results.md` |

The repo can be **implementation-ready** after the quick path; it is **fully submission-ready** only after the matrix and `results.md` are populated from CSV.