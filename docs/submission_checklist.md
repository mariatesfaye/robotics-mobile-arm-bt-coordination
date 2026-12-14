# Submission checklist

Mark **DONE** only when the artifact exists. Do not tick a cell because the code path exists.

**Run locally:** [`submission_runbook.md`](submission_runbook.md) — `./scripts/submit_from_host.sh quick` then `matrix-bg` (Cursor agent disconnects on long Gazebo runs).

| Item | Artifact | Status |
|------|----------|--------|
| Unit tests (no ROS) | `eval_results/pytest.log` — `python3 -m pytest -q` | DONE (34 passed in Docker) |
| BT Retry prove-attempts | `eval_results/prove_attempts.log` | DONE (in `quick` or `./scripts/submit_from_host.sh gates`) |
| One end-to-end order verified | `eval_results/e2e/` run log and/or screenshot (RViz or Gazebo of a completed `box` → `slot_*` order) | TODO |
| Matrix CSV complete for all cells | `eval_results/trials.csv` with 8 × 30 = 240 **non-flake** rows (or a pre-registered reduced N, declared in this file) | TODO |
| `docs/results.md` populated | [`docs/results.md`](results.md) tables no longer TBD | TODO |
| Generalization cells populated | `offset_dock` and `unseen_part` (`l_bracket`) rows in `trials.csv` and in `docs/results.md`; frozen-estimator statement already in the protocol / results.md | TODO |
| Fault cell populated with recovery rate | `injected_fault` rows in `trials.csv`; recovery rate table in `docs/results.md` | TODO |
| Flake log present and denominator correct | `eval_results/flakes.csv`; completion rate uses pre-registered N=30; flakes excluded; system failures in | TODO |
| Smoke-test run logged | `eval_results/smoke.log` from `scripts/run_smoke.sh` (all five checks PASS) | DONE (after `./scripts/submit_from_host.sh quick`) |
| Honest-claims sentences present | [`docs/architecture.md`](architecture.md) (engine.py test-double + calibration); [`docs/evaluation_protocol.md`](evaluation_protocol.md) (`flakes.csv` exclusion log + N) | DONE |

Phase 3 tree-load gate (not a results claim): `python3 -m mission_bt.load_tree_v4` or `ros2 run bt_xml_loader load_tree <path>` prints PASS. Attempt-count gate (fault metric): `ros2 run bt_xml_loader load_tree --prove-attempts` (or `pytest src/mission_bt/test/test_engine.py`) — a stub that always returns FAILURE is entered exactly 3 times under `Retry(3)` and exactly 2 times under `Retry(2)`. `Retry` is a factory registration of `BT::RetryNode`, not a tag substitution.
