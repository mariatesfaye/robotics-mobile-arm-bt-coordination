# Submission checklist

Tick an item only when its artifact exists on this machine. `eval_results/` is not in git, so attach the files you want to hand in. How to produce each one: [`submission_runbook.md`](submission_runbook.md).

| Item | Artifact | Status |
|------|----------|--------|
| Unit tests | `eval_results/pytest.log` | done |
| Retry budgets in BehaviorTree.CPP | `eval_results/prove_attempts.log` | done |
| Smoke test | `eval_results/smoke.log` ends with `ALL SMOKE CHECKS PASSED` | done |
| One order from start to end, camera mode | `eval_results/e2e/submit_order.log` shows `success=True` | done |
| Evaluation trials | `eval_results/trials.csv`; planned 300 | done: 300 of 300 (30 per cell) |
| Results tables | [`results.md`](results.md), written from the CSV | done, 30 trials per cell |
| Generalization results | `offset_dock` and `unseen_part` in `results.md` | done, 30 trials per cell |
| Fault recovery results | `injected_fault` in `results.md` | done, 30 trials per cell |
| Flake log | `eval_results/flakes.csv` (missing means none) | done: none in the final run |
| Extension: two mobile robots | log or video of a `num_mobiles:=2` run | done: `eval_results/two_robots/`, also with injected grasp failures; video `eval_results/video/two_robots_obstacles.mp4` |
| Extra: crate and walking person (`obstacles:=true`) | `obstacles` in `results.md`; same video | done, 30 trials per cell |

## Claims to keep accurate in the report

- The mission runs on the project's Python tree engine. BehaviorTree.CPP v4 loads the same XML and confirms the retry counts; it does not run the mission.
- Loading a part at the bin is done by the simulator.
- The bracket was seen during development, see "Unseen part" in [`evaluation_protocol.md`](evaluation_protocol.md).
- The gripper holds parts by simulated friction, and a part can turn between the fingers, see "Known limit of the simulated grip" in the protocol.
- Report the real number of trials per cell and the interval, not only the percentage.
