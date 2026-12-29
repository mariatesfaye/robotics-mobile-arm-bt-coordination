# Results

The tables below are written by `scripts/fill_results_from_csv.py` from `eval_results/trials.csv` and `eval_results/flakes.csv`. Do not edit them by hand. Cells without trials show **TBD**.

<!-- BEGIN status -->
Scored trials: **300** of 300 planned (30 to 30 per cell, 30 planned). Excluded infrastructure flakes: **0**.
<!-- END status -->

Definitions (full version in [`evaluation_protocol.md`](evaluation_protocol.md)):

- **Baseline** grasps with the true part pose from the simulator. **System** grasps with the pose estimated from the depth camera. Everything else is identical, and both modes run the same seeds.
- **Completed** means the order finished *and* the part really rests on the shelf board within 5 cm of its slot. This is checked against the simulator, not reported by the robot.
- **Cycle time** is simulation time, from submitting the order to its end.

## Order completion rate

<!-- BEGIN completion -->
| Condition | Mode | Trials | Completed | Completion rate | 95 % interval |
|---|---|---|---|---|---|
| nominal | baseline | 30 | 30 | 100 % | 89-100 % |
| nominal | system | 30 | 30 | 100 % | 89-100 % |
| offset_dock | baseline | 30 | 30 | 100 % | 89-100 % |
| offset_dock | system | 30 | 30 | 100 % | 89-100 % |
| unseen_part | baseline | 30 | 30 | 100 % | 89-100 % |
| unseen_part | system | 30 | 30 | 100 % | 89-100 % |
| injected_fault | baseline | 30 | 30 | 100 % | 89-100 % |
| injected_fault | system | 30 | 30 | 100 % | 89-100 % |
| obstacles | baseline | 30 | 30 | 100 % | 89-100 % |
| obstacles | system | 30 | 30 | 100 % | 89-100 % |
<!-- END completion -->

## Placement error (mm, completed orders)

<!-- BEGIN placement -->
| Condition | Baseline mean | Baseline median | System mean | System median | Paired difference (mean) | Pairs |
|---|---|---|---|---|---|---|
| nominal | 4 | 4 | 4 | 3 | -0 | 30 |
| offset_dock | 4 | 3 | 4 | 4 | +0 | 30 |
| unseen_part | 6 | 4 | 23 | 23 | +17 | 30 |
| injected_fault | 3 | 3 | 4 | 4 | +1 | 30 |
| obstacles | 3 | 3 | 4 | 3 | +1 | 30 |
<!-- END placement -->

The paired difference is system minus baseline on the same seed. The bracket's estimated position is the centre of its visible area, while the error is measured from the origin of its 3D model, so `unseen_part` in system mode carries a fixed offset of about 23 mm that is a difference of definition, not a sensing error. For the same reason the bracket is set down turned by about 35 to 40° in that mode (see the protocol).

The bracket sometimes lands less accurately even with the true pose: 27 of the 30 baseline errors were at most 7 mm, the other three 21, 23 and 26 mm. In system mode the largest was 46 mm, close to the 50 mm limit. Measurements showed that a part can turn between the fingers of the simulated gripper, most of all the bracket (see "Known limit of the simulated grip" in the protocol). So the 100 % for this part has little margin.

## Cycle time (s, completed orders)

<!-- BEGIN cycle -->
| Condition | Mode | Median | Middle half (IQR) |
|---|---|---|---|
| nominal | baseline | 64 | 62-67 |
| nominal | system | 64 | 62-65 |
| offset_dock | baseline | 64 | 62-68 |
| offset_dock | system | 66 | 63-69 |
| unseen_part | baseline | 62 | 61-65 |
| unseen_part | system | 63 | 62-65 |
| injected_fault | baseline | 64 | 63-65 |
| injected_fault | system | 65 | 63-67 |
| obstacles | baseline | 67 | 64-70 |
| obstacles | system | 65 | 64-69 |
<!-- END cycle -->

## Completion after an injected fault

The proxy makes the first docking and the first grasp of every order fail. Recovered means the order completed with at most 2 docking attempts and 3 grasp attempts.

<!-- BEGIN fault -->
| Mode | Recovered | Recovery rate |
|---|---|---|
| baseline | 30 / 30 | 100 % |
| system | 30 / 30 | 100 % |
<!-- END fault -->

## Generalization

<!-- BEGIN generalization -->
| Test | Mode | Completion rate | Placement error median (mm) | Cycle time median (s) |
|---|---|---|---|---|
| nominal | baseline | 100 % | 4 | 64 |
| nominal | system | 100 % | 3 | 64 |
| offset_dock | baseline | 100 % | 3 | 64 |
| offset_dock | system | 100 % | 4 | 66 |
| unseen_part | baseline | 100 % | 4 | 62 |
| unseen_part | system | 100 % | 23 | 63 |
<!-- END generalization -->

## Obstacles

The same trials as `nominal`, with a crate and a walking person that are not on the map. Extra cycle time is obstacles minus nominal on the same seed.

<!-- BEGIN obstacles -->
| Mode | Completion without | Completion with obstacles | Extra cycle time, median (s) | Pairs | Closest to the person, median (m) | Closest of all trials (m) |
|---|---|---|---|---|---|---|
| baseline | 100 % | 100 % | +2 | 30 | 0.73 | 0.52 |
| system | 100 % | 100 % | +2 | 30 | 0.76 | 0.55 |
<!-- END obstacles -->

## Failures

<!-- BEGIN failures -->
No failed trials in the scored set.
<!-- END failures -->

## Earlier obstacle demonstrations (not scored)

Run with `obstacles:=true`: a crate and a walking person that are not on the map, camera mode. These demonstration runs from 2026-12-24 came before obstacles became a scored condition, with the slower arm. Logs: `eval_results/obstacles/`.

| Test | Orders delivered | Closest distance to the person (centre to centre) | Notes |
|---|---|---|---|
| One robot | 6 of 6 | 0.53-0.78 m | cycle 66-80 s, placement error 2-24 mm |
| Two robots | 3 of 3 | 0.61-0.79 m | a fourth order was never accepted: the test script sent it before the order queue was ready |
| Person stands on the dock for about 10 s | 1 of 1 | 0.56 m | the robot waited, then docked at the first attempt; cycle 86 s |
| Person stands on the dock for 60 s | 1 of 1 | 0.48 m | docking timed out, the behaviour tree retried and the second attempt succeeded; cycle 135 s. Run before the safety distance was widened |

The larger placement errors (23 and 24 mm) belong to the bracket, as explained above.
