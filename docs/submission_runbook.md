# Submission runbook

How to build, check, demonstrate and evaluate the system. Everything runs in Docker and logs to `eval_results/`, so you can stop and continue at any time.

Run the commands from the repository folder: on Linux in a terminal, on Windows in **Git Bash** with Docker Desktop running, after `export COMPOSE_FILE="docker-compose.yml;docker-compose.windows.yml"`. The scripts create a container named `robotics-eval`, which the others reuse.

## 1. Build (once, and after code changes)

```bash
docker compose build
./scripts/submit_from_host.sh build
```

## 2. Quick check: one real order

```bash
./scripts/submit_from_host.sh quick
```

This starts the simulator without a window, runs the smoke test and the behaviour-tree checks, then submits one order and waits for it. The last lines must show `success=True`.

| Log | Expect |
|-----|--------|
| `eval_results/smoke.log` | `ALL SMOKE CHECKS PASSED` |
| `eval_results/prove_attempts.log` | `PASS Retry(3)` and `PASS Retry(2)` |
| `eval_results/e2e/submit_order.log` | `success=True` |

Unit tests and tree checks alone: `./scripts/submit_from_host.sh gates`.

If something fails, search `eval_results/launch_headless.log` for `ERROR` or `process has died`.

After changing code, restart the running stack with `FORCE_LAUNCH=1 ./scripts/submit_from_host.sh launch`.

## 3. Demonstrate

See "Watch it" in the [README](../README.md) for the version with the Gazebo and RViz windows. Orders can also be sent from outside the container:

```bash
./scripts/ros2_in_docker.sh run mission_order_queue submit_order --part cylinder --slot slot_2 --wait
```

Record a video (inside the container, `./scripts/submit_from_host.sh shell`). Start the system in the background, wait until it is up, then record while an order runs:

```bash
./scripts/start_system.sh headless:=true rviz:=false obstacles:=true >/tmp/system.log 2>&1 &
source install/setup.bash
./scripts/record_video.sh eval_results/video/demo.mp4 'ros2 run mission_order_queue submit_order --part box --slot slot_1 --wait'
./scripts/stop_stack.sh
```

## 4. Evaluation

```bash
./scripts/submit_from_host.sh matrix-bg
tail -f eval_results/matrix.log
```

The script starts the simulator itself, all baseline cells first, then all system cells, each time without and then with obstacles. Run it again after an interruption: it skips trials already in `eval_results/trials.csv`. See [`evaluation_protocol.md`](evaluation_protocol.md) for the time it needs and for running fewer trials.

**Keep the computer awake.** On a laptop, plug it in, leave the lid open and switch off automatic sleep while it runs. Sleep pauses the simulation.

## 5. Results

```bash
./scripts/submit_from_host.sh results
```

This rewrites the tables in [`results.md`](results.md) from the CSV files. Then update [`submission_checklist.md`](submission_checklist.md).

## Other commands

```bash
./scripts/submit_from_host.sh status
./scripts/submit_from_host.sh stop      # stop the simulator
./scripts/submit_from_host.sh shell     # open a shell in the container
```
