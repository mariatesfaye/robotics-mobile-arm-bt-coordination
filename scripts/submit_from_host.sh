#!/usr/bin/env bash
# Run submission steps from the host — does not depend on the Cursor agent staying connected.
set -euo pipefail
export MSYS_NO_PATHCONV=1  # Git Bash on Windows would rewrite /ws
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
case "$(uname -s)" in
  MINGW* | MSYS* | CYGWIN*) export COMPOSE_FILE="docker-compose.yml;docker-compose.windows.yml" ;;
esac
STEP="${1:-help}"
CONTAINER="${ROBOTICS_EVAL_CONTAINER:-robotics-eval}"

ensure_container() {
  if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    return 0
  fi
  if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    docker start "$CONTAINER" >/dev/null
    return 0
  fi
  echo "Creating $CONTAINER (docker compose run -d) ..."
  docker compose run -d --name "$CONTAINER" dev bash -c 'sleep infinity'
  docker update --restart=unless-stopped "$CONTAINER" >/dev/null
}

run_in_container() {
  ensure_container
  docker exec -e "FORCE_LAUNCH=${FORCE_LAUNCH:-0}" -w /ws "$CONTAINER" \
    bash -lc "chmod +x scripts/*.sh && ./scripts/submit.sh $*"
}

stop_in_container() {
  ensure_container
  docker exec -w /ws "$CONTAINER" bash -lc './scripts/stop_stack.sh'
}

case "$STEP" in
  stop)
    stop_in_container
    ;;
  shell)
    ensure_container
    docker exec -it -w /ws "$CONTAINER" bash
    ;;
  build)
    ensure_container
    docker exec -w /ws "$CONTAINER" bash -lc \
      'source /opt/ros/humble/setup.bash && colcon build'
    ;;
  *)
    run_in_container "$STEP"
    ;;
esac
