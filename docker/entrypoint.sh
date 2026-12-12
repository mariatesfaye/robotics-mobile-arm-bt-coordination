#!/bin/bash
# Humble + Fortress entrypoint: source ROS, then model resource paths.
set -e

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f /ws/install/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /ws/install/setup.bash
fi

append_dir() {
  local var="$1"
  local dir="$2"
  [[ -d "$dir" ]] || return 0
  local cur="${!var:-}"
  case ":${cur}:" in
    *":${dir}:"*) ;;
    *) export "$var"="${dir}${cur:+:$cur}" ;;
  esac
}

for d in \
  /ws/install/sim_cell/share/sim_cell/models \
  /ws/src/sim_cell/models
do
  append_dir GZ_SIM_RESOURCE_PATH "$d"
  append_dir IGN_GAZEBO_RESOURCE_PATH "$d"
done

exec "$@"
