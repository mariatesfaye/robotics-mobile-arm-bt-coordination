#!/usr/bin/env bash
# Record a video of a running simulator (inside the container). Start it with
# headless:=true, then:
#   ./scripts/record_video.sh OUT.mp4 'COMMAND THAT RUNS WHILE RECORDING'
# Video time is simulation time, so it plays at real speed however slow the computer is.
# VIEW=overview|station picks the camera.
set -euo pipefail
OUT="$(realpath -m "$1")"; RUN="$2"
SHARE="$(ros2 pkg prefix --share sim_cell)"
export IGN_GAZEBO_RESOURCE_PATH="$SHARE/models:$(dirname "$(ros2 pkg prefix --share ur_description)")"
if [[ -e /dev/dxg && -e /usr/lib/wsl/lib/libd3d12.so ]]; then  # as _window_env() in demo_cell.launch.py
  export LIBGL_ALWAYS_SOFTWARE=0 GALLIUM_DRIVER=d3d12 MESA_EXTENSION_OVERRIDE=+GL_ARB_copy_image
  export LD_LIBRARY_PATH="/usr/lib/wsl/lib:${LD_LIBRARY_PATH:-}"
fi
case "${VIEW:-overview}" in
  overview) CAMERA='0.1 -4.6 3.6 0 0.65 1.571' ;;
  station) CAMERA='1.6 -1.7 1.9 0 0.6 1.0' ;;
  *) echo "VIEW must be overview or station"; exit 2 ;;
esac
CONFIG="$(mktemp --suffix=.config)"
# Only the older 3D view (GzScene3D) can be told to record from a script.
cat >"$CONFIG" <<X
<?xml version="1.0"?>
<window><width>1280</width><height>760</height></window>
<plugin filename="GzScene3D" name="3D View">
  <ignition-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property>
    <property type="string" key="state">docked</property></ignition-gui>
  <engine>ogre2</engine><scene>scene</scene>
  <ambient_light>0.4 0.4 0.4</ambient_light><background_color>0.8 0.85 0.9</background_color>
  <camera_pose>$CAMERA</camera_pose>
  <record_video><use_sim_time>true</use_sim_time><lockstep>false</lockstep><bitrate>6000000</bitrate></record_video>
</plugin>
X
ruby "$(command -v ign)" gazebo --force-version 6 -v 1 -g --gui-config "$CONFIG" >/tmp/record_gui.log 2>&1 &
GUI=$!
trap 'kill -9 $GUI 2>/dev/null || true; rm -f "$CONFIG"' EXIT
record() {
  ign service -s /gui/record_video --reqtype ignition.msgs.VideoRecord \
    --reptype ignition.msgs.Boolean --timeout 10000 --req "$1"
}
for _ in $(seq 60); do
  ign service -l 2>/dev/null | grep -q '^/gui/record_video$' && break
  sleep 1
done
sleep "${LOAD_SEC:-15}"  # robot meshes
mkdir -p "$(dirname "$OUT")"
record "start: true, format: \"mp4\", save_filename: \"$OUT\""
bash -c "$RUN" || echo "WARN the command failed"
sleep 2
record 'stop: true'
for _ in $(seq 30); do [[ -s "$OUT" ]] && break; sleep 1; done
sleep 2
ls -l "$OUT"
