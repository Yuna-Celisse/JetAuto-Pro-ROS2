#!/usr/bin/env bash
# Observation-only autonomous sorting pipeline in the existing ROS 2 container.
set -euo pipefail
CONTAINER="${JETAUTO_CONTAINER:-jetauto}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE="$SCRIPT_DIR/camera_capture_bridge.py"
BRIDGE_PIDS=()

cleanup() {
  trap - EXIT INT TERM
  for pid in "${BRIDGE_PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
  for pid in "${BRIDGE_PIDS[@]:-}"; do
    wait "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

pkill -TERM -f '[c]amera_capture_bridge.py' >/dev/null 2>&1 || true
python3 "$BRIDGE" --device /dev/jetauto-depth --port 8765 --jpeg-port 8775 &
BRIDGE_PIDS+=("$!")
python3 "$BRIDGE" --device /dev/jetauto-gripper --port 8766 --jpeg-port 8776 &
BRIDGE_PIDS+=("$!")
sleep .4
for pid in "${BRIDGE_PIDS[@]}"; do
  if ! kill -0 "$pid" >/dev/null 2>&1; then
    echo "Camera capture bridge failed to start" >&2
    exit 1
  fi
done

docker exec -i "$CONTAINER" bash -lc '
  set -e
  source /opt/ros/humble/setup.bash
  source /home/ubuntu/ros2_ws/install/setup.bash
  exec ros2 launch jetauto_task task.launch.py \
    enable_motion:=false arm_backend:=ros require_chassis_subscriber:=true
'
