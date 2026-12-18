#!/usr/bin/env bash
set -euo pipefail
for pattern in \
  'ros2 launch jetauto_task' \
  'ros2 launch jetauto_vision' \
  'jetauto_vision/camera_node' \
  'jetauto_vision/vision_node' \
  'jetauto_task/task_node'; do
  docker exec jetauto pkill -INT -f "$pattern" >/dev/null 2>&1 || true
done
for _ in $(seq 1 50); do
  if ! docker exec jetauto pgrep -f 'jetauto_vision/vision_node|jetauto_vision/camera_node|jetauto_task/task_node' >/dev/null 2>&1; then
    pkill -TERM -f '[c]amera_capture_bridge.py' >/dev/null 2>&1 || true
    echo "Stopped vision/task nodes"
    exit 0
  fi
  sleep .1
done
echo "Sort nodes did not stop within 5 seconds" >&2
exit 1
