#!/usr/bin/env bash
# Start in the background and leave a readable log on the Jetson host.
set -euo pipefail
ROOT="${JETAUTO_ARM_DIR:-/home/jetauto/ros2_arm}"
mkdir -p "$ROOT"
if docker exec jetauto pgrep -f 'jetauto_arm.arm_node' >/dev/null 2>&1; then
  echo "jetauto_arm node is already running"
  exit 0
fi
rm -f "$ROOT/arm_node.exit"
nohup bash -c '
  ROOT="$1"
  "$ROOT/run_arm_node.sh"
  code=$?
  echo "$code" > "$ROOT/arm_node.exit"
  exit "$code"
' _ "$ROOT" >"$ROOT/arm_node.log" 2>&1 </dev/null &
echo $! >"$ROOT/arm_node.pid"
echo "Started jetauto_arm node, log: $ROOT/arm_node.log"
