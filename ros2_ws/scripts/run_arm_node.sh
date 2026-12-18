#!/usr/bin/env bash
# Run the ROS 2 node inside the existing JetAuto Humble container.
# The host owns nvgetty because systemd is not available inside the container.
set -euo pipefail

CONTAINER="${JETAUTO_CONTAINER:-jetauto}"
restore_getty() {
  systemctl reset-failed nvgetty >/dev/null 2>&1 || true
  systemctl start nvgetty >/dev/null 2>&1 || true
}
trap restore_getty EXIT

systemctl stop nvgetty
docker exec -i "$CONTAINER" bash -lc '
  set -e
  source /opt/ros/humble/setup.bash
  source /home/ubuntu/ros2_ws/install/setup.bash
  exec python3 -m jetauto_arm.arm_node --ros-args -r __ns:=/arm
'
