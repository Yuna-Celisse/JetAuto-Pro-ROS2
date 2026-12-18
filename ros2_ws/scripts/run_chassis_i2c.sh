#!/usr/bin/env bash
set -euo pipefail
docker exec -i "${JETAUTO_CONTAINER:-jetauto}" bash -lc '
  set -e
  source /opt/ros/humble/setup.bash
  source /home/ubuntu/ros2_ws/install/setup.bash
  exec ros2 launch jetauto_chassis_i2c chassis.launch.py
'
