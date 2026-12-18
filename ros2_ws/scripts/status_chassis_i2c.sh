#!/usr/bin/env bash
set -u
if docker exec jetauto pgrep -af 'jetauto_chassis_i2c/chassis_i2c_node'; then
  exit 0
fi
echo "chassis I2C node is stopped"
exit 1
