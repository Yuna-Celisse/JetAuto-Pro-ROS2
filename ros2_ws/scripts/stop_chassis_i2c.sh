#!/usr/bin/env bash
set -euo pipefail
docker exec jetauto pkill -INT -f 'jetauto_chassis_i2c/chassis_i2c_node' >/dev/null 2>&1 || true
for _ in $(seq 1 50); do
  if ! docker exec jetauto pgrep -f 'jetauto_chassis_i2c/chassis_i2c_node' >/dev/null 2>&1; then
    echo "Stopped chassis I2C node"
    exit 0
  fi
  sleep .1
done
echo "Chassis I2C node did not stop within 5 seconds" >&2
exit 1
