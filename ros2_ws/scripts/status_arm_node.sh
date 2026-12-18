#!/usr/bin/env bash
set -u
echo "nvgetty=$(systemctl is-active nvgetty 2>/dev/null || true)"
if docker exec jetauto pgrep -af 'jetauto_arm.arm_node'; then
  exit 0
fi
echo "jetauto_arm node is stopped"
exit 1
