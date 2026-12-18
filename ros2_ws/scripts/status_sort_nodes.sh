#!/usr/bin/env bash
set -u
if docker exec jetauto pgrep -af 'jetauto_vision/camera_node|jetauto_vision/vision_node|jetauto_task/task_node'; then
  exit 0
fi
echo "vision/task nodes are stopped"
exit 1
