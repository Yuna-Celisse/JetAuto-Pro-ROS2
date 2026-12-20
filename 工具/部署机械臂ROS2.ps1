param(
    [string]$Address = '192.168.1.122',
    [string]$HostKeyAlias = '192.168.1.120',
    [switch]$NoService
)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$workspace = Join-Path $root 'ros2_ws'
$bundle = Join-Path $root 'work\jetauto_arm_ros2.tgz'
if (!(Test-Path -LiteralPath $workspace)) { throw '缺少 ros2_ws 工作区' }
if ($Address -notmatch '^192\.168\.1\.\d{1,3}$') { throw '请输入局域网 JetAuto 地址' }

New-Item -ItemType Directory -Force -Path (Split-Path $bundle -Parent) | Out-Null
tar.exe -czf $bundle -C $workspace src scripts README.md
if ($LASTEXITCODE -ne 0) { throw 'ROS 2 源码打包失败' }

$sshOptions = @(
    '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
    '-o', "HostName=$Address", '-o', "HostKeyAlias=$HostKeyAlias",
    '-o', 'StrictHostKeyChecking=yes'
)
$scpOptions = @(
    '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
    '-o', "HostName=$Address", '-o', "HostKeyAlias=$HostKeyAlias",
    '-o', 'StrictHostKeyChecking=yes'
)
& scp.exe @scpOptions $bundle 'jetson:/tmp/jetauto_arm_ros2.tgz'
if ($LASTEXITCODE -ne 0) { throw '源码复制到 Jetson 失败' }

$installService = if ($NoService) { 'false' } else { 'true' }
$remote = @'
set -e
rm -rf /tmp/jetauto_arm_deploy
mkdir -p /tmp/jetauto_arm_deploy
tar -xzf /tmp/jetauto_arm_ros2.tgz -C /tmp/jetauto_arm_deploy
docker exec jetauto mkdir -p /usr/local/lib/python3.10/dist-packages
if ! docker exec jetauto python3 -c 'import serial' >/dev/null 2>&1; then
  docker cp /usr/local/lib/python3.6/dist-packages/serial jetauto:/usr/local/lib/python3.10/dist-packages/
fi
if ! docker exec jetauto python3 -c 'import Jetson.GPIO' >/dev/null 2>&1; then
  docker cp /usr/lib/python3/dist-packages/Jetson jetauto:/usr/local/lib/python3.10/dist-packages/
fi
if ! docker exec jetauto python3 -c 'import smbus2' >/dev/null 2>&1; then
  docker cp /usr/local/lib/python3.6/dist-packages/smbus2 jetauto:/usr/local/lib/python3.10/dist-packages/
fi
for pkg in jetauto_arm_interfaces jetauto_arm jetauto_task_interfaces jetauto_vision jetauto_task jetauto_chassis_i2c; do
  docker exec jetauto mkdir -p /home/ubuntu/ros2_ws/src/$pkg
  docker cp /tmp/jetauto_arm_deploy/src/$pkg/. jetauto:/home/ubuntu/ros2_ws/src/$pkg/
done
docker exec jetauto bash -lc 'set -e; source /opt/ros/humble/setup.bash; cd /home/ubuntu/ros2_ws; colcon build --packages-select jetauto_arm_interfaces jetauto_arm jetauto_task_interfaces jetauto_vision jetauto_task jetauto_chassis_i2c --symlink-install'
mkdir -p /home/jetauto/ros2_arm
cp /tmp/jetauto_arm_deploy/scripts/*.sh /home/jetauto/ros2_arm/
cp /tmp/jetauto_arm_deploy/scripts/camera_capture_bridge.py /home/jetauto/ros2_arm/
chmod +x /home/jetauto/ros2_arm/*.sh
chmod +x /home/jetauto/ros2_arm/camera_capture_bridge.py
for file in /home/jetauto/ros2_arm/*.sh; do bash -n "$file"; done
if [ "__INSTALL_SERVICE__" = "true" ]; then
  if sudo -n systemctl cat jetauto-sort.service >/dev/null 2>&1; then
    sudo -n systemctl stop jetauto-sort.service || true
  fi
  sudo -n /home/jetauto/ros2_arm/stop_sort_nodes.sh >/dev/null 2>&1 || true
  if sudo -n systemctl cat jetauto-arm.service >/dev/null 2>&1; then
    sudo -n systemctl stop jetauto-arm.service || true
  else
    sudo -n /home/jetauto/ros2_arm/stop_arm_node.sh >/dev/null 2>&1 || true
  fi
  sleep 1
  if systemctl is-enabled start_app_node.service >/dev/null 2>&1; then
    sudo -n systemctl disable --now start_app_node.service
  fi
  sudo -n cp /tmp/jetauto_arm_deploy/scripts/99-jetauto-usb-camera.rules /etc/udev/rules.d/99-jetauto-usb-camera.rules
  sudo -n udevadm control --reload-rules
  sudo -n udevadm trigger --subsystem-match=video4linux --action=change
  sudo -n udevadm settle --timeout=5
  sudo -n cp /tmp/jetauto_arm_deploy/scripts/jetauto-arm.service /etc/systemd/system/jetauto-arm.service
  sudo -n cp /tmp/jetauto_arm_deploy/scripts/jetauto-sort.service /etc/systemd/system/jetauto-sort.service
  sudo -n cp /tmp/jetauto_arm_deploy/scripts/jetauto-chassis.service /etc/systemd/system/jetauto-chassis.service
  sudo -n systemctl daemon-reload
  sudo -n systemctl enable jetauto-arm.service
  sudo -n systemctl enable jetauto-sort.service
  sudo -n systemctl enable jetauto-chassis.service
  sudo -n systemctl start jetauto-arm.service
  sleep 5
  sudo -n systemctl is-active jetauto-arm.service
  sudo -n systemctl start jetauto-sort.service
  sleep 5
  sudo -n systemctl is-active jetauto-sort.service
  sudo -n systemctl restart jetauto-chassis.service
  sleep 3
  sudo -n systemctl is-active jetauto-chassis.service
fi
echo ROS2_DEPLOY_OK
'@
$remote = $remote.Replace('__INSTALL_SERVICE__', $installService)
& ssh.exe @sshOptions jetson $remote
if ($LASTEXITCODE -ne 0) { throw 'Jetson ROS 2 部署失败' }

