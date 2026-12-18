@echo off
echo Start ROS 2 board driver only when robot is stationary. Ctrl+C to exit.
ssh -t -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson "docker exec -it -u ubuntu jetauto bash -c 'test -c /dev/rrc || { echo NO_RRC; exit 1; }; if pgrep -f ^/usr/bin/python3.*ros_robot_controller/ros_robot_controller; then echo Already_running; exit 1; fi; source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && exec ros2 run ros_robot_controller ros_robot_controller'"
pause



