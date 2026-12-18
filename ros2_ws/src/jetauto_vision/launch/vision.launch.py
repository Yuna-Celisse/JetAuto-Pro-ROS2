import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('jetauto_vision'), 'config', 'vision.yaml')
    gripper_config = os.path.join(
        get_package_share_directory('jetauto_vision'),
        'config', 'gripper_vision.yaml')
    return LaunchDescription([
        Node(package='jetauto_vision', executable='camera_node',
             name='camera_node', output='screen', parameters=[config]),
        Node(package='jetauto_vision', executable='vision_node',
             name='vision_node', output='screen', parameters=[config]),
        Node(package='jetauto_vision', executable='camera_node',
             name='gripper_camera_node', output='screen',
             parameters=[gripper_config]),
        Node(package='jetauto_vision', executable='vision_node',
             name='gripper_vision_node', output='screen',
             parameters=[gripper_config]),
    ])
