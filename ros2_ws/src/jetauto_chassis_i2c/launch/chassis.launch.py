import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('jetauto_chassis_i2c'),
        'config', 'chassis.yaml')
    return LaunchDescription([
        Node(
            package='jetauto_chassis_i2c',
            executable='chassis_i2c_node',
            name='jetauto_chassis_i2c',
            output='screen',
            parameters=[config],
        )
    ])
