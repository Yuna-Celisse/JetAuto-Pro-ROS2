import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('jetauto_arm'), 'config', 'arm.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('mock', default_value='false'),
        DeclareLaunchArgument('state_rate_hz', default_value='1.0'),
        Node(
            package='jetauto_arm',
            executable='arm_node',
            name='arm_node',
            namespace='arm',
            output='screen',
            parameters=[config, {
                'mock': ParameterValue(LaunchConfiguration('mock'), value_type=bool),
                'state_rate_hz': ParameterValue(
                    LaunchConfiguration('state_rate_hz'), value_type=float),
            }],
        )
    ])
