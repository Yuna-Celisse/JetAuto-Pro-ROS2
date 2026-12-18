import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('jetauto_task')
    vision_share = get_package_share_directory('jetauto_vision')
    config = os.path.join(share, 'config', 'task.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('arm_backend', default_value='ros'),
        DeclareLaunchArgument('require_chassis_subscriber', default_value='true'),
        DeclareLaunchArgument('start_vision', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                vision_share, 'launch', 'vision.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_vision')),
        ),
        Node(
            package='jetauto_task', executable='task_node',
            name='task_node', output='screen',
            parameters=[config, {
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'arm_backend': LaunchConfiguration('arm_backend'),
                'require_chassis_subscriber': ParameterValue(
                    LaunchConfiguration('require_chassis_subscriber'),
                    value_type=bool),
                'points_file': os.path.join(share, 'config', 'points.json'),
                'factory_file': os.path.join(share, 'config', 'factory-map.json'),
            }],
        ),
    ])
