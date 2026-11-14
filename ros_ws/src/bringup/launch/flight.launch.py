"""
Launch the flight stack: camera and detector, target estimator, and mission.

Start the PX4 bridge (MicroXRCEAgent) and any bag recording separately, so
these nodes can be restarted without dropping the PX4 link or splitting a
recording.

    ros2 launch bringup flight.launch.py end:=transit

The mission takes off takeoff_delay seconds after the pilot arms.
"""

import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for the whole flight stack."""
    bringup = get_package_share_directory('bringup')
    params_file = LaunchConfiguration('params_file')

    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup, 'config', 'flight.yaml'),
            description='Measurements and target coordinate for the estimator and mission'),
        DeclareLaunchArgument(
            'end',
            default_value='transit',
            choices=['transit', 'align', 'descend', 'land'],
            description='Where the flight stops (PLAN.md testing ladder steps 5 to 8)'),

        # Camera and target detector, sharing one process
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'perception.launch.py'))),

        Node(
            package='estimation',
            executable='target_estimator',
            name='target_estimator',
            parameters=[params_file],
            output='screen'),

        Node(
            package='mission',
            executable='mission',
            name='mission',
            parameters=[params_file, {'end': LaunchConfiguration('end')}],
            output='screen'),
    ])
