"""
Launch the flight stack: camera and detector, target estimator, and mission.

Start the PX4 bridge (MicroXRCEAgent) and any bag recording separately, so
these nodes can be restarted without dropping the PX4 link or splitting a
recording.

    ros2 launch bringup flight.launch.py end:=transit target_lat:=37.8721 target_lon:=-122.2585

target_lat and target_lon override the coordinate in params_file; leave both
off to use the file's. The mission takes off takeoff_delay seconds after the
pilot arms.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mission_node(context):
    """Build the mission node, applying a target coordinate given on the command line."""
    overrides = {'end': LaunchConfiguration('end').perform(context)}
    given = {name: LaunchConfiguration(name).perform(context).strip()
             for name in ('target_lat', 'target_lon')}
    if any(given.values()):
        if not all(given.values()):
            raise RuntimeError('Give both target_lat and target_lon, or neither')
        for name, text in given.items():
            try:
                value = float(text)
            except ValueError:
                raise RuntimeError(f"{name} must be a number in degrees, not '{text}'")
            if not math.isfinite(value):
                raise RuntimeError(f'{name} must be a finite number of degrees')
            overrides[name] = value
    return [Node(
        package='mission',
        executable='mission',
        name='mission',
        # Later entries win, so the command line overrides the file
        parameters=[LaunchConfiguration('params_file'), overrides],
        output='screen')]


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
        DeclareLaunchArgument(
            'target_lat', default_value='',
            description='Target latitude in degrees; overrides params_file'),
        DeclareLaunchArgument(
            'target_lon', default_value='',
            description='Target longitude in degrees; overrides params_file'),

        # Camera and target detector, sharing one process
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'perception.launch.py'))),

        Node(
            package='estimation',
            executable='target_estimator',
            name='target_estimator',
            parameters=[params_file],
            output='screen'),

        OpaqueFunction(function=mission_node),
    ])
