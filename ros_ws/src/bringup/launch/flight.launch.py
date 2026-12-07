"""
Launch the flight stack: camera and detector, target estimator, and mission.

Start the PX4 bridge (MicroXRCEAgent) and any bag recording separately, so
these nodes can be restarted without dropping the PX4 link or splitting a
recording.

    ros2 launch bringup flight.launch.py end:=transit target_lat:=37.8721 target_lon:=-122.2585

target_lat and target_lon override the coordinate in params_file; leave both
off to use the file's. The mission takes off takeoff_delay seconds after the
pilot arms.

With end:=land, after landing on the target the mission opens the claw, then
arms again, flies back to where the pilot armed, and lands there. Turn either
off with release_after_landing:=false or return_after_landing:=false (or in
params_file). Opening the claw adds the gripper node.

Given a pickup coordinate too (pickup_lat and pickup_lon, here or in
params_file), the drone first picks up the box from its GCP, then lands on
the target and lets go of it. That adds the pickup detector, a second
target estimator for the box (pickup_estimator), and the gripper node.
pickup_end sets how far the pickup goes; end then applies to the target.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

PICKUP_ENDINGS = ['transit', 'align', 'descend', 'land', 'grip', 'deliver']


def coordinate_overrides(context, names):
    """Read a lat/lon pair from the command line: {} if neither is given."""
    given = {name: LaunchConfiguration(name).perform(context).strip() for name in names}
    if not any(given.values()):
        return {}
    if not all(given.values()):
        raise RuntimeError(f'Give both {names[0]} and {names[1]}, or neither')
    overrides = {}
    for name, text in given.items():
        try:
            value = float(text)
        except ValueError:
            raise RuntimeError(f"{name} must be a number in degrees, not '{text}'")
        if not math.isfinite(value):
            raise RuntimeError(f'{name} must be a finite number of degrees')
        overrides[name] = value
    return overrides


def flag_overrides(context, names):
    """Read true/false arguments from the command line: those left empty aren't overrides."""
    overrides = {}
    for name in names:
        text = LaunchConfiguration(name).perform(context).strip().lower()
        if text:
            overrides[name] = text == 'true'
    return overrides


def node_parameters(params, node_name):
    """Return a node's ros__parameters from a loaded parameters file."""
    for key in (node_name, '/' + node_name):
        if key in params:
            return dict(params[key].get('ros__parameters', {}))
    return {}


def pickup_estimator_parameters(params):
    """
    Return the target estimator's parameters (camera mount and all), changed for the box.

    The box's size comes from the pickup detector's section, so it's set in one place.
    """
    merged = node_parameters(params, 'target_estimator')
    detector = node_parameters(params, 'pickup_detector')
    length = float(detector.get('box_length', 0.069))
    width = float(detector.get('box_width', 0.046))
    merged.update({
        'dot_radius': math.sqrt(length * width) / 2.0,
        'dot_name': 'box',
        'max_dot_depth': 2.5,
    })
    merged.update(node_parameters(params, 'pickup_estimator'))
    return merged


def flight_nodes(context):
    """Build the nodes, adding the pickup ones if there's a pickup coordinate."""
    params_file = LaunchConfiguration('params_file').perform(context)
    with open(params_file) as f:
        params = yaml.safe_load(f) or {}

    overrides = {'end': LaunchConfiguration('end').perform(context)}
    overrides.update(coordinate_overrides(context, ('target_lat', 'target_lon')))
    pickup = coordinate_overrides(context, ('pickup_lat', 'pickup_lon'))
    mission_file = node_parameters(params, 'mission')
    has_pickup = bool(pickup) or (
        'pickup_lat' in mission_file and 'pickup_lon' in mission_file)
    overrides.update(pickup)
    if has_pickup:
        overrides['pickup_end'] = LaunchConfiguration('pickup_end').perform(context)
    overrides.update(flag_overrides(context, ('release_after_landing', 'return_after_landing')))
    # True unless turned off: the same default as the mission's
    releases = bool(overrides.get(
        'release_after_landing', mission_file.get('release_after_landing', True)))

    bringup = get_package_share_directory('bringup')
    nodes = [
        # Camera and target detector (and pickup detector), sharing one process
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'perception.launch.py')),
            launch_arguments={
                'pickup': 'true' if has_pickup else 'false',
                'params_file': params_file,
            }.items()),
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
            # Later entries win, so the command line overrides the file
            parameters=[params_file, overrides],
            output='screen'),
    ]
    if has_pickup:
        nodes.append(
            Node(
                package='estimation',
                executable='target_estimator',
                name='pickup_estimator',
                parameters=[pickup_estimator_parameters(params)],
                remappings=[
                    ('target_detection', 'pickup_detection'),
                    ('target_estimate', 'pickup_estimate'),
                ],
                output='screen'))
    if has_pickup or releases:
        nodes.append(
            Node(
                package='gripper',
                executable='gripper',
                name='gripper',
                parameters=[params_file],
                output='screen'))
    return nodes


def generate_launch_description():
    """Generate launch description for the whole flight stack."""
    bringup = get_package_share_directory('bringup')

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
        DeclareLaunchArgument(
            'pickup_lat', default_value='',
            description='Box latitude in degrees; overrides params_file. Turns on the pickup'),
        DeclareLaunchArgument(
            'pickup_lon', default_value='',
            description='Box longitude in degrees; overrides params_file'),
        DeclareLaunchArgument(
            'pickup_end',
            default_value='deliver',
            choices=PICKUP_ENDINGS,
            description='Where the pickup stops; with deliver, the flight goes on to the target'),
        DeclareLaunchArgument(
            'release_after_landing', default_value='', choices=['', 'true', 'false'],
            description='Open the claw after landing on the target; empty: params_file '
                        '(default true)'),
        DeclareLaunchArgument(
            'return_after_landing', default_value='', choices=['', 'true', 'false'],
            description='Then arm again and fly back to the launch point; empty: params_file '
                        '(default true)'),
        OpaqueFunction(function=flight_nodes),
    ])
