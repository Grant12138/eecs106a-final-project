"""
Launch the camera and the target detector in one process.

With pickup:=true, the pickup detector (GCP and box) joins them, reading its
parameters from params_file.
"""

import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def container(context):
    """Build the container, with the pickup detector if asked for."""
    calibration = os.path.join(
        get_package_share_directory('bringup'), 'config', 'camera_info.yaml')
    nodes = [
        ComposableNode(
            package='camera_ros',
            plugin='camera::CameraNode',
            # Publishes /camera/image_raw and /camera/camera_info
            name='camera',
            parameters=[{
                'sensor_mode': '2304:1296',
                'width': 1280,
                'height': 720,
                'format': 'RGB888',
                'FrameDurationLimits': [33333, 33333],
                # Focus locked at infinity (the target is 2-15 m away), so it can't
                # refocus in flight and change the calibrated focal length. Ignored
                # if the module has no focus motor.
                'AfMode': 0,           # Manual
                'LensPosition': 0.0,   # Dioptres (1 / distance in m): infinity
                'camera_info_url': 'file://' + calibration,
                # Exposure and white balance stay automatic until they're tuned on
                # site. Then add AeEnable, ExposureTime, AnalogueGain, AwbEnable and
                # ColourGains here (see Camera setup in docs/PLAN.md).
            }],
            extra_arguments=[{'use_intra_process_comms': True}]),
        ComposableNode(
            package='perception',
            plugin='perception::TargetDetectorNode',
            name='target_detector',
            extra_arguments=[{'use_intra_process_comms': True}]),
    ]
    if LaunchConfiguration('pickup').perform(context).lower() == 'true':
        nodes.append(ComposableNode(
            package='perception',
            plugin='perception::PickupDetectorNode',
            name='pickup_detector',
            parameters=[LaunchConfiguration('params_file').perform(context)],
            extra_arguments=[{'use_intra_process_comms': True}]))

    return [ComposableNodeContainer(
        name='perception_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=nodes,
        output='screen',
    )]


def generate_launch_description():
    """Generate launch description with the camera and detector components."""
    bringup = get_package_share_directory('bringup')
    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'pickup', default_value='false', choices=['true', 'false'],
            description='Also run the pickup detector (GCP and box)'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(bringup, 'config', 'flight.yaml'),
            description='Parameters file; the pickup detector reads its section'),
        OpaqueFunction(function=container),
    ])
