"""Launch the camera and the target detector in one process."""

import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """Generate launch description with the camera and detector components."""
    # Placeholder lens model until the camera is calibrated
    calibration = os.path.join(
        get_package_share_directory('bringup'), 'config', 'camera_info_nominal.yaml')

    container = ComposableNodeContainer(
            name='perception_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=[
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
                    extra_arguments=[{'use_intra_process_comms': True}])
            ],
            output='screen',
    )

    return launch.LaunchDescription([container])
