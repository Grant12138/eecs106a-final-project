import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('landing_perception')
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_calibration',
            default_value=os.path.join(share, 'config', 'camera_nominal_1280x720.yaml')),
        Node(
            package='landing_perception',
            executable='target_estimator',
            parameters=[
                os.path.join(share, 'config', 'target_estimator.yaml'),
                {'camera_calibration': LaunchConfiguration('camera_calibration')},
            ],
            output='screen',
        ),
    ])
