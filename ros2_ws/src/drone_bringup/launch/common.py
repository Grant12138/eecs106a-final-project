import os
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def params():
    return LaunchConfiguration('params_file')


def default_params():
    return os.path.join(get_package_share_directory('drone_bringup'), 'config', 'params.yaml')


def pipeline_nodes():
    """vision -> estimation -> control -> actuation -> logging (driver-agnostic)."""
    p = params()
    return [
        Node(package='drone_vision', executable='vision_node', parameters=[p], output='screen'),
        Node(package='drone_estimation', executable='estimator_node', parameters=[p], output='screen'),
        Node(package='drone_control', executable='controller_node', parameters=[p], output='screen'),
        Node(package='drone_actuation', executable='actuator_node', parameters=[p], output='screen'),
        Node(package='drone_eval', executable='trial_logger', parameters=[p], output='screen'),
    ]
