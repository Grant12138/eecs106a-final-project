"""Full pipeline on the real Tello. `ros2 launch drone_bringup tello.launch.py`"""
import sys, os
sys.path.insert(0, os.path.dirname(__file__))
from common import pipeline_nodes, default_params, params
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params()),
        Node(package='drone_driver', executable='tello_driver', parameters=[params()], output='screen'),
        *pipeline_nodes(),
    ])
