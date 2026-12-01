import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('vs_bringup'), 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='vs_perception',
            executable='feature_detector',
            name='feature_detector',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='vs_controller',
            executable='ibvs_controller',
            name='ibvs_controller',
            parameters=[params],
            output='screen',
        ),
    ])
