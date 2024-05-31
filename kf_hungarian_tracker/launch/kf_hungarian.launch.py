import os
import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("kf_hungarian_tracker"),
        "config",
        "kf_hungarian.yaml",
    )

    kf_hungarian_node = Node(
        package='kf_hungarian_tracker',
        executable = 'kf_hungarian_node',
        name = 'kf_hungarian_node',
        output = 'screen',
        parameters=[config],
        arguments=['--ros-args', '--log-level', 'INFO'],
        remappings=[('detection', 'base_link/obstacle_array')]
    )

    return launch.LaunchDescription([kf_hungarian_node])
