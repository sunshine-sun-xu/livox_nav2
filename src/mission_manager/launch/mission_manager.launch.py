import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("mission_manager")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(pkg_share, "config", "manager.yaml"),
                description="Full path to the mission manager parameter file",
            ),
            Node(
                package="mission_manager",
                executable="mission_manager_node",
                name="mission_manager_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
