import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("base_driver")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(pkg_share, "config", "point_cmd_vel_test.yaml"),
                description="Full path to the point cmd_vel test parameters file",
            ),
            Node(
                package="base_driver",
                executable="point_cmd_vel_test_node",
                name="point_cmd_vel_test_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
