from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    map_to_lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_lidar_tf',
        arguments=[
            '0', '0', '0',          # x y z
            '0', '0', '0',          # roll pitch yaw
            'map',                  # parent
            'lidar'                 # child
        ]
    )

    return LaunchDescription([
        map_to_lidar_tf
    ])
