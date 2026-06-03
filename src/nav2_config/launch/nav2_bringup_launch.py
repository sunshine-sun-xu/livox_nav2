from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Nav2 bringup
        Node(
            package='nav2_bringup',
            executable='nav2_bringup',
            output='screen',
            name='nav2_bringup',
            parameters=['/home/hust-craic/ws_livox/src/nav2_config/nav2_params.yaml']
        )
    ])
