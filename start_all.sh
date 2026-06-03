#!/bin/bash

# 1️⃣ 设置 ROS2 环境
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash

# 2️⃣ 启动 RViz 和 Livox 驱动
gnome-terminal -- bash -c "ros2 launch livox_ros_driver2 rviz_MID360_launch.py; exec bash"

# 3️⃣ 启动 FAST-LIO2
gnome-terminal -- bash -c "ros2 launch fastlio2 lio_launch.py; exec bash"

# 4️⃣ 启动 lidar_to_map 节点
gnome-terminal -- bash -c "ros2 run lidar_to_map lidar_to_map_node; exec bash"

# 5️⃣ 启动静态 map → lidar 的转换
gnome-terminal -- bash -c "ros2 launch lidar_to_map static_map_to_lidar.launch.py; exec bash"


gnome-terminal -- bash -c "ros2 launch lidar_to_map nav2_mppi_navigation.launch.py \
    params_file:=/home/hust-craic/ws_livox/src/lidar_to_map/config/nav2_mppi_params.yaml; exec bash"
