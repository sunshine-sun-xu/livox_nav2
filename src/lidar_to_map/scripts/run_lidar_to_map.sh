#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="/home/hust-craic/ws_livox"

source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"

exec ros2 run lidar_to_map lidar_to_map_node
