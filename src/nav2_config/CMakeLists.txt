cmake_minimum_required(VERSION 3.8)
project(nav2_config)

# 这是一个纯配置包，不需要编译 cpp
find_package(ament_cmake REQUIRED)

# 安装 launch 文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# 安装 yaml 文件
install(DIRECTORY .
  DESTINATION share/${PROJECT_NAME}/
  FILES_MATCHING PATTERN "*.yaml"
)

ament_package()
