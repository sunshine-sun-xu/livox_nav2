cmake_minimum_required(VERSION 3.8)
project(base_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(chassis_serial_node src/chassis_serial_node.cpp)
add_executable(point_cmd_vel_test_node src/point_cmd_vel_test_node.cpp)

ament_target_dependencies(chassis_serial_node
  geometry_msgs
  rclcpp
)

ament_target_dependencies(point_cmd_vel_test_node
  geometry_msgs
  rclcpp
  tf2
  tf2_ros
)

install(TARGETS
  chassis_serial_node
  point_cmd_vel_test_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
