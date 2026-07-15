cmake_minimum_required(VERSION 3.8)
project(mission_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/DetectTarget.srv"
  "srv/PickTarget.srv"
  "srv/PlaceTarget.srv"
  DEPENDENCIES geometry_msgs
)

include_directories(include)

add_executable(mission_manager_node
  src/main.cpp
  src/mission_loader.cpp
  src/nav_client.cpp
  src/vision_client.cpp
  src/arm_client.cpp
  src/mission_manager_node.cpp
)

ament_target_dependencies(mission_manager_node
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
)

rosidl_target_interfaces(mission_manager_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(mission_manager_node yaml-cpp)

install(TARGETS mission_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
