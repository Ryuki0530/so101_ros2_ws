cmake_minimum_required(VERSION 3.8)
project(so101_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(so101_interfaces REQUIRED)

include_directories(include)

add_library(feetech_adapter
  src/feetech_adapter.cpp
)

target_include_directories(feetech_adapter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(feedback_probe_node
  src/feedback_probe_node.cpp
)

target_link_libraries(feedback_probe_node
  feetech_adapter
)

ament_target_dependencies(feedback_probe_node
  rclcpp
  sensor_msgs
  so101_interfaces
)

add_executable(leader_node
  src/leader_node.cpp
)

target_link_libraries(leader_node
  feetech_adapter
)

ament_target_dependencies(leader_node
  rclcpp
  sensor_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS feetech_adapter
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    feedback_probe_node
    leader_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)

ament_package()