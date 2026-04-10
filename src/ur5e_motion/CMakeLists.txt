cmake_minimum_required(VERSION 3.8)
project(ur5e_motion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(motion_interface_node src/motion_interface_node.cpp)

ament_target_dependencies(motion_interface_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  kdl_parser
  orocos_kdl
  ament_index_cpp
)

# ---------- Node 2: velocity_control_node (Task 2) ----------
add_executable(velocity_control_node src/velocity_control_node.cpp)

ament_target_dependencies(velocity_control_node
  rclcpp
  sensor_msgs
  std_msgs
  kdl_parser
  orocos_kdl
  ament_index_cpp
)
target_include_directories(velocity_control_node PRIVATE ${EIGEN3_INCLUDE_DIRS})

install(TARGETS
  motion_interface_node
  velocity_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
