cmake_minimum_required(VERSION 3.8)
project(imu_kalman_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(px4_ros_com REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${px4_ros_com_INCLUDE_DIRS}
)

add_executable(imu_ekf_node
  src/imu_ekf_node.cpp
  src/ekf_estimator.cpp
  src/imu_processor.cpp
)

ament_target_dependencies(imu_ekf_node
  rclcpp
  px4_msgs
  sensor_msgs
  nav_msgs
  tf2_ros
  tf2_geometry_msgs
  px4_ros_com
  Eigen3
  geometry_msgs
)

install(TARGETS
  imu_ekf_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()