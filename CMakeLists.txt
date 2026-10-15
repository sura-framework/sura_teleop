cmake_minimum_required(VERSION 3.8)
project(sura_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(task_priority_kinematic_control REQUIRED)

add_executable(cirtesub_teleop
  src/cirtesub_teleop.cpp
)

target_compile_features(cirtesub_teleop PRIVATE cxx_std_17)

ament_target_dependencies(cirtesub_teleop
  ament_index_cpp
  controller_manager_msgs
  geometry_msgs
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  task_priority_kinematic_control
)

install(
  TARGETS cirtesub_teleop
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_task_priority_teleop test/test_task_priority_teleop.cpp)
  if(TARGET test_task_priority_teleop)
    target_compile_features(test_task_priority_teleop PRIVATE cxx_std_17)
    ament_target_dependencies(test_task_priority_teleop
      ament_index_cpp controller_manager_msgs geometry_msgs rclcpp rcl_interfaces sensor_msgs
      std_msgs std_srvs tf2_ros task_priority_kinematic_control)
  endif()
endif()

ament_package()
