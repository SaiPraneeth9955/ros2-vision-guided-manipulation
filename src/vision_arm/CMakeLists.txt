cmake_minimum_required(VERSION 3.16)
project(vision_arm)

find_package(ament_cmake REQUIRED)
find_package(arm_core REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(manipulate src/manipulate.cpp)
target_compile_features(manipulate PRIVATE cxx_std_17)
target_compile_options(manipulate PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(manipulate arm_core control_msgs geometry_msgs moveit_msgs
  moveit_ros_planning_interface rclcpp rclcpp_action sensor_msgs shape_msgs std_msgs std_srvs trajectory_msgs)
install(TARGETS manipulate DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/localize scripts/record_trial DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY scripts/vision_perception DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config description launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_test(NAME vision_perception
    COMMAND python3 -m pytest -q -p no:cacheprovider ${CMAKE_CURRENT_SOURCE_DIR}/test)
  set_tests_properties(vision_perception PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
endif()

ament_package()
