cmake_minimum_required(VERSION 3.16)
project(arm_core)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)

add_library(arm_core SHARED src/model.cpp src/trajectory.cpp)
target_compile_features(arm_core PUBLIC cxx_std_17)
target_compile_options(arm_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(arm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(arm_core PUBLIC Eigen3::Eigen
  PRIVATE urdf::urdf kdl_parser::kdl_parser orocos-kdl)
install(TARGETS arm_core EXPORT export_arm_core DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_arm_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  enable_testing()
  add_executable(arm_core_validation test/validation.cpp)
  target_link_libraries(arm_core_validation PRIVATE arm_core kdl_parser::kdl_parser orocos-kdl)
  set(robot_file "${CMAKE_CURRENT_SOURCE_DIR}/../vision_arm/description/arm.urdf.xacro")
  add_test(NAME arm_core_validation COMMAND bash -c
    "xacro '${robot_file}' > arm_validation.urdf && ./arm_core_validation arm_validation.urdf benchmark.csv")
  install(TARGETS arm_core_validation DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
