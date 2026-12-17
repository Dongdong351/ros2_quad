cmake_minimum_required(VERSION 3.8)
project(quad_core)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(control_toolbox REQUIRED)

add_library(quad_core STATIC src/config.cpp src/kinematics.cpp src/trajectory.cpp
  src/command_filter.cpp src/safety_monitor.cpp src/core.cpp)
# Linked into the quad_controller plugin (a shared library).
set_target_properties(quad_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(quad_core PUBLIC Eigen3::Eigen control_toolbox::rate_limiter)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS quad_core EXPORT export_quad_core ARCHIVE DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_config test/test_config.cpp)
  target_link_libraries(test_config quad_core)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics quad_core)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
  target_link_libraries(test_trajectory quad_core)
  ament_add_gtest(test_command_filter test/test_command_filter.cpp)
  target_link_libraries(test_command_filter quad_core)
  ament_add_gtest(test_safety_monitor test/test_safety_monitor.cpp)
  target_link_libraries(test_safety_monitor quad_core)
  ament_add_gtest(test_core_stand test/test_core_stand.cpp)
  target_link_libraries(test_core_stand quad_core)
  ament_add_gtest(test_core_init test/test_core_init.cpp)
  target_link_libraries(test_core_init quad_core)
  ament_add_gtest(test_core_policy test/test_core_policy.cpp)
  target_link_libraries(test_core_policy quad_core)
  ament_add_gtest(test_core_rt test/test_core_rt.cpp)
  target_link_libraries(test_core_rt quad_core)
  ament_add_gtest(test_core_faults test/test_core_faults.cpp)
  target_link_libraries(test_core_faults quad_core)
  ament_add_gtest(test_core_random test/test_core_random.cpp)
  target_link_libraries(test_core_random quad_core)
  # The transitions the random run took, for the G3 check of the plan's task 8.
  target_compile_definitions(test_core_random PRIVATE
    QUAD_CORE_TRANSITIONS_FILE="${CMAKE_CURRENT_BINARY_DIR}/transitions.txt")
endif()

ament_export_targets(export_quad_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 control_toolbox)
ament_package()
