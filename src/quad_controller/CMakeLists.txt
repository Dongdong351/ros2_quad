cmake_minimum_required(VERSION 3.8)
project(quad_controller)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(quad_core REQUIRED)
find_package(quad_msgs REQUIRED)
find_package(quad_policy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(quad_controller SHARED src/quad_controller.cpp src/config_loader.cpp src/policy_runner.cpp src/diagnostics.cpp)
target_include_directories(quad_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(quad_controller PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  quad_core::quad_core
  quad_policy::quad_policy
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${quad_msgs_TARGETS})
pluginlib_export_plugin_description_file(controller_interface quad_controller_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS quad_controller LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_config_loader test/test_config_loader.cpp)
  target_link_libraries(test_config_loader quad_controller)
  # The file the launch files load; the test keeps it equal to default_config().
  target_compile_definitions(test_config_loader PRIVATE
    QUAD_CORE_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../quad_bringup/config/quad_core.yaml")
  ament_add_gtest(test_loop_overrun test/test_loop_overrun.cpp)
  target_link_libraries(test_loop_overrun quad_controller)
  ament_add_gtest(test_diagnostics test/test_diagnostics.cpp)
  target_link_libraries(test_diagnostics quad_controller)
  # Isolated: the test uses the absolute topic and service names of a running robot.
  find_package(ament_cmake_ros REQUIRED)
  # TIMEOUT: RequestTableMatchesAcceptance alone runs about 30 s of real time; the default is 60 s for the file.
  ament_add_ros_isolated_gtest(test_quad_controller test/test_quad_controller.cpp TIMEOUT 300)
  target_link_libraries(test_quad_controller quad_controller)
  target_compile_definitions(test_quad_controller PRIVATE
    QUAD_POLICY_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../quad_bringup/config/policy/moe_s92d_65206.yaml"
    QUAD_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../models/s92d_65206")
  ament_add_gtest(test_policy_runner test/test_policy_runner.cpp)
  target_link_libraries(test_policy_runner quad_controller)
  target_compile_definitions(test_policy_runner PRIVATE
    QUAD_POLICY_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../quad_bringup/config/policy/moe_s92d_65206.yaml")
endif()

ament_package()
