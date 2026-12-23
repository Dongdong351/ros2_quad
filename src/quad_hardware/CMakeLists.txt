cmake_minimum_required(VERSION 3.8)
project(quad_hardware)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# CAN 프레임과 IMU 레코드 변환, SocketCAN 입출력, IMU 수신 스레드. ROS 의존 없음. 하드웨어 플러그인(공유 라이브러리)에 링크한다.
add_library(quad_hardware_protocol STATIC src/robstride.cpp src/iahrs.cpp src/can_bus.cpp src/imu_reader.cpp)
set_target_properties(quad_hardware_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_hardware_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# 실기체 진단 도구(절차서 2, 3, 4단계)와 can_watchdog. ROS 의존 없음. ros2 run quad_hardware <이름>으로 돈다.
add_library(quad_hardware_tools STATIC src/can_tools.cpp src/can_watchdog.cpp)
target_link_libraries(quad_hardware_tools quad_hardware_protocol)
add_executable(can_listen src/can_listen_main.cpp)
target_link_libraries(can_listen quad_hardware_tools)
add_executable(can_timeout_read src/can_timeout_read_main.cpp)
target_link_libraries(can_timeout_read quad_hardware_tools)
add_executable(joint_record src/joint_record_main.cpp)
target_link_libraries(joint_record quad_hardware_tools)
# 제어 프로세스가 죽어도 모터를 댐핑으로 둔다(DESIGN 14.8). robot.launch.py가 실기에서 같이 띄운다.
add_executable(can_watchdog src/can_watchdog_main.cpp)
target_link_libraries(can_watchdog quad_hardware_tools)
install(TARGETS can_listen can_timeout_read joint_record can_watchdog RUNTIME DESTINATION lib/${PROJECT_NAME})

# IMU 축·사원수 순서 확인 도구(IMU-05). ROS 의존 없음. CAN을 쓰지 않는다.
add_library(quad_hardware_imu_monitor STATIC src/imu_monitor.cpp)
target_link_libraries(quad_hardware_imu_monitor quad_hardware_protocol)
add_executable(imu_monitor src/imu_monitor_main.cpp)
target_link_libraries(imu_monitor quad_hardware_imu_monitor)
install(TARGETS imu_monitor RUNTIME DESTINATION lib/${PROJECT_NAME})

# ros2_control 하드웨어 플러그인(DESIGN 14).
add_library(quad_hardware SHARED src/quad_system.cpp)
target_link_libraries(quad_hardware PUBLIC
  quad_hardware_protocol
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface quad_hardware_plugin.xml)
install(TARGETS quad_hardware LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robstride test/test_robstride.cpp)
  target_link_libraries(test_robstride quad_hardware_protocol)
  ament_add_gtest(test_iahrs test/test_iahrs.cpp)
  target_link_libraries(test_iahrs quad_hardware_protocol)
  ament_add_gtest(test_imu_reader test/test_imu_reader.cpp)
  target_link_libraries(test_imu_reader quad_hardware_protocol)
  ament_add_gtest(test_can_bus test/test_can_bus.cpp)
  target_link_libraries(test_can_bus quad_hardware_protocol)
  ament_add_gtest(test_can_tools test/test_can_tools.cpp)
  target_link_libraries(test_can_tools quad_hardware_tools)
  ament_add_gtest(test_can_watchdog test/test_can_watchdog.cpp)
  target_link_libraries(test_can_watchdog quad_hardware_tools)
  ament_add_gtest(test_imu_monitor test/test_imu_monitor.cpp)
  target_link_libraries(test_imu_monitor quad_hardware_imu_monitor)
  # executor를 주지 않으므로 플러그인은 노드를 만들지 않는다. ROS 그래프에 나타나지 않는다.
  ament_add_gtest(test_quad_system test/test_quad_system.cpp)
  target_link_libraries(test_quad_system quad_hardware quad_hardware_tools)  # tools: can_watchdog 같이 돌리기
endif()

ament_package()
