cmake_minimum_required(VERSION 3.8)
project(quad_hardware)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

# CAN 프레임과 IMU 레코드 변환, SocketCAN 입출력. ROS 의존 없음. 하드웨어 플러그인(공유 라이브러리)에 링크한다.
add_library(quad_hardware_protocol STATIC src/robstride.cpp src/iahrs.cpp src/can_bus.cpp)
set_target_properties(quad_hardware_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_hardware_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# 실기체 진단 도구(절차서 2, 3단계). ROS 의존 없음. ros2 run quad_hardware <이름>으로 돈다.
add_library(quad_hardware_tools STATIC src/can_tools.cpp)
target_link_libraries(quad_hardware_tools quad_hardware_protocol)
add_executable(can_listen src/can_listen_main.cpp)
target_link_libraries(can_listen quad_hardware_tools)
add_executable(can_timeout_read src/can_timeout_read_main.cpp)
target_link_libraries(can_timeout_read quad_hardware_tools)
install(TARGETS can_listen can_timeout_read RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_robstride test/test_robstride.cpp)
  target_link_libraries(test_robstride quad_hardware_protocol)
  ament_add_gtest(test_iahrs test/test_iahrs.cpp)
  target_link_libraries(test_iahrs quad_hardware_protocol)
  ament_add_gtest(test_can_bus test/test_can_bus.cpp)
  target_link_libraries(test_can_bus quad_hardware_protocol)
  ament_add_gtest(test_can_tools test/test_can_tools.cpp)
  target_link_libraries(test_can_tools quad_hardware_tools)
endif()

ament_package()
