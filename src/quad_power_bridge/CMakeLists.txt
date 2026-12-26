cmake_minimum_required(VERSION 3.8)
project(quad_power_bridge)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/battery_state_node.py scripts/power_query_loop.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
