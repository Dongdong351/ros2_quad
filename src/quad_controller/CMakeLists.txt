cmake_minimum_required(VERSION 3.8)
project(quad_controller)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

ament_package()
