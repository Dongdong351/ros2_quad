cmake_minimum_required(VERSION 3.8)
project(quad_bringup)

find_package(ament_cmake REQUIRED)

# OPTIONAL: these directories arrive with later tasks.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(DIRECTORY scripts/ DESTINATION lib/${PROJECT_NAME} USE_SOURCE_PERMISSIONS OPTIONAL)
# Every policy package: the launch files pick one with policy:=<folder name>.
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../models/ DESTINATION share/${PROJECT_NAME}/models)

ament_package()
