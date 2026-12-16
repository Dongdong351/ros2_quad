cmake_minimum_required(VERSION 3.8)
project(quad_bringup)

find_package(ament_cmake REQUIRED)

# OPTIONAL: these directories arrive with later tasks.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(DIRECTORY scripts/ DESTINATION lib/${PROJECT_NAME} USE_SOURCE_PERMISSIONS OPTIONAL)

ament_package()
