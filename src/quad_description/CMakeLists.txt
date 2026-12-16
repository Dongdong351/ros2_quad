cmake_minimum_required(VERSION 3.8)
project(quad_description)

find_package(ament_cmake REQUIRED)

# OPTIONAL: these directories arrive with later tasks.
install(DIRECTORY urdf mjcf meshes DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()
