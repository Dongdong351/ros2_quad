cmake_minimum_required(VERSION 3.8)
project(quad_policy)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

add_library(quad_policy STATIC src/spec.cpp)
# Linked into the quad_controller plugin (a shared library).
set_target_properties(quad_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS quad_policy EXPORT export_quad_policy ARCHIVE DESTINATION lib)

ament_export_targets(export_quad_policy HAS_LIBRARY_TARGET)
ament_package()
