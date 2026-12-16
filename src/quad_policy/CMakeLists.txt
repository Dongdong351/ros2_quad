cmake_minimum_required(VERSION 3.8)
project(quad_policy)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(quad_policy STATIC src/spec.cpp src/observation.cpp)
# Linked into the quad_controller plugin (a shared library).
set_target_properties(quad_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(quad_policy PRIVATE yaml-cpp::yaml-cpp)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS quad_policy EXPORT export_quad_policy ARCHIVE DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nlohmann_json REQUIRED)
  foreach(name test_spec test_observation)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} quad_policy nlohmann_json::nlohmann_json)
    # The spec the launch files load, and the reference written by test/make_reference.py.
    target_compile_definitions(${name} PRIVATE
      QUAD_POLICY_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../quad_bringup/config/policy/moe_c14_20968.yaml"
      QUAD_REFERENCE_C14="${CMAKE_CURRENT_SOURCE_DIR}/test/reference_c14.json")
  endforeach()
endif()

ament_export_targets(export_quad_policy HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)
ament_package()
