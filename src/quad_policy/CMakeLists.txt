cmake_minimum_required(VERSION 3.8)
project(quad_policy)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(onnxruntime_vendor REQUIRED)

add_library(quad_policy STATIC src/spec.cpp src/observation.cpp src/policy.cpp src/onnx_engine.cpp)
# Linked into the quad_controller plugin (a shared library).
set_target_properties(quad_policy PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quad_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# ONNX Runtime stays out of our headers. PRIVATE still passes the link to consumers of this static library; they
# find onnxruntime_vendor through ament_export_dependencies below.
target_link_libraries(quad_policy PRIVATE yaml-cpp::yaml-cpp OpenSSL::Crypto onnxruntime::onnxruntime)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS quad_policy EXPORT export_quad_policy ARCHIVE DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nlohmann_json REQUIRED)
  foreach(name test_spec test_observation test_policy)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} quad_policy nlohmann_json::nlohmann_json)
    # The spec the launch files load, the reference written by test/make_reference.py, and the model package.
    target_compile_definitions(${name} PRIVATE
      QUAD_POLICY_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../quad_bringup/config/policy/moe_s92d_65206.yaml"
      QUAD_REFERENCE_S92D="${CMAKE_CURRENT_SOURCE_DIR}/test/reference_s92d.json"
      QUAD_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../models/s92d_65206")
  endforeach()
endif()

ament_export_targets(export_quad_policy HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp OpenSSL onnxruntime_vendor)
ament_package()
