#pragma once

#include <array>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "quad_policy/spec.hpp"

// Paths come from CMake: QUAD_POLICY_YAML (quad_bringup's c14 spec), QUAD_REFERENCE_C14 (make_reference.py output).
inline const nlohmann::json& reference() {
  static const nlohmann::json json = nlohmann::json::parse(std::ifstream(QUAD_REFERENCE_C14));
  return json;
}

inline quad_policy::Spec c14_spec() {
  std::string error;
  const auto spec = quad_policy::load_spec(QUAD_POLICY_YAML, &error);
  if (!spec) ADD_FAILURE() << "load_spec: " << error;
  return spec.value_or(quad_policy::Spec{});
}
