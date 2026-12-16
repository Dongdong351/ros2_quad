#pragma once

#include <array>
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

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

// The c14 YAML with the line that starts with `key:` replaced (removed if replacement is empty), in a temp file.
inline std::filesystem::path edited_yaml(const std::string& key, const std::string& replacement) {
  static int count = 0;
  std::ifstream in(QUAD_POLICY_YAML);
  std::string text, line;
  bool found = false;
  while (std::getline(in, line)) {
    if (line.rfind(key + ":", 0) == 0) {
      found = true;
      if (!replacement.empty()) text += replacement + "\n";
    } else {
      text += line + "\n";
    }
  }
  EXPECT_TRUE(found) << key;
  const auto path = std::filesystem::path(::testing::TempDir()) /
                    ("quad_policy_spec_" + std::to_string(::getpid()) + "_" + std::to_string(count++) + ".yaml");
  std::ofstream(path) << text;
  return path;
}
