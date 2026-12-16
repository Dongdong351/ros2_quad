#include "quad_policy/spec.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace quad_policy {
namespace {

constexpr int kMaxHistoryLength = 100, kMaxPolicyPeriodTicks = 500;   // 100 frames = 4,500 inputs; 500 ticks = 1 s

struct FieldError : std::runtime_error { using std::runtime_error::runtime_error; };
[[noreturn]] void fail(const std::string& field, const std::string& what) { throw FieldError(field + ": " + what); }

// field is "key" or "group.key". The const Node is never assigned: Node::operator= would write into the tree.
YAML::Node at(const YAML::Node& root, const std::string& field) {
  const auto dot = field.find('.');
  const YAML::Node parent = dot == std::string::npos ? root : root[field.substr(0, dot)];
  if (!parent.IsMap()) fail(field.substr(0, dot), "missing or not a map");
  const YAML::Node node = parent[dot == std::string::npos ? field : field.substr(dot + 1)];
  if (!node.IsDefined() || node.IsNull()) fail(field, "missing");
  return node;
}

template <class T> T scalar(const YAML::Node& node, const std::string& field) {
  T value{};
  if (!node.IsScalar() || !YAML::convert<T>::decode(node, value)) fail(field, "wrong type");
  if constexpr (std::is_floating_point_v<T>) if (!std::isfinite(value)) fail(field, "not finite");
  return value;
}
template <class T> T get(const YAML::Node& root, const std::string& field) { return scalar<T>(at(root, field), field); }

template <std::size_t N> std::array<double, N> numbers(const YAML::Node& root, const std::string& field) {
  const YAML::Node node = at(root, field);
  if (!node.IsSequence() || node.size() != N) fail(field, "needs " + std::to_string(N) + " numbers");
  std::array<double, N> values{};
  for (std::size_t i = 0; i < N; ++i) values[i] = scalar<double>(node[i], field + "[" + std::to_string(i) + "]");
  return values;
}

Spec parse(const std::filesystem::path& yaml_path) {
  const YAML::Node root = YAML::LoadFile(yaml_path.string());
  if (!root.IsMap()) fail(yaml_path.string(), "not a YAML map");
  Spec s;
  s.name = get<std::string>(root, "name");
  s.model_file = get<std::string>(root, "model_file");
  s.sha256 = get<std::string>(root, "sha256");
  s.policy_period_ticks = get<int>(root, "policy_period_ticks");
  s.history_length = get<int>(root, "history_length");
  s.observation_clip = get<double>(root, "observation.clip");
  s.angular_velocity_scale = get<double>(root, "observation.angular_velocity_scale");
  s.joint_velocity_scale = get<double>(root, "observation.joint_velocity_scale");
  s.command_deadzone_xy = get<double>(root, "observation.command_deadzone_xy");
  s.action_scale = get<double>(root, "action.scale");
  s.action_clip = get<double>(root, "action.clip");
  s.default_pose = numbers<12>(root, "default_pose");
  s.joint_lower = numbers<12>(root, "joint_lower");
  s.joint_upper = numbers<12>(root, "joint_upper");
  s.kp = numbers<12>(root, "kp");
  s.kd = numbers<12>(root, "kd");
  s.command_limits = numbers<3>(root, "command_limits");

  if (s.name.empty()) fail("name", "empty");
  if (s.model_file.empty()) fail("model_file", "empty");
  for (const auto& [field, value] : {std::pair{"policy_period_ticks", double(s.policy_period_ticks)},
                                     {"history_length", double(s.history_length)},
                                     {"observation.clip", s.observation_clip},
                                     {"observation.angular_velocity_scale", s.angular_velocity_scale},
                                     {"observation.joint_velocity_scale", s.joint_velocity_scale},
                                     {"action.scale", s.action_scale}, {"action.clip", s.action_clip}})
    if (!(value > 0)) fail(field, "must be positive");
  // A typo here must not size buffers in gigabytes.
  if (s.history_length > kMaxHistoryLength)
    fail("history_length", "must be at most " + std::to_string(kMaxHistoryLength));
  if (s.policy_period_ticks > kMaxPolicyPeriodTicks)
    fail("policy_period_ticks", "must be at most " + std::to_string(kMaxPolicyPeriodTicks));
  if (s.command_deadzone_xy < 0) fail("observation.command_deadzone_xy", "must not be negative");
  for (std::size_t i = 0; i < 12; ++i) {
    const std::string joint = "[" + std::to_string(i) + "]";
    if (s.joint_lower[i] > s.joint_upper[i]) fail("joint_lower" + joint, "above joint_upper" + joint);
    if (s.default_pose[i] < s.joint_lower[i] || s.default_pose[i] > s.joint_upper[i])
      fail("default_pose" + joint, "outside joint_lower..joint_upper");
    if (!(s.kp[i] > 0)) fail("kp" + joint, "must be positive");
    if (!(s.kd[i] > 0)) fail("kd" + joint, "must be positive");
  }
  for (std::size_t i = 0; i < 3; ++i)
    if (!(s.command_limits[i] > 0)) fail("command_limits[" + std::to_string(i) + "]", "must be positive");
  return s;
}

}  // namespace

std::optional<Spec> load_spec(const std::filesystem::path& yaml_path, std::string* error) {
  try {
    return parse(yaml_path);
  } catch (const YAML::BadFile&) {
    if (error) *error = "cannot read " + yaml_path.string();
  } catch (const std::exception& e) {   // FieldError, YAML parse errors, filesystem errors
    if (error) *error = e.what();
  } catch (...) {
    if (error) *error = "unknown error";
  }
  return std::nullopt;
}

}  // namespace quad_policy
