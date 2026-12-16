#pragma once

#include <array>
#include <filesystem>
#include <memory>
#include <span>
#include <string>

#include "quad_policy/engine.hpp"
#include "quad_policy/observation.hpp"
#include "quad_policy/spec.hpp"

namespace quad_policy {

struct Result { std::array<double, 12> q_target{}, kp{}, kd{}, action_raw{}; bool valid{}; };

// Observation history + network + output conversion. Not thread-safe; never throws.
class Policy {
 public:
  Policy(Spec spec, std::unique_ptr<Engine> engine);   // engine must not be null
  void reset();                         // 이력과 직전 액션을 버린다
  // 정책 한 스텝. 입력·출력에 비유한값이 있거나 추론이 실패하면 valid == false이고 내부 상태는 바뀌지 않는다.
  // action_raw is the network output; q_target = clip(default_pose + action_scale * clip(raw, ±action_clip), limits).
  Result step(const Sample& sample);
  const Spec& spec() const;
  std::span<const float> last_observation() const;   // the input of the last valid step; valid until the next step()

 private:
  Spec spec_;
  std::unique_ptr<Engine> engine_;
  ObservationBuilder history_, trial_;   // trial_ takes the next push; it replaces history_ only if the step is valid
  std::array<float, 12> last_action_{};  // clipped, before scaling
};

// Loads the spec, checks sha256 of package_dir / model_file (skipped if the spec's value is empty), builds the
// engine and warms it up. Never throws; on failure returns nullptr and, if error is given, the reason.
std::unique_ptr<Policy> load_policy(const std::filesystem::path& spec_yaml, const std::filesystem::path& package_dir,
                                    std::string* error);

}  // namespace quad_policy
