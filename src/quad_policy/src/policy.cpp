#include "quad_policy/policy.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <utility>
#include <vector>

namespace quad_policy {
namespace {

// TorchScript profiles and optimises the graph during its first calls. Measured for c14 on one thread: call 2
// takes ~3 ms (call 1 is inside make_torch_engine), from call 3 on ~0.2 ms. 20 calls (~4 ms) leave a margin.
constexpr int kWarmupCalls = 20;

template <class Range> bool all_finite(const Range& values) {
  return std::all_of(std::begin(values), std::end(values), [](auto v) { return std::isfinite(v); });
}

// Lowercase hex SHA-256 of a file, or "" if it cannot be read.
std::string sha256_of(const std::filesystem::path& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) return "";
  const std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1) return "";
  std::vector<char> buffer(1 << 16);
  while (in) {
    in.read(buffer.data(), std::streamsize(buffer.size()));
    if (in.gcount() > 0 && EVP_DigestUpdate(ctx.get(), buffer.data(), std::size_t(in.gcount())) != 1) return "";
  }
  if (in.bad()) return "";
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int size = 0;
  if (EVP_DigestFinal_ex(ctx.get(), digest, &size) != 1) return "";
  constexpr char kHex[] = "0123456789abcdef";
  std::string hex;
  for (unsigned int i = 0; i < size; ++i) hex += {kHex[digest[i] >> 4], kHex[digest[i] & 15]};
  return hex;
}

}  // namespace

Policy::Policy(Spec spec, std::unique_ptr<Engine> engine)
    : spec_(std::move(spec)), engine_(std::move(engine)), history_(spec_), trial_(spec_) {}

void Policy::reset() {
  history_.reset();
  last_action_.fill(0.0f);
}

Result Policy::step(const Sample& s) {
  try {
    // ObservationBuilder does not filter non-finite values; a NaN must not enter the history.
    if (!all_finite(s.angular_velocity) || !all_finite(s.projected_gravity) || !all_finite(s.velocity_command) ||
        !all_finite(s.q) || !all_finite(s.dq))
      return {};
    trial_ = history_;   // same sizes: copies without allocating
    trial_.push(s, last_action_);
    std::array<float, kActionDim> raw;
    if (!engine_->infer(trial_.flat(), raw) || !all_finite(raw)) return {};

    Result r;
    std::array<float, kActionDim> action;
    for (int i = 0; i < kActionDim; ++i) {
      const double clipped = std::clamp(double(raw[i]), -spec_.action_clip, spec_.action_clip);
      action[i] = float(clipped);
      r.action_raw[i] = raw[i];
      r.q_target[i] = std::clamp(spec_.default_pose[i] + spec_.action_scale * clipped, spec_.joint_lower[i],
                                 spec_.joint_upper[i]);
    }
    r.kp = spec_.kp;
    r.kd = spec_.kd;
    r.valid = true;
    std::swap(history_, trial_);
    last_action_ = action;
    return r;
  } catch (...) {   // only a failed copy could throw; history_ and last_action_ are untouched then
    return {};
  }
}

const Spec& Policy::spec() const { return spec_; }

std::span<const float> Policy::last_observation() const { return history_.flat(); }

std::unique_ptr<Policy> load_policy(const std::filesystem::path& spec_yaml, const std::filesystem::path& package_dir,
                                    std::string* error) {
  const auto fail = [&](const std::string& what) -> std::unique_ptr<Policy> {
    if (error) *error = what;
    return nullptr;
  };
  try {
    std::string why;
    auto spec = load_spec(spec_yaml, &why);
    if (!spec) return fail("spec " + spec_yaml.string() + ": " + why);

    const std::filesystem::path model = package_dir / spec->model_file;
    if (!spec->sha256.empty()) {
      const std::string actual = sha256_of(model);
      if (actual.empty()) return fail("cannot read " + model.string() + " to check its sha256");
      if (actual != spec->sha256)
        return fail("sha256 of " + model.string() + " is " + actual + ", spec " + spec_yaml.string() + " expects " +
                    spec->sha256);
    }

    const int input_dim = kObsTermDim * spec->history_length;
    auto engine = make_torch_engine(model, input_dim, kActionDim, &why);
    if (!engine) return fail(why);
    const std::vector<float> zeros(static_cast<std::size_t>(input_dim), 0.0f);
    std::array<float, kActionDim> action;
    for (int call = 0; call < kWarmupCalls; ++call)
      if (!engine->infer(zeros, action) || !all_finite(action))
        return fail("model " + model.string() + ": warm-up call " + std::to_string(call + 1) +
                    " failed or gave a non-finite action");
    return std::make_unique<Policy>(std::move(*spec), std::move(engine));
  } catch (const std::exception& e) {
    return fail(e.what());
  } catch (...) {
    return fail("unknown error");
  }
}

}  // namespace quad_policy
