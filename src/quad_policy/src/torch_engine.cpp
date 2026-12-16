#include <ATen/Parallel.h>
#include <torch/script.h>

#include <algorithm>
#include <exception>
#include <mutex>
#include <vector>

#include "quad_policy/engine.hpp"

namespace quad_policy {
namespace {

std::string message(const std::exception& e) {
  if (const auto* torch_error = dynamic_cast<const c10::Error*>(&e)) return torch_error->what_without_backtrace();
  return e.what();
}

class TorchEngine final : public Engine {
 public:
  TorchEngine(torch::jit::Module module, int input_dim, int output_dim)
      : module_(std::move(module)), input_(torch::zeros({1, input_dim})), output_dim_(output_dim) {
    module_.eval();
    inputs_.emplace_back(input_);
  }

  bool infer(std::span<const float> observation, std::span<float> action) override {
    return run(observation, action, nullptr);
  }

  // why, if given, gets the reason of a failure.
  bool run(std::span<const float> observation, std::span<float> action, std::string* why) {
    try {
      if (observation.size() != std::size_t(input_.size(1)) || action.size() != std::size_t(output_dim_)) {
        if (why) *why = "wrong buffer size";
        return false;
      }
      // at::set_num_threads(1) reaches a thread only through this. Without it the first matrix product on a new
      // thread starts an OpenMP team as large as the CPU (measured: 13 extra threads, 7-20 ms).
      thread_local bool thread_initialised = false;
      if (!thread_initialised) {
        at::init_num_threads();
        thread_initialised = true;
      }
      c10::InferenceMode inference_mode;
      std::copy(observation.begin(), observation.end(), input_.data_ptr<float>());   // input_ is [1, input_dim]
      const at::Tensor out = module_.forward(inputs_).toTensor().contiguous();
      if (out.scalar_type() != at::kFloat || out.numel() != output_dim_) {
        if (why)
          *why = "output is " + std::string(c10::toString(out.scalar_type())) + " with " +
                 std::to_string(out.numel()) + " values, expected Float with " + std::to_string(output_dim_);
        return false;
      }
      std::copy_n(out.data_ptr<float>(), output_dim_, action.begin());
      return true;
    } catch (const std::exception& e) {
      if (why) *why = message(e);
    } catch (...) {
      if (why) *why = "unknown error";
    }
    return false;
  }

 private:
  torch::jit::Module module_;
  at::Tensor input_;
  std::vector<c10::IValue> inputs_;   // holds input_
  int output_dim_;
};

}  // namespace

std::unique_ptr<Engine> make_torch_engine(const std::filesystem::path& model_file, int input_dim, int output_dim,
                                          std::string* error) {
  const auto fail = [&](const std::string& what) -> std::unique_ptr<Engine> {
    if (error) *error = "model " + model_file.string() + ": " + what;
    return nullptr;
  };
  try {
    if (input_dim <= 0 || output_dim <= 0) return fail("input and output dimensions must be positive");
    at::set_num_threads(1);
    static std::once_flag interop_once;
    std::call_once(interop_once, [] {
      // Throws once inter-op work has started in this process; one inter-op thread is then not ours to choose.
      try { at::set_num_interop_threads(1); } catch (...) {}
    });

    auto engine = std::make_unique<TorchEngine>(torch::jit::load(model_file.string(), torch::kCPU), input_dim,
                                                output_dim);
    const std::vector<float> zeros(static_cast<std::size_t>(input_dim), 0.0f);
    std::vector<float> out(static_cast<std::size_t>(output_dim));
    std::string why;
    if (!engine->run(zeros, out, &why))
      return fail("a zero input of " + std::to_string(input_dim) + " values: " + why);
    return engine;
  } catch (const std::exception& e) {
    return fail(message(e));
  } catch (...) {
    return fail("unknown error");
  }
}

}  // namespace quad_policy
