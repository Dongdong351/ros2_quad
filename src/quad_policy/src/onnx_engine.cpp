#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <vector>

#include "quad_policy/engine.hpp"

namespace quad_policy {
namespace {

Ort::SessionOptions one_thread() {
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);
  options.SetInterOpNumThreads(1);
  options.SetExecutionMode(ORT_SEQUENTIAL);
  return options;
}

// Input and output tensors wrap input_ and output_, made once; infer() only copies in and out.
class OnnxEngine final : public Engine {
 public:
  OnnxEngine(const std::filesystem::path& model_file, int input_dim, int output_dim)
      : session_(env_, model_file.c_str(), one_thread()),
        input_(std::size_t(input_dim), 0.0f),
        output_(std::size_t(output_dim), 0.0f) {
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const std::array<int64_t, 2> input_shape{1, input_dim}, output_shape{1, output_dim};
    input_tensor_ = Ort::Value::CreateTensor<float>(memory, input_.data(), input_.size(), input_shape.data(), 2);
    output_tensor_ = Ort::Value::CreateTensor<float>(memory, output_.data(), output_.size(), output_shape.data(), 2);
  }

  bool infer(std::span<const float> observation, std::span<float> action) override {
    if (observation.size() != input_.size() || action.size() != output_.size()) return false;
    std::copy(observation.begin(), observation.end(), input_.begin());
    if (!run(nullptr)) return false;
    std::copy(output_.begin(), output_.end(), action.begin());
    return true;
  }

  // Runs the network on input_ into output_. why, if given, gets the reason of a failure.
  bool run(std::string* why) {
    try {
      const char* input_name = input_name_.c_str();
      const char* output_name = output_name_.c_str();
      session_.Run(Ort::RunOptions{nullptr}, &input_name, &input_tensor_, 1, &output_name, &output_tensor_, 1);
      return true;
    } catch (const std::exception& e) {
      if (why) *why = e.what();
    } catch (...) {
      if (why) *why = "unknown error";
    }
    return false;
  }

 private:
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "quad_policy"};   // before session_, which uses it
  Ort::Session session_;
  std::vector<float> input_, output_;
  std::string input_name_, output_name_;
  Ort::Value input_tensor_{nullptr}, output_tensor_{nullptr};
};

}  // namespace

std::unique_ptr<Engine> make_onnx_engine(const std::filesystem::path& model_file, int input_dim, int output_dim,
                                         std::string* error) {
  const auto fail = [&](const std::string& what) -> std::unique_ptr<Engine> {
    if (error) *error = "model " + model_file.string() + ": " + what;
    return nullptr;
  };
  try {
    if (input_dim <= 0 || output_dim <= 0) return fail("input and output dimensions must be positive");
    auto engine = std::make_unique<OnnxEngine>(model_file, input_dim, output_dim);
    std::string why;
    if (!engine->run(&why))   // input_ is still zero: checks both dimensions and warms the session up
      return fail("a zero input of " + std::to_string(input_dim) + " values, expecting " +
                  std::to_string(output_dim) + " outputs: " + why);
    return engine;
  } catch (const std::exception& e) {
    return fail(e.what());
  } catch (...) {
    return fail("unknown error");
  }
}

}  // namespace quad_policy
