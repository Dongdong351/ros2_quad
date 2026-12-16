#pragma once

#include <filesystem>
#include <memory>
#include <span>
#include <string>

namespace quad_policy {

// One network evaluation. Never throws; returns false on failure (wrong sizes, inference error). Not thread-safe.
class Engine {
 public:
  virtual ~Engine() = default;
  virtual bool infer(std::span<const float> observation, std::span<float> action) = 0;
};

// TorchScript model on the CPU, one intra-op thread. Checks that a zero input of input_dim gives output_dim
// values. Never throws; on failure returns nullptr and, if error is given, the reason.
std::unique_ptr<Engine> make_torch_engine(const std::filesystem::path& model_file, int input_dim, int output_dim,
                                          std::string* error);

}  // namespace quad_policy
