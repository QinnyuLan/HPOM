#include "hpom/policy_engine.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>

#if defined(HPOM_HAS_ONNXRUNTIME)
#include <onnxruntime_cxx_api.h>
#if defined(__has_include)
#if __has_include(<coreml_provider_factory.h>)
#include <coreml_provider_factory.h>
#define HPOM_HAS_COREML_FACTORY 1
#elif __has_include(<onnxruntime/core/providers/coreml/coreml_provider_factory.h>)
#include <onnxruntime/core/providers/coreml/coreml_provider_factory.h>
#define HPOM_HAS_COREML_FACTORY 1
#endif
#endif
#endif

namespace hpom {

namespace {

#if defined(HPOM_HAS_ONNXRUNTIME)
std::size_t product_shape(const std::vector<int64_t>& shape) {
  std::size_t product = 1;
  for (int64_t dim : shape) {
    product *= static_cast<std::size_t>(dim > 0 ? dim : 1);
  }
  return product;
}

void normalize_shape(std::vector<int64_t>* shape) {
  for (auto& dim : *shape) {
    if (dim <= 0) {
      dim = 1;
    }
  }
}
#endif

class ZeroActionPolicyEngine final : public PolicyEngine {
 public:
  explicit ZeroActionPolicyEngine(PolicyEngineConfig config) : config_(std::move(config)) {}

  bool available() const override { return true; }
  const char* backend_name() const override { return "zero-action"; }
  std::size_t input_size() const override { return 0; }
  std::size_t output_size() const override { return config_.joint_count; }

  bool infer(const std::vector<float>& observation, std::vector<float>* action) override {
    (void)observation;
    action->assign(config_.joint_count, 0.0F);
    return true;
  }

 private:
  PolicyEngineConfig config_;
};

#if defined(HPOM_HAS_ONNXRUNTIME)
class OnnxPolicyEngine final : public PolicyEngine {
 public:
  explicit OnnxPolicyEngine(PolicyEngineConfig config)
      : config_(std::move(config)),
        env_(ORT_LOGGING_LEVEL_WARNING, "hpom"),
        memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {
    session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_options_.SetIntraOpNumThreads(1);
    session_options_.SetInterOpNumThreads(1);

#if defined(__APPLE__) && defined(HPOM_HAS_COREML_FACTORY)
    if (config_.prefer_coreml && !config_.force_cpu) {
      const uint32_t coreml_flags = 0;
      const OrtStatus* status = OrtSessionOptionsAppendExecutionProvider_CoreML(session_options_, coreml_flags);
      if (status != nullptr) {
        std::cerr << "warning: failed to enable CoreML EP; falling back to CPU EP\n";
      } else {
        backend_name_ = "onnxruntime-coreml";
      }
    }
#else
    if (config_.prefer_coreml && !config_.force_cpu) {
      std::cerr << "warning: this ONNX Runtime build does not expose CoreML EP factory; using CPU EP\n";
    }
#endif
    if (config_.force_cpu || backend_name_ == nullptr) {
      backend_name_ = "onnxruntime-cpu";
    }

    session_ = std::make_unique<Ort::Session>(env_, config_.model_path.c_str(), session_options_);
    Ort::AllocatorWithDefaultOptions allocator;

    auto input_name = session_->GetInputNameAllocated(0, allocator);
    input_name_storage_ = input_name.get();
    input_names_[0] = input_name_storage_.c_str();
    auto output_name = session_->GetOutputNameAllocated(0, allocator);
    output_name_storage_ = output_name.get();
    output_names_[0] = output_name_storage_.c_str();

    input_shape_ = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    output_shape_ = session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    normalize_shape(&input_shape_);
    normalize_shape(&output_shape_);
    input_buffer_.resize(product_shape(input_shape_));
    output_buffer_.resize(product_shape(output_shape_));
    if (input_buffer_.empty() || output_buffer_.empty()) {
      throw std::runtime_error("ONNX model has empty input or output tensor");
    }
  }

  bool available() const override { return true; }
  const char* backend_name() const override { return backend_name_; }
  std::size_t input_size() const override { return input_buffer_.size(); }
  std::size_t output_size() const override { return output_buffer_.size(); }

  bool infer(const std::vector<float>& observation, std::vector<float>* action) override {
    std::fill(input_buffer_.begin(), input_buffer_.end(), 0.0F);
    const std::size_t count = std::min(input_buffer_.size(), observation.size());
    std::copy_n(observation.begin(), count, input_buffer_.begin());
    auto input = Ort::Value::CreateTensor<float>(memory_info_, input_buffer_.data(), input_buffer_.size(),
                                                input_shape_.data(), input_shape_.size());
    auto output = Ort::Value::CreateTensor<float>(memory_info_, output_buffer_.data(), output_buffer_.size(),
                                                 output_shape_.data(), output_shape_.size());
    session_->Run(run_options_, input_names_.data(), &input, 1, output_names_.data(), &output, 1);
    action->assign(output_buffer_.begin(), output_buffer_.end());
    return true;
  }

 private:
  PolicyEngineConfig config_;
  const char* backend_name_ = nullptr;
  Ort::Env env_;
  Ort::SessionOptions session_options_;
  Ort::RunOptions run_options_;
  Ort::MemoryInfo memory_info_;
  std::unique_ptr<Ort::Session> session_;
  std::string input_name_storage_;
  std::string output_name_storage_;
  std::array<const char*, 1> input_names_{};
  std::array<const char*, 1> output_names_{};
  std::vector<int64_t> input_shape_;
  std::vector<int64_t> output_shape_;
  std::vector<float> input_buffer_;
  std::vector<float> output_buffer_;
};
#endif

}  // namespace

std::unique_ptr<PolicyEngine> create_policy_engine(const PolicyEngineConfig& config) {
  if (config.model_path.empty()) {
    return std::make_unique<ZeroActionPolicyEngine>(config);
  }
#if defined(HPOM_HAS_ONNXRUNTIME)
  return std::make_unique<OnnxPolicyEngine>(config);
#else
  std::cerr << "warning: built without ONNX Runtime; using zero-action fallback instead of "
            << config.model_path << "\n";
  return std::make_unique<ZeroActionPolicyEngine>(config);
#endif
}

ActionMode parse_action_mode(const std::string& value) {
  if (value == "position") return ActionMode::kPosition;
  if (value == "delta" || value == "delta-position") return ActionMode::kDeltaPosition;
  if (value == "full" || value == "full-command") return ActionMode::kFullCommand;
  throw std::invalid_argument("unknown action mode: " + value);
}

const char* action_mode_name(ActionMode mode) {
  switch (mode) {
    case ActionMode::kPosition:
      return "position";
    case ActionMode::kDeltaPosition:
      return "delta";
    case ActionMode::kFullCommand:
      return "full";
  }
  return "unknown";
}

}  // namespace hpom
