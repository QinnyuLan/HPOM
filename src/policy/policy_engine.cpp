#include "hpom/policy_engine.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <unordered_map>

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

#if defined(__APPLE__) && defined(HPOM_HAS_COREML_FACTORY)
std::string env_string(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? std::string{} : std::string(value);
}

std::string normalize_coreml_compute_units(std::string value) {
  if (value.empty()) {
    return {};
  }
  std::replace(value.begin(), value.end(), '-', '_');
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (value == "all" || value == "default") {
    return {};
  }
  if (value == "cpu" || value == "cpuonly" || value == "cpu_only" ||
      value == "mlcomputeunitscpuonly") {
    return "CPUOnly";
  }
  if (value == "cpuandgpu" || value == "cpu_and_gpu" || value == "cpu_gpu" ||
      value == "mlcomputeunitscpuandgpu") {
    return "CPUAndGPU";
  }
  if (value == "ane" || value == "neuralengine" || value == "neural_engine" ||
      value == "cpuandneuralengine" || value == "cpu_and_neural_engine" ||
      value == "cpu_neural_engine" ||
      value == "mlcomputeunitscpuandneuralengine") {
    return "CPUAndNeuralEngine";
  }
  return value;
}

std::filesystem::path default_coreml_cache_dir() {
  const std::string from_env = env_string("HPOM_COREML_CACHE_DIR");
  if (!from_env.empty()) {
    return from_env;
  }
  return std::filesystem::current_path() / ".cache" / "hpom" / "coreml";
}

bool enable_coreml_with_provider_options(Ort::SessionOptions* session_options,
                                         const PolicyEngineConfig& config) {
  std::unordered_map<std::string, std::string> options;
  const std::string compute_units = normalize_coreml_compute_units(config.coreml_compute_units);
  if (!compute_units.empty()) {
    options.emplace(kCoremlProviderOption_MLComputeUnits, compute_units);
  }
  if (config.coreml_require_static_shapes) {
    options.emplace(kCoremlProviderOption_RequireStaticInputShapes, "1");
  }
  if (config.coreml_enable_on_subgraphs) {
    options.emplace(kCoremlProviderOption_EnableOnSubgraphs, "1");
  }
  if (config.coreml_create_mlprogram) {
    options.emplace(kCoremlProviderOption_ModelFormat, "MLProgram");
  }
  if (config.coreml_use_model_cache) {
    const std::filesystem::path cache_dir =
        config.coreml_cache_dir.empty() ? default_coreml_cache_dir()
                                        : std::filesystem::path(config.coreml_cache_dir);
    std::error_code ec;
    std::filesystem::create_directories(cache_dir, ec);
    if (!ec) {
      options.emplace(kCoremlProviderOption_ModelCacheDirectory, cache_dir.string());
    }
  }

  try {
    session_options->AppendExecutionProvider("CoreML", options);
    return true;
  } catch (const Ort::Exception& e) {
    std::cerr << "warning: failed to enable CoreML EP with provider options: "
              << e.what() << "; trying flags API\n";
    return false;
  }
}

bool enable_coreml_with_flags(Ort::SessionOptions* session_options,
                              const PolicyEngineConfig& config) {
  uint32_t coreml_flags = 0;
  if (config.coreml_require_static_shapes) {
    coreml_flags |= COREML_FLAG_ONLY_ALLOW_STATIC_INPUT_SHAPES;
  }
  if (config.coreml_enable_on_subgraphs) {
    coreml_flags |= COREML_FLAG_ENABLE_ON_SUBGRAPH;
  }
  if (config.coreml_create_mlprogram) {
    coreml_flags |= COREML_FLAG_CREATE_MLPROGRAM;
  }
  const std::string compute_units = normalize_coreml_compute_units(config.coreml_compute_units);
  if (compute_units == "CPUOnly") {
    coreml_flags |= COREML_FLAG_USE_CPU_ONLY;
  } else if (compute_units == "CPUAndGPU") {
    coreml_flags |= COREML_FLAG_USE_CPU_AND_GPU;
  } else if (compute_units == "CPUAndNeuralEngine") {
    coreml_flags |= COREML_FLAG_ONLY_ENABLE_DEVICE_WITH_ANE;
  }

  const OrtStatus* status = OrtSessionOptionsAppendExecutionProvider_CoreML(*session_options, coreml_flags);
  if (status != nullptr) {
    std::cerr << "warning: failed to enable CoreML EP; falling back to CPU EP\n";
    return false;
  }
  return true;
}
#endif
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
        env_(ORT_LOGGING_LEVEL_WARNING, config_.engine_name.empty() ? "hpom" : config_.engine_name.c_str()),
        memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {
    if (!std::filesystem::is_regular_file(config_.model_path)) {
      throw std::runtime_error("ONNX model not found: " + config_.model_path);
    }
    session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_options_.SetIntraOpNumThreads(1);
    session_options_.SetInterOpNumThreads(1);
    session_options_.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    session_options_.SetLogSeverityLevel(2);

#if defined(__APPLE__) && defined(HPOM_HAS_COREML_FACTORY)
    if (config_.prefer_coreml && !config_.force_cpu) {
      if (enable_coreml_with_provider_options(&session_options_, config_) ||
          enable_coreml_with_flags(&session_options_, config_)) {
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
    input_tensor_ = Ort::Value::CreateTensor<float>(memory_info_, input_buffer_.data(),
                                                   input_buffer_.size(), input_shape_.data(),
                                                   input_shape_.size());
    output_tensor_ = Ort::Value::CreateTensor<float>(memory_info_, output_buffer_.data(),
                                                    output_buffer_.size(), output_shape_.data(),
                                                    output_shape_.size());
  }

  bool available() const override { return true; }
  const char* backend_name() const override { return backend_name_; }
  std::size_t input_size() const override { return input_buffer_.size(); }
  std::size_t output_size() const override { return output_buffer_.size(); }

  bool infer(const std::vector<float>& observation, std::vector<float>* action) override {
    const std::size_t count = std::min(input_buffer_.size(), observation.size());
    if (count < input_buffer_.size()) {
      std::fill(input_buffer_.begin(), input_buffer_.end(), 0.0F);
    }
    std::copy_n(observation.begin(), count, input_buffer_.begin());
    session_->Run(run_options_, input_names_.data(), &input_tensor_, 1,
                  output_names_.data(), &output_tensor_, 1);
    if (action->size() != output_buffer_.size()) {
      action->resize(output_buffer_.size());
    }
    std::copy(output_buffer_.begin(), output_buffer_.end(), action->begin());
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
  Ort::Value input_tensor_{nullptr};
  Ort::Value output_tensor_{nullptr};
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
