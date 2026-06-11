#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "hpom/policy_engine.hpp"
#include "hpom/realtime.hpp"

namespace {

struct Options {
  std::string model_path;
  hpom::RobotType robot_type = hpom::RobotType::kG1;
  std::size_t joint_count = hpom::default_joint_count(hpom::RobotType::kG1);
  int warmup = 50;
  int iterations = 1000;
  bool prefer_coreml = true;
  bool force_cpu = false;
  bool coreml_require_static_shapes = true;
  bool coreml_enable_on_subgraphs = false;
  bool coreml_create_mlprogram = false;
  bool coreml_use_model_cache = false;
  std::string coreml_compute_units;
  std::string coreml_cache_dir;
};

std::string require_value(int* index, int argc, char** argv) {
  if (*index + 1 >= argc) {
    throw std::invalid_argument(std::string("missing value for ") + argv[*index]);
  }
  ++(*index);
  return argv[*index];
}

void usage(const char* argv0) {
  std::cerr
      << "Usage: " << argv0 << " --model PATH [options]\n"
      << "  --robot g1|h1\n"
      << "  --joints N\n"
      << "  --warmup N\n"
      << "  --iterations N\n"
      << "  --cpu\n"
      << "  --no-coreml\n"
      << "  --coreml-compute-units VALUE  default|cpu|cpu-gpu|ane\n"
      << "  --coreml-cache-dir PATH      Enable persistent CoreML cache\n"
      << "  --coreml-no-cache\n"
      << "  --coreml-no-static-shapes\n"
      << "  --coreml-enable-subgraphs\n"
      << "  --coreml-mlprogram\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (arg == "--model") {
      options.model_path = require_value(&i, argc, argv);
    } else if (arg == "--robot") {
      const std::string value = require_value(&i, argc, argv);
      options.robot_type = hpom::parse_robot_type(value.c_str());
      options.joint_count = hpom::default_joint_count(options.robot_type);
    } else if (arg == "--joints") {
      options.joint_count = static_cast<std::size_t>(std::stoul(require_value(&i, argc, argv)));
    } else if (arg == "--warmup") {
      options.warmup = std::stoi(require_value(&i, argc, argv));
    } else if (arg == "--iterations") {
      options.iterations = std::stoi(require_value(&i, argc, argv));
    } else if (arg == "--cpu") {
      options.force_cpu = true;
      options.prefer_coreml = false;
    } else if (arg == "--no-coreml") {
      options.prefer_coreml = false;
    } else if (arg == "--coreml-compute-units") {
      options.coreml_compute_units = require_value(&i, argc, argv);
    } else if (arg == "--coreml-cache-dir") {
      options.coreml_cache_dir = require_value(&i, argc, argv);
      options.coreml_use_model_cache = true;
    } else if (arg == "--coreml-no-cache") {
      options.coreml_use_model_cache = false;
    } else if (arg == "--coreml-no-static-shapes") {
      options.coreml_require_static_shapes = false;
    } else if (arg == "--coreml-enable-subgraphs") {
      options.coreml_enable_on_subgraphs = true;
    } else if (arg == "--coreml-mlprogram") {
      options.coreml_create_mlprogram = true;
    } else {
      throw std::invalid_argument("unknown option: " + arg);
    }
  }
  if (options.model_path.empty()) {
    throw std::invalid_argument("--model is required");
  }
  return options;
}

uint64_t percentile(const std::vector<uint64_t>& values, double p) {
  if (values.empty()) return 0;
  const auto index = static_cast<std::size_t>((values.size() - 1) * p);
  return values[index];
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    hpom::PolicyEngineConfig config;
    config.model_path = options.model_path;
    config.robot_type = options.robot_type;
    config.joint_count = options.joint_count;
    config.prefer_coreml = options.prefer_coreml;
    config.force_cpu = options.force_cpu;
    config.coreml_require_static_shapes = options.coreml_require_static_shapes;
    config.coreml_enable_on_subgraphs = options.coreml_enable_on_subgraphs;
    config.coreml_create_mlprogram = options.coreml_create_mlprogram;
    config.coreml_use_model_cache = options.coreml_use_model_cache;
    config.coreml_compute_units = options.coreml_compute_units;
    config.coreml_cache_dir = options.coreml_cache_dir;

    auto engine = hpom::create_policy_engine(config);
    std::vector<float> observation(std::max<std::size_t>(engine->input_size(), options.joint_count), 0.0F);
    for (std::size_t i = 0; i < observation.size(); ++i) {
      observation[i] = 0.001F * static_cast<float>(i % 97);
    }
    std::vector<float> action;
    for (int i = 0; i < options.warmup; ++i) {
      engine->infer(observation, &action);
    }

    std::vector<uint64_t> samples;
    samples.reserve(static_cast<std::size_t>(options.iterations));
    for (int i = 0; i < options.iterations; ++i) {
      const uint64_t start = hpom::monotonic_time_ns();
      engine->infer(observation, &action);
      samples.push_back(hpom::monotonic_time_ns() - start);
    }
    std::sort(samples.begin(), samples.end());
    uint64_t sum = 0;
    for (uint64_t sample : samples) sum += sample;
    const double avg_us = static_cast<double>(sum) / static_cast<double>(samples.size()) / 1000.0;

    std::cout << "backend=" << engine->backend_name()
              << " input=" << engine->input_size()
              << " output=" << engine->output_size()
              << " iterations=" << samples.size() << "\n";
    std::cout << "avg_us=" << avg_us
              << " p50_us=" << percentile(samples, 0.50) / 1000
              << " p95_us=" << percentile(samples, 0.95) / 1000
              << " p99_us=" << percentile(samples, 0.99) / 1000
              << " max_us=" << samples.back() / 1000 << "\n";

    const uint64_t p99_ns = percentile(samples, 0.99);
    const double suggested_hz = p99_ns > 0 ? 1'000'000'000.0 / (static_cast<double>(p99_ns) / 0.70) : 0.0;
    std::cout << "suggested_rate_hz_at_70pct_budget=" << static_cast<int>(suggested_hz) << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-bench-model: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}
