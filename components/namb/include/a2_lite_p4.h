#pragma once

#include <memory>

#include <NAM/model_config.h>

namespace nam
{
namespace wavenet
{
namespace a2_lite_p4
{

/// Worker-facing base so dual-core ESP32-P4 slices can invoke layer/head blocks.
class A2LiteP4WorkerModel
{
public:
  virtual ~A2LiteP4WorkerModel() = default;
  virtual void run_layer_frames(int layer_idx, const float *cond, int begin, int end) = 0;
  virtual void run_head_frames(float *output, int begin, int end) = 0;
};

/// Passed as nam_parallel_fn ctx from A2LiteP4Model layer/head splits.
struct FrameJob {
  A2LiteP4WorkerModel *model = nullptr;
  int layer = -1; /* >=0: layer forward; -1: head */
  const float *cond = nullptr;
  float *head_out = nullptr;
};

/// Build a ModelConfig that instantiates the ESP32-P4 3-channel A2-Lite float model in HP L2MEM SRAM.
std::unique_ptr<ModelConfig> create_a2_lite_p4_config(double sample_rate);

} // namespace a2_lite_p4
} // namespace wavenet
} // namespace nam
