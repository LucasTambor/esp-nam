#pragma once

#include <memory>

#include <NAM/model_config.h>

namespace nam
{
namespace wavenet
{
namespace a2_esp_s3
{

/// Worker-facing base so parallel slices can call into the model without templates.
class A2EspS3WorkerModel
{
public:
  virtual ~A2EspS3WorkerModel() = default;
  virtual void run_layer_frames(int layer_idx, const float *cond, int begin, int end) = 0;
  virtual void run_head_frames(float *output, int begin, int end) = 0;
};

/// Passed as nam_parallel_fn ctx from A2EspS3Model layer/head splits.
struct FrameJob {
  A2EspS3WorkerModel *model = nullptr;
  int layer = -1; /* >=0: layer forward; -1: head */
  const float *cond = nullptr;
  float *head_out = nullptr;
};

/// \brief Build a ModelConfig that instantiates A2EspS3Model<3> or A2EspS3Model<8>.
/// \param channels Must be 3 or 8.
/// \param sample_rate Expected training sample rate (-1 if unknown).
std::unique_ptr<ModelConfig> create_a2_esp_s3_config(int channels, double sample_rate);

} // namespace a2_esp_s3
} // namespace wavenet
} // namespace nam