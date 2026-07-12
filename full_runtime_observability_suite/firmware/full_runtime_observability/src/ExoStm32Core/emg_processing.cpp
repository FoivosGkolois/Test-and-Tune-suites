#include "emg_processing.h"

#include <math.h>

namespace exo {
namespace {

constexpr uint8_t MAX_EMG_WINDOW_SAMPLES = 50;
int emg_1_buffer[MAX_EMG_WINDOW_SAMPLES] = {};
int emg_2_buffer[MAX_EMG_WINDOW_SAMPLES] = {};
uint8_t emg_index = 0;
uint8_t emg_count = 0;

uint8_t constrainedWindowSamples(const RuntimeParameters& parameters) {
  const int requested = parameters.assist_emg_window_samples;
  if (requested < 1) {
    return 1;
  }
  if (requested > MAX_EMG_WINDOW_SAMPLES) {
    return MAX_EMG_WINDOW_SAMPLES;
  }
  return static_cast<uint8_t>(requested);
}

void updateEmgBuffers(int emg_1_raw_adc,
                      int emg_2_raw_adc,
                      const RuntimeParameters& parameters) {
  const uint8_t window = constrainedWindowSamples(parameters);
  if (emg_count > window) {
    resetEmgProcessingState();
  }

  emg_1_buffer[emg_index] = emg_1_raw_adc;
  emg_2_buffer[emg_index] = emg_2_raw_adc;
  emg_index = static_cast<uint8_t>((emg_index + 1) % window);
  if (emg_count < window) {
    ++emg_count;
  }
}

float meanCenteredRms(const int* buffer, uint8_t count) {
  if (count == 0) {
    return 0.0f;
  }

  float mean = 0.0f;
  for (uint8_t i = 0; i < count; ++i) {
    mean += static_cast<float>(buffer[i]);
  }
  mean /= static_cast<float>(count);

  float sum_sq = 0.0f;
  for (uint8_t i = 0; i < count; ++i) {
    const float centered = static_cast<float>(buffer[i]) - mean;
    sum_sq += centered * centered;
  }
  return sqrtf(sum_sq / static_cast<float>(count));
}

}  // namespace

void initializeEmgProcessing() { resetEmgProcessingState(); }

void resetEmgProcessingState() {
  for (uint8_t i = 0; i < MAX_EMG_WINDOW_SAMPLES; ++i) {
    emg_1_buffer[i] = 0;
    emg_2_buffer[i] = 0;
  }
  emg_index = 0;
  emg_count = 0;
}

EmgProcessingOutput updateEmgProcessing(int emg_1_raw_adc,
                                        int emg_2_raw_adc,
                                        const RuntimeParameters& parameters) {
  updateEmgBuffers(emg_1_raw_adc, emg_2_raw_adc, parameters);

  EmgProcessingOutput output;
  output.emg_1_envelope_adc_rms = meanCenteredRms(emg_1_buffer, emg_count);
  output.emg_2_envelope_adc_rms = meanCenteredRms(emg_2_buffer, emg_count);
  output.muscle_activation =
      output.emg_1_envelope_adc_rms >= parameters.assist_emg_active_threshold_adc_rms;
  return output;
}

}  // namespace exo
