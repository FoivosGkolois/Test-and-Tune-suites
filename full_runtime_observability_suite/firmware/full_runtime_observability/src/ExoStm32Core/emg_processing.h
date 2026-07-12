#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

struct EmgProcessingOutput {
  float emg_1_envelope_adc_rms = 0.0f;
  float emg_2_envelope_adc_rms = 0.0f;
  bool muscle_activation = false;
};

void initializeEmgProcessing();
void resetEmgProcessingState();
EmgProcessingOutput updateEmgProcessing(int emg_1_raw_adc,
                                        int emg_2_raw_adc,
                                        const RuntimeParameters& parameters);

}  // namespace exo
