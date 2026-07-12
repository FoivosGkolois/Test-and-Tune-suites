/*
  Full-runtime observability firmware.

  This is a diagnostic copy of the active Mode 1 firmware. It preserves the
  production protocol and telemetry schema while adding low-rate DBG_OBS and
  event-level DBG_EVT lines. Motor behavior, safety logic, I2C acquisition,
  command semantics, and telemetry field order are not intentionally changed.
*/

#include <Arduino.h>
#include "src/ExoStm32Core/ExoStm32Core.h"
#include "src/ExoStm32Core/config.h"

void setup() {
  Serial.begin(exo::SERIAL_BAUD_RATE);

  const uint32_t wait_start_ms = millis();
  while (!Serial && (millis() - wait_start_ms < exo::SERIAL_WAIT_TIMEOUT_MS)) {
  }

  exo::initializeFirmwareCore(Serial, exo::FirmwareProfile::FULL_WEARABLE_SAFETY);
}

void loop() {
  exo::updateFirmwareCore(Serial);
}
