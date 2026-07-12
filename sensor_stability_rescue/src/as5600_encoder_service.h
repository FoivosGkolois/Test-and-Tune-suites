#pragma once

#include <Arduino.h>

namespace exo {

struct As5600EncoderSnapshot {
  bool ok = false;
  uint16_t raw_angle = 0;
  uint32_t timestamp_us = 0;
  bool simplefoc_snapshot = false;
  const char* failure_reason = "not_read_yet";
};

void initializeAs5600EncoderService();
void setAs5600SimpleFocSnapshotActive(bool active);
void publishAs5600SimpleFocAngleRad(float angle_rad, uint32_t timestamp_us);
As5600EncoderSnapshot readAs5600EncoderForFrame(uint32_t timestamp_us);
As5600EncoderSnapshot getLastAs5600EncoderSnapshot();
// Diagnostic-only accessor: exact result returned for the most recent 100 Hz frame.
As5600EncoderSnapshot getLastAs5600FrameResult();
bool isAs5600SimpleFocSnapshotActive();

}  // namespace exo
