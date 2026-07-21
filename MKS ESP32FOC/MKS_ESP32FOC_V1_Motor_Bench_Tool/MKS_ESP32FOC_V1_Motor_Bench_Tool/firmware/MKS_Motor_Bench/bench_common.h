#pragma once

#include <Arduino.h>
#include <math.h>
#include <string.h>

namespace bench {

constexpr unsigned long SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_PERIOD_MS = 20;  // 50 Hz
constexpr uint32_t HOST_TIMEOUT_MS = 750;
constexpr size_t RX_BUFFER_SIZE = 256;
constexpr size_t MAX_ARGS = 12;

struct ParsedCommand {
  long id = -1;
  char* verb = nullptr;
  char* args[MAX_ARGS] = {nullptr};
  size_t arg_count = 0;
};

class LineReader {
 public:
  bool poll(Stream& stream, char*& line_out) {
    while (stream.available() > 0) {
      const char c = static_cast<char>(stream.read());
      if (c == '\r') continue;
      if (c == '\n') {
        if (length_ == 0) continue;
        buffer_[length_] = '\0';
        length_ = 0;
        line_out = buffer_;
        return true;
      }
      if (length_ < RX_BUFFER_SIZE - 1) {
        buffer_[length_++] = c;
      } else {
        length_ = 0;
        overflowed_ = true;
      }
    }
    return false;
  }

  bool takeOverflowFlag() {
    const bool value = overflowed_;
    overflowed_ = false;
    return value;
  }

 private:
  char buffer_[RX_BUFFER_SIZE] = {0};
  size_t length_ = 0;
  bool overflowed_ = false;
};

inline bool parseCommand(char* line, ParsedCommand& out) {
  char* save = nullptr;
  char* token = strtok_r(line, ",", &save);
  if (token == nullptr || strcmp(token, "CMD") != 0) return false;

  token = strtok_r(nullptr, ",", &save);
  if (token == nullptr) return false;
  char* end = nullptr;
  const long id = strtol(token, &end, 10);
  if (end == token || *end != '\0' || id < 0) return false;

  token = strtok_r(nullptr, ",", &save);
  if (token == nullptr || *token == '\0') return false;

  out = ParsedCommand{};
  out.id = id;
  out.verb = token;
  while (out.arg_count < MAX_ARGS) {
    token = strtok_r(nullptr, ",", &save);
    if (token == nullptr) break;
    out.args[out.arg_count++] = token;
  }
  return true;
}

inline bool parseFloat(const char* text, float& value) {
  if (text == nullptr) return false;
  char* end = nullptr;
  const float parsed = strtof(text, &end);
  if (end == text || *end != '\0' || !isfinite(parsed)) return false;
  value = parsed;
  return true;
}

inline bool parseInt(const char* text, int& value) {
  if (text == nullptr) return false;
  char* end = nullptr;
  const long parsed = strtol(text, &end, 10);
  if (end == text || *end != '\0') return false;
  value = static_cast<int>(parsed);
  return true;
}

inline float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

inline void printFloat(Print& out, float value, int decimals = 6) {
  if (isfinite(value)) out.print(value, decimals);
  else out.print("nan");
}

inline void sendAck(long id, const char* verb, const char* detail = nullptr) {
  Serial.print("ACK,"); Serial.print(id); Serial.print(','); Serial.print(verb);
  if (detail != nullptr && *detail != '\0') { Serial.print(','); Serial.print(detail); }
  Serial.println();
}

inline void sendNack(long id, const char* reason) {
  Serial.print("NACK,"); Serial.print(id); Serial.print(','); Serial.println(reason);
}

inline void sendEvent(const char* level, const char* name, const char* detail = nullptr) {
  Serial.print("EVENT,"); Serial.print(level); Serial.print(','); Serial.print(name);
  if (detail != nullptr && *detail != '\0') { Serial.print(','); Serial.print(detail); }
  Serial.println();
}

inline const char* magnetStatusName(uint8_t status_register) {
  const bool detected = (status_register & 0x20U) != 0;
  const bool weak = (status_register & 0x10U) != 0;
  const bool strong = (status_register & 0x08U) != 0;
  if (!detected) return "NO_MAGNET";
  if (weak) return "TOO_WEAK";
  if (strong) return "TOO_STRONG";
  return "OK";
}

}  // namespace bench
