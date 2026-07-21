#pragma once

#include <Arduino.h>
#include <math.h>
#include <string.h>

namespace nodeproto {

constexpr size_t RX_BUFFER_SIZE = 256;
constexpr size_t MAX_ARGS = 14;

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
    const bool result = overflowed_;
    overflowed_ = false;
    return result;
  }

 private:
  char buffer_[RX_BUFFER_SIZE] = {0};
  size_t length_ = 0;
  bool overflowed_ = false;
};

inline bool parseCommand(char* line, ParsedCommand& out) {
  char* save = nullptr;
  char* token = strtok_r(line, ",", &save);
  if (token == nullptr || strcmp(token, "MKS_CMD") != 0) return false;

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

inline void sendAck(Print& out, long id, const char* verb, const char* detail = nullptr) {
  out.print("MKS_ACK,"); out.print(id); out.print(','); out.print(verb);
  if (detail != nullptr && *detail != '\0') { out.print(','); out.print(detail); }
  out.println();
}

inline void sendNack(Print& out, long id, const char* reason) {
  out.print("MKS_NACK,"); out.print(id); out.print(','); out.println(reason);
}

inline void sendEvent(Print& out, const char* level, const char* name, const char* detail = nullptr) {
  out.print("MKS_EVENT,"); out.print(level); out.print(','); out.print(name);
  if (detail != nullptr && *detail != '\0') { out.print(','); out.print(detail); }
  out.println();
}

inline bool uartPinAllowed(int pin) {
  // Avoid flash pins and all pins already used by M0 PWM, encoder and current sense.
  if (pin < 0 || pin > 39) return false;
  switch (pin) {
    case 6: case 7: case 8: case 9: case 10: case 11:
    case 18: case 19: case 22: case 25: case 32: case 33:
    case 36: case 39:
      return false;
    default:
      return true;
  }
}


}  // namespace nodeproto
