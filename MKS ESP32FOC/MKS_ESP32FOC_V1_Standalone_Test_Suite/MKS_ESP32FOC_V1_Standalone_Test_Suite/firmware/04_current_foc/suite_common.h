#pragma once

#include <Arduino.h>
#include <math.h>

namespace mks_suite {

constexpr unsigned long SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_PERIOD_MS = 20;       // 50 Hz
constexpr uint32_t HOST_TIMEOUT_MS = 750;
constexpr size_t RX_BUFFER_SIZE = 192;
constexpr size_t MAX_ARGS = 5;

struct ParsedCommand {
  long id = -1;
  char* verb = nullptr;
  char* args[MAX_ARGS] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  size_t arg_count = 0;
};

struct TelemetryFrame {
  const char* stage = "UNKNOWN";
  uint32_t sample_index = 0;
  uint32_t timestamp_ms = 0;
  const char* state = "BOOT";
  bool enabled = false;
  bool foc_ready = false;
  float angle_rad = NAN;
  float velocity_rad_s = NAN;
  int raw_angle = -1;
  const char* magnet = "UNKNOWN";
  int adc_a_raw = -1;
  int adc_b_raw = -1;
  float ia_A = NAN;
  float ib_A = NAN;
  float ic_A = NAN;
  float iq_A = NAN;
  float id_A = NAN;
  float target = 0.0f;
  const char* fault = "NONE";
  uint32_t loop_us = 0;
};

class LineReader {
 public:
  bool poll(Stream& stream, char*& line_out) {
    while (stream.available() > 0) {
      const char c = static_cast<char>(stream.read());
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        if (length_ == 0) {
          continue;
        }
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
  if (token == nullptr || strcmp(token, "CMD") != 0) {
    return false;
  }

  token = strtok_r(nullptr, ",", &save);
  if (token == nullptr) {
    return false;
  }
  char* end = nullptr;
  const long id = strtol(token, &end, 10);
  if (end == token || *end != '\0' || id < 0) {
    return false;
  }

  token = strtok_r(nullptr, ",", &save);
  if (token == nullptr || *token == '\0') {
    return false;
  }

  out = ParsedCommand{};
  out.id = id;
  out.verb = token;
  while (out.arg_count < MAX_ARGS) {
    token = strtok_r(nullptr, ",", &save);
    if (token == nullptr) {
      break;
    }
    out.args[out.arg_count++] = token;
  }
  return true;
}

inline bool parseFiniteFloat(const char* text, float& value) {
  if (text == nullptr) {
    return false;
  }
  char* end = nullptr;
  const float parsed = strtof(text, &end);
  if (end == text || *end != '\0' || !isfinite(parsed)) {
    return false;
  }
  value = parsed;
  return true;
}

inline float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

inline void printFloatOrNan(Print& out, float value, int decimals = 6) {
  if (isfinite(value)) {
    out.print(value, decimals);
  } else {
    out.print("nan");
  }
}

inline void sendAck(long id, const char* verb, const char* detail = nullptr) {
  Serial.print("ACK,");
  Serial.print(id);
  Serial.print(',');
  Serial.print(verb);
  if (detail != nullptr && *detail != '\0') {
    Serial.print(',');
    Serial.print(detail);
  }
  Serial.println();
}

inline void sendNack(long id, const char* reason) {
  Serial.print("NACK,");
  Serial.print(id);
  Serial.print(',');
  Serial.println(reason);
}

inline void sendEvent(const char* level, const char* name, const char* detail = nullptr) {
  Serial.print("EVENT,");
  Serial.print(level);
  Serial.print(',');
  Serial.print(name);
  if (detail != nullptr && *detail != '\0') {
    Serial.print(',');
    Serial.print(detail);
  }
  Serial.println();
}

inline void sendHello(const char* stage, const char* capabilities) {
  Serial.print("HELLO,MKS_V1_SUITE,");
  Serial.print(stage);
  Serial.print(",1.0.0,");
  Serial.print(SERIAL_BAUD);
  Serial.print(',');
  Serial.println(capabilities);
}

inline void sendStatus(const char* stage,
                       const char* state,
                       bool enabled,
                       bool foc_ready,
                       const char* fault,
                       const char* extra = nullptr) {
  Serial.print("STATUS,");
  Serial.print(stage);
  Serial.print(',');
  Serial.print(state);
  Serial.print(',');
  Serial.print(enabled ? 1 : 0);
  Serial.print(',');
  Serial.print(foc_ready ? 1 : 0);
  Serial.print(',');
  Serial.print(fault);
  if (extra != nullptr && *extra != '\0') {
    Serial.print(',');
    Serial.print(extra);
  }
  Serial.println();
}

inline void sendTelemetry(const TelemetryFrame& f) {
  Serial.print("TEL,");
  Serial.print(f.stage); Serial.print(',');
  Serial.print(f.sample_index); Serial.print(',');
  Serial.print(f.timestamp_ms); Serial.print(',');
  Serial.print(f.state); Serial.print(',');
  Serial.print(f.enabled ? 1 : 0); Serial.print(',');
  Serial.print(f.foc_ready ? 1 : 0); Serial.print(',');
  printFloatOrNan(Serial, f.angle_rad); Serial.print(',');
  printFloatOrNan(Serial, f.velocity_rad_s); Serial.print(',');
  Serial.print(f.raw_angle); Serial.print(',');
  Serial.print(f.magnet); Serial.print(',');
  Serial.print(f.adc_a_raw); Serial.print(',');
  Serial.print(f.adc_b_raw); Serial.print(',');
  printFloatOrNan(Serial, f.ia_A); Serial.print(',');
  printFloatOrNan(Serial, f.ib_A); Serial.print(',');
  printFloatOrNan(Serial, f.ic_A); Serial.print(',');
  printFloatOrNan(Serial, f.iq_A); Serial.print(',');
  printFloatOrNan(Serial, f.id_A); Serial.print(',');
  printFloatOrNan(Serial, f.target); Serial.print(',');
  Serial.print(f.fault); Serial.print(',');
  Serial.println(f.loop_us);
}

inline const char* magnetStatusName(uint8_t status_register) {
  const bool md = (status_register & 0x20U) != 0;
  const bool ml = (status_register & 0x10U) != 0;
  const bool mh = (status_register & 0x08U) != 0;
  if (!md) return "NO_MAGNET";
  if (ml) return "TOO_WEAK";
  if (mh) return "TOO_STRONG";
  return "OK";
}

inline bool isCommonPassiveCommand(const ParsedCommand& cmd) {
  return strcmp(cmd.verb, "HELLO") == 0 || strcmp(cmd.verb, "STATUS") == 0 ||
         strcmp(cmd.verb, "START_TELEM") == 0 || strcmp(cmd.verb, "STOP_TELEM") == 0 ||
         strcmp(cmd.verb, "PING") == 0 || strcmp(cmd.verb, "ESTOP") == 0 ||
         strcmp(cmd.verb, "DISABLE") == 0;
}

}  // namespace mks_suite
