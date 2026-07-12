/*
  AS5600 Live Alignment Tool
  Standalone diagnostic firmware. Does not drive the motor.

  Purpose:
    Stream AS5600 magnetic quality and angle data in a simple CSV format
    for the host-side live alignment GUI.

  Wiring assumption:
    AS5600 on default Wire bus, address 0x36.

  Serial:
    115200 baud
*/

#include <Arduino.h>
#include <Wire.h>

static const uint8_t AS5600_ADDR = 0x36;
static const uint32_t SERIAL_BAUD = 115200;
static const uint32_t SAMPLE_PERIOD_MS = 50;  // 20 Hz, human-friendly live tuning

static const uint8_t REG_STATUS = 0x0B;
static const uint8_t REG_RAW_ANGLE_H = 0x0C;
static const uint8_t REG_AGC = 0x1A;
static const uint8_t REG_MAGNITUDE_H = 0x1B;

static uint32_t last_sample_ms = 0;
static bool have_last_raw = false;
static uint16_t last_raw = 0;

bool writeRegisterAddress(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  return Wire.endTransmission(false) == 0;
}

bool readU8(uint8_t reg, uint8_t &value) {
  if (!writeRegisterAddress(reg)) return false;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool readU16_12bit(uint8_t reg_hi, uint16_t &value) {
  if (!writeRegisterAddress(reg_hi)) return false;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return false;
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  value = ((uint16_t)(hi & 0x0F) << 8) | lo;
  return true;
}

bool probeAck() {
  Wire.beginTransmission(AS5600_ADDR);
  return Wire.endTransmission() == 0;
}

int16_t circularDeltaRaw(uint16_t current, uint16_t previous) {
  int16_t delta = (int16_t)current - (int16_t)previous;
  if (delta > 2048) delta -= 4096;
  if (delta < -2048) delta += 4096;
  return delta;
}

const char* qualityLabel(bool ack, bool md, bool ml, bool mh, uint16_t mag, uint8_t agc) {
  if (!ack) return "NO_I2C_ACK";
  if (!md) return "NO_MAGNET";
  if (ml) return "FIELD_TOO_LOW";
  if (mh) return "FIELD_TOO_HIGH";

  // AS5600 gives only coarse magnetic flags. AGC/MAG are used as stability hints,
  // not as absolute calibration truth across all magnet geometries.
  if (mag < 80) return "LOW_MARGIN";
  if (mag > 3900) return "HIGH_MARGIN";
  if (agc < 5 || agc > 250) return "AGC_EDGE";
  return "GOOD";
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);

  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  Serial.println("# AS5600 Live Alignment Tool");
  Serial.println("# Motor driver must remain powered off / disabled.");
  Serial.println("# Format:");
  Serial.println("# AS5600,ms,ack,MD,ML,MH,AGC,MAG,RAW,DEG,DELTA_RAW,QUALITY");
}

void loop() {
  const uint32_t now = millis();
  if (now - last_sample_ms < SAMPLE_PERIOD_MS) return;
  last_sample_ms = now;

  const bool ack = probeAck();

  uint8_t status = 0;
  uint8_t agc = 0;
  uint16_t mag = 0;
  uint16_t raw = 0;

  bool status_ok = false;
  bool agc_ok = false;
  bool mag_ok = false;
  bool raw_ok = false;

  if (ack) {
    status_ok = readU8(REG_STATUS, status);
    agc_ok = readU8(REG_AGC, agc);
    mag_ok = readU16_12bit(REG_MAGNITUDE_H, mag);
    raw_ok = readU16_12bit(REG_RAW_ANGLE_H, raw);
  }

  const bool md = status_ok && ((status & 0x20) != 0);
  const bool ml = status_ok && ((status & 0x10) != 0);
  const bool mh = status_ok && ((status & 0x08) != 0);

  int16_t delta_raw = 0;
  if (raw_ok && have_last_raw) {
    delta_raw = circularDeltaRaw(raw, last_raw);
  }
  if (raw_ok) {
    last_raw = raw;
    have_last_raw = true;
  } else {
    have_last_raw = false;
  }

  const float deg = raw_ok ? (raw * 360.0f / 4096.0f) : -1.0f;
  const char* q = qualityLabel(ack, md, ml, mh, mag_ok ? mag : 0, agc_ok ? agc : 0);

  Serial.print("AS5600,");
  Serial.print(now);
  Serial.print(',');
  Serial.print(ack ? 1 : 0);
  Serial.print(',');
  Serial.print(md ? 1 : 0);
  Serial.print(',');
  Serial.print(ml ? 1 : 0);
  Serial.print(',');
  Serial.print(mh ? 1 : 0);
  Serial.print(',');
  Serial.print(agc_ok ? agc : 0);
  Serial.print(',');
  Serial.print(mag_ok ? mag : 0);
  Serial.print(',');
  Serial.print(raw_ok ? raw : 0);
  Serial.print(',');
  Serial.print(deg, 2);
  Serial.print(',');
  Serial.print(delta_raw);
  Serial.print(',');
  Serial.println(q);
}
