#include <Arduino_Modulino.h>
#include <Arduino_LSM6DSOX.h>

/*
  Lightweight Arduino role:
  - read two IMUs
  - timestamp
  - sample counter
  - status flags
  - stream raw CSV
  - accept C/c as calibration trigger marker only

  Heavy processing stays in Python:
  - axis mapping
  - angle estimation
  - complementary filter
  - calibration average
  - knee flexion / knee phi
  - GUI
*/

const unsigned long SAMPLE_INTERVAL_MS = 10;   // ~100 Hz

LSM6DSOXClass imuThigh(Wire1, 0x6A);
LSM6DSOXClass imuShank(Wire1, 0x6B);

struct ImuData {
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
};

unsigned long lastSampleTimeMs = 0;
unsigned long sampleCounter = 0;

bool calibrationTriggerPending = false;

// status bitmask
// bit 0 = valid sample
// bit 1 = calibration trigger received
const int STATUS_VALID_SAMPLE = 1;
const int STATUS_CALIBRATION_TRIGGER = 2;

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char command = Serial.read();

    if (command == 'C' || command == 'c') {
      calibrationTriggerPending = true;
    }
  }
}

bool allImuDataAvailable() {
  return (
    imuThigh.accelerationAvailable() &&
    imuThigh.gyroscopeAvailable() &&
    imuShank.accelerationAvailable() &&
    imuShank.gyroscopeAvailable()
  );
}

bool readOneImu(LSM6DSOXClass &imu, ImuData &data) {
  bool accOk = imu.readAcceleration(data.ax, data.ay, data.az);
  bool gyroOk = imu.readGyroscope(data.gx, data.gy, data.gz);

  return accOk && gyroOk;
}

void printCsvHeader() {
  Serial.println(
    "time_ms,"
    "sample_id,"
    "status,"
    "thigh_ax,thigh_ay,thigh_az,"
    "thigh_gx,thigh_gy,thigh_gz,"
    "shank_ax,shank_ay,shank_az,"
    "shank_gx,shank_gy,shank_gz"
  );
}

void printRawSample(
  unsigned long timeMs,
  unsigned long sampleId,
  int status,
  const ImuData &thigh,
  const ImuData &shank
) {
  Serial.print(timeMs);
  Serial.print(",");

  Serial.print(sampleId);
  Serial.print(",");

  Serial.print(status);
  Serial.print(",");

  Serial.print(thigh.ax, 6);
  Serial.print(",");
  Serial.print(thigh.ay, 6);
  Serial.print(",");
  Serial.print(thigh.az, 6);
  Serial.print(",");

  Serial.print(thigh.gx, 6);
  Serial.print(",");
  Serial.print(thigh.gy, 6);
  Serial.print(",");
  Serial.print(thigh.gz, 6);
  Serial.print(",");

  Serial.print(shank.ax, 6);
  Serial.print(",");
  Serial.print(shank.ay, 6);
  Serial.print(",");
  Serial.print(shank.az, 6);
  Serial.print(",");

  Serial.print(shank.gx, 6);
  Serial.print(",");
  Serial.print(shank.gy, 6);
  Serial.print(",");
  Serial.println(shank.gz, 6);
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  Modulino.begin();

  if (!imuThigh.begin()) {
    Serial.println("ERROR,THIGH_IMU_NOT_FOUND,0x6A");
    while (1);
  }

  if (!imuShank.begin()) {
    Serial.println("ERROR,SHANK_IMU_NOT_FOUND,0x6B");
    while (1);
  }

  printCsvHeader();

  lastSampleTimeMs = millis();
}

void loop() {
  handleSerialCommands();

  unsigned long nowMs = millis();

  if (nowMs - lastSampleTimeMs < SAMPLE_INTERVAL_MS) {
    return;
  }

  if (!allImuDataAvailable()) {
    return;
  }

  ImuData thigh;
  ImuData shank;

  bool thighOk = readOneImu(imuThigh, thigh);
  bool shankOk = readOneImu(imuShank, shank);

  if (!thighOk || !shankOk) {
    return;
  }

  lastSampleTimeMs = nowMs;
  sampleCounter++;

  int status = STATUS_VALID_SAMPLE;

  if (calibrationTriggerPending) {
    status |= STATUS_CALIBRATION_TRIGGER;
    calibrationTriggerPending = false;
  }

  printRawSample(
    nowMs,
    sampleCounter,
    status,
    thigh,
    shank
  );
}