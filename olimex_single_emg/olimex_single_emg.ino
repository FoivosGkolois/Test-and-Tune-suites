/*
  Arduino UNO R4 + Olimex EKG/EMG Shield
  Lightweight raw EMG acquisition

  Purpose:
  - Read raw analog EMG from Olimex shield
  - Send timestamped raw ADC samples to Python
  - No filtering, no baseline correction, no RMS, no envelope

  Hardware:
  - Olimex AIN_SEL jumper at 9/10 -> Arduino analog input A4
  - D4/D9 jumper is for calibration signal routing, not for analog EMG reading

  Serial output:
  sample_index,time_us,raw_adc

  Python handles:
  - baseline estimation
  - centering
  - rectification
  - RMS
  - envelope
  - thresholding
  - activation detection
*/

const int EMG_PIN = A4;

// Sampling
const unsigned long SAMPLE_INTERVAL_US = 2000;   // 100 Hz

// ADC
const int ADC_BITS = 14;                          // UNO R4 scale: 0-16383
const int ADC_MAX_VALUE = (1 << ADC_BITS) - 1;

// Serial
const unsigned long BAUD_RATE = 460800;

// State
unsigned long lastSampleUs = 0;
unsigned long sampleIndex = 0;

void setup() {
  Serial.begin(BAUD_RATE);
  while (!Serial) {
    ;
  }

  analogReadResolution(ADC_BITS);

  // Do not drive Olimex calibration-related pins.
  pinMode(4, INPUT);
  pinMode(9, INPUT);

  delay(500);

  Serial.print("# Arduino UNO R4 raw Olimex EMG acquisition | ");
  Serial.print("EMG_PIN=A4 | ");
  Serial.print("ADC_BITS=");
  Serial.print(ADC_BITS);
  Serial.print(" | ADC_MAX=");
  Serial.print(ADC_MAX_VALUE);
  Serial.print(" | fs=100Hz");
  Serial.println();

  Serial.println("sample_index,time_us,raw_adc");

  lastSampleUs = micros();
}

void loop() {
  unsigned long nowUs = micros();

  if ((unsigned long)(nowUs - lastSampleUs) >= SAMPLE_INTERVAL_US) {
    lastSampleUs += SAMPLE_INTERVAL_US;

    int rawAdc = analogRead(EMG_PIN);

    Serial.print(sampleIndex);
    Serial.print(",");
    Serial.print(nowUs);
    Serial.print(",");
    Serial.println(rawAdc);

    sampleIndex++;
  }
}