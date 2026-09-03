/*
  Arduino UNO R4 + 2x Olimex EKG/EMG boards
  Lightweight dual raw EMG acquisition

  Purpose:
  - Read raw analog EMG from two Olimex EMG analog outputs
  - Board 1 OUT -> Arduino A0
  - Board 2 OUT -> Arduino A1
  - Send timestamped raw ADC samples to Python
  - No filtering, no baseline correction, no RMS, no envelope on Arduino

  Serial output:
  sample_index,time_us,emg_a0_adc,emg_a1_adc

  Python handles:
  - baseline estimation per channel
  - centering per channel
  - rectification per channel
  - RMS per channel
  - envelope per channel
  - thresholding per channel
  - activation detection per channel
*/

const int EMG_A0_PIN = A0;
const int EMG_A1_PIN = A1;

// Sampling
const unsigned long SAMPLE_INTERVAL_US = 2000;   // 500 Hz

// ADC
const int ADC_BITS = 14;                         // UNO R4 scale: 0-16383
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

  // Olimex calibration-related digital pins are not used here.
  // Keep them high-impedance so they do not inject calibration signals.
  pinMode(4, INPUT);
  pinMode(9, INPUT);

  delay(500);

  Serial.print("# Arduino UNO R4 dual raw Olimex EMG acquisition | ");
  Serial.print("EMG_A0_PIN=A0 | EMG_A1_PIN=A1 | ");
  Serial.print("ADC_BITS=");
  Serial.print(ADC_BITS);
  Serial.print(" | ADC_MAX=");
  Serial.print(ADC_MAX_VALUE);
  Serial.print(" | fs=500Hz");
  Serial.println();

  Serial.println("sample_index,time_us,emg_a0_adc,emg_a1_adc");

  lastSampleUs = micros();
}

void loop() {
  unsigned long nowUs = micros();

  if ((unsigned long)(nowUs - lastSampleUs) >= SAMPLE_INTERVAL_US) {
    lastSampleUs += SAMPLE_INTERVAL_US;

    int emgA0Adc = analogRead(EMG_A0_PIN);
    int emgA1Adc = analogRead(EMG_A1_PIN);

    Serial.print(sampleIndex);
    Serial.print(",");
    Serial.print(nowUs);
    Serial.print(",");
    Serial.print(emgA0Adc);
    Serial.print(",");
    Serial.println(emgA1Adc);

    sampleIndex++;
  }
}
