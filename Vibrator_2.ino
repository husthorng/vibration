
/************************************************************
https://chatgpt.com/c/6b12839e-cd30-83e8-a5a6-52bd347119cc
  ESP32 + A227 CNC Vibration Monitoring System
  FFT + 8 Features + Blynk + Double Click Alarm Cancel

  BUT1       : GPIO16
  A227 OUT   : GPIO34
  LED1       : GPIO13 (Monitoring)
  LED2       : GPIO12 (Alarm)

  Blynk V6   : RMS (mV)

  Sampling Rate : 4000 Hz
  Sample Count  : 2048
  Serial        : 921600

  BUTTON:
  Short Press       = START
  Double Short Press= CANCEL ALARM
  Long Press 1 sec  = STOP

  ALARM:
  RMS > 5 mV = LED2 continuous blinking
  Double click = Cancel alarm
************************************************************/

//#define BLYNK_TEMPLATE_ID "TMPL6Nap1P2MW"
//#define BLYNK_TEMPLATE_NAME "hung cloud"
//#define BLYNK_AUTH_TOKEN "WyvirgReSWsTWpHRXeyDuR8HOlppvDjO"

#define BLYNK_TEMPLATE_ID "TMPL6xehbR8ym"
#define BLYNK_TEMPLATE_NAME "Quickstart Template"
#define BLYNK_AUTH_TOKEN "vsVt7s2ekCN3-0WYxef90jFYxuduEgcX"
//109horng@gmail.com mc327
//https://blynk.cloud/dashboard/1164610/global/devices/448309/organization/1164610/devices/4267104/dashboard

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <arduinoFFT.h>
#include <math.h>

// =================================================
// WiFi
// =================================================

char ssid[] = "husthung";
char pass[] = "ma2553968";

// =================================================
// Hardware
// =================================================

#define BUT1_PIN  16
#define PIEZO_PIN 34
#define LED1_PIN  13
#define LED2_PIN  12

// =================================================
// Sampling
// =================================================

#define SAMPLE_RATE  4000
#define SAMPLE_COUNT 2048

const uint32_t SAMPLE_PERIOD_US =
  1000000UL / SAMPLE_RATE;

// =================================================
// RMS thresholds (mV)
// =================================================

#define RMS_LOW_THRESHOLD  0.0f
#define RMS_HIGH_THRESHOLD 5.0f

// =================================================
// Button settings
// =================================================

const uint32_t DEBOUNCE_TIME = 30;
const uint32_t LONG_PRESS_TIME = 1000;
const uint32_t DOUBLE_CLICK_TIME = 500;

bool rawButtonState = HIGH;
bool stableButtonState = HIGH;

uint32_t lastDebounceTime = 0;
uint32_t buttonPressTime = 0;

bool longPressHandled = false;

uint8_t clickCount = 0;
uint32_t firstClickTime = 0;

// =================================================
// Monitoring
// =================================================

bool monitoring = false;

// =================================================
// Alarm settings
// =================================================

const uint32_t BLINK_INTERVAL = 250;

bool alarmActive = false;
bool led2State = false;

// True after alarm is cancelled.
// It prevents immediate retriggering until RMS
// returns to normal.
bool alarmAcknowledged = false;

uint32_t lastBlinkTime = 0;

// =================================================
// CNC experiment parameters
// =================================================

const char RUN_ID[] = "RUN001";

const int PART_ID = 0;
const char TOOL_ID[] = "T01";

const float RPM = 3000.0f;
const float FEED_RATE = 500.0f;
const float DOC = 0.5f;

// =================================================
// FFT arrays
// =================================================

float vReal[SAMPLE_COUNT];
float vImag[SAMPLE_COUNT];

ArduinoFFT<float> FFT(
  vReal,
  vImag,
  SAMPLE_COUNT,
  SAMPLE_RATE
);

// =================================================
// Features
// =================================================

float RMS = 0;
float Std = 0;
float PeakToPeak = 0;
float CrestFactor = 0;
float Kurtosis = 0;

float DominantFreq = 0;
float SpectralCentroid = 0;
float BandPower = 0;

// =================================================
// Block counter
// =================================================

uint32_t blockCount = 0;

// =================================================
// LED control
// =================================================

void normalLED(bool state) {

  digitalWrite(
    LED1_PIN,
    state ? HIGH : LOW
  );
}

void alarmLED(bool state) {

  digitalWrite(
    LED2_PIN,
    state ? HIGH : LOW
  );
}

// =================================================
// START monitoring
// =================================================

void startMonitoring() {

  if (monitoring) return;

  monitoring = true;

  alarmActive = false;
  alarmAcknowledged = false;

  clickCount = 0;
  led2State = false;

  normalLED(true);
  alarmLED(false);

  Serial.println("SYSTEM START");
  Serial.println("Monitoring ON");
}

// =================================================
// STOP monitoring
// =================================================

void stopMonitoring() {

  monitoring = false;

  alarmActive = false;
  alarmAcknowledged = false;

  clickCount = 0;
  led2State = false;

  normalLED(false);
  alarmLED(false);

  Serial.println("SYSTEM STOP");
  Serial.println("LED1 OFF");
  Serial.println("LED2 OFF");
}

// =================================================
// CANCEL alarm
// =================================================

void cancelAlarm() {

  alarmActive = false;

  // Prevent immediate retrigger
  alarmAcknowledged = true;

  led2State = false;

  alarmLED(false);

  Serial.println();
  Serial.println("================================");
  Serial.println("ALARM CANCELLED");
  Serial.println("DOUBLE CLICK DETECTED");
  Serial.println("MONITORING CONTINUES");
  Serial.println("================================");
}

// =================================================
// Button handling
// =================================================

void serviceButton() {

  bool reading = digitalRead(BUT1_PIN);

  // Detect input change
  if (reading != rawButtonState) {

    rawButtonState = reading;
    lastDebounceTime = millis();
  }

  // Debounce
  if ((uint32_t)(millis() - lastDebounceTime)
      >= DEBOUNCE_TIME) {

    if (stableButtonState != rawButtonState) {

      stableButtonState = rawButtonState;

      // --------------------------------------
      // Button pressed
      // --------------------------------------

      if (stableButtonState == LOW) {

        buttonPressTime = millis();
        longPressHandled = false;
      }

      // --------------------------------------
      // Button released
      // --------------------------------------

      else {

        if (!longPressHandled) {

          uint32_t pressDuration =
            millis() - buttonPressTime;

          if (pressDuration < LONG_PRESS_TIME) {

            // If monitoring is OFF:
            // one short press starts system

            if (!monitoring) {

              clickCount = 0;

              startMonitoring();
            }

            // If alarm is active:
            // detect double click

            else if (alarmActive) {

              uint32_t now = millis();

              if (clickCount == 0 ||
                  (uint32_t)(now - firstClickTime)
                  > DOUBLE_CLICK_TIME) {

                // First click
                clickCount = 1;
                firstClickTime = now;
              }

              else {

                // Second click
                clickCount = 0;

                cancelAlarm();
              }
            }
          }
        }
      }
    }
  }

  // --------------------------------------
  // Long press STOP
  // --------------------------------------

  if (stableButtonState == LOW &&
      !longPressHandled) {

    if ((uint32_t)(millis() - buttonPressTime)
        >= LONG_PRESS_TIME) {

      longPressHandled = true;

      stopMonitoring();
    }
  }

  // Reset expired single click
  if (clickCount > 0) {

    if ((uint32_t)(millis() - firstClickTime)
        > DOUBLE_CLICK_TIME) {

      clickCount = 0;
    }
  }
}

// =================================================
// START alarm
// =================================================

void startAlarm() {

  if (!alarmActive && !alarmAcknowledged) {

    alarmActive = true;

    lastBlinkTime = millis();

    led2State = true;

    alarmLED(true);

    Serial.println();
    Serial.println("!!! ABNORMAL VIBRATION !!!");
    Serial.println("ALARM START");
    Serial.println("DOUBLE CLICK BUT1 TO CANCEL");
  }
}

// =================================================
// Continuous alarm blinking
// =================================================

void updateAlarmLED() {

  if (!monitoring || !alarmActive) {

    alarmLED(false);
    return;
  }

  uint32_t now = millis();

  if ((uint32_t)(now - lastBlinkTime)
      >= BLINK_INTERVAL) {

    lastBlinkTime = now;

    led2State = !led2State;

    alarmLED(led2State);
  }
}

// =================================================
// Capture vibration data
// =================================================

bool captureVibration() {

  uint32_t nextSampleTime = micros();

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    // Maintain sampling interval
    while ((int32_t)(micros() - nextSampleTime) < 0) {

      serviceButton();
      updateAlarmLED();

      if (!monitoring) {
        return false;
      }
    }

    nextSampleTime += SAMPLE_PERIOD_US;

    // Calibrated ADC millivolts
    uint32_t adc_mV =
      analogReadMilliVolts(PIEZO_PIN);

    vReal[i] = (float)adc_mV;
    vImag[i] = 0.0f;

    serviceButton();
    updateAlarmLED();

    if (!monitoring) {
      return false;
    }
  }

  return true;
}

// =================================================
// Time-domain feature calculation
// =================================================

void calculateTimeFeatures() {

  double mean = 0.0;

  float maxValue = vReal[0];
  float minValue = vReal[0];

  // Mean and peak-to-peak
  for (int i = 0; i < SAMPLE_COUNT; i++) {

    mean += vReal[i];

    if (vReal[i] > maxValue)
      maxValue = vReal[i];

    if (vReal[i] < minValue)
      minValue = vReal[i];
  }

  mean /= SAMPLE_COUNT;

  PeakToPeak = maxValue - minValue;

  double sumSquare = 0.0;
  double sumFourth = 0.0;

  float peakAbsolute = 0.0f;

  // Remove DC offset
  for (int i = 0; i < SAMPLE_COUNT; i++) {

    float centered =
      vReal[i] - (float)mean;

    vReal[i] = centered;

    double x2 =
      (double)centered * centered;

    sumSquare += x2;
    sumFourth += x2 * x2;

    float absValue = fabsf(centered);

    if (absValue > peakAbsolute)
      peakAbsolute = absValue;
  }

  // RMS
  RMS = sqrt(sumSquare / SAMPLE_COUNT);

  // Standard deviation
  Std = RMS;

  // Crest Factor
  if (RMS > 0.000001f) {

    CrestFactor = peakAbsolute / RMS;
  }
  else {

    CrestFactor = 0.0f;
  }

  // Kurtosis
  if (sumSquare > 0.000001) {

    double variance =
      sumSquare / SAMPLE_COUNT;

    Kurtosis =
      (sumFourth / SAMPLE_COUNT) /
      (variance * variance);
  }
  else {

    Kurtosis = 0.0f;
  }
}

// =================================================
// FFT feature calculation
// =================================================

void calculateFFTFeatures() {

  // Hamming Window
  FFT.windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );

  // FFT
  FFT.compute(
    FFTDirection::Forward
  );

  // Magnitude
  FFT.complexToMagnitude();

  float maxMagnitude = 0.0f;

  double totalMagnitude = 0.0;
  double weightedFrequency = 0.0;
  double totalPower = 0.0;

  int dominantBin = 0;

  // Exclude DC
  for (int i = 1; i < SAMPLE_COUNT / 2; i++) {

    float magnitude = vReal[i];

    float frequency =
      (float)i * SAMPLE_RATE / SAMPLE_COUNT;

    // Dominant frequency
    if (magnitude > maxMagnitude) {

      maxMagnitude = magnitude;
      dominantBin = i;
    }

    // Spectral centroid
    totalMagnitude += magnitude;

    weightedFrequency +=
      (double)frequency * magnitude;

    // Band power
    totalPower +=
      (double)magnitude * magnitude;
  }

  // Dominant frequency
  DominantFreq =
    (float)dominantBin * SAMPLE_RATE / SAMPLE_COUNT;

  // Spectral centroid
  if (totalMagnitude > 0.0) {

    SpectralCentroid =
      weightedFrequency / totalMagnitude;
  }
  else {

    SpectralCentroid = 0.0f;
  }

  // Band power
  BandPower = totalPower;
}

// =================================================
// RMS alarm decision
// =================================================

void updateRMSLEDs() {

  // LED1 ON while monitoring
  normalLED(monitoring);

  if (!monitoring) {

    alarmLED(false);
    return;
  }

  // RMS above abnormal threshold
  if (RMS > RMS_HIGH_THRESHOLD) {

    if (!alarmAcknowledged) {

      startAlarm();
    }
  }

  // RMS returns to normal
  else if (RMS <= RMS_HIGH_THRESHOLD) {

    // Allow future alarm after normal recovery
    alarmAcknowledged = false;
  }

  // Do NOT stop an active alarm automatically.
  // Alarm only stops through BUT1 double click
  // or system STOP.
}

// =================================================
// Serial CSV output
// =================================================

void printCSV() {

  Serial.printf(
    "%s,%lu,%d,%s,%.1f,%.1f,%.2f,%d,%d,",
    RUN_ID,
    (unsigned long)blockCount,
    PART_ID,
    TOOL_ID,
    RPM,
    FEED_RATE,
    DOC,
    SAMPLE_RATE,
    SAMPLE_COUNT
  );

  Serial.printf(
    "%.6f,%.6f,%.6f,%.6f,%.6f,%.2f,%.2f,%.6f\n",
    RMS,
    Std,
    PeakToPeak,
    CrestFactor,
    Kurtosis,
    DominantFreq,
    SpectralCentroid,
    BandPower
  );
}

// =================================================
// Blynk V6 RMS display
// =================================================

void sendRMSBlynk() {

  if (Blynk.connected()) {

    Blynk.virtualWrite(V6, RMS);
  }
}

// =================================================
// Setup
// =================================================

void setup() {

  Serial.begin(921600);

  // Button
  pinMode(BUT1_PIN, INPUT_PULLUP);

  // LEDs
  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);

  normalLED(false);
  alarmLED(false);

  // ESP32 ADC
  analogReadResolution(12);

  analogSetPinAttenuation(
    PIEZO_PIN,
    ADC_11db
  );

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("ESP32 A227 CNC Vibration System");
  Serial.println("================================");

  Serial.println("BUT1 GPIO23");
  Serial.println("LED1 GPIO13");
  Serial.println("LED2 GPIO12");
  Serial.println("ADC GPIO34");

  Serial.println("Sampling Rate = 4000 Hz");
  Serial.println("Sample Count  = 2048");

  Serial.println("Blynk V6 = RMS mV");

  Serial.println("Short Press = START");
  Serial.println("Double Click = CANCEL ALARM");
  Serial.println("Long Press = STOP");

  Serial.println();

  // CSV Header
  Serial.println(
    "RUN_ID,Block,PART_ID,TOOL_ID,RPM,FEED_RATE,DOC,"
    "SAMPLE_RATE,SAMPLE_COUNT,"
    "RMS,Std,PeakToPeak,CrestFactor,Kurtosis,"
    "DominantFreq,SpectralCentroid,BandPower"
  );

  // Blynk connection
  Blynk.begin(
    BLYNK_AUTH_TOKEN,
    ssid,
    pass
  );

  Serial.println("BLYNK CONNECTED");
}

// =================================================
// Main loop
// =================================================

void loop() {

  // Blynk communication
  Blynk.run();

  // Button detection
  serviceButton();

  // Alarm blinking
  updateAlarmLED();

  // Wait for START
  if (!monitoring) {
    return;
  }

  // 1. Capture vibration
  if (!captureVibration()) {
    return;
  }

  // 2. Time-domain features
  calculateTimeFeatures();

  // 3. FFT features
  calculateFFTFeatures();

  // 4. RMS alarm decision
  updateRMSLEDs();

  // 5. Block counter
  blockCount++;

  // 6. CSV output
  printCSV();

  // 7. Send RMS to Blynk V6
  sendRMSBlynk();

  // 8. Blynk communication
  Blynk.run();

  // 9. Update alarm LED
  updateAlarmLED();
}
