
/* **horng@hust
  https://chatgpt.com/c/6b0d994a-66f0-83ee-8867-0c6bf748b7e7
  https://chatgpt.com/c/6b0e30b4-eb68-83e8-937b-c3a9a3cd41f8

  ESP32 38PIN + A227 Vibration Monitoring System

  Functions:
  1. A227 vibration sensor
  2. ADC calibrated millivolt reading
  3. 4000 Hz sampling
  4. 2048 samples per block
  5. FFT analysis
  6. 8 vibration features
  7. Taipei NTP time
  8. CSV output
  9. LED normal / abnormal indication

  Sensor AO : GPIO34
  LED1      : GPIO13
  LED2      : GPIO12

  RMS <= 0.1 mV       : Both LEDs OFF
  0.1 < RMS <= 5 mV   : LED1 ON
  RMS > 5 mV          : LED2 flashes for 3 seconds

  ArduinoFFT 2.x
*/

#include <Arduino.h>
#include <WiFi.h>
#include <time.h>
#include <sys/time.h> 
#include <arduinoFFT.h>
#include <math.h>

// =================================================
// 1. WiFi settings
// =================================================

const char* WIFI_SSID = "husthung";
const char* WIFI_PASSWORD = "ma2553968";

// Taipei timezone: UTC+8
const long GMT_OFFSET_SEC = 8L * 3600L;
const int DAYLIGHT_OFFSET_SEC = 0;

const char* NTP_SERVER_1 = "pool.ntp.org";
const char* NTP_SERVER_2 = "time.google.com";
const char* NTP_SERVER_3 = "time.cloudflare.com";

// =================================================
// 2. Hardware pins
// =================================================

#define PIEZO_PIN 34
#define LED1_PIN  13
#define LED2_PIN  12

// =================================================
// 3. Sampling parameters
// =================================================

#define SAMPLE_RATE  4000
#define SAMPLE_COUNT 2048

const uint32_t SAMPLE_PERIOD_US =
  1000000UL / SAMPLE_RATE;

// =================================================
// 4. RMS thresholds (mV)
// =================================================

#define RMS_LOW_THRESHOLD  0.0f
#define RMS_HIGH_THRESHOLD 3.0f

// =================================================
// 5. LED alarm settings
// =================================================

const uint32_t ALARM_DURATION = 3000;
const uint32_t BLINK_INTERVAL = 250;

bool alarmActive = false;
bool led2State = false;

uint32_t alarmStartTime = 0;
uint32_t lastBlinkTime = 0;

// =================================================
// 6. CNC experiment parameters
// =================================================

const char RUN_ID[] = "RUN001";
const int PART_ID = 0;
const char TOOL_ID[] = "T01";

const float RPM = 3000.0f;
const float FEED_RATE = 500.0f;
const float DOC = 0.5f;

// =================================================
// 7. FFT arrays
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
// 8. Vibration features
// =================================================

float RMS = 0.0f;
float Std = 0.0f;
float PeakToPeak = 0.0f;
float CrestFactor = 0.0f;
float Kurtosis = 0.0f;
float DominantFreq = 0.0f;
float SpectralCentroid = 0.0f;
float BandPower = 0.0f;

uint32_t blockCount = 0;

// =================================================
// 9. Time synchronization status
// =================================================

bool timeIsValid() {

  time_t now = time(nullptr);

  // Valid epoch must be later than 2020-01-01
  return now >= 1577836800;
}

// =================================================
// 10. WiFi connection and NTP synchronization
// =================================================

void setupTaipeiTime() {

  WiFi.mode(WIFI_STA);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.println();
  Serial.print("Connecting WiFi");

  uint32_t startTime = millis();

  while (WiFi.status() != WL_CONNECTED &&
         (uint32_t)(millis() - startTime) < 15000) {

    delay(300);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("WiFi connection failed.");
    Serial.println("Taipei time is not synchronized.");

    return;
  }

  Serial.println("WiFi connected.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // Set UTC+8 timezone
  configTime(
    GMT_OFFSET_SEC,
    DAYLIGHT_OFFSET_SEC,
    NTP_SERVER_1,
    NTP_SERVER_2,
    NTP_SERVER_3
  );

  Serial.println("Synchronizing Taipei NTP time...");

  uint32_t ntpStart = millis();

  while (!timeIsValid() &&
         (uint32_t)(millis() - ntpStart) < 20000) {

    delay(250);
  }

  if (timeIsValid()) {

    Serial.println("Taipei time synchronized.");

  } else {

    Serial.println("NTP synchronization failed.");
  }
}

// =================================================
// 11. Taipei timestamp
// Format: YYYY-MM-DD HH:MM:SS.mmm
// =================================================

String getTimeStamp() {

  if (!timeIsValid()) {
    return "TIME_NOT_SYNC";
  }

  struct timeval tv;

  gettimeofday(&tv, nullptr);

  struct tm timeInfo;

  localtime_r(&tv.tv_sec, &timeInfo);

  char buffer[32];

  snprintf(
    buffer,
    sizeof(buffer),
    "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
    timeInfo.tm_year + 1900,
    timeInfo.tm_mon + 1,
    timeInfo.tm_mday,
    timeInfo.tm_hour,
    timeInfo.tm_min,
    timeInfo.tm_sec,
    (long)(tv.tv_usec / 1000)
  );

  return String(buffer);
}

// =================================================
// 12. LED functions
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
// 13. Start 3-second alarm
// =================================================

void startAlarm() {

  if (!alarmActive) {

    alarmActive = true;

    alarmStartTime = millis();

    lastBlinkTime = millis();

    led2State = true;

    alarmLED(true);
  }
}

// =================================================
// 14. Non-blocking LED2 flashing
// =================================================

void updateAlarmLED() {

  if (!alarmActive) {

    alarmLED(false);

    return;
  }

  uint32_t now = millis();

  // Stop after 3 seconds
  if ((uint32_t)(now - alarmStartTime) >= ALARM_DURATION) {

    alarmActive = false;

    led2State = false;

    alarmLED(false);

    return;
  }

  // Toggle LED2 every 250 ms
  if ((uint32_t)(now - lastBlinkTime) >= BLINK_INTERVAL) {

    lastBlinkTime = now;

    led2State = !led2State;

    alarmLED(led2State);
  }
}

// =================================================
// 15. Capture vibration data
// =================================================

void captureVibration() {

  uint32_t nextSampleTime = micros();

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    // Wait for scheduled sample time
    while ((int32_t)(micros() - nextSampleTime) < 0) {

      updateAlarmLED();
    }

    nextSampleTime += SAMPLE_PERIOD_US;

    // Read calibrated ADC millivolts
    uint32_t adc_mV =
      analogReadMilliVolts(PIEZO_PIN);

    vReal[i] = (float)adc_mV;

    vImag[i] = 0.0f;

    updateAlarmLED();
  }
}

// =================================================
// 16. Time-domain feature calculation
// =================================================

void calculateTimeFeatures() {

  double mean = 0.0;

  float maxValue = vReal[0];
  float minValue = vReal[0];

  // Calculate mean, max and min
  for (int i = 0; i < SAMPLE_COUNT; i++) {

    mean += vReal[i];

    if (vReal[i] > maxValue) {
      maxValue = vReal[i];
    }

    if (vReal[i] < minValue) {
      minValue = vReal[i];
    }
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

    if (absValue > peakAbsolute) {
      peakAbsolute = absValue;
    }
  }

  // RMS
  RMS = sqrt(sumSquare / SAMPLE_COUNT);

  // Standard deviation
  Std = RMS;

  // Crest factor
  if (RMS > 0.000001f) {

    CrestFactor = peakAbsolute / RMS;

  } else {

    CrestFactor = 0.0f;
  }

  // Pearson kurtosis
  if (sumSquare > 0.000001) {

    double variance =
      sumSquare / SAMPLE_COUNT;

    Kurtosis =
      (sumFourth / SAMPLE_COUNT) /
      (variance * variance);

  } else {

    Kurtosis = 0.0f;
  }
}

// =================================================
// 17. FFT feature calculation
// =================================================

void calculateFFTFeatures() {

  // Hamming window
  FFT.windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );

  // FFT calculation
  FFT.compute(
    FFTDirection::Forward
  );

  // Complex to magnitude
  FFT.complexToMagnitude();

  float maxMagnitude = 0.0f;

  double totalMagnitude = 0.0;
  double weightedFrequency = 0.0;
  double totalPower = 0.0;

  int dominantBin = 0;

  // Exclude DC bin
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

    // Band power indicator
    totalPower +=
      (double)magnitude * magnitude;
  }

  DominantFreq =
    (float)dominantBin *
    SAMPLE_RATE / SAMPLE_COUNT;

  if (totalMagnitude > 0.0) {

    SpectralCentroid =
      weightedFrequency / totalMagnitude;

  } else {

    SpectralCentroid = 0.0f;
  }

  BandPower = totalPower;
}

// =================================================
// 18. RMS LED decision
// =================================================

void updateRMSLEDs() {

  if (RMS >= RMS_LOW_THRESHOLD &&
      RMS <= RMS_HIGH_THRESHOLD) {

    // Normal
    normalLED(true);

    alarmActive = false;

    led2State = false;

    alarmLED(false);
  }

  else if (RMS > RMS_HIGH_THRESHOLD) {

    // Abnormal
    normalLED(false);

    startAlarm();
  }

  else {

    // Low signal
    normalLED(false);

    alarmActive = false;

    led2State = false;

    alarmLED(false);
  }
}

// =================================================
// 19. CSV header
// =================================================
void printCSVHeader() {

  Serial.println(
    "Time_Taipei,RUN_ID,Block,PART_ID,TOOL_ID,"
    "RPM,FEED_RATE,DOC,SAMPLE_RATE,SAMPLE_COUNT,"
    "RMS,Std,PeakToPeak,CrestFactor,Kurtosis,"
    "DominantFreq,SpectralCentroid,BandPower"
  );
}

// =================================================
// 20. CSV data output
// =================================================

void printCSV() {

  // Taipei time in first column
  String timestamp = getTimeStamp();

  Serial.printf(
    "%s,%s,%lu,%d,%s,%.1f,%.1f,%.2f,%d,%d,",
    timestamp.c_str(),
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
// 21. Setup
// =================================================

void setup() {

  Serial.begin(921600);

  delay(500);

  Serial.println();
  Serial.println("==================================");
  Serial.println("ESP32 A227 Vibration FFT System");
  Serial.println("Taipei Time + NTP");
  Serial.println("==================================");

  // LED setup
  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);

  normalLED(false);
  alarmLED(false);

  // ADC setup
  analogReadResolution(12);

  analogSetPinAttenuation(
    PIEZO_PIN,
    ADC_11db
  );

  // WiFi and NTP
  setupTaipeiTime();

  Serial.println();
  Serial.println("Sampling Rate = 4000 Hz");
  Serial.println("Sample Count = 2048");
  Serial.println("FFT Resolution = 1.953125 Hz");

  Serial.println();

  printCSVHeader();
}

// =================================================
// 22. Main loop
// =================================================

void loop() {

  // 1. Capture vibration samples
  captureVibration();

  // 2. Calculate time-domain features
  calculateTimeFeatures();

  // 3. Calculate FFT features
  calculateFFTFeatures();

  // 4. RMS LED decision
  updateRMSLEDs();

  // 5. Increase block counter
  blockCount++;

  // 6. Output CSV
  printCSV();

  // 7. Update alarm LED
  updateAlarmLED();
}
