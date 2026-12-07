//https://script.google.com/d/1IRO0tCP3yCLEl6_hEY4l3Kok9Hq53TWQFYw4Eks9H0GD1b7_IOpW0Qze/edit?usp=sharing
//https://colab.research.google.com/drive/1OKKbKEt9uCj6o9Z5oy4YH6__CU9Igan2?usp=sharing
/*******************************************************
ESP32 +A227振動感測
每次感測資料 作FFT分析转换,找出主要特徵,RMS,Peak,Peak-to-Peak,Standard Deviation,Kurtosis,Skewness,Crest Factor,Mean Absolute Value,FFT Peak,FFT Magnitude
WIFI 將feature資料上傳至雲端.CSV檔

 * CNC Vibration Diagnostic System
 *
 * ESP32 + A227 Analog Vibration Sensor
 *
 * GPIO34 / 4000Hz / 2048 Samples
 *
 * FFT + Hann Window
 * 10 Vibration Features
 *
 * Upload every 20 Blocks to Google Drive
 * File: feature.csv
 *
 *******************************************************/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <math.h>

// =====================================================
// 1. WiFi Configuration
// =====================================================

const char* WIFI_SSID = "husthung";
const char* WIFI_PASSWORD = "ma2553968";

// Google Apps Script Web App URL
const char* GOOGLE_SCRIPT_URL =
  "https://script.google.com/macros/s/AKfycby49eTPH5-vee-HsPZfhjEOQXI_U1lp6EHNyBa7XO-Vf2a3aRllvIorhc51H0PZMDRd/exec";
//https://script.google.com/d/1Iphd_zkGweo1Dle0rdVXwg1EfuhpXyHtz5pxn9ZKw57cvOrtIVmnYxd5/edit?usp=sharing
// =====================================================
// 2. Sensor Configuration
// =====================================================

#define VIB_PIN       34

#define SAMPLE_RATE   4000
#define SAMPLE_COUNT  2048

#define SAMPLE_PERIOD_US (1000000UL / SAMPLE_RATE)

#define BATCH_SIZE    20

// =====================================================
// 3. Data Arrays
// =====================================================

float samples[SAMPLE_COUNT];

float fftReal[SAMPLE_COUNT];
float fftImag[SAMPLE_COUNT];

// =====================================================
// 4. Feature Data Structure
// =====================================================

struct FeatureRecord {

  uint32_t block;

  char date[16];
  char time[16];

  float x1;
  float x2;
  float x3;
  float x4;
  float x5;
  float x6;
  float x7;
  float x8;
  float x9;
  float x10;
};

FeatureRecord records[BATCH_SIZE];

int recordCount = 0;

uint32_t blockNumber = 0;

// =====================================================
// 5. WiFi Connection
// =====================================================

void connectWiFi() {

  Serial.println();
  Serial.println("Connecting WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int retry = 0;

  while (WiFi.status() != WL_CONNECTED) {

    delay(500);

    Serial.print(".");

    retry++;

    if (retry >= 40) {

      Serial.println();
      Serial.println("WiFi connection failed.");

      retry = 0;
      WiFi.disconnect();
      delay(1000);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
  }

  Serial.println();
  Serial.println("WiFi connected.");

  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
}

// =====================================================
// 6. Date and Time
// =====================================================

void initializeTime() {

  // Taiwan UTC+8
  configTime(
    8 * 3600,
    0,
    "pool.ntp.org",
    "time.google.com"
  );

  Serial.println("Synchronizing time...");

  struct tm timeInfo;

  for (int i = 0; i < 20; i++) {

    if (getLocalTime(&timeInfo, 1000)) {

      Serial.println("Time synchronized.");
      return;
    }

    delay(500);
  }

  Serial.println("Time synchronization timeout.");
}

// =====================================================
// 7. Get Date and Time
// =====================================================

void getDateTime(char* dateBuffer, char* timeBuffer) {

  struct tm timeInfo;

  if (getLocalTime(&timeInfo, 1000)) {

    strftime(
      dateBuffer,
      16,
      "%Y-%m-%d",
      &timeInfo
    );

    strftime(
      timeBuffer,
      16,
      "%H:%M:%S",
      &timeInfo
    );

  } else {

    strcpy(dateBuffer, "1970-01-01");
    strcpy(timeBuffer, "00:00:00");
  }
}

// =====================================================
// 8. Vibration Sampling
// =====================================================

void acquireSamples() {

  uint32_t nextSampleUs = micros();

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    while ((int32_t)(micros() - nextSampleUs) < 0) {
      // Wait for sampling time
    }

    samples[i] = (float)analogRead(VIB_PIN);

    nextSampleUs += SAMPLE_PERIOD_US;
  }
}

// =====================================================
// 9. FFT Bit Reversal
// =====================================================

void fftBitReverse() {

  int j = 0;

  for (int i = 1; i < SAMPLE_COUNT; i++) {

    int bit = SAMPLE_COUNT >> 1;

    while (j & bit) {

      j ^= bit;
      bit >>= 1;
    }

    j ^= bit;

    if (i < j) {

      float temp = fftReal[i];
      fftReal[i] = fftReal[j];
      fftReal[j] = temp;

      temp = fftImag[i];
      fftImag[i] = fftImag[j];
      fftImag[j] = temp;
    }
  }
}

// =====================================================
// 10. FFT Radix-2
// =====================================================

void calculateFFT(float* peakFrequency,
                  float* peakMagnitude) {

  const float PI_VALUE = 3.14159265358979323846f;

  float windowSum = 0.0f;

  // Mean removal
  float mean = 0.0f;

  for (int i = 0; i < SAMPLE_COUNT; i++) {
    mean += samples[i];
  }

  mean /= SAMPLE_COUNT;

  // Hann Window
  for (int i = 0; i < SAMPLE_COUNT; i++) {

    float window =
      0.5f *
      (1.0f - cosf(
        2.0f * PI_VALUE * i /
        (SAMPLE_COUNT - 1)
      ));

    fftReal[i] = (samples[i] - mean) * window;
    fftImag[i] = 0.0f;

    windowSum += window;
  }

  fftBitReverse();

  // FFT butterfly
  for (int length = 2;
       length <= SAMPLE_COUNT;
       length <<= 1) {

    int halfLength = length >> 1;

    float angle =
      -2.0f * PI_VALUE / length;

    float wLenReal = cosf(angle);
    float wLenImag = sinf(angle);

    for (int i = 0; i < SAMPLE_COUNT; i += length) {

      float wReal = 1.0f;
      float wImag = 0.0f;

      for (int j = 0; j < halfLength; j++) {

        int evenIndex = i + j;
        int oddIndex = i + j + halfLength;

        float oddReal =
          fftReal[oddIndex] * wReal -
          fftImag[oddIndex] * wImag;

        float oddImag =
          fftReal[oddIndex] * wImag +
          fftImag[oddIndex] * wReal;

        float evenReal = fftReal[evenIndex];
        float evenImag = fftImag[evenIndex];

        fftReal[evenIndex] = evenReal + oddReal;
        fftImag[evenIndex] = evenImag + oddImag;

        fftReal[oddIndex] = evenReal - oddReal;
        fftImag[oddIndex] = evenImag - oddImag;

        float nextWReal =
          wReal * wLenReal - wImag * wLenImag;

        float nextWImag =
          wReal * wLenImag + wImag * wLenReal;

        wReal = nextWReal;
        wImag = nextWImag;
      }
    }
  }

  // Search positive-frequency peak, excluding DC
  float maxMagnitude = 0.0f;
  int peakIndex = 0;

  for (int i = 1; i < SAMPLE_COUNT / 2; i++) {

    float magnitude =
      sqrtf(
        fftReal[i] * fftReal[i] +
        fftImag[i] * fftImag[i]
      );

    // Hann window amplitude correction
    float amplitude =
      2.0f * magnitude / windowSum;

    if (amplitude > maxMagnitude) {

      maxMagnitude = amplitude;
      peakIndex = i;
    }
  }

  *peakFrequency =
    (float)peakIndex * SAMPLE_RATE / SAMPLE_COUNT;

  *peakMagnitude = maxMagnitude;
}

// =====================================================
// 11. Calculate 10 Features
// =====================================================

void calculateFeatures(FeatureRecord* result) {

  float mean = 0.0f;

  float minValue = samples[0];
  float maxValue = samples[0];

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    mean += samples[i];

    if (samples[i] < minValue) {
      minValue = samples[i];
    }

    if (samples[i] > maxValue) {
      maxValue = samples[i];
    }
  }

  mean /= SAMPLE_COUNT;

  float sum2 = 0.0f;
  float sum3 = 0.0f;
  float sum4 = 0.0f;
  float sumAbs = 0.0f;

  float peak = 0.0f;

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    float x = samples[i] - mean;

    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x2 * x2;

    sum2 += x2;
    sum3 += x3;
    sum4 += x4;

    sumAbs += fabsf(x);

    float absX = fabsf(x);

    if (absX > peak) {
      peak = absX;
    }
  }

  float variance = sum2 / SAMPLE_COUNT;

  float rms = sqrtf(variance);

  float stdDev = rms;

  float skewness = 0.0f;
  float kurtosis = 0.0f;
  float crestFactor = 0.0f;

  if (variance > 0.000001f) {

    skewness =
      (sum3 / SAMPLE_COUNT) /
      powf(variance, 1.5f);

    // Pearson kurtosis: normal distribution = 3
    kurtosis =
      (sum4 / SAMPLE_COUNT) /
      (variance * variance);

  }

  if (rms > 0.000001f) {
    crestFactor = peak / rms;
  }

  float peakToPeak = maxValue - minValue;

  float mav = sumAbs / SAMPLE_COUNT;

  float fftPeakFrequency = 0.0f;
  float fftMagnitude = 0.0f;

  calculateFFT(
    &fftPeakFrequency,
    &fftMagnitude
  );

  // Store features
  result->x1 = rms;
  result->x2 = peak;
  result->x3 = peakToPeak;
  result->x4 = stdDev;
  result->x5 = kurtosis;
  result->x6 = skewness;
  result->x7 = crestFactor;
  result->x8 = mav;
  result->x9 = fftPeakFrequency;
  result->x10 = fftMagnitude;
}

// =====================================================
// 12. Save One Block
// =====================================================

void saveFeatureRecord() {

  FeatureRecord& r = records[recordCount];

  r.block = blockNumber;

  getDateTime(r.date, r.time);

  calculateFeatures(&r);

  recordCount++;

  Serial.println();
  Serial.println("Feature Block Saved");

  Serial.print("Block: ");
  Serial.println(r.block);

  Serial.print("RMS X1: ");
  Serial.println(r.x1, 4);

  Serial.print("Peak X2: ");
  Serial.println(r.x2, 4);

  Serial.print("Peak-to-Peak X3: ");
  Serial.println(r.x3, 4);

  Serial.print("StdDev X4: ");
  Serial.println(r.x4, 4);

  Serial.print("Kurtosis X5: ");
  Serial.println(r.x5, 4);

  Serial.print("Skewness X6: ");
  Serial.println(r.x6, 4);

  Serial.print("Crest Factor X7: ");
  Serial.println(r.x7, 4);

  Serial.print("MAV X8: ");
  Serial.println(r.x8, 4);

  Serial.print("FFT Peak Frequency X9: ");
  Serial.println(r.x9, 4);

  Serial.print("FFT Magnitude X10: ");
  Serial.println(r.x10, 4);

  Serial.print("Batch count: ");
  Serial.print(recordCount);
  Serial.print("/");
  Serial.println(BATCH_SIZE);
}

// =====================================================
// 13. Create JSON Payload
// =====================================================

String createJSON() {

  String json;

  json.reserve(10000);

  json = "{\"records\":[";

  for (int i = 0; i < recordCount; i++) {

    FeatureRecord& r = records[i];

    if (i > 0) {
      json += ",";
    }

    json += "{";

    json += "\"block\":";
    json += String(r.block);

    json += ",\"date\":\"";
    json += r.date;
    json += "\"";

    json += ",\"time\":\"";
    json += r.time;
    json += "\"";

    json += ",\"x1\":";
    json += String(r.x1, 6);

    json += ",\"x2\":";
    json += String(r.x2, 6);

    json += ",\"x3\":";
    json += String(r.x3, 6);

    json += ",\"x4\":";
    json += String(r.x4, 6);

    json += ",\"x5\":";
    json += String(r.x5, 6);

    json += ",\"x6\":";
    json += String(r.x6, 6);

    json += ",\"x7\":";
    json += String(r.x7, 6);

    json += ",\"x8\":";
    json += String(r.x8, 6);

    json += ",\"x9\":";
    json += String(r.x9, 6);

    json += ",\"x10\":";
    json += String(r.x10, 6);

    json += "}";
  }

  json += "]}";

  return json;
}

// =====================================================
// 14. Upload to Google Drive
// =====================================================


// =====================================================
// 修正版：Google Apps Script 上傳函式
// =====================================================

// =====================================================
// 修正版：Apps Script POST + Location GET
// =====================================================

bool uploadFeatureCSV() {

  if (recordCount != BATCH_SIZE) {
    Serial.println("Batch is not ready.");
    return false;
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi disconnected. Reconnecting...");
    connectWiFi();
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi reconnect failed.");
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure();  // 測試用途

  // ---------- 第一階段：POST ----------
  HTTPClient postHttp;

  const char* headerKeys[] = {"Location"};

  postHttp.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  postHttp.setTimeout(60000);
  postHttp.collectHeaders(headerKeys, 1);

  Serial.println();
  Serial.println("Stage 1: POST to Apps Script");

  if (!postHttp.begin(client, GOOGLE_SCRIPT_URL)) {
    Serial.println("POST begin failed.");
    return false;
  }

  postHttp.addHeader("Content-Type", "application/json");
  postHttp.addHeader("Accept", "application/json");

  String payload = createJSON();

  Serial.print("Record count: ");
  Serial.println(recordCount);

  Serial.print("JSON length: ");
  Serial.println(payload.length());

  int postCode = postHttp.POST(payload);

  Serial.print("POST HTTP Code: ");
  Serial.println(postCode);

  String location = postHttp.header("Location");
  String postResponse = postHttp.getString();

  Serial.print("POST Location: ");
  Serial.println(location);

  if (postResponse.length() > 0) {
    Serial.println("POST response:");
    Serial.println(postResponse);
  }

  postHttp.end();

  // ---------- 判斷第一階段結果 ----------
  String finalResponse = "";
  int finalCode = postCode;

  if (postCode >= 200 && postCode < 300) {

    // 有些情況會直接回傳 JSON
    finalResponse = postResponse;

  } else if (
    (postCode == 301 || postCode == 302 ||
     postCode == 303) &&
    location.length() > 0
  ) {

    // ---------- 第二階段：GET Location ----------
    Serial.println();
    Serial.println("Stage 2: GET redirected URL");

    HTTPClient getHttp;

    getHttp.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    getHttp.setTimeout(60000);

    if (!getHttp.begin(client, location)) {
      Serial.println("Redirect GET begin failed.");
      return false;
    }

    getHttp.addHeader("Accept", "application/json");

    finalCode = getHttp.GET();

    Serial.print("Redirect GET HTTP Code: ");
    Serial.println(finalCode);

    finalResponse = getHttp.getString();

    getHttp.end();

  } else {

    Serial.println("POST failed or redirect Location missing.");

    Serial.println("Keep all 20 records in RAM.");
    return false;
  }

  // ---------- 顯示最終回應 ----------
  Serial.println();
  Serial.println("Final server response:");
  Serial.println(finalResponse);

  // ---------- 驗證 Apps Script 回應 ----------
  bool success =
    (finalCode >= 200 && finalCode < 300) &&
    (finalResponse.indexOf("\"result\":\"success\"") >= 0) &&
    (finalResponse.indexOf("\"saved\":20") >= 0);

  if (success) {

    Serial.println();
    Serial.println("Google Drive upload SUCCESS!");

    recordCount = 0;

    Serial.println("Batch buffer cleared.");

    return true;

  } else {

    Serial.println();
    Serial.println("Upload FAILED.");
    Serial.println("Data retained for retry.");

    return false;
  }
}



// =====================================================
// 15. Setup
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("==================================");
  Serial.println(" CNC Vibration Diagnostic System ");
  Serial.println(" ESP32 + A227 + FFT + Google Drive");
  Serial.println("==================================");

  analogReadResolution(12);

  analogSetPinAttenuation(
    VIB_PIN,
    ADC_11db
  );

  pinMode(VIB_PIN, INPUT);

  connectWiFi();

  initializeTime();

  Serial.println();
  Serial.println("System Ready.");
  Serial.println("Sampling frequency: 4000 Hz");
  Serial.println("Samples per Block: 2048");
  Serial.println("Upload batch: 20 Blocks");
}

// =====================================================
// 16. Main Loop
// =====================================================

void loop() {

  // Retry upload if a complete batch is waiting
  if (recordCount >= BATCH_SIZE) {

    bool uploaded = uploadFeatureCSV();

    if (!uploaded) {
      delay(5000);
    }

    return;
  }

  // Acquire one vibration block
  acquireSamples();

  // Calculate FFT and 10 features
  blockNumber++;

  saveFeatureRecord();

  // Upload automatically after 20 Blocks
  if (recordCount >= BATCH_SIZE) {

    uploadFeatureCSV();
  }
}
