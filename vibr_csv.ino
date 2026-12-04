//https://chatgpt.com/c/6b12a192-c7e0-83ee-a0dc-8e2cd0f19f53
#include <Arduino.h>

// =====================================
// A227 Vibration Sensor Configuration
// =====================================

#define PIEZO_PIN 34

#define SAMPLE_RATE 4000
#define SAMPLE_COUNT 2048

#define SAMPLE_PERIOD_US (1000000UL / SAMPLE_RATE)

// =====================================
// Experiment Parameters
// =====================================

#define RUN_ID "RUN001"
#define PART_ID 0
#define TOOL_ID "T01"

#define RPM 3000
#define FEED_RATE 500
#define DOC 0.5

// =====================================
// Data Storage
// =====================================

uint16_t vibration[SAMPLE_COUNT];

unsigned long blockNumber = 0;

// =====================================
// Setup
// =====================================

void setup() {

  Serial.begin(921600);

  analogReadResolution(12);

  // GPIO34 ADC attenuation
  analogSetPinAttenuation(PIEZO_PIN, ADC_11db);

  pinMode(PIEZO_PIN, INPUT);

  delay(1000);

  Serial.println();
  Serial.println("A227 Vibration Acquisition Started");

}

// =====================================
// Read 2048 Samples at 4000 Hz
// =====================================

void acquireWave() {

  unsigned long nextSample = micros();

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    // Wait for sampling interval
    while ((long)(micros() - nextSample) < 0) {
      // Wait
    }

    vibration[i] = analogRead(PIEZO_PIN);

    nextSample += SAMPLE_PERIOD_US;
  }

}

// =====================================
// Print META
// =====================================

void printMeta() {

  Serial.print("META,");

  Serial.print(blockNumber);
  Serial.print(",");

  Serial.print(RUN_ID);
  Serial.print(",");

  Serial.print(PART_ID);
  Serial.print(",");

  Serial.print(TOOL_ID);
  Serial.print(",");

  Serial.print(RPM);
  Serial.print(",");

  Serial.print(FEED_RATE);
  Serial.print(",");

  Serial.print(DOC, 1);
  Serial.print(",");

  Serial.print(SAMPLE_RATE);
  Serial.print(",");

  Serial.println(SAMPLE_COUNT);

}

// =====================================
// Print WAVE Data
// =====================================

void printWave() {

  Serial.print("WAVE");

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    Serial.print(",");
    Serial.print(vibration[i]);

  }

  Serial.println();

  Serial.println("END_BLOCK");

}

// =====================================
// Main Loop
// =====================================

void loop() {

  blockNumber++;

  // 1. Acquire vibration signals
  acquireWave();

  // 2. Print experiment metadata
  printMeta();

  // 3. Print 2048 ADC samples
  printWave();

  // 4. Short interval before next block
  delay(100);

}
