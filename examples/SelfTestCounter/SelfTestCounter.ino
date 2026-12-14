#include <Arduino.h>
#include "ESP32C3FreqCounter.h"
#include "ESP32C3TestGen.h"

#define INPUT_PIN      2   // FSPIQ (Connect to GPIO 3 for self-test)
#define DUMMY_SCLK_PIN 6   // FSPICLK (Leave unconnected)
#define TEST_OUT_PIN   3   // Test square wave output

ESP32C3FreqCounter freqCounter;
ESP32C3TestGen     testGen;

void handleSerialCommands() {
  if (Serial.available() == 0) return;

  String input = Serial.readStringUntil('\n');
  input.trim();
  if (input.length() == 0) return;

  String lower = input;
  lower.toLowerCase();

  // 1. Calibration command: "cal <ref_freq>" or "cal reset"
  if (lower.startsWith("cal ")) {
    String arg = input.substring(4);
    arg.trim();

    if (arg.equalsIgnoreCase("reset")) {
      freqCounter.resetCalibration();
      Serial.println(">> Calibration Reset: factor = 1.00000000 (0.00 ppm)");
      return;
    }

    double refFreq = ESP32C3TestGen::parseFrequencyString(arg);
    if (refFreq > 0 && freqCounter.calibrate(refFreq) > 0) {
      Serial.printf(">> Calibrated to %.4f Hz | Factor: %.9f (%.2f ppm) [Saved to NVS]\n",
                    refFreq, freqCounter.getCalibrationFactor(), freqCounter.getCalibrationPpm());
    } else {
      Serial.println("Error: Measure a valid reference signal first, then send 'cal <ref_freq>'");
    }
    return;
  }

  // 2. Stop test output: "stop"
  if (lower == "stop") {
    testGen.stop();
    Serial.println(">> Test Signal Stopped");
    return;
  }

  // 3. Set test signal frequency: e.g., "32m", "20m", "500k", "1"
  double targetFreq = ESP32C3TestGen::parseFrequencyString(input);
  if (targetFreq > 0 && testGen.setFrequency((uint32_t)targetFreq)) {
    Serial.printf(">> Test Signal Updated: %lu Hz\n", testGen.getFrequency());
  } else {
    Serial.println("Invalid command. Use '<freq>' (e.g., 32m, 500k, 1), 'stop', 'cal <ref>', or 'cal reset'");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Initialize Frequency Counter in 80MHz IOMUX mode
  if (!freqCounter.begin(INPUT_PIN, DUMMY_SCLK_PIN, true)) {
    Serial.println("Failed to initialize ESP32C3FreqCounter!");
    while (1) delay(100);
  }

  // Initialize Test Signal Generator at 20MHz
  testGen.begin(TEST_OUT_PIN);
  testGen.setFrequency(20000000);

  Serial.println("=================================================================");
  Serial.println(" ESP32-C3 Modular Frequency Counter & Test Generator Ready");
  Serial.printf(" Calibration Factor: %.9f (%.2f ppm)\n",
                freqCounter.getCalibrationFactor(), freqCounter.getCalibrationPpm());
  Serial.println(" Commands: '<freq>' (1Hz-40MHz), 'stop', 'cal <ref>', 'cal reset'");
  Serial.println("=================================================================");
}

void loop() {
  handleSerialCommands();

  // Measure for ~1s (aborts immediately if serial command arrives)
  FreqMeasureResult res = freqCounter.measure(true);

  if (res.valid) {
    if (res.frequencyHz >= 1000000.0) {
      Serial.printf("[%s] Freq: %.7f MHz | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz / 1000000.0, res.gateTimeSec, res.cycles);
    } else if (res.frequencyHz >= 1000.0) {
      Serial.printf("[%s] Freq: %.5f kHz | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz / 1000.0, res.gateTimeSec, res.cycles);
    } else {
      Serial.printf("[%s] Freq: %.4f Hz  | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz, res.gateTimeSec, res.cycles);
    }
  } else {
    Serial.printf("[%s] No signal (or < 1 Hz)\n", res.rangeName);
  }
}
