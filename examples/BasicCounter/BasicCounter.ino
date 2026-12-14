#include <Arduino.h>
#include "ESP32C3FreqCounter.h"

ESP32C3FreqCounter freqCounter;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Initialize in 80MHz IOMUX mode (Input: GPIO 2, Dummy SCLK: GPIO 6)
  // For 40MHz any-pin mode, call: freqCounter.begin(4, 5, false);
  if (!freqCounter.begin(2, 6, true)) {
    Serial.println("Failed to initialize Frequency Counter!");
    while (1) delay(100);
  }

  Serial.printf("Counter Ready! Cal Factor: %.9f (%.2f ppm)\n",
                freqCounter.getCalibrationFactor(), freqCounter.getCalibrationPpm());
}

void loop() {
  // Handle simple serial calibration commands ('cal 10m' or 'cal reset')
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("cal reset")) {
      freqCounter.resetCalibration();
      Serial.println(">> Calibration Reset");
    } else if (cmd.startsWith("cal ")) {
      double ref = cmd.substring(4).toDouble();
      if (ref > 0 && freqCounter.calibrate(ref) > 0) {
        Serial.printf(">> Calibrated: %.2f ppm\n", freqCounter.getCalibrationPpm());
      }
    }
  }

  // Run one measurement cycle (~1 second)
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
