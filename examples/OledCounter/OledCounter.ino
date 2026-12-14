#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "ESP32C3FreqCounter.h"
#include "ESP32C3TestGen.h"

// ============================================================================
// Pin Definitions (ESP32-C3)
// ============================================================================
#define INPUT_PIN 2       // FSPIQ   : Frequency counter input (3.3V logic)
#define DUMMY_SCLK_PIN 6  // FSPICLK : Dummy sampling clock (leave unconnected)
#define TEST_OUT_PIN 3    // Test signal output (1Hz - 40MHz)
#define MODE_BTN_PIN 10   // Tactile push button to GND (Internal Pull-Up)

// I2C Pins for SSD1306 OLED
#define OLED_SDA_PIN 8
#define OLED_SCL_PIN 9
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_I2C_ADDR 0x3C

// ============================================================================
// Display Modes & Global Objects
// ============================================================================
enum DisplayMode {
  MODE_FREQ = 0,    // Mode 0: Main Frequency Readout
  MODE_PERIOD = 1,  // Mode 1: Period (s / ms / us / ns) & Frequency
  MODE_DUTY = 2,    // Mode 2: Duty Cycle (%) Bar Graph & Sample Rate
  MODE_COUNT = 3
};

DisplayMode currentMode = MODE_FREQ;
FreqMeasureResult lastResult = { false, 0.0, 0.0, 50.0, 0.0, 0, 80000000, "80MHz" };

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
ESP32C3FreqCounter freqCounter;
ESP32C3TestGen testGen;
bool oledAvailable = false;

// Button debounce state
int lastBtnState = HIGH;
uint32_t lastDebounceMs = 0;

// ============================================================================
// OLED Rendering Functions for Each Mode
// ============================================================================
void updateOledDisplay(const FreqMeasureResult& res) {
  if (!oledAvailable) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // --- Common Top Header Bar ---
  display.setTextSize(1);
  display.setCursor(0, 0);
  const char* modeLabels[] = { "FREQ", "PERIOD", "DUTY" };
  display.printf("[%s] %s", modeLabels[currentMode], res.rangeName);

  double ppm = freqCounter.getCalibrationPpm();
  display.setCursor(74, 0);
  if (abs(ppm) >= 0.01) {
    display.printf("%+.1fppm", ppm);
  } else {
    display.print("CAL:0ppm");
  }
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // --- No Signal Screen ---
  if (!res.valid) {
    display.setTextSize(2);
    display.setCursor(8, 22);
    display.print("NO SIGNAL");
    display.drawLine(0, 50, 127, 50, SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 54);
    display.print("BTN(GPIO10): Mode");
    display.display();
    return;
  }

  // --- Mode 0: Standard Frequency View ---
  if (currentMode == MODE_FREQ) {
    char numBuf[20];
    const char* unitStr = "Hz";

    if (res.frequencyHz >= 1000000.0) {
      snprintf(numBuf, sizeof(numBuf), "%.6f", res.frequencyHz / 1000000.0);
      unitStr = "MHz";
    } else if (res.frequencyHz >= 1000.0) {
      snprintf(numBuf, sizeof(numBuf), "%.5f", res.frequencyHz / 1000.0);
      unitStr = "kHz";
    } else {
      snprintf(numBuf, sizeof(numBuf), "%.5f", res.frequencyHz);
      unitStr = "Hz";
    }

    display.setTextSize(2);
    display.setCursor(0, 18);
    display.print(numBuf);

    display.setTextSize(1);
    display.setCursor(104, 38);
    display.print(unitStr);

    // display.drawLine(0, 50, 127, 50, SSD1306_WHITE);
    display.setCursor(0, 48);
    display.printf("Gate:%.2fs", res.gateTimeSec);
    display.setCursor(0, 56);
    display.printf("Cycle:%llu", res.cycles);
  }
  // --- Mode 1: Period (T = 1 / f) View ---
  else if (currentMode == MODE_PERIOD) {
    double periodSec = 1.0 / res.frequencyHz;
    char perBuf[20];
    const char* perUnit = "s";

    if (periodSec < 0.000001) {
      snprintf(perBuf, sizeof(perBuf), "%.2f", periodSec * 1e9);
      perUnit = "ns";
    } else if (periodSec < 0.001) {
      snprintf(perBuf, sizeof(perBuf), "%.3f", periodSec * 1e6);
      perUnit = "us";
    } else if (periodSec < 1.0) {
      snprintf(perBuf, sizeof(perBuf), "%.4f", periodSec * 1e3);
      perUnit = "ms";
    } else {
      snprintf(perBuf, sizeof(perBuf), "%.5f", periodSec);
      perUnit = "s";
    }

    display.setTextSize(2);
    display.setCursor(0, 18);
    display.print(perBuf);

    display.setTextSize(1);
    display.setCursor(108, 38);
    display.print(perUnit);

    // Show compact frequency on the footer
    display.drawLine(0, 50, 127, 50, SSD1306_WHITE);
    display.setCursor(0, 54);
    if (res.frequencyHz >= 1000000.0) {
      display.printf("Freq: %.6f MHz", res.frequencyHz / 1000000.0);
    } else if (res.frequencyHz >= 1000.0) {
      display.printf("Freq: %.5f kHz", res.frequencyHz / 1000.0);
    } else {
      display.printf("Freq: %.5f Hz", res.frequencyHz);
    }
  }
  // --- Mode 2: Duty Cycle & Bar Graph View ---
  else if (currentMode == MODE_DUTY) {
    display.setTextSize(2);
    display.setCursor(0, 15);
    display.printf("%.1f %%", res.dutyCyclePercent);

    // Visual Duty Cycle Bar Graph (x=0..127, y=35..45)
    display.drawRect(0, 35, 128, 11, SSD1306_WHITE);
    int barWidth = (int)((res.dutyCyclePercent / 100.0) * 124.0);
    if (barWidth < 0) barWidth = 0;
    if (barWidth > 124) barWidth = 124;
    display.fillRect(2, 37, barWidth, 7, SSD1306_WHITE);

    display.drawLine(0, 50, 127, 50, SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 54);
    display.printf("Sample:%luMHz", res.sampleRateHz / 1000000);
  }

  display.display();
}

// ============================================================================
// Push Button Polling (Debounced)
// ============================================================================
void checkModeButton() {
  int reading = digitalRead(MODE_BTN_PIN);
  if (reading == LOW && lastBtnState == HIGH && (millis() - lastDebounceMs) > 200) {
    lastDebounceMs = millis();
    currentMode = static_cast<DisplayMode>((currentMode + 1) % MODE_COUNT);
    updateOledDisplay(lastResult);  // Immediately refresh screen with cached result
  }
  lastBtnState = reading;
}

// ============================================================================
// Serial Command Handler (Test Generator & NVS Calibration)
// ============================================================================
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
      updateOledDisplay(lastResult);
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
    Serial.println("Invalid command. Use '<freq>' (1Hz-40MHz), 'stop', 'cal <ref>', or 'cal reset'");
  }
}

// ============================================================================
// Setup & Main Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(MODE_BTN_PIN, INPUT_PULLUP);

  // 1. Initialize I2C & SSD1306 OLED Display
  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    oledAvailable = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 16);
    display.println("ESP32-C3 Freq Counter");
    display.setCursor(0, 32);
    display.println("Initializing DMA...");
    display.display();
  } else {
    Serial.println("Warning: SSD1306 OLED not found. Running in Serial-only mode.");
  }

  // 2. Initialize Frequency Counter (80MHz IOMUX mode)
  if (!freqCounter.begin(INPUT_PIN, DUMMY_SCLK_PIN, true)) {
    Serial.println("Failed to initialize ESP32C3FreqCounter!");
    while (1) delay(100);
  }

  // 3. Start default 20MHz test signal on GPIO 3
  testGen.begin(TEST_OUT_PIN);
  testGen.setFrequency(20000000);

  Serial.println("=================================================================");
  Serial.println(" ESP32-C3 OLED Frequency Counter & Test Generator Ready");
  Serial.printf(" Calibration Factor: %.9f (%.2f ppm)\n",
                freqCounter.getCalibrationFactor(), freqCounter.getCalibrationPpm());
  Serial.println(" Commands: '<freq>' (1Hz-40MHz), 'stop', 'cal <ref>', 'cal reset'");
  Serial.println("=================================================================");
}

void loop() {
  checkModeButton();
  handleSerialCommands();

  // Measure for ~1s (aborts immediately if serial command arrives)
  FreqMeasureResult res = freqCounter.measure(true);

  // Ignore aborted empty measurement when interrupted by serial input
  if (Serial.available() > 0 && !res.valid) {
    return;
  }

  lastResult = res;
  updateOledDisplay(lastResult);
  checkModeButton();

  // Output to Serial Monitor as well
  if (res.valid) {
    if (res.frequencyHz >= 1000000.0) {
      Serial.printf("[%s] Freq: %.7f MHz | Duty: %.1f%% | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz / 1000000.0, res.dutyCyclePercent, res.gateTimeSec, res.cycles);
    } else if (res.frequencyHz >= 1000.0) {
      Serial.printf("[%s] Freq: %.5f kHz | Duty: %.1f%% | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz / 1000.0, res.dutyCyclePercent, res.gateTimeSec, res.cycles);
    } else {
      Serial.printf("[%s] Freq: %.5f Hz  | Duty: %.1f%% | Gate: %.3fs | Cycles: %llu\n",
                    res.rangeName, res.frequencyHz, res.dutyCyclePercent, res.gateTimeSec, res.cycles);
    }
  } else {
    Serial.printf("[%s] No signal (or < 1 Hz)\n", res.rangeName);
  }
}