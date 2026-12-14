#ifndef ESP32C3_FREQ_COUNTER_H
#define ESP32C3_FREQ_COUNTER_H

#include <Arduino.h>
#include <Preferences.h>
#include "driver/spi_master.h"
#include "esp_timer.h"

// Measurement result structure
struct FreqMeasureResult {
  bool valid;               // True if a valid signal (>= 1Hz) was detected
  double frequencyHz;       // Calibrated frequency in Hz
  double rawFrequencyHz;    // Uncalibrated raw frequency in Hz
  double dutyCyclePercent;  // Estimated duty cycle (0.0 - 100.0%)
  double gateTimeSec;       // Effective measurement gate time in seconds
  uint64_t cycles;          // Total accumulated signal cycles
  uint32_t sampleRateHz;    // Current SPI sampling rate (80MHz/40MHz, 4MHz, or 200kHz)
  const char* rangeName;    // Human-readable range label ("80MHz", "4MHz", "200kHz")
};

class ESP32C3FreqCounter {
public:
  ESP32C3FreqCounter();
  ~ESP32C3FreqCounter();

  /**
   * @brief Initialize the SPI DMA frequency counter.
   * @param misoPin Signal input GPIO (Use GPIO 2 for 80MHz IOMUX mode, or any GPIO for 40MHz mode)
   * @param sclkPin Dummy SCLK output GPIO (Use GPIO 6 for 80MHz IOMUX mode, leave unconnected)
   * @param use80MHz True for 80MHz IOMUX mode (GPIO 2 & 6), False for 40MHz GPIO-Matrix mode
   * @param dmaBufSize DMA buffer size in bytes (default: 32768)
   * @return True if initialization succeeded
   */
  bool begin(int misoPin = 2, int sclkPin = 6, bool use80MHz = true, size_t dmaBufSize = 32768);

  /**
   * @brief Perform one measurement cycle (~1.0s for >=400Hz, ~2.6s for <400Hz) and auto-adjust range.
   * @param abortOnSerial If true, aborts measurement immediately when Serial.available() > 0
   * @return FreqMeasureResult struct containing frequency, gate time, and range info
   */
  FreqMeasureResult measure(bool abortOnSerial = false);

  /**
   * @brief Calibrate the counter against a known reference frequency and save to NVS.
   * @param referenceFreqHz Known accurate reference frequency in Hz
   * @return Calculated calibration factor (or -1.0 if no valid measurement exists yet)
   */
  double calibrate(double referenceFreqHz);

  /**
   * @brief Reset calibration factor to 1.0 and save to NVS.
   */
  void resetCalibration();

  /**
   * @brief Get the current calibration multiplier factor.
   */
  double getCalibrationFactor() const { return _calFactor; }

  /**
   * @brief Get the current clock offset in ppm.
   */
  double getCalibrationPpm() const { return (_calFactor - 1.0) * 1000000.0; }

private:
  spi_device_handle_t _spiHandle;
  uint8_t* _dmaRxBuf;
  size_t _dmaBufSize;

  uint32_t _sampleRates[3];
  const char* _rangeNames[3];
  int _currentRange;

  uint32_t _normalAccumUs;
  uint32_t _lowFreqAccumUs;

  Preferences _prefs;
  double _calFactor;
  double _lastRawFreqHz;

  static uint8_t _risingEdgeLut[256];
  static uint8_t _firstBitLut[256];
  static uint8_t _lastBitLut[256];
  static uint8_t _popcountLut[256];
  static bool _lutInitialized;

  void initLookupTables();
  void setSpiSampleRate(int rangeIdx);
  static void IRAM_ATTR analyzeBufferLut8Fast(const uint8_t* buf, size_t bufSize, uint32_t* outEdges, uint32_t* outHighBits, int32_t* outFirst, int32_t* outLast);
};

#endif // ESP32C3_FREQ_COUNTER_H
