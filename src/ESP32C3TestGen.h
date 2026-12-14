#ifndef ESP32C3_TEST_GEN_H
#define ESP32C3_TEST_GEN_H

#include <Arduino.h>
#include "esp_timer.h"

class ESP32C3TestGen {
public:
  ESP32C3TestGen();
  ~ESP32C3TestGen();

  /**
   * @brief Initialize the test square wave generator on the specified GPIO pin.
   * @param outputPin GPIO pin to output the square wave (e.g., GPIO 3)
   */
  void begin(int outputPin);

  /**
   * @brief Set output frequency (1Hz to 40,000,000Hz).
   *        Uses esp_timer toggle for <3Hz, and hardware LEDC PWM for 3Hz - 40MHz.
   * @param freqHz Target frequency in Hz
   * @return True if frequency was successfully set
   */
  bool setFrequency(uint32_t freqHz);

  /**
   * @brief Stop the test signal output and release hardware timers.
   */
  void stop();

  /**
   * @brief Get the currently configured frequency in Hz.
   */
  uint32_t getFrequency() const { return _currentFreqHz; }

  /**
   * @brief Parse a frequency string with optional 'k' or 'm' suffix (e.g., "20m", "500k", "1250").
   * @return Frequency in Hz, or -1.0 if invalid
   */
  static double parseFrequencyString(String str);

private:
  int _outputPin;
  uint32_t _currentFreqHz;
  esp_timer_handle_t _lowFreqTimer;
  volatile bool _pinState;

  static void IRAM_ATTR onLowFreqTimer(void* arg);
  void stopLowFreqTimer();
};

#endif // ESP32C3_TEST_GEN_H
