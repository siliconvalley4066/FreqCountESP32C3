#include "ESP32C3TestGen.h"

ESP32C3TestGen::ESP32C3TestGen()
  : _outputPin(-1),
    _currentFreqHz(0),
    _lowFreqTimer(NULL),
    _pinState(false) {}

ESP32C3TestGen::~ESP32C3TestGen() {
  stop();
}

void ESP32C3TestGen::begin(int outputPin) {
  _outputPin = outputPin;
  pinMode(_outputPin, OUTPUT);
  digitalWrite(_outputPin, LOW);
}

void IRAM_ATTR ESP32C3TestGen::onLowFreqTimer(void* arg) {
  ESP32C3TestGen* instance = static_cast<ESP32C3TestGen*>(arg);
  if (instance && instance->_outputPin >= 0) {
    instance->_pinState = !instance->_pinState;
    digitalWrite(instance->_outputPin, instance->_pinState);
  }
}

void ESP32C3TestGen::stopLowFreqTimer() {
  if (_lowFreqTimer != NULL) {
    esp_timer_stop(_lowFreqTimer);
    esp_timer_delete(_lowFreqTimer);
    _lowFreqTimer = NULL;
  }
}

void ESP32C3TestGen::stop() {
  if (_outputPin >= 0) {
    ledcDetach(_outputPin);
  }
  stopLowFreqTimer();
  _currentFreqHz = 0;
  if (_outputPin >= 0) {
    digitalWrite(_outputPin, LOW);
  }
}

bool ESP32C3TestGen::setFrequency(uint32_t freqHz) {
  if (_outputPin < 0 || freqHz == 0 || freqHz > 40000000) {
    return false;
  }

  ledcDetach(_outputPin);
  stopLowFreqTimer();

  // Use esp_timer GPIO toggle for frequencies below 3Hz (1Hz, 2Hz)
  if (freqHz < 3) {
    pinMode(_outputPin, OUTPUT);
    _pinState = false;
    digitalWrite(_outputPin, LOW);

    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback        = &ESP32C3TestGen::onLowFreqTimer;
    timerArgs.arg             = this;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name            = "test_gen_low";

    if (esp_timer_create(&timerArgs, &_lowFreqTimer) != ESP_OK) {
      return false;
    }
    if (esp_timer_start_periodic(_lowFreqTimer, 500000ULL / freqHz) != ESP_OK) {
      return false;
    }

    _currentFreqHz = freqHz;
    return true;
  }

  // Use XTAL (40MHz) for 3Hz - 9Hz, and APB (80MHz) for 10Hz - 40MHz
  if (freqHz < 10) {
    ledcSetClockSource(LEDC_USE_XTAL_CLK);
  } else {
    ledcSetClockSource(LEDC_USE_APB_CLK);
  }

  uint32_t baseClk = (freqHz < 10) ? 40000000UL : 80000000UL;
  uint8_t resBits = 1; // 1-bit resolution allows up to 40MHz output from 80MHz APB clock

  if (freqHz <= 10000000) {
    resBits = 14;
    while (resBits > 1) {
      uint64_t div = baseClk / ((uint64_t)freqHz * (1ULL << resBits));
      if (div >= 2 && div <= 1023) {
        break;
      }
      resBits--;
    }
  }

  if (ledcAttach(_outputPin, freqHz, resBits)) {
    uint32_t duty = (resBits == 1) ? 1 : ((1 << resBits) / 2);
    ledcWrite(_outputPin, duty);
    _currentFreqHz = freqHz;
    return true;
  }

  return false;
}

double ESP32C3TestGen::parseFrequencyString(String str) {
  str.trim();
  if (str.length() == 0) return -1.0;

  char lastChar = tolower(str.charAt(str.length() - 1));
  double multiplier = 1.0;
  if (lastChar == 'k') {
    multiplier = 1000.0;
    str.remove(str.length() - 1);
  } else if (lastChar == 'm') {
    multiplier = 1000000.0;
    str.remove(str.length() - 1);
  }
  double val = str.toDouble();
  return (val > 0) ? (val * multiplier) : -1.0;
}
