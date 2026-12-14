#include "ESP32C3FreqCounter.h"

uint8_t ESP32C3FreqCounter::_risingEdgeLut[256];
uint8_t ESP32C3FreqCounter::_firstBitLut[256];
uint8_t ESP32C3FreqCounter::_lastBitLut[256];
uint8_t ESP32C3FreqCounter::_popcountLut[256];
bool ESP32C3FreqCounter::_lutInitialized = false;

ESP32C3FreqCounter::ESP32C3FreqCounter()
  : _spiHandle(NULL),
    _dmaRxBuf(NULL),
    _dmaBufSize(32768),
    _currentRange(0),
    _normalAccumUs(1000000),
    _lowFreqAccumUs(2600000),
    _calFactor(1.0),
    _lastRawFreqHz(0.0) {
  _sampleRates[0] = 80000000;
  _sampleRates[1] = 4000000;
  _sampleRates[2] = 200000;

  _rangeNames[0] = "80MHz";
  _rangeNames[1] = "4MHz";
  _rangeNames[2] = "200kHz";
}

ESP32C3FreqCounter::~ESP32C3FreqCounter() {
  if (_spiHandle != NULL) {
    spi_bus_remove_device(_spiHandle);
    _spiHandle = NULL;
  }
  if (_dmaRxBuf != NULL) {
    heap_caps_free(_dmaRxBuf);
    _dmaRxBuf = NULL;
  }
}

void ESP32C3FreqCounter::initLookupTables() {
  if (_lutInitialized) return;
  for (int i = 0; i < 256; i++) {
    uint8_t edges = 0;
    for (int bit = 7; bit > 0; bit--) {
      uint8_t curr = (i >> bit) & 1;
      uint8_t next = (i >> (bit - 1)) & 1;
      if (curr == 0 && next == 1) {
        edges++;
      }
    }
    _risingEdgeLut[i] = edges;
    _firstBitLut[i]   = (i >> 7) & 1;
    _lastBitLut[i]    = i & 1;
    _popcountLut[i] = __builtin_popcount(i);
  }
  _lutInitialized = true;
}

bool ESP32C3FreqCounter::begin(int misoPin, int sclkPin, bool use80MHz, size_t dmaBufSize) {
  initLookupTables();
  _dmaBufSize = dmaBufSize;

  if (use80MHz) {
    _sampleRates[0] = 80000000;
    _rangeNames[0]  = "80MHz";
  } else {
    _sampleRates[0] = 40000000;
    _rangeNames[0]  = "40MHz";
  }

  // Load saved calibration factor from NVS
  _prefs.begin("freq_cnt", true);
  _calFactor = _prefs.getDouble("cal_factor", 1.0);
  _prefs.end();

  _dmaRxBuf = (uint8_t*)heap_caps_malloc(_dmaBufSize, MALLOC_CAP_DMA);
  if (!_dmaRxBuf) {
    return false;
  }

  spi_bus_config_t buscfg = {};
  buscfg.mosi_io_num     = -1;
  buscfg.miso_io_num     = misoPin;
  buscfg.sclk_io_num     = sclkPin;
  buscfg.quadwp_io_num   = -1;
  buscfg.quadhd_io_num   = -1;
  buscfg.max_transfer_sz = _dmaBufSize;

  if (spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
    return false;
  }

  setSpiSampleRate(0);
  return true;
}

void ESP32C3FreqCounter::setSpiSampleRate(int rangeIdx) {
  if (_spiHandle != NULL) {
    spi_bus_remove_device(_spiHandle);
    _spiHandle = NULL;
  }

  spi_device_interface_config_t devcfg = {};
  devcfg.mode           = 0;
  devcfg.clock_speed_hz = (int)_sampleRates[rangeIdx];
  devcfg.spics_io_num   = -1;
  devcfg.queue_size     = 1;

  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &_spiHandle));
  _currentRange = rangeIdx;
}

void IRAM_ATTR ESP32C3FreqCounter::analyzeBufferLut8Fast(const uint8_t* buf, size_t bufSize, uint32_t* outEdges, uint32_t* outHighBits, int32_t* outFirst, int32_t* outLast) {
  const uint32_t* buf32 = (const uint32_t*)buf;
  const size_t len32 = bufSize / 4;

  const uint8_t* rLut = _risingEdgeLut;
  const uint8_t* fLut = _firstBitLut;
  const uint8_t* lLut = _lastBitLut;
  const uint8_t* pLut = _popcountLut;

  uint32_t total = 0;
  uint32_t highBits = 0;
  uint8_t prevLsb = 1;

  size_t i = 0;
  for (; i + 1 < len32; i += 2) {
    uint32_t w0 = buf32[i];
    uint32_t w1 = buf32[i + 1];

    uint8_t b0 = w0 & 0xFF;
    uint8_t b1 = (w0 >> 8) & 0xFF;
    uint8_t b2 = (w0 >> 16) & 0xFF;
    uint8_t b3 = (w0 >> 24) & 0xFF;

    total += ((prevLsb ^ 1) & fLut[b0]) + rLut[b0];
    total += ((lLut[b0] ^ 1) & fLut[b1]) + rLut[b1];
    total += ((lLut[b1] ^ 1) & fLut[b2]) + rLut[b2];
    total += ((lLut[b2] ^ 1) & fLut[b3]) + rLut[b3];
    highBits += pLut[b0] + pLut[b1] + pLut[b2] + pLut[b3];

    uint8_t b4 = w1 & 0xFF;
    uint8_t b5 = (w1 >> 8) & 0xFF;
    uint8_t b6 = (w1 >> 16) & 0xFF;
    uint8_t b7 = (w1 >> 24) & 0xFF;

    total += ((lLut[b3] ^ 1) & fLut[b4]) + rLut[b4];
    total += ((lLut[b4] ^ 1) & fLut[b5]) + rLut[b5];
    total += ((lLut[b5] ^ 1) & fLut[b6]) + rLut[b6];
    total += ((lLut[b6] ^ 1) & fLut[b7]) + rLut[b7];
    highBits += pLut[b4] + pLut[b5] + pLut[b6] + pLut[b7];

    prevLsb = lLut[b7];
  }

  for (; i < len32; i++) {
    uint32_t w = buf32[i];
    uint8_t b0 = w & 0xFF;
    uint8_t b1 = (w >> 8) & 0xFF;
    uint8_t b2 = (w >> 16) & 0xFF;
    uint8_t b3 = (w >> 24) & 0xFF;

    total += ((prevLsb ^ 1) & fLut[b0]) + rLut[b0];
    total += ((lLut[b0] ^ 1) & fLut[b1]) + rLut[b1];
    total += ((lLut[b1] ^ 1) & fLut[b2]) + rLut[b2];
    total += ((lLut[b2] ^ 1) & fLut[b3]) + rLut[b3];
    highBits += pLut[b0] + pLut[b1] + pLut[b2] + pLut[b3];
    prevLsb = lLut[b3];
  }

  *outEdges = total;
  *outHighBits = highBits;
  *outFirst = -1;
  *outLast  = -1;

  if (total < 2) return;

  uint8_t prevBit = 0;
  for (size_t j = 0; j < bufSize; j++) {
    uint8_t b = buf[j];
    for (int bit = 7; bit >= 0; bit--) {
      uint8_t currBit = (b >> bit) & 1;
      int32_t bitIdx = (j * 8) + (7 - bit);
      if (bitIdx > 0 && prevBit == 0 && currBit == 1) {
        *outFirst = bitIdx;
        goto found_first;
      }
      prevBit = currBit;
    }
  }
found_first:

  for (int32_t j = bufSize - 1; j >= 0; j--) {
    uint8_t b = buf[j];
    for (int bit = 0; bit <= 7; bit++) {
      uint8_t currBit = (b >> bit) & 1;
      int32_t bitIdx = (j * 8) + (7 - bit);
      if (bitIdx > *outFirst && currBit == 1) {
        uint8_t leftBit = (bit < 7) ? ((b >> (bit + 1)) & 1) : (buf[j - 1] & 1);
        if (leftBit == 0) {
          *outLast = bitIdx;
          return;
        }
      }
    }
  }
}

FreqMeasureResult ESP32C3FreqCounter::measure(bool abortOnSerial) {
  FreqMeasureResult res = {false, 0.0, 0.0, 50.0, 0.0, 0, _sampleRates[_currentRange], _rangeNames[_currentRange]};

  uint32_t sampleRate    = _sampleRates[_currentRange];
  uint64_t accumCycles   = 0;
  uint64_t accumSamples  = 0;
  uint64_t accumHighBits  = 0;
  uint64_t accumTotalBits = 0;
  uint32_t validCaptures = 0;

  int64_t  spanFirstEdgeUs = -1;
  int64_t  spanLastEdgeUs  = -1;
  uint32_t spanTotalEdges  = 0;
  uint64_t spanHighBits     = 0;
  uint64_t spanTotalBits    = 0;
  uint8_t  spanPrevBit     = 0;
  bool     spanInitialized = false;

  spi_transaction_t trans = {};
  trans.length    = _dmaBufSize * 8;
  trans.rxlength  = _dmaBufSize * 8;
  trans.rx_buffer = _dmaRxBuf;

  uint32_t startUs  = micros();
  uint32_t targetUs = (_currentRange == 2) ? _lowFreqAccumUs : _normalAccumUs;
  const int64_t frameDurationUs = ((int64_t)(_dmaBufSize * 8) * 1000000LL) / 200000LL;

  while ((micros() - startUs) < targetUs) {
    if (abortOnSerial && Serial.available() > 0) {
      return res;
    }

    if (spi_device_transmit(_spiHandle, &trans) != ESP_OK) {
      break;
    }
    int64_t rxEndUs = esp_timer_get_time();

    if (_currentRange < 2) {
      uint32_t totalEdges = 0;
      uint32_t highBits = 0;
      int32_t firstEdgeBit = -1;
      int32_t lastEdgeBit = -1;

      analyzeBufferLut8Fast(_dmaRxBuf, _dmaBufSize, &totalEdges, &highBits, &firstEdgeBit, &lastEdgeBit);

      if (totalEdges >= 2 && firstEdgeBit != -1 && lastEdgeBit > firstEdgeBit) {
        accumCycles  += (uint64_t)(totalEdges - 1);
        accumSamples += (uint64_t)(lastEdgeBit - firstEdgeBit);
        accumHighBits  += (uint64_t)highBits;
        accumTotalBits += (uint64_t)(_dmaBufSize * 8);
        validCaptures++;
      }
    } else {
      int64_t frameStartUs = rxEndUs - frameDurationUs;

      for (size_t i = 0; i < _dmaBufSize; i++) {
        uint8_t b = _dmaRxBuf[i];
        spanHighBits  += _popcountLut[b];
        spanTotalBits += 8;
        for (int bit = 7; bit >= 0; bit--) {
          uint8_t currBit = (b >> bit) & 1;
          if (!spanInitialized) {
            spanPrevBit = currBit;
            spanInitialized = true;
            continue;
          }

          if (spanPrevBit == 0 && currBit == 1) {
            int64_t bitIdx = (int64_t)(i * 8) + (7 - bit);
            int64_t edgeTimeUs = frameStartUs + (bitIdx * 5LL);

            if (spanFirstEdgeUs == -1) {
              spanFirstEdgeUs = edgeTimeUs;
            }
            spanLastEdgeUs = edgeTimeUs;
            spanTotalEdges++;
          }
          spanPrevBit = currBit;
        }
      }
    }
  }

  double freqHz = 0.0;
  double dutyPct = 50.0;
  double gateTimeSec = 0.0;
  uint64_t displayCycles = 0;
  bool hasValid = false;

  if (_currentRange < 2 && validCaptures > 0 && accumSamples > 0) {
    freqHz        = ((double)accumCycles * (double)sampleRate) / (double)accumSamples;
    dutyPct       = (accumTotalBits > 0) ? (((double)accumHighBits / (double)accumTotalBits) * 100.0) : 50.0;
    gateTimeSec   = (double)accumSamples / (double)sampleRate;
    displayCycles = accumCycles;
    hasValid      = true;
  } else if (_currentRange == 2 && spanTotalEdges >= 2 && spanLastEdgeUs > spanFirstEdgeUs) {
    uint64_t exactCycles     = (uint64_t)(spanTotalEdges - 1);
    int64_t  exactDurationUs = spanLastEdgeUs - spanFirstEdgeUs;

    freqHz        = ((double)exactCycles * 1000000.0) / (double)exactDurationUs;
    dutyPct       = (spanTotalBits > 0) ? (((double)spanHighBits / (double)spanTotalBits) * 100.0) : 50.0;
    gateTimeSec   = (double)exactDurationUs / 1000000.0;
    displayCycles = exactCycles;
    hasValid      = true;
  }

  if (hasValid) {
    _lastRawFreqHz     = freqHz;
    res.valid          = true;
    res.rawFrequencyHz = freqHz;
    res.frequencyHz    = freqHz * _calFactor;
    res.dutyCyclePercent = dutyPct;
    res.gateTimeSec    = gateTimeSec;
    res.cycles         = displayCycles;
    res.sampleRateHz   = sampleRate;
    res.rangeName      = _rangeNames[_currentRange];

    // Auto-range switching with hysteresis
    if (_currentRange == 0 && res.frequencyHz < 8000.0) {
      setSpiSampleRate(1);
    } else if (_currentRange == 1 && res.frequencyHz < 400.0) {
      setSpiSampleRate(2);
    } else if (_currentRange == 2 && res.frequencyHz > 600.0) {
      setSpiSampleRate(1);
    } else if (_currentRange == 1 && res.frequencyHz > 12000.0) {
      setSpiSampleRate(0);
    }
  } else {
    if (_currentRange < 2) {
      setSpiSampleRate(_currentRange + 1);
    } else {
      setSpiSampleRate(0);
    }
  }

  return res;
}

double ESP32C3FreqCounter::calibrate(double referenceFreqHz) {
  if (referenceFreqHz <= 0.0 || _lastRawFreqHz <= 0.0) {
    return -1.0;
  }
  _calFactor = referenceFreqHz / _lastRawFreqHz;
  _prefs.begin("freq_cnt", false);
  _prefs.putDouble("cal_factor", _calFactor);
  _prefs.end();
  return _calFactor;
}

void ESP32C3FreqCounter::resetCalibration() {
  _calFactor = 1.0;
  _prefs.begin("freq_cnt", false);
  _prefs.putDouble("cal_factor", _calFactor);
  _prefs.end();
}
