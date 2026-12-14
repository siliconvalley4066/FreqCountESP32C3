#include <Arduino.h>
#include <Preferences.h>
#include "driver/spi_master.h"
#include "esp_timer.h"

// ============================================================================
// Compile-Time Sampling Mode Selection
// Comment out the line below to use 80MHz IOMUX mode (requires GPIO 2 & 6).
// Uncomment the line below to use 40MHz GPIO-Matrix mode (any free GPIOs).
// ============================================================================
// #define USE_40MHZ_ANY_PIN

#ifdef USE_40MHZ_ANY_PIN
// 40MHz Mode (GPIO Matrix routing: up to 40MHz sampling, max ~10-15MHz input)
// Note: ESP32-C3 SPI1 shares the bus with Flash, so SPI2 is safely used via GPIO Matrix.
#define MAX_SAMPLE_RATE_HZ 40000000
#define MAX_RANGE_LABEL "40MHz"
#define INPUT_MISO_PIN GPIO_NUM_4  // Any free GPIO for signal input
#define DUMMY_SCLK_PIN GPIO_NUM_5  // Any free GPIO for dummy SCLK (leave unconnected)
#else
// 80MHz Mode (IOMUX direct routing: 80MHz sampling, up to 20MHz input)
#define MAX_SAMPLE_RATE_HZ 80000000
#define MAX_RANGE_LABEL "80MHz"
#define INPUT_MISO_PIN GPIO_NUM_2  // Must be GPIO 2 (FSPIQ) for 80MHz IOMUX
#define DUMMY_SCLK_PIN GPIO_NUM_6  // Must be GPIO 6 (FSPICLK) for 80MHz IOMUX (leave unconnected)
#endif

#define DUMMY_MOSI_PIN -1        // Unused
#define TEST_OUT_PIN GPIO_NUM_3  // Test square wave output pin (1Hz - 40MHz)

// ============================================================================
// Sampling & Accumulation Parameters
// ============================================================================
#define DMA_BUF_SIZE 32768         // DMA transfer buffer size (32KB = 262,144 bits)
#define TARGET_ACCUM_US 1000000    // Normal accumulation target time (1.0 second)
#define LOW_FREQ_ACCUM_US 2600000  // Low-freq range (200kHz) target time (2.6s for >=2 cycles at 1Hz)

// Auto-range sampling rate table
const uint32_t SAMPLE_RATES[] = { MAX_SAMPLE_RATE_HZ, 4000000, 200000 };
const char* RANGE_NAMES[] = { MAX_RANGE_LABEL, "4MHz", "200kHz" };
int current_range = 0;  // 0: High (80MHz or 40MHz), 1: Mid (4MHz), 2: Low (200kHz)

// ============================================================================
// Global Variables, Calibration & Fast Lookup Tables (768 bytes total)
// ============================================================================
spi_device_handle_t spi_handle = NULL;
uint8_t* dma_rx_buf = NULL;

uint8_t rising_edge_lut[256];
uint8_t first_bit_lut[256];
uint8_t last_bit_lut[256];

// NVS Calibration variables
Preferences prefs;
double freq_cal_factor = 1.0;   // Calibration multiplier (1.0 = uncalibrated)
double last_raw_freq_hz = 0.0;  // Latest uncalibrated frequency for 'cal' command

// Test signal generator variables (esp_timer for <3Hz, LEDC for 3Hz - 40MHz)
uint32_t current_test_freq = 20000000;  // Default test output: 20MHz
esp_timer_handle_t low_freq_timer = NULL;
volatile bool test_pin_state = false;

// ============================================================================
// Initialize 8-bit Fast Lookup Tables
// ============================================================================
void init_lookup_tables() {
  for (int i = 0; i < 256; i++) {
    uint8_t edges = 0;
    for (int bit = 7; bit > 0; bit--) {
      uint8_t curr = (i >> bit) & 1;
      uint8_t next = (i >> (bit - 1)) & 1;
      if (curr == 0 && next == 1) {
        edges++;
      }
    }
    rising_edge_lut[i] = edges;
    first_bit_lut[i] = (i >> 7) & 1;
    last_bit_lut[i] = i & 1;
  }
}

// ============================================================================
// IRAM-Resident 8-bit LUT Fast Edge Analyzer (for High (80MHz) & Mid (4MHz) ranges)
// ============================================================================
void IRAM_ATTR analyze_buffer_lut8_fast(const uint8_t* buf, size_t buf_size, uint32_t* out_edges, int32_t* out_first, int32_t* out_last) {
  const uint32_t* buf32 = (const uint32_t*)buf;
  const size_t len32 = buf_size / 4;

  const uint8_t* r_lut = rising_edge_lut;
  const uint8_t* f_lut = first_bit_lut;
  const uint8_t* l_lut = last_bit_lut;

  uint32_t total = 0;
  uint8_t prev_lsb = 1;  // Initialize to 1 to prevent false edge detection on the very first bit

  // Load 32-bit (4 bytes) words at once with 2-word (8 bytes) loop unrolling
  size_t i = 0;
  for (; i + 1 < len32; i += 2) {
    uint32_t w0 = buf32[i];
    uint32_t w1 = buf32[i + 1];

    uint8_t b0 = w0 & 0xFF;
    uint8_t b1 = (w0 >> 8) & 0xFF;
    uint8_t b2 = (w0 >> 16) & 0xFF;
    uint8_t b3 = (w0 >> 24) & 0xFF;

    total += ((prev_lsb ^ 1) & f_lut[b0]) + r_lut[b0];
    total += ((l_lut[b0] ^ 1) & f_lut[b1]) + r_lut[b1];
    total += ((l_lut[b1] ^ 1) & f_lut[b2]) + r_lut[b2];
    total += ((l_lut[b2] ^ 1) & f_lut[b3]) + r_lut[b3];

    uint8_t b4 = w1 & 0xFF;
    uint8_t b5 = (w1 >> 8) & 0xFF;
    uint8_t b6 = (w1 >> 16) & 0xFF;
    uint8_t b7 = (w1 >> 24) & 0xFF;

    total += ((l_lut[b3] ^ 1) & f_lut[b4]) + r_lut[b4];
    total += ((l_lut[b4] ^ 1) & f_lut[b5]) + r_lut[b5];
    total += ((l_lut[b5] ^ 1) & f_lut[b6]) + r_lut[b6];
    total += ((l_lut[b6] ^ 1) & f_lut[b7]) + r_lut[b7];

    prev_lsb = l_lut[b7];
  }

  for (; i < len32; i++) {
    uint32_t w = buf32[i];
    uint8_t b0 = w & 0xFF;
    uint8_t b1 = (w >> 8) & 0xFF;
    uint8_t b2 = (w >> 16) & 0xFF;
    uint8_t b3 = (w >> 24) & 0xFF;

    total += ((prev_lsb ^ 1) & f_lut[b0]) + r_lut[b0];
    total += ((l_lut[b0] ^ 1) & f_lut[b1]) + r_lut[b1];
    total += ((l_lut[b1] ^ 1) & f_lut[b2]) + r_lut[b2];
    total += ((l_lut[b2] ^ 1) & f_lut[b3]) + r_lut[b3];
    prev_lsb = l_lut[b3];
  }

  *out_edges = total;
  *out_first = -1;
  *out_last = -1;

  if (total < 2) return;

  // Find the first rising edge bit index
  uint8_t prev_bit = 0;
  for (size_t j = 0; j < buf_size; j++) {
    uint8_t b = buf[j];
    for (int bit = 7; bit >= 0; bit--) {
      uint8_t curr_bit = (b >> bit) & 1;
      int32_t bit_idx = (j * 8) + (7 - bit);
      if (bit_idx > 0 && prev_bit == 0 && curr_bit == 1) {
        *out_first = bit_idx;
        goto found_first;
      }
      prev_bit = curr_bit;
    }
  }
found_first:

  // Find the last rising edge bit index
  for (int32_t j = buf_size - 1; j >= 0; j--) {
    uint8_t b = buf[j];
    for (int bit = 0; bit <= 7; bit++) {
      uint8_t curr_bit = (b >> bit) & 1;
      int32_t bit_idx = (j * 8) + (7 - bit);
      if (bit_idx > *out_first && curr_bit == 1) {
        uint8_t left_bit = (bit < 7) ? ((b >> (bit + 1)) & 1) : (buf[j - 1] & 1);
        if (left_bit == 0) {
          *out_last = bit_idx;
          return;
        }
      }
    }
  }
}

// ============================================================================
// Dynamically Switch SPI Sampling Rate
// ============================================================================
void set_spi_sample_rate(int range_idx) {
  if (spi_handle != NULL) {
    spi_bus_remove_device(spi_handle);
    spi_handle = NULL;
  }

  spi_device_interface_config_t devcfg = {
    .mode = 0,
    .clock_speed_hz = (int)SAMPLE_RATES[range_idx],
    .spics_io_num = -1,
    .queue_size = 1,
  };
  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &spi_handle));
  current_range = range_idx;
}

// ============================================================================
// Test Square Wave Generator (Supports 1Hz - 40MHz)
// ============================================================================
void IRAM_ATTR on_low_freq_timer(void* arg) {
  test_pin_state = !test_pin_state;
  digitalWrite(TEST_OUT_PIN, test_pin_state);
}

void stop_low_freq_timer() {
  if (low_freq_timer != NULL) {
    esp_timer_stop(low_freq_timer);
    esp_timer_delete(low_freq_timer);
    low_freq_timer = NULL;
  }
}

void set_test_frequency(uint32_t freq_hz) {
  if (freq_hz == 0 || freq_hz > 40000000) {
    Serial.println("Error: Frequency must be between 1 Hz and 40,000,000 Hz (40MHz)");
    return;
  }

  ledcDetach(TEST_OUT_PIN);
  stop_low_freq_timer();

  // Use esp_timer GPIO toggle for frequencies below 3Hz (1Hz, 2Hz)
  if (freq_hz < 3) {
    pinMode(TEST_OUT_PIN, OUTPUT);
    test_pin_state = false;
    digitalWrite(TEST_OUT_PIN, LOW);

    esp_timer_create_args_t timer_args = {
      .callback = &on_low_freq_timer,
      .arg = NULL,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "low_freq_gen"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &low_freq_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(low_freq_timer, 500000ULL / freq_hz));

    current_test_freq = freq_hz;
    Serial.printf(">> Test Signal Updated: %lu Hz (Mode: esp_timer)\n", current_test_freq);
    return;
  }

  // Use XTAL (40MHz) for 3Hz - 9Hz, and APB (80MHz) for 10Hz - 40MHz
  if (freq_hz < 10) {
    ledcSetClockSource(LEDC_USE_XTAL_CLK);
  } else {
    ledcSetClockSource(LEDC_USE_APB_CLK);
  }

  uint32_t base_clk = (freq_hz < 10) ? 40000000UL : 80000000UL;
  uint8_t res_bits = 1;  // 1-bit resolution allows up to 40MHz output from 80MHz APB clock

  if (freq_hz <= 10000000) {
    res_bits = 14;
    while (res_bits > 1) {
      uint64_t div = base_clk / ((uint64_t)freq_hz * (1ULL << res_bits));
      if (div >= 2 && div <= 1023) {
        break;
      }
      res_bits--;
    }
  }

  if (ledcAttach(TEST_OUT_PIN, freq_hz, res_bits)) {
    uint32_t duty = (res_bits == 1) ? 1 : ((1 << res_bits) / 2);
    ledcWrite(TEST_OUT_PIN, duty);
    current_test_freq = freq_hz;
    Serial.printf(">> Test Signal Updated: %lu Hz (Mode: LEDC %u-bit)\n", current_test_freq, res_bits);
  } else {
    Serial.println(">> Failed to update LEDC frequency!");
  }
}

// ============================================================================
// Serial Command Handler (Test Generator & NVS Calibration)
// ============================================================================
double parse_freq_string(String str) {
  str.trim();
  if (str.length() == 0) return -1.0;
  char last_char = tolower(str.charAt(str.length() - 1));
  double multiplier = 1.0;
  if (last_char == 'k') {
    multiplier = 1000.0;
    str.remove(str.length() - 1);
  } else if (last_char == 'm') {
    multiplier = 1000000.0;
    str.remove(str.length() - 1);
  }
  double val = str.toDouble();
  return (val > 0) ? (val * multiplier) : -1.0;
}
void handle_serial_command() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) return;
    String lower_input = input;
    lower_input.toLowerCase();
    // Calibration command: "cal <reference_freq>" or "cal reset"
    if (lower_input.startsWith("cal ")) {
      String arg = input.substring(4);
      arg.trim();
      if (arg.equalsIgnoreCase("reset")) {
        freq_cal_factor = 1.0;
        prefs.begin("freq_cnt", false);
        prefs.putDouble("cal_factor", freq_cal_factor);
        prefs.end();
        Serial.println(">> Calibration Reset: factor = 1.00000000 (0.00 ppm)");
        return;
      }
      double ref_freq = parse_freq_string(arg);
      if (ref_freq > 0 && last_raw_freq_hz > 0) {
        freq_cal_factor = ref_freq / last_raw_freq_hz;
        double ppm_offset = (freq_cal_factor - 1.0) * 1000000.0;
        prefs.begin("freq_cnt", false);
        prefs.putDouble("cal_factor", freq_cal_factor);
        prefs.end();
        Serial.printf(">> Calibrated to %.4f Hz | Factor: %.9f (%.2f ppm) [Saved to NVS]\n",
                      ref_freq, freq_cal_factor, ppm_offset);
      } else {
        Serial.println("Error: Measure a valid reference signal first, then type 'cal <ref_freq>' (e.g., 'cal 10m')");
      }
      return;
    }
    // Standard test signal frequency command
    double val = parse_freq_string(input);
    if (val > 0) {
      set_test_frequency((uint32_t)val);
    } else {
      Serial.println("Invalid input. Commands: '' (e.g., 20m, 500k) or 'cal <ref_freq>' (e.g., cal 10m)");
    }
  }
}
// ============================================================================
// Main Setup
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  init_lookup_tables();
  // Load saved calibration factor from NVS
  prefs.begin("freq_cnt", true);
  freq_cal_factor = prefs.getDouble("cal_factor", 1.0);
  prefs.end();
  dma_rx_buf = (uint8_t*)heap_caps_malloc(DMA_BUF_SIZE, MALLOC_CAP_DMA);
  if (!dma_rx_buf) {
    Serial.println("DMA memory allocation failed!");
    while (1) delay(100);
  }
  spi_bus_config_t buscfg = {
    .mosi_io_num = DUMMY_MOSI_PIN,
    .miso_io_num = INPUT_MISO_PIN,
    .sclk_io_num = DUMMY_SCLK_PIN,
    .quadwp_io_num = -1,
    .quadhd_io_num = -1,
    .max_transfer_sz = DMA_BUF_SIZE,
  };
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
  set_spi_sample_rate(0);  // Start with max sample rate range
  set_test_frequency(current_test_freq);
  Serial.println("=================================================================");
#ifdef USE_40MHZ_ANY_PIN
  Serial.printf(" ESP32-C3 Frequency Counter [40MHz GPIO-Matrix Mode] Ready\n");
#else
  Serial.printf(" ESP32-C3 Frequency Counter [80MHz IOMUX Mode] Ready\n");
#endif
  Serial.printf(" Input Pin: GPIO %d | Dummy SCLK: GPIO %d | Test Out: GPIO %d\n",
                INPUT_MISO_PIN, DUMMY_SCLK_PIN, TEST_OUT_PIN);
  Serial.printf(" Calibration Factor: %.9f (%.2f ppm)\n",
                freq_cal_factor, (freq_cal_factor - 1.0) * 1000000.0);
  Serial.println(" Commands: '' (e.g. 20m, 500k, 1) | 'cal ' | 'cal reset'");
  Serial.println("=================================================================");
}
// ============================================================================
// Main Measurement Loop
// ============================================================================
void loop() {
  handle_serial_command();
  uint32_t sample_rate = SAMPLE_RATES[current_range];
  uint64_t accum_cycles = 0;
  uint64_t accum_samples = 0;
  uint32_t valid_captures = 0;
  // Absolute timestamp (us) tracking variables for low-frequency range (200kHz)
  int64_t span_first_edge_us = -1;
  int64_t span_last_edge_us = -1;
  uint32_t span_total_edges = 0;
  uint8_t span_prev_bit = 0;
  bool span_initialized = false;
  spi_transaction_t trans = {};
  trans.length = DMA_BUF_SIZE * 8;
  trans.rxlength = DMA_BUF_SIZE * 8;
  trans.rx_buffer = dma_rx_buf;
  uint32_t start_us = micros();
  uint32_t target_us = (current_range == 2) ? LOW_FREQ_ACCUM_US : TARGET_ACCUM_US;
  // Frame duration in microseconds for 200kHz range (262,144 bits / 200kHz = 1,310,720 us)
  const int64_t frame_duration_us = ((int64_t)(DMA_BUF_SIZE * 8) * 1000000LL) / 200000LL;
  while ((micros() - start_us) < target_us) {
    if (Serial.available() > 0) return;
    if (spi_device_transmit(spi_handle, &trans) != ESP_OK) {
      break;
    }
    int64_t rx_end_us = esp_timer_get_time();
    // High-speed (80MHz) & Mid-speed (4MHz) ranges: IRAM + 8-bit LUT reciprocal accumulation
    if (current_range < 2) {
      uint32_t total_edges = 0;
      int32_t first_edge_bit = -1;
      int32_t last_edge_bit = -1;
      analyze_buffer_lut8_fast(dma_rx_buf, DMA_BUF_SIZE, &total_edges, &first_edge_bit, &last_edge_bit);
      if (total_edges >= 2 && first_edge_bit != -1 && last_edge_bit > first_edge_bit) {
        accum_cycles += (uint64_t)(total_edges - 1);
        accum_samples += (uint64_t)(last_edge_bit - first_edge_bit);
        valid_captures++;
      }
    }
    // Low-speed range (200kHz): Continuous edge tracking with absolute timestamp compensation
    else {
      int64_t frame_start_us = rx_end_us - frame_duration_us;
      for (size_t i = 0; i < DMA_BUF_SIZE; i++) {
        uint8_t b = dma_rx_buf[i];
        for (int bit = 7; bit >= 0; bit--) {
          uint8_t curr_bit = (b >> bit) & 1;
          if (!span_initialized) {
            span_prev_bit = curr_bit;
            span_initialized = true;
            continue;
          }
          if (span_prev_bit == 0 && curr_bit == 1) {
            int64_t bit_idx = (int64_t)(i * 8) + (7 - bit);
            int64_t edge_time_us = frame_start_us + (bit_idx * 5LL);  // 200kHz = 5us/bit
            if (span_first_edge_us == -1) {
              span_first_edge_us = edge_time_us;
            }
            span_last_edge_us = edge_time_us;
            span_total_edges++;
          }
          span_prev_bit = curr_bit;
        }
      }
    }
  }
  // ==========================================================================
  // Frequency Calculation, Calibration & Auto-Range Control
  // ==========================================================================
  double freq_hz = 0.0;
  double gate_time_sec = 0.0;
  uint64_t display_cycles = 0;
  bool has_valid_result = false;
  if (current_range < 2 && valid_captures > 0 && accum_samples > 0) {
    freq_hz = ((double)accum_cycles * (double)sample_rate) / (double)accum_samples;
    gate_time_sec = (double)accum_samples / (double)sample_rate;
    display_cycles = accum_cycles;
    has_valid_result = true;
  } else if (current_range == 2 && span_total_edges >= 2 && span_last_edge_us > span_first_edge_us) {
    uint64_t exact_cycles = (uint64_t)(span_total_edges - 1);
    int64_t exact_duration_us = span_last_edge_us - span_first_edge_us;
    freq_hz = ((double)exact_cycles * 1000000.0) / (double)exact_duration_us;
    gate_time_sec = (double)exact_duration_us / 1000000.0;
    display_cycles = exact_cycles;
    has_valid_result = true;
  }
  if (has_valid_result) {
    last_raw_freq_hz = freq_hz;  // Store uncalibrated frequency for 'cal' command
    freq_hz *= freq_cal_factor;  // Apply NVS crystal calibration factor
    if (freq_hz >= 1000000.0) {
      Serial.printf("[%s] Freq: %.7f MHz | Gate: %.3fs | Cycles: %llu\n", RANGE_NAMES[current_range], freq_hz / 1000000.0, gate_time_sec, display_cycles);
    } else if (freq_hz >= 1000.0) {
      Serial.printf("[%s] Freq: %.5f kHz | Gate: %.3fs | Cycles: %llu\n", RANGE_NAMES[current_range], freq_hz / 1000.0, gate_time_sec, display_cycles);
    } else {
      Serial.printf("[%s] Freq: %.4f Hz  | Gate: %.3fs | Cycles: %llu\n", RANGE_NAMES[current_range], freq_hz, gate_time_sec, display_cycles);
    }
    // Auto-range switching with hysteresis
    if (current_range == 0 && freq_hz < 8000.0) {
      set_spi_sample_rate(1);
    } else if (current_range == 1 && freq_hz < 400.0) {
      set_spi_sample_rate(2);
    } else if (current_range == 2 && freq_hz > 600.0) {
      set_spi_sample_rate(1);
    } else if (current_range == 1 && freq_hz > 12000.0) {
      set_spi_sample_rate(0);
    }
  } else {
    if (current_range < 2) {
      set_spi_sample_rate(current_range + 1);
    } else {
      Serial.println("[200kHz] No signal (or < 1 Hz)");
      set_spi_sample_rate(0);
    }
  }
}
