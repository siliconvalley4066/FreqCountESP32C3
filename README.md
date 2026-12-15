# FreqCountESP32C3
Reciprocal Frequency Counter for ESP32-C3

# ESP32-C3 High-Precision Frequency Counter (1Hz – 32MHz Practical / 40MHz Nyquist)

A standalone, zero-external-IC **1Hz to 32MHz practical (40MHz theoretical Nyquist limit) frequency counter** built on the **ESP32-C3** (RISC-V).

Unlike the classic ESP32 or ESP32-S3, the **ESP32-C3 lacks a dedicated Hardware Pulse Counter (PCNT)** peripheral. To overcome this limitation without external prescalers or logic ICs, this project repurposes the **SPI Master peripheral as a 1-bit high-speed logic analyzer** using **80MHz DMA continuous sampling**, combined with a **1-second accumulating reciprocal algorithm** to achieve up to **8 digits of resolution**.

---

## Key Features

- **Wide Measurement Range (1Hz – 32MHz Practical / 40MHz Nyquist):** Automatically switches between three sampling ranges (`80MHz`, `4MHz`, and `200kHz`) with hysteresis to maintain optimal gate time and resolution across the entire spectrum.
- **80MHz DMA Continuous Capture:** Uses IOMUX-routed SPI pins (`GPIO 2` / `GPIO 6`) to stream 32KB (262,144 bits) per frame at 12.5ns intervals without CPU interrupt overhead.
- **Reciprocal 1-Second Accumulation:** Eliminates ±1 count windowing errors by measuring the exact sample span between the first and last rising edges in each DMA frame, accumulating over ~1 second (~43.2 million samples at 80MHz).
- **RISC-V Optimized Fast Parsing:** Uses 32-bit word loads with loop unrolling and an IRAM-resident 8-bit Lookup Table (`IRAM_ATTR`, 768 bytes SRAM) to maximize effective gate time (~0.54s/sec).
- **Dead-Time-Free Low-Frequency Mode:** In the `200kHz` range (1Hz – 600Hz), uses `esp_timer_get_time()` absolute timestamps to completely eliminate inter-frame CPU processing dead-time.
- **Built-in Test Signal Generator (1Hz – 40MHz):** Outputs a reference square wave on `GPIO 3` (using `esp_timer` below 3Hz and hardware `LEDC` from 3Hz to 40MHz) for instant self-testing with a single jumper wire.
- **NVS Crystal Calibration:** Supports one-command ppm offset calibration (`cal <ref_freq>`) saved permanently to Non-Volatile Storage (NVS).

---

## How It Works

1. **1-Bit DMA Stream Capture:** The SPI bus continuously samples the input pin (`MISO`) into a 32KB DMA buffer (`262,144 bits`).
2. **Reciprocal Span Extraction:** An IRAM-resident analyzer scans the buffer to count total rising edges (`0 -> 1`) and locates the exact bit indices of the **first** ($B_{\text{first}}$) and **last** ($B_{\text{last}}$) rising edges. Partial periods at both ends of the buffer are discarded.
3. **Multi-Frame Accumulation:** Valid cycle counts ($\Delta C = N_{\text{edges}} - 1$) and sample spans ($\Delta S = B_{\text{last}} - B_{\text{first}}$) are accumulated for ~1 second. Any CPU analysis time between DMA transfers is excluded from $\Delta S$, preventing dead-time bias:

$$f = \frac{\sum \Delta C \times f_{\text{sample}}}{\sum \Delta S}$$

---

## Resolution & Accuracy Specifications

| Input Frequency | Auto Range (Sample Interval) | Effective Gate Time | Theoretical Quantization Resolution | Typical Serial Output |
| :--- | :--- | :--- | :--- | :--- |
| **32 MHz** *(Practical Max)* | `80MHz` (12.5 ns) | ~0.54 s | ±0.023 ppm (±0.74 Hz) | `32.0000000 MHz` |
| **20 MHz** | `80MHz` (12.5 ns) | ~0.54 s | ±0.023 ppm (±0.46 Hz) | `20.0000000 MHz` |
| **10 MHz** | `80MHz` (12.5 ns) | ~0.54 s | ±0.023 ppm (±0.23 Hz) | `10.0000000 MHz` |
| **1 MHz** | `80MHz` (12.5 ns) | ~0.54 s | ±0.023 ppm (±0.023 Hz) | `1.0000000 MHz` |
| **100 kHz** | `80MHz` (12.5 ns) | ~0.54 s | ±0.023 ppm (±0.0023 Hz) | `100.00000 kHz` |
| **1 kHz** | `4MHz` (250 ns) | ~0.90 s | ±0.28 ppm (±0.00028 Hz) | `1.00000 kHz` |
| **50 Hz / 60 Hz** | `200kHz` (5 µs) | ~2.50 s | ±2.0 ppm (±0.0001 Hz) | `50.0000 Hz` |
| **1 Hz** | `200kHz` (5 µs) | ~2.00 s | ±2.5 ppm (±0.0000025 Hz) | `1.0000 Hz` |

> **Note on Upper Limit & Absolute Accuracy:**
> - **Upper Frequency Limit:** With an 80MHz sample rate, the theoretical Nyquist limit is **40MHz**. Accounting for duty-cycle variations and pin capacitance, the **practical upper limit for reliable measurement is ~32MHz** (requires a clean 3.3V square wave with a ~50% duty cycle).
> - **Absolute Accuracy:** When measuring external oscillators, absolute accuracy is governed by the onboard 40MHz crystal tolerance (typically ±10–20 ppm), which can be calibrated out using the `cal` command.

---

## Hardware Wiring

### Default Mode: 80MHz IOMUX Mode (Recommended for up to 32MHz)
To achieve 80MHz SPI sampling on the ESP32-C3, signals must bypass the GPIO Matrix and use dedicated IOMUX pins:

| ESP32-C3 Pin | Function | Notes |
| :--- | :--- | :--- |
| **`GPIO 2`** | **Signal Input (`FSPIQ` / MISO)** | Connect **3.3V logic square wave** only (1Hz – 32MHz). |
| **`GPIO 6`** | **Dummy Clock (`FSPICLK` / SCLK)** | Outputs 80MHz sampling clock. **Leave unconnected (open).** |
| **`GPIO 3`** | **Test Signal Out (1Hz – 40MHz)** | Jumper directly to `GPIO 2` for self-testing. |
| **`GPIO 8` / `GPIO 9`** | **I2C OLED (`SDA` / `SCL`)** | *(Optional for `OledCounter`)* Connect 3.3V SSD1306 128×64 display. |
| **`GPIO 10`** | **Mode Push Button** | *(Optional for `OledCounter`)* Connect tactile switch to `GND` (uses internal pull-up). |
| **`GND`** | **Common Ground** | Connect to the ground of the signal source. |

### Alternative Mode: 40MHz Any-Pin Mode (Runtime Argument)
If `GPIO 2` or `GPIO 6` are unavailable on your board, pass `false` as the third argument (`use80MHz`) to `begin()` along with any free GPIO pins:

```cpp
// Use GPIO 4 (Input) and GPIO 5 (Dummy SCLK) in 40MHz GPIO-Matrix mode
freqCounter.begin(4, 5, false);
```

This routes SPI through the GPIO Matrix on arbitrary pins with a 40MHz sampling rate (**~16MHz practical / 20MHz theoretical Nyquist limit**).

---

## Getting Started & Serial Commands

1. **Environment:** Install **Arduino IDE** with **ESP32 Board Manager v3.x** (ESP-IDF v5 based).
2. **Upload:** Flash the sketch to your ESP32-C3 board.
3. **Self-Test:** Connect `GPIO 3` to `GPIO 2` with a short jumper wire and open the Serial Monitor at **`115200 baud`** (Newline / NL).
4. **Commands:**
   - **Set Test Frequency (`1Hz` – `40MHz`):** Type a number with optional `k` or `m` suffix and press Enter:
     - `32m` → 32,000,000 Hz (32 MHz)
     - `20m` → 20,000,000 Hz (20 MHz)
     - `12.345m` → 12,345,000 Hz (12.345 MHz)
     - `500k` → 500,000 Hz (500 kHz)
     - `1250` → 1,250 Hz
     - `1` → 1 Hz
   - **Calibrate Against a Reference Signal:** Feed a known reference frequency (e.g., a 10MHz GPSDO) into `GPIO 2`, wait for the reading to stabilize, and send:
     - `cal 10m` → Calculates the exact ppm correction factor and saves it permanently to NVS flash.
   - **Reset Calibration:**
     - `cal reset` → Resets the calibration factor back to `1.00000000` (0.00 ppm).

---

## Included Examples

This library comes with three ready-to-use example sketches under the `examples/` directory:

1. **`examples/BasicCounter/BasicCounter.ino`**
   - **Minimal Frequency Counter:** Demonstrates the core `ESP32C3FreqCounter` class without the test signal generator or external display.
   - Outputs calibrated frequency, effective gate time, and cycle count to the Serial Monitor (`115200 baud`).
   - Supports basic serial calibration commands (`cal <ref_freq>` and `cal reset`).

     <img width="640" height="400" alt="ESP32C3FreqBasic" src="image/ESP32C3FreqBasic.png">

2. **`examples/SelfTestCounter/SelfTestCounter.ino`**
   - **All-in-One Counter & Signal Generator:** Combines `ESP32C3FreqCounter` with `ESP32C3TestGen` (`GPIO 3` test output).
   - Allows instant self-testing by jumpering `GPIO 3` directly to `GPIO 2`.
   - Supports real-time test frequency control (`1Hz` – `40MHz`, e.g., `32m`, `500k`, `1`), output stop (`stop`), and NVS ppm calibration via Serial commands.

     <img width="640" height="400" alt="ESP32C3FreqBasic" src="image/ESP32C3FreqTest.png">

3. **`examples/OledCounter/OledCounter.ino`**
   - **Standalone Portable Meter with OLED & Mode Button:** Adds a 128×64 I2C OLED display (`SSD1306` on `SDA: GPIO 8`, `SCL: GPIO 9`) and a tactile push button (`GPIO 10` to `GND`) while retaining full Serial command support.
   - Pressing the button cycles through three display modes in real time:
     - **`[FREQ]`:** Large frequency readout (`MHz` / `kHz` / `Hz`), active range, ppm calibration offset, gate time, and total cycles.
     - **`[PERIOD]`:** Signal period readout (`ns` / `µs` / `ms` / `s`) with frequency in the footer.
     - **`[DUTY]`:** Estimated duty cycle (`%`) with a visual bar graph and active sampling rate.
   - *Requires `Adafruit SSD1306` and `Adafruit GFX Library`.*

     <img width="640" height="400" alt="ESP32C3FreqBasic" src="image/ESP32C3FreqOled.png">

---

## Safety & Input Conditioning Notice

- The ESP32-C3 GPIO pins are **3.3V tolerant only**. Applying 5V logic or negative voltages directly will damage the chip.
- For 5V digital signals, use a resistive voltage divider (e.g., 1.8kΩ + 3.3kΩ) or a 3.3V level shifter.
- For sine waves or slow-edge analog signals, condition the input through a **Schmitt Trigger buffer** (such as `74HC14` or `74LVC1G14` powered at 3.3V) before feeding it into `GPIO 2`.

---

## License

This project is open-source and available under the GPL-3.0 license.
