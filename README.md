# RP2350 IMU Telemetry & Artificial Horizon Node

Deterministic, zero-heap **Embedded C++17 + FreeRTOS** firmware for the **Raspberry Pi Pico 2 (RP2350A, ARM Cortex-M33 @ 150 MHz)** that fuses 6-DOF MPU-6050 accelerometer/gyroscope readings at **100 Hz**, renders a live **20 Hz** artificial horizon on an SSD1306 128×64 OLED, streams **50 Hz** CRC-16 binary telemetry over UART1 to a second Pico 2 receiver node, and enforces fail-safe FSM fault recovery.

- **Pure C++17 Host-Testable Core (`core/`):** zero Pico SDK / FreeRTOS dependencies; builds with `-std=c++17 -Wall -Wextra -Werror -Wshadow -Wconversion -fno-exceptions -fno-rtti` and runs **11 unit tests** under both standard strict flags and `-O2 -fsanitize=address,undefined` on GitHub Actions CI.
- **Zero Dynamic Heap (`0 B`):** `configSUPPORT_DYNAMIC_ALLOCATION = 0`, 100% static FreeRTOS tasks/queues/mutexes, static `.bss` OLED framebuffer (`1024 B`) + dirty-page shadow (`1024 B`) + `33 B` chunk TX buffer, `PICO_PRINTF_SUPPORT_FLOAT=0` integer-only `printf` (zero `%f` / `_malloc_r`), and ISR-safe `configASSERT`.
- **Real-Time Concurrency & Fail-Safes:** strict Rate-Monotonic priorities (`4/3/2/1`), per-page I2C0 mutex locking (~3.2 ms max bus hold via 4× 32 B chunks) with Priority Inheritance, 1-slot Mailbox (`xQueueOverwrite` / `xQueuePeek`), single-writer atomic error counters (`mtx=imu/oled`), `last_valid_ms` staleness checks (`> 100 ms → Fault`) across all consumers, 50-sample boot gyro bias calibration, and 9-clock I2C bus recovery.
- **Dual Target Support:** real RP2350 hardware target (`imu_telemetry.uf2` with full Cortex-M33 `configENABLE_FPU = 1`), Pico #2 UART1 receiver (`rx_receiver.uf2` with 200 ms `LINK_LOST` fail-safe), and Wokwi Simulator target (`imu_telemetry_wokwi.uf2`).

---

## Architecture

```mermaid
flowchart LR
    MPU["MPU-6050 (0x68)\nI2C0 400 kHz"] -->|"100 Hz burst read\n(I2C0 Mutex)"| IMU["imu_task (Prio 4)\nComplementaryFilter + HealthFsm"]
    IMU -->|"xQueueOverwrite\nAttitudeSample (20 B)"| MB["g_attitude_mailbox\n(1-slot Static Queue)"]
    MB -->|"xQueuePeek (50 Hz)"| TELEM["telem_task (Prio 3)\nCRC-16 Binary Encoder"]
    MB -->|"xQueuePeek (20 Hz)"| OLED_T["oled_task (Prio 2)\nHorizonFramebuffer (.bss)"]
    MB -->|"xQueuePeek (1 Hz)"| DIAG["diag_task (Prio 1)\nInteger-Only Stdio + LED"]
    TELEM -->|"UART1 GP8 (115200 8N1)\n20 B CRC-16 Frame"| RX["Pico #2: rx_receiver\nUART1 IRQ RingBuf + FrameDecoder"]
    OLED_T -->|"Per-page flush (~3.2 ms)\n(I2C0 Mutex)"| OLED["SSD1306 128x64 (0x3C)\nI2C0 400 kHz"]
```

### FreeRTOS Task Topology & Footprint

| Task | Rate / Period | Priority | Stack | Timing API | Role |
|---|---|---|---|---|---|
| `imu_task` | `100 Hz` (`10 ms`) | `4` (highest) | `512` words (`2048 B`) | `xTaskDelayUntil` | Runs 50-sample (~0.5 s) boot gyro calibration, reads MPU-6050 (14 B burst, `8000 µs` timeout), runs `ComplementaryFilter` + `HealthFsm`, updates `last_valid_ms` only on valid awake reads |
| `telem_task` | `50 Hz` (`20 ms`) | `3` | `512` words (`2048 B`) | `xTaskDelayUntil` | Checks staleness (`> 100 ms → Fault`), encodes 20 B CRC-16 frame, transmits on `UART1` with 3 ms timeout |
| `oled_task` | `20 Hz` (`50 ms`) | `2` | `768` words (`3072 B`) | `xTaskDelayUntil` | Renders 128×64 horizon outside mutex (`NaN`/`±Inf` guarded), diffs dirty pages, flushes SSD1306 strictly per-page in 4× 32 B chunks (`33 B` buffer, `10000 µs` per-char timeout) |
| `diag_task` | `1 Hz` (`1000 ms`) | `1` (lowest) | `512` words (`2048 B`) | `xTaskDelayUntil` | Toggles GP25 LED, checks staleness (`> 100 ms → Fault`), prints integer-only telemetry (`PICO_PRINTF_SUPPORT_FLOAT=0`), split `mtx=imu/oled` counters, and stack high-water marks |

**Measured RP2350 Binary Footprint (`arm-none-eabi-size`, Release `-O3`):**

| Target | Flash (`.text`) | Static RAM (`.bss`) | Notes |
|---|---|---|---|
| `imu_telemetry.elf` | `54.2 KiB` (`55,528 B`) | `18.9 KiB` (`19,380 B`, `3.6%` of 520 KiB SRAM) | Real Pico 2 hardware (`configENABLE_FPU = 1`, `.data = 0`) |
| `imu_telemetry_wokwi.elf` | `54.3 KiB` (`55,620 B`) | `18.9 KiB` (`19,380 B`) | Wokwi RP2350 simulator build (`WOKWI_SIM=1`, `.data = 0`) |
| `rx_receiver.elf` | `31.1 KiB` (`31,852 B`) | `2.9 KiB` (`2,924 B`) | Pico #2 UART1 CRC-16 telemetry receiver (`.data = 0`) |

---

## Hardware Wiring (3.3V Logic Only)

> **Safety Notice:** RP2350 GPIOs are **NOT 5V tolerant**. Always power MPU-6050 and SSD1306 from **`3V3(OUT)` (Pin 36)** with a common `GND`, and unplug USB before changing breadboard wiring.

| Signal | RP2350 GPIO | Physical Pin | Destination | Notes |
|---|---|---|---|---|
| `I2C0_SDA` | `GP4` | Pin 6 | MPU-6050 `SDA` + SSD1306 `SDA` | Shared bus, 400 kHz, pull-up to 3.3V |
| `I2C0_SCL` | `GP5` | Pin 7 | MPU-6050 `SCL` + SSD1306 `SCL` | Shared bus, 400 kHz, pull-up to 3.3V |
| `UART1_TX` | `GP8` | Pin 11 | Pico #2 `GP9` (Pin 12) | 50 Hz binary CRC-16 telemetry (`115200 8N1`) |
| `UART1_RX` | `GP9` | Pin 12 | Pico #2 `GP8` (or loopback) | Internal `gpio_pull_up` enabled |
| `UART0_TX/RX` | `GP0` / `GP1` | Pin 1 / Pin 2 | USB/UART Serial Diagnostics | `115200 8N1` (`GP1` pull-up enabled) |
| `LED_STATUS` | `GP25` | Onboard | Status heartbeat | 1 Hz toggle (fast blink on stack overflow) |
| `3V3(OUT)` / `GND` | — | Pin 36 / Pin 38 | Module `VCC` / `GND` + `AD0 → GND` | MPU-6050 address `0x68`, OLED `0x3C` |

---

## Binary Telemetry Protocol (`20 bytes`, Little-Endian)

| Offset | Size | Field | Description |
|---|---|---|---|
| `0` | 2 B | `sync` | `0xAA, 0x55` |
| `2` | 1 B | `version` | `0x01` |
| `3` | 1 B | `flags` | `bits[1:0] = SystemState`, `bit[2] = fault_flag` |
| `4` | 4 B | `seq` | Monotonic sample sequence (`uint32_t` LE) |
| `8` | 4 B | `timestamp_ms` | Uptime ms (`uint32_t` LE) |
| `12` | 2 B | `pitch_cdeg` | Pitch in centi-degrees (`int16_t` LE, `[-9000, +9000]`) |
| `14` | 2 B | `roll_cdeg` | Roll in centi-degrees (`int16_t` LE, `[-18000, +18000]`) |
| `16` | 2 B | `imu_i2c_errors` | Saturating IMU I2C error count (`uint16_t` LE) |
| `18` | 2 B | `crc16` | CRC-16/CCITT-FALSE (`poly=0x1021, init=0xFFFF`) over bytes `[0..17]` |

`FrameDecoder` implements sliding-window resynchronization: if `0xAA 0x55` appears inside a payload and causes a CRC mismatch, the decoder rescans from byte index `1` rather than flushing the buffer.

---

## Repository Layout

```text
rp2350-imu-telemetry/
├── SPEC.md                        # Hardware pinout, math, RTOS timing & failure-mode spec
├── NOTES.md                       # Engineering notes & emulator/audit takeaways
├── Makefile                       # Host C++17 strict build & unit tests
├── CMakeLists.txt                 # RP2350 Pico SDK + FreeRTOS build (3 firmware targets)
├── diagram.json & wokwi.toml      # Wokwi RP2350 + MPU-6050 + SSD1306 simulation setup
├── .github/workflows/ci.yml       # GitHub Actions CI for host unit tests
├── core/include/                  # Pure C++17 hardware-independent domain logic
│   ├── imu_types.hpp
│   ├── complementary_filter.hpp
│   ├── health_fsm.hpp
│   ├── telemetry_protocol.hpp
│   └── horizon_renderer.hpp
├── tests/                         # Native host unit test suites (11 test cases + ASan/UBSan)
│   ├── test_core_step1.cpp
│   └── test_core_step2.cpp
└── firmware/                      # RP2350 FreeRTOS firmware & drivers
    ├── FreeRTOSConfig.h
    ├── i2c_bus.hpp                # RAII mutex guard + 9-clock I2C bus recovery
    ├── mpu6050.hpp
    ├── ssd1306.hpp
    ├── main.cpp                   # 4-task FreeRTOS node (Pico #1 / Wokwi)
    └── rx_receiver.cpp            # UART1 IRQ ring-buffer receiver + LINK_LOST fail-safe (Pico #2)
```

---

## Real-Hardware Bench Validation

Validated end-to-end on physical hardware: **2× Raspberry Pi Pico 2 H (RP2350A) + GY-521 (MPU-6050) + SSD1306 128×64 I2C OLED** on a shared 400 kHz `I2C0` bus (`GP4`/`GP5`) with `UART1` (`GP8 ↔ GP9`) telemetry between boards.

- **Sustained Zero-Error Bench Run (424+ s continuous capture on physical Pico 2 H):**
  ```text
  [OK] P=-21.03 R=+172.67 | seq=42404 tx=21202 | err(imu=0 rst=0 oled=0 mtx=0/0 miss=0) | stk(w):435/471/685/369
  ```
  *(Original bench capture printed unified `mtx=0`; current firmware splits `mtx` into strict single-writer `imu/oled` counters `mtx=0/0`.)*
- **Key Bench-Hardened Features:**
  - **Dirty-Page OLED Diffing + 32 B I2C Chunks:** compares each 128 B page against `g_oled_prev_raw` and flushes only changed pages in 4× 32 B I2C transfers (`33 B` static chunk buffer, `10000 µs` per-char timeout), dropping stationary OLED I2C traffic to **0%** and eliminating mid-frame tearing on fast tilts.
  - **MPU-6050 Brownout / `PWR_MGMT_1.SLEEP` Auto-Recovery:** detects transient power dips that silently reset MPU-6050 back into sleep mode (`0x40`) or stuck all-zero output (25 consecutive reads), escalates to `Fault`, runs 9-clock `I2C0` recovery + full register re-init every 500 ms, and re-seeds the complementary filter on recovery.
  - **50-Sample Boot Gyro Bias Calibration:** accumulates the first 50 valid stationary reads (~0.5 s at 100 Hz) while holding `SystemState::Init` (`"INIT"` banner on OLED), applies the measured `°/s` zero-rate offset to `ComplementaryFilter`, and transitions cleanly to `Ok` with a dead-level horizon.

---

## Build, Test & Run

### 1. Run Host Unit Tests (Strict C++17 + `-O2` ASan/UBSan — No Hardware Needed)
```bash
make test
```
*(Runs both `make test-std` and `make test-san`; override compiler with `make CXX=g++ test`.)*

### 2. Build RP2350 Firmware (Requires Pico SDK + FreeRTOS-Kernel + ARM GCC)
```bash
cmake -S . -B build -G Ninja \
  -DPICO_SDK_PATH=/path/to/pico-sdk \
  -DFREERTOS_KERNEL_PATH=/path/to/FreeRTOS-Kernel
cmake --build build -j$(nproc)
```
Outputs in `build/`:
- `imu_telemetry.uf2` — flash to **Pico #1** (real hardware, full Cortex-M33 FPU context switching, `PICO_PRINTF_SUPPORT_FLOAT=0`).
- `rx_receiver.uf2` — flash to **Pico #2** (connect Pico #1 `GP8` → Pico #2 `GP9` and common `GND`).
- `imu_telemetry_wokwi.uf2` — pre-configured in `wokwi.toml` for Wokwi Simulator.

### 3. Verify Pico #2 UART1 Receiver (`rx_receiver.uf2`) & `LINK_LOST` Fail-Safe
1. Hold `BOOTSEL` on **Pico #2**, plug USB, and copy `build/rx_receiver.uf2` onto the `RP2350` drive.
2. Unplug USB, wire **Pico #1 `GP8` (Pin 11) → Pico #2 `GP9` (Pin 12)** and **common `GND` (Pin 38 ↔ Pin 38)**, then power both boards.
3. Open Pico #2 USB serial (`115200 8N1`): onboard LED stays **ON** during valid non-fault frames and logs every 500 ms:
   ```text
   [RX] ok=1250 crc_err=0 drops=0 | seq=2500 fault=0 P=+0.12 R=-0.34
   ```
4. Unplug the `GP8 → GP9` jumper wire: within **200 ms**, Pico #2 turns the onboard LED **OFF** and switches to fail-safe output instead of displaying frozen angles:
   ```text
   [RX] LINK_LOST ok=1250 crc_err=0 drops=0
   ```

### 4. Run in Wokwi Simulator
Open this folder in VS Code with the **Wokwi Simulator** extension (or run `wokwi-cli .`), click on the **MPU-6050** module, and drag the acceleration/gyroscope sliders to watch the artificial horizon rotate live on the SSD1306 OLED alongside 1 Hz diagnostics:
```text
[OK] P=+17.58 R=-180.00 | seq=15003 tx=7502 | err(imu=0 rst=0 oled=0 mtx=0/0 miss=0) | stk(w):435/471/685/369
```
