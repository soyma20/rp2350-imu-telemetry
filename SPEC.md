# SPEC.md — RP2350 IMU Telemetry & Artificial Horizon Node

> **Project:** `rp2350-imu-telemetry` (Module 4 Portfolio Capstone — `[SPEC + REVIEW]`)
> **Target MCU:** Raspberry Pi Pico 2 (**RP2350A**, Dual ARM Cortex-M33 @ 150 MHz, FPU, 520 KB SRAM, 4 MB Flash)
> **Firmware Stack:** Embedded C++17 (`-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit`) + Pico SDK + FreeRTOS (100% static allocation)
> **Sim & Hardware:** Wokwi Simulator (Pico 2 + MPU-6050 + SSD1306) & real Pico 2 breadboard + Pico #2 UART1 receiver

---

## 1. Hardware Pinout & Electrical Assumptions

> ⚠️ **3.3V Logic Only:** RP2350 GPIOs are **not 5V tolerant**. Power both I2C modules from `3V3(OUT)` (Pin 36) with common `GND`. Always unplug USB before modifying breadboard/SWD wiring.

| Signal | RP2350 GPIO | Physical Pin | Peripheral / Device | Electrical / Protocol Config |
|---|---|---|---|---|
| `I2C0_SDA` | `GP4` | Pin 6 | Shared bus: MPU-6050 (`0x68`, `AD0 → GND`) + SSD1306 (`0x3C`) | Open-drain, 400 kHz Fast Mode; external module pull-ups (`~4.7 kΩ` GY-521 ∥ `~4.7–10 kΩ` OLED ≈ `2.3–3.2 kΩ` to `3.3V`) + internal `gpio_pull_up` |
| `I2C0_SCL` | `GP5` | Pin 7 | Shared bus: MPU-6050 (`0x68`, `AD0 → GND`) + SSD1306 (`0x3C`) | Open-drain, 400 kHz Fast Mode; same pull-up network |
| `UART1_TX` | `GP8` | Pin 11 | Binary telemetry TX → Pico #2 RX (or Wokwi loopback to `GP9`) | Push-pull, `115200 8N1`, 3.3V |
| `UART1_RX` | `GP9` | Pin 12 | Telemetry RX / loopback | Input with **`gpio_pull_up(9)`** (UART idle = HIGH; prevents floating input noise) |
| `UART0_TX` | `GP0` | Pin 1 | `stdio` diagnostics (Wokwi Serial Monitor) | `115200 8N1` |
| `UART0_RX` | `GP1` | Pin 2 | `stdio` diagnostics (Wokwi Serial Monitor) | Input with **`gpio_pull_up(1)`** |
| `LED_STATUS` | `GP25` | Onboard | Heartbeat / fault blink pattern | Push-pull output |
| `3V3(OUT)` | — | Pin 36 | VCC for MPU-6050 & SSD1306 | `3.3V` regulated |
| `GND` | — | Pin 38 / 3 | Common ground | Shared across Pico 2, IMU, OLED, Pico #2, and MPU-6050 `AD0` |

### Coordinate Frame & MPU-6050 Configuration
- **Axes (MPU-6050 silkscreen, right-handed):** `+X` forward, `+Y` left/right per board silkscreen, `+Z` up (`+1g` when flat on desk).
- **Explicit MPU-6050 Init Registers:**
  - `PWR_MGMT_1 (0x6B) = 0x01` (wake from sleep, X-axis gyro PLL clock source)
  - `PWR_MGMT_2 (0x6C) = 0x00` (all 6 accel/gyro axes active)
  - `CONFIG (0x1A) = 0x03` (DLPF ~42 Hz hardware low-pass anti-aliasing filter for 100 Hz sampling)
  - `SMPLRT_DIV (0x19) = 0x09` (1 kHz / (1 + 9) = 100 Hz internal sample rate)
  - `GYRO_CONFIG (0x1B) = 0x00` (`±250 °/s`, `131.0f LSB/(°/s)`)
  - `ACCEL_CONFIG (0x1C) = 0x00` (`±2g`, `16384.0f LSB/g`)
  - Verify `WHO_AM_I (0x75) == 0x68` before entering `Ok`.
- **I2C Bus Recovery (`i2c_bus_recover(GP4, GP5)`):**
  - Runs at boot (before `i2c_init`) and under `i2c0_mutex` before `Fault` re-init attempts.
  - If `SDA == 0` (slave holding bus after mid-transaction reset): bit-bangs up to **9 SCL clock pulses** (~100 kHz, open-drain via `GPIO_OUT LOW` / `GPIO_IN+pullup`) until `SDA == 1`, generates a manual `STOP` condition, then re-initializes `i2c0`.

---

## 2. Public Types, Math & Binary Telemetry Protocol (Host-Testable Core)

All domain logic lives in `core/` (pure C++17, zero Pico SDK / FreeRTOS includes) and compiles cleanly with `-Wall -Wextra -Werror -Wshadow -Wconversion -fno-exceptions -fno-rtti` on both macOS/Linux host (CI) and ARM Cortex-M33.

### 2.1 Core Data Types (`core/include/imu_types.hpp`)

```cpp
namespace imu {

enum class SystemState : uint8_t {
    Init     = 0U,
    Ok       = 1U,
    Degraded = 2U,  // 1..4 consecutive I2C errors (< 50 ms): brief hold
    Fault    = 3U,  // >= 5 consecutive I2C errors (>= 50 ms) or stale data
};

struct RawImuSample {
    int16_t ax;  // Accelerometer raw counts (±2g, 16384 LSB/g)
    int16_t ay;
    int16_t az;
    int16_t gx;  // Gyroscope raw counts (±250 °/s, 131 LSB/(°/s))
    int16_t gy;
    int16_t gz;
};

struct AttitudeSample {
    float       pitch_deg;       // Nose up/down [-90, +90]
    float       roll_deg;        // Bank left/right [-180, +180]
    uint32_t    timestamp_ms;    // Monotonic ms (wrap-safe uint32_t math)
    uint32_t    seq;             // Monotonic sample counter
    uint16_t    imu_i2c_errors;  // Saturating total IMU I2C errors (single-writer: imu_task)
    SystemState state;           // Current FSM health state
};  // 20 bytes total (fits in existing alignment padding, zero race!)

}  // namespace imu
```

### 2.2 Complementary Filter (`core/include/complementary_filter.hpp`)
- Sample period: `dt = 0.01f` s (100 Hz); default `alpha = 0.98f`.
- **Step 1 — Convert `RawImuSample` to `float` FIRST** (`ax_g, ay_g, az_g` in `g`; `gx_dps, gy_dps, gz_dps` in `°/s`) before any squaring or math to prevent `int32_t` overflow UB on `-32768`.
- **Step 2 — Gyro Bias Subtraction:** supports configurable zero-rate bias (`set_gyro_bias(bx, by, bz)`); firmware runs a short ~50-sample (0.5 s) stationary calibration at boot to eliminate static horizon tilt from real MPU-6050 bias.
- **Step 3 — Magnitude Gating & Gimbal Lock Guard:**
  - Compute `mag_sq = ax_g*ax_g + ay_g*ay_g + az_g*az_g`.
  - Only trust accel correction if `mag_sq >= 0.25f && mag_sq <= 2.25f` (`|a| ∈ [0.5g, 1.5g]`) — rejects free-fall (`0,0,0`) and sharp linear shocks.
  - Pitch: `pitch_acc = atan2f(-ax_g, sqrtf(ay_g*ay_g + az_g*az_g)) * kRadToDeg`, clamped to `[-90.0f, +90.0f]`.
  - Roll gimbal-lock guard: only apply `roll_acc = atan2f(ay_g, az_g) * kRadToDeg` when `ay_g*ay_g + az_g*az_g >= 0.01f` (avoids chaotic `atan2f` noise near `pitch = ±90°`).
- **Step 4 — Shortest-Arc `±180°` Wrap-Around for `roll`:**
  ```cpp
  const float roll_pred = wrap_deg_180(roll_ + gx_dps * dt);
  const float roll_err  = wrap_deg_180(roll_acc - roll_pred);
  roll_ = wrap_deg_180(roll_pred + (1.0f - alpha_) * roll_err);
  ```
- **Step 5 — Seeding & Reset:** First valid sample seeds `pitch`/`roll` directly from accel (when accel magnitude is valid). Calling `filter.reset()` on `Fault → Ok` transition re-seeds immediately instead of slowly converging over ~2.5 s.

### 2.3 Health FSM (`core/include/health_fsm.hpp`)
- `Init → Ok`: on first valid IMU init + read.
- `Ok → Degraded`: on 1st consecutive IMU I2C error (holds last valid attitude for brief EMI glitches).
- `Degraded → Ok`: immediately on next successful I2C read **after verifying `PWR_MGMT_1.SLEEP == 0`** (resets consecutive error counter).
- `Degraded → Fault`: on `kFaultThreshold` (**5** consecutive IMU I2C errors = 50 ms at 100 Hz) **or** if `PWR_MGMT_1.SLEEP == 1` (brownout reset); records `last_retry_ms = now_ms` immediately.
- `Ok → Fault` (brownout / stuck-zero guard): if an all-zero raw sample (`ax..gz == 0`) triggers `PWR_MGMT_1.SLEEP == 1` or persists for **25** consecutive reads (250 ms at 100 Hz), escalates to `Fault` (`on_sensor_reset`) so `imu_task` re-initializes I2C0 and MPU-6050.
- `Fault → Ok`: attempts I2C bus recovery + `mpu6050_init()` every **500 ms** using wrap-safe check `(uint32_t)(now_ms - last_retry_ms) >= 500U` (with explicit `has_attempted_init` for `t < 500 ms` boot edge). On recovery, resets `ComplementaryFilter` and transitions to `Ok`.
- **Safety Invariant:** `imu_task` updates `last_valid_ms` **only** on valid, awake MPU-6050 reads and publishes `timestamp_ms = last_valid_ms`. In `Fault` (or if `oled_task`, `telem_task`, or `diag_task` observes stale data `(uint32_t)(now_ms - sample.timestamp_ms) > 100U`), stale angles are **never** presented as valid (`OLED` renders `"IMU FAULT"`, UART frame sets `fault_flag = 1`, `diag_task` reports `[FAULT]`).

### 2.4 Artificial Horizon Renderer (`core/include/horizon_renderer.hpp`)
- Pure 1-bit monochrome framebuffer (`128 × 64` = `1024` bytes, stored in `static` `.bss`, never on task stack).
- In `Ok` / `Degraded`: draws rotated horizon line centered at `(64, 32)` with vertical pitch offset and roll rotation + fixed center aircraft reticle.
- In `Fault` / `Init` — or if `pitch_deg`/`roll_deg` is non-finite (`NaN`/`±Inf`, guarded via `std::isfinite`) — clears horizon line and renders explicit `"IMU FAULT"` / `"INIT"` visual banner.

### 2.5 Binary UART Telemetry Frame (`core/include/telemetry_protocol.hpp`)
Fixed-size little-endian frame (**20 bytes**, framed + CRC-16/CCITT-FALSE):

| Offset | Size | Field | Description |
|---|---|---|---|
| `0` | 2 B | `sync` | `0xAA, 0x55` frame start markers |
| `2` | 1 B | `version` | Protocol version (`0x01`) |
| `3` | 1 B | `flags` | `bits[1:0] = SystemState`, `bit[2] = fault_flag` (`1` if `Fault`), `bits[7:3] = 0` |
| `4` | 4 B | `seq` | `uint32_t` little-endian sequence number |
| `8` | 4 B | `timestamp_ms` | `uint32_t` little-endian uptime ms |
| `12` | 2 B | `pitch_cdeg` | `int16_t` little-endian centi-degrees (`[-9000, +9000]`) |
| `14` | 2 B | `roll_cdeg` | `int16_t` little-endian centi-degrees (`[-18000, +18000]`) |
| `16` | 2 B | `imu_i2c_errors` | `uint16_t` little-endian saturating IMU I2C error counter |
| `18` | 2 B | `crc16` | `uint16_t` little-endian CRC-16/CCITT-FALSE (`poly=0x1021, init=0xFFFF`, vector `"123456789" → 0x29B1`) over bytes `[0..17]` |

- **Safe float → `int16_t` conversion:** `encode_frame` checks `std::isfinite()`, clamps `pitch` to `[-90, +90]` and `roll` to `[-180, +180]`, and rounds via `std::lround` (prevents C++ UB).
- **Sliding-Resync `FrameDecoder`:** On bad `version` or `CRC-16` mismatch, the decoder **shifts its internal 20-byte window and scans from index `1`** for the next `0xAA 0x55` (never drops a real header that started inside a false `0xAA 0x55` payload match).
- **Pico #2 Receiver Target:** Separate `rx_receiver` firmware target sharing `core/telemetry_protocol.hpp` + IRQ-driven `StaticByteRing` (with IRQ-guarded `drops_snapshot()` and `GP1`/`GP9` pull-ups) and a **200 ms `LINK_LOST` fail-safe** (turns LED OFF and logs `[RX] LINK_LOST ...` instead of frozen angles). Also testable on single Pico 2 / Wokwi via `GP8 ↔ GP9` loopback.

---

## 3. FreeRTOS Task Topology, Synchronization & Timing Budgets

### Mandatory `FreeRTOSConfig.h` Requirements
- `configSUPPORT_STATIC_ALLOCATION = 1`, `configSUPPORT_DYNAMIC_ALLOCATION = 0`
- **`configENABLE_FPU = 1`** (critical on Cortex-M33 so tasks do not clobber each other's FPU registers `S0–S31`!)
- `configUSE_MUTEXES = 1`, `configNUMBER_OF_CORES = 1`, `configTICK_RATE_HZ = 1000`
- `INCLUDE_xTaskDelayUntil = 1`, `configCHECK_FOR_STACK_OVERFLOW = 2`
- ISR/critical-section-safe `configASSERT(x)`: calls `portDISABLE_INTERRUPTS()` and halts in `for (;;) {}` (zero `printf`).

### Task Table (Strict Rate-Monotonic Priorities)

| Task | Period / Rate | Priority | Stack (Words / Bytes) | Timing API | Responsibilities |
|---|---|---|---|---|---|
| `imu_task` | `10 ms` (**100 Hz**) | `4` (highest) | `512` words (`2048 B`) | `xTaskDelayUntil` | Locks `i2c0_mutex` (`7 ms` timeout), reads MPU-6050 (`8000 µs` I2C timeout `kMpuTimeoutUs`), runs 50-sample (~0.5 s) boot stationary gyro bias calibration in `Init`, then `ComplementaryFilter` + `HealthFsm`, updates `last_valid_ms` only on valid awake reads, and publishes `AttitudeSample` via `xQueueOverwrite`. On `xTaskDelayUntil == pdFALSE`, resyncs `last_wake` and increments `deadline_misses`. |
| `telem_task` | `20 ms` (**50 Hz**) | `3` | `512` words (`2048 B`) | `xTaskDelayUntil` | Peeks `g_attitude_mailbox` (`xQueuePeek`), checks staleness (`> 100 ms → Fault`), encodes 20 B CRC-16 frame, sends via `UART1` (`3000 µs` TX timeout wrapper — never `uart_write_blocking`). |
| `oled_task` | `50 ms` (**20 Hz**) | `2` | `768` words (`3072 B`) | `xTaskDelayUntil` | Peeks `g_attitude_mailbox`, checks staleness (`> 100 ms → Fault`), renders `128×64` horizon into **static `.bss` framebuffer outside mutex**, diffs each page against `g_oled_prev_raw` (dirty-page diffing), and flushes changed pages **strictly per-page** (`for page = 0..7`: lock mutex `15 ms`, send 3 B page cmd + 4× 32 B chunks using `33 B` static `g_oled_page_buf` with `10000 µs` per-byte timeout `kOledCharTimeoutUs`, unlock; recover bus & `break` on error). |
| `diag_task` | `1000 ms` (**1 Hz**) | `1` (lowest) | `512` words (`2048 B`) | `xTaskDelayUntil` | Toggles LED, checks staleness (`> 100 ms → Fault`), prints **integer-only** health line over `stdio` (`%s%d.%02d` from centi-degrees — `PICO_PRINTF_SUPPORT_FLOAT=0`, **zero `%f`** to avoid `newlib` `_malloc_r` and stack bloat!), including FSM state, `imu_i2c_errors`, `g_imu_resets`, `g_oled_i2c_errors`, `g_imu_mutex_timeouts`/`g_oled_mutex_timeouts`, `deadline_misses`, and stack high-water marks. |

### I2C0 Bus Contention Math (400 kHz Fast Mode)
- MPU-6050 14-byte burst read: `~0.45–0.50 ms` (`4.5%` bus load at 100 Hz; timeout `kMpuTimeoutUs = 8000 µs`).
- SSD1306 **single page** (3 B cmd + 4× 32 B data chunks with `kOledCharTimeoutUs = 10000 µs` per-byte timeout): `~3.2–3.4 ms` (full 8-page frame = `~26 ms`; stationary frame = `0 ms` with dirty-page diffing).
- **Why per-page locking is mandatory:** holding `i2c0_mutex` for all 8 pages (`~26 ms`) would starve `imu_task` (`10 ms` period) on every OLED frame. With per-page lock/unlock + Priority Inheritance + 32 B chunks, `imu_task` preempts between pages with max wait `~3.4 ms` (< `7 ms` mutex timeout, < `10 ms` period).
- **Separate single-writer counters (zero races):**
  - `AttitudeSample::imu_i2c_errors` — single-writer `imu_task`.
  - `std::atomic<uint16_t> g_imu_resets` — single-writer `imu_task`, read by `diag_task`.
  - `std::atomic<uint16_t> g_oled_i2c_errors` — single-writer `oled_task`, read by `diag_task`.
  - `std::atomic<uint16_t> g_imu_mutex_timeouts` — single-writer `imu_task`, read by `diag_task`.
  - `std::atomic<uint16_t> g_oled_mutex_timeouts` — single-writer `oled_task`, read by `diag_task`.

### Mailbox Startup Invariant
- `main()` seeds `g_attitude_mailbox` with a default `SystemState::Init` sample **before** `vTaskStartScheduler()`, guaranteeing `xQueuePeek` never fails on startup.

---

## 4. Memory Bounds & Failure Modes

- **Dynamic Heap:** `0 bytes` allocated at runtime (`malloc`/`new` forbidden; `configSUPPORT_DYNAMIC_ALLOCATION = 0`; `PICO_PRINTF_SUPPORT_FLOAT=0`, zero `%f` in `printf`).
- **Static RAM Budget:** ~18 KB total `.bss` (< 3.6% of 520 KB SRAM):
  - 4 task stacks (`9.2 KB`) + Idle/Timer stacks (`~2 KB`) + static `.bss` OLED framebuffer (`1024 B`) + dirty-page shadow buffer (`1024 B`) + static 32 B chunk TX buffer (`33 B`) + Mailbox (`20 B`) + Pico SDK / USB stdio buffers.
- **Failure Modes:**
  - MPU-6050 missing/disconnected → `Ok → Degraded` (1..4 errs) → `Fault` (≥5 errs) → I2C 9-clock recovery + re-init every 500 ms → `filter.reset()` + `Ok` on reconnect.
  - `imu_task` stalled or I2C mutex starved (>100 ms since `last_valid_ms`) → `oled_task`, `telem_task`, and `diag_task` independently force `Fault` indication.
  - SSD1306 disconnected → `oled_task` breaks out of page loop immediately, recovers I2C0 bus, counts `g_oled_i2c_errors`, backs off 1000 ms after 3 consecutive errors without disturbing `imu_task`/`telem_task`.
  - Stack overflow → `vApplicationStackOverflowHook` disables IRQs and blinks LED via direct GPIO (no `printf`).

---

## 5. Verification Plan

1. **Host Unit Tests (Strict C++17 + `-O2 -fsanitize=address,undefined` via `make test` & GitHub Actions CI — 11 test cases):**
   - `test_core_step1.cpp` (6 cases): static tilt seeding, gyro integration & bias subtraction, `±180°` roll wrap-around, `int16_t` extreme/shock/free-fall magnitude gating, HealthFsm transitions & `uint32_t` rollover, brownout `PWR_MGMT_1.SLEEP` & 25-sample stuck-zero recovery.
   - `test_core_step2.cpp` (5 cases): CRC-16 vector (`"123456789" → 0x29B1`), encode/decode round-trip & clamping, **`0xAA 0x55` inside payload sliding-resync**, horizon renderer (`0°` level, `+30°` roll, `Fault` banner), and `NaN`/`±Inf` UB guard rendering `"IMU FAULT"`.
2. **Wokwi Simulator Verification:**
   - Pico 2 + MPU-6050 + SSD1306 OLED on `GP4`/`GP5`; interactively tilt MPU-6050 sliders and verify live artificial horizon + 1 Hz integer-only `diag_task` logs with healthy stack high-water marks.
3. **Real Hardware Verification (home bench):**
   - Flash Pico #1 (TX/Horizon) and Pico #2 (`rx_receiver`), test physical tilt, live I2C disconnect/reconnect fault recovery, 50-sample boot calibration, Pico #2 200 ms `LINK_LOST` fail-safe, and real 400 kHz bus load without mutex timeouts.
