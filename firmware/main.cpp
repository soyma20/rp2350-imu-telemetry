#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#include "complementary_filter.hpp"
#include "health_fsm.hpp"
#include "horizon_renderer.hpp"
#include "i2c_bus.hpp"
#include "imu_types.hpp"
#include "mpu6050.hpp"
#include "ssd1306.hpp"
#include "telemetry_protocol.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

// --- Pinout & Timing Constants (per SPEC.md) ---
constexpr uint     kTelemTxPin        = 8U;       // GP8 (Pin 11) UART1 TX
constexpr uint     kTelemRxPin        = 9U;       // GP9 (Pin 12) UART1 RX (pull-up)
constexpr uint     kStdioRxPin        = 1U;       // GP1 (Pin 2)  UART0 RX (pull-up)
constexpr uint32_t kTelemBaud         = 115200U;
constexpr uint32_t kUartTxTimeoutUs   = 3000U;

constexpr uint32_t kImuPeriodMs       = 10U;      // 100 Hz
constexpr uint32_t kTelemPeriodMs     = 20U;      // 50 Hz
constexpr uint32_t kOledPeriodMs      = 50U;      // 20 Hz
constexpr uint32_t kDiagPeriodMs      = 1000U;    // 1 Hz
constexpr uint32_t kOledRetryBackoffMs = 1000U;
constexpr uint8_t  kGyroCalibSamples   = 50U;      // ~0.5 s stationary calibration at 100 Hz

constexpr TickType_t kImuMutexTimeout  = pdMS_TO_TICKS(7U);
constexpr TickType_t kOledMutexTimeout = pdMS_TO_TICKS(15U);

// Rate-Monotonic Priorities (higher rate = higher priority)
constexpr UBaseType_t kImuPrio   = 4U;
constexpr UBaseType_t kTelemPrio = 3U;
constexpr UBaseType_t kOledPrio  = 2U;
constexpr UBaseType_t kDiagPrio  = 1U;

// Static Task Stacks
constexpr uint32_t kImuStackWords   = 512U;
constexpr uint32_t kTelemStackWords = 512U;
constexpr uint32_t kOledStackWords  = 768U;
constexpr uint32_t kDiagStackWords  = 512U;

StackType_t  g_imu_stack[kImuStackWords];
StaticTask_t g_imu_tcb;
TaskHandle_t g_imu_handle = nullptr;

StackType_t  g_telem_stack[kTelemStackWords];
StaticTask_t g_telem_tcb;
TaskHandle_t g_telem_handle = nullptr;

StackType_t  g_oled_stack[kOledStackWords];
StaticTask_t g_oled_tcb;
TaskHandle_t g_oled_handle = nullptr;

StackType_t  g_diag_stack[kDiagStackWords];
StaticTask_t g_diag_tcb;
TaskHandle_t g_diag_handle = nullptr;

// Static I2C0 Mutex
StaticSemaphore_t g_i2c_mutex_buf;
SemaphoreHandle_t g_i2c_mutex = nullptr;

// Static 1-Slot Mailbox for Latest AttitudeSample
StaticQueue_t g_mailbox_struct;
uint8_t       g_mailbox_storage[sizeof(imu::AttitudeSample)];
QueueHandle_t g_attitude_mailbox = nullptr;

// Static OLED & Filter state in .bss (NEVER on task stack or cached in FPU regs across yields)
imu::ComplementaryFilter              g_imu_filter;
imu::HorizonFramebuffer               g_oled_fb;
std::array<uint8_t, imu::kOledFbSize> g_oled_prev_raw{};
uint8_t                               g_oled_page_buf[fw::kSsd1306ChunkBufSize];

// Race-free atomic diagnostic counters (strict single-writer each)
std::atomic<uint16_t> g_imu_resets{0U};
std::atomic<uint16_t> g_oled_i2c_errors{0U};
std::atomic<uint16_t> g_imu_mutex_timeouts{0U};   // Single-writer: imu_task
std::atomic<uint16_t> g_oled_mutex_timeouts{0U};  // Single-writer: oled_task
std::atomic<uint16_t> g_imu_deadline_misses{0U};
std::atomic<uint32_t> g_telem_frames_sent{0U};

inline void sat_inc(std::atomic<uint16_t> &counter) noexcept {
    const uint16_t cur = counter.load(std::memory_order_relaxed);
    if (cur < UINT16_MAX) {
        counter.store(static_cast<uint16_t>(cur + 1U), std::memory_order_relaxed);
    }
}

inline void single_writer_inc(std::atomic<uint32_t> &counter) noexcept {
    // Single-writer atomic load+store avoids LDREX/STREX (which hangs Wokwi RP2350 emulator)
    const uint32_t cur = counter.load(std::memory_order_relaxed);
    counter.store(cur + 1U, std::memory_order_relaxed);
}

inline uint32_t now_ms() noexcept {
    return to_ms_since_boot(get_absolute_time());
}

#ifdef WOKWI_SIM
// Wokwi RP2350 emulator workaround: Cortex-M33 extended FPU exception unstacking
// (EXC_RETURN = 0xFFFFFFED) corrupts PC on PendSV task switch. Disable automatic
// FPU state preservation (FPCCR.ASPEN/LSPEN = 0) and guard short FPU math blocks
// with vTaskSuspendAll() so tasks never preempt each other mid-FPU computation.
// Real Pico 2 hardware builds (imu_telemetry.uf2) do NOT define WOKWI_SIM and use
// full hardware FPU context switching (configENABLE_FPU = 1).
inline void wokwi_disable_fpu_auto_stacking() noexcept {
    *reinterpret_cast<volatile uint32_t *>(0xE000EF34UL) = 0U;  // FPCCR: ASPEN=0, LSPEN=0
    uint32_t ctrl = 0U;
    __asm volatile("mrs %0, control" : "=r"(ctrl));
    ctrl &= ~(1UL << 2U);  // Clear CONTROL.FPCA
    __asm volatile("msr control, %0\nisb" : : "r"(ctrl));
}

class WokwiFpuGuard {
public:
    WokwiFpuGuard() noexcept { vTaskSuspendAll(); }
    ~WokwiFpuGuard() noexcept { (void)xTaskResumeAll(); }
    WokwiFpuGuard(const WokwiFpuGuard &)            = delete;
    WokwiFpuGuard &operator=(const WokwiFpuGuard &) = delete;
};
#else
inline void wokwi_disable_fpu_auto_stacking() noexcept {}

class WokwiFpuGuard {
public:
    WokwiFpuGuard() noexcept {}
    ~WokwiFpuGuard() noexcept {}
};
#endif

bool uart_write_timeout(uart_inst_t *uart, const uint8_t *data, size_t len, uint32_t timeout_us) noexcept {
    const uint32_t start_us = time_us_32();
    for (size_t i = 0U; i < len; ++i) {
        while (!uart_is_writable(uart)) {
            if (static_cast<uint32_t>(time_us_32() - start_us) >= timeout_us) {
                return false;
            }
        }
        uart_putc_raw(uart, static_cast<char>(data[i]));
    }
    return true;
}

const char *state_name(imu::SystemState s) noexcept {
    switch (s) {
        case imu::SystemState::Init:     return "INIT";
        case imu::SystemState::Ok:       return "OK";
        case imu::SystemState::Degraded: return "DEG";
        case imu::SystemState::Fault:    return "FAULT";
    }
    return "?";
}

// Isolated noinline FPU helpers: ensures task main loops keep ZERO live FPU registers
// across FreeRTOS blocking/yield calls (critical for WOKWI_SIM where FPCCR=0).
[[gnu::noinline]] void imu_apply_gyro_bias(int32_t sum_gx,
                                           int32_t sum_gy,
                                           int32_t sum_gz,
                                           uint8_t count) noexcept {
    WokwiFpuGuard fpu_guard;
    const float denom = static_cast<float>(count) * imu::kGyroLsbPerDps;
    g_imu_filter.set_gyro_bias(
        static_cast<float>(sum_gx) / denom,
        static_cast<float>(sum_gy) / denom,
        static_cast<float>(sum_gz) / denom);
}

[[gnu::noinline]] void imu_filter_step(const imu::RawImuSample &raw,
                                       bool reset_first,
                                       imu::AttitudeSample &out) noexcept {
    WokwiFpuGuard fpu_guard;
    if (reset_first) {
        g_imu_filter.reset();
    }
    g_imu_filter.update(raw);
    out.pitch_deg = g_imu_filter.pitch_deg();
    out.roll_deg  = g_imu_filter.roll_deg();
}

[[gnu::noinline]] void telem_encode_step(const imu::AttitudeSample &sample,
                                         std::array<uint8_t, imu::kFrameSize> &wire) noexcept {
    WokwiFpuGuard fpu_guard;
    imu::encode_frame(sample, wire);
}

[[gnu::noinline]] void oled_render_step(const imu::AttitudeSample &sample) noexcept {
    WokwiFpuGuard fpu_guard;
    imu::render_horizon(g_oled_fb, sample);
}

[[gnu::noinline]] void diag_convert_step(const imu::AttitudeSample &sample,
                                         int16_t &pitch_cdeg,
                                         int16_t &roll_cdeg) noexcept {
    WokwiFpuGuard fpu_guard;
    pitch_cdeg = imu::float_deg_to_cdeg(sample.pitch_deg, -9000, 9000);
    roll_cdeg  = imu::float_deg_to_cdeg(sample.roll_deg, -18000, 18000);
}

// ============================================================================
// Task 1: imu_task (100 Hz, Prio 4) — MPU-6050 + ComplementaryFilter + FSM
// ============================================================================
void imu_task(void *) {
    wokwi_disable_fpu_auto_stacking();
    imu::HealthFsm      fsm;
    uint32_t            seq           = 0U;
    uint32_t            last_valid_ms = now_ms();
    bool                gyro_calibrated = false;
    uint8_t             calib_count     = 0U;
    int32_t             calib_gx_sum    = 0;
    int32_t             calib_gy_sum    = 0;
    int32_t             calib_gz_sum    = 0;
    imu::AttitudeSample latest{};
    latest.state        = imu::SystemState::Init;
    latest.timestamp_ms = last_valid_ms;

    auto process_valid_read = [&](const imu::RawImuSample &raw, bool all_zero, uint32_t t_ms) noexcept {
        const bool reset_filter = fsm.on_read_ok(all_zero, t_ms);
        if (fsm.state() == imu::SystemState::Ok) {
            last_valid_ms = t_ms;
            if (!gyro_calibrated) {
                if (!all_zero) {
                    calib_gx_sum += static_cast<int32_t>(raw.gx);
                    calib_gy_sum += static_cast<int32_t>(raw.gy);
                    calib_gz_sum += static_cast<int32_t>(raw.gz);
                    ++calib_count;
                    if (calib_count >= kGyroCalibSamples) {
                        imu_apply_gyro_bias(calib_gx_sum, calib_gy_sum, calib_gz_sum, calib_count);
                        gyro_calibrated = true;
                        imu_filter_step(raw, true, latest);
                    }
                }
            } else {
                imu_filter_step(raw, reset_filter, latest);
            }
        }
    };

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        const uint32_t t_ms = now_ms();

        if (fsm.should_attempt_recovery(t_ms)) {
            fw::I2cLockGuard lock(g_i2c_mutex, kImuMutexTimeout);
            if (lock.is_locked()) {
                fsm.mark_recovery_attempt(t_ms);
                if (fsm.state() == imu::SystemState::Fault) {
                    fw::i2c_bus_init(i2c0);
                }
                if (fw::mpu6050_init(i2c0)) {
                    imu::RawImuSample raw{};
                    if (fw::mpu6050_read_raw(i2c0, raw)) {
                        const bool all_zero = imu::is_raw_sample_all_zero(raw);
                        process_valid_read(raw, all_zero, t_ms);
                    } else {
                        fsm.on_read_error(t_ms);
                    }
                } else {
                    fsm.on_read_error(t_ms);
                }
            } else {
                sat_inc(g_imu_mutex_timeouts);
            }
        } else if ((fsm.state() == imu::SystemState::Ok) ||
                   (fsm.state() == imu::SystemState::Degraded)) {
            fw::I2cLockGuard lock(g_i2c_mutex, kImuMutexTimeout);
            if (lock.is_locked()) {
                imu::RawImuSample raw{};
                if (fw::mpu6050_read_raw(i2c0, raw)) {
                    const bool all_zero         = imu::is_raw_sample_all_zero(raw);
                    const bool need_awake_check = (fsm.state() == imu::SystemState::Degraded) || all_zero;
                    bool       sensor_ok        = true;

                    if (need_awake_check) {
                        const fw::MpuAwakeStatus awake = fw::mpu6050_check_awake(i2c0);
                        if (awake == fw::MpuAwakeStatus::I2cError) {
                            fsm.on_read_error(t_ms);
                            sensor_ok = false;
                        } else if (awake == fw::MpuAwakeStatus::Asleep) {
                            fsm.on_sensor_reset(t_ms);
                            sensor_ok = false;
                        }
                    }

                    if (sensor_ok) {
                        process_valid_read(raw, all_zero, t_ms);
                    }
                } else {
                    fsm.on_read_error(t_ms);
                }
            } else {
                // Bus contention is tracked separately; do NOT fault MPU-6050 for OLED stall,
                // and do NOT refresh last_valid_ms so >100 ms starvation still triggers staleness Fault.
                sat_inc(g_imu_mutex_timeouts);
            }
        }

        if (!gyro_calibrated && (fsm.state() == imu::SystemState::Fault)) {
            calib_count  = 0U;
            calib_gx_sum = 0;
            calib_gy_sum = 0;
            calib_gz_sum = 0;
        }

        g_imu_resets.store(fsm.sensor_resets(), std::memory_order_relaxed);
        ++seq;
        latest.timestamp_ms   = last_valid_ms;
        latest.seq            = seq;
        latest.imu_i2c_errors = fsm.total_errors();
        latest.state          = (!gyro_calibrated && (fsm.state() == imu::SystemState::Ok))
                                    ? imu::SystemState::Init
                                    : fsm.state();

        xQueueOverwrite(g_attitude_mailbox, &latest);

        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kImuPeriodMs)) == pdFALSE) {
            sat_inc(g_imu_deadline_misses);
            last_wake = xTaskGetTickCount();
        }
    }
}

// ============================================================================
// Task 2: telem_task (50 Hz, Prio 3) — 20-byte CRC-16 frame over UART1
// ============================================================================
void telem_task(void *) {
    std::array<uint8_t, imu::kFrameSize> wire{};
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        imu::AttitudeSample sample{};
        if (xQueuePeek(g_attitude_mailbox, &sample, 0U) == pdTRUE) {
            if (imu::is_sample_stale(now_ms(), sample.timestamp_ms)) {
                sample.state = imu::SystemState::Fault;
            }
            telem_encode_step(sample, wire);
            if (uart_write_timeout(uart1, wire.data(), wire.size(), kUartTxTimeoutUs)) {
                single_writer_inc(g_telem_frames_sent);
            }
        }

        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTelemPeriodMs)) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }
    }
}

// ============================================================================
// Task 3: oled_task (20 Hz, Prio 2) — Horizon render + per-page I2C flush
// ============================================================================
void oled_task(void *) {
    bool     oled_ready        = false;
    uint32_t last_oled_init    = 0U;
    bool     attempted_init    = false;
    uint8_t  valid_pages_mask  = 0U;  // Bitmask of pages synced to SSD1306 RAM (dirty-page diffing)
    uint8_t  oled_consec_errs  = 0U;

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        const uint32_t t_ms = now_ms();

        if (!oled_ready) {
            const bool due = !attempted_init ||
                             (static_cast<uint32_t>(t_ms - last_oled_init) >= kOledRetryBackoffMs);
            if (due) {
                attempted_init = true;
                last_oled_init = t_ms;
                fw::I2cLockGuard lock(g_i2c_mutex, kOledMutexTimeout);
                if (lock.is_locked()) {
                    oled_ready = fw::ssd1306_init(i2c0);
                    if (oled_ready) {
                        valid_pages_mask = 0U;  // Force clean full-screen refresh after init
                        oled_consec_errs = 0U;
                    } else {
                        sat_inc(g_oled_i2c_errors);
                    }
                } else {
                    sat_inc(g_oled_mutex_timeouts);
                }
            }
        }

        if (oled_ready) {
            imu::AttitudeSample sample{};
            if (xQueuePeek(g_attitude_mailbox, &sample, 0U) == pdTRUE) {
                if (imu::is_sample_stale(t_ms, sample.timestamp_ms)) {
                    sample.state = imu::SystemState::Fault;
                }

                // Pure CPU render into static .bss framebuffer OUTSIDE I2C mutex!
                oled_render_step(sample);

                // Flush ONLY changed pages with strict per-page lock/unlock (~3.2 ms/page):
                // cuts stationary I2C0 load to 0% and eliminates mid-frame tearing on tilt.
                for (size_t page = 0U; page < imu::kOledPages; ++page) {
                    const uint8_t  page_bit = static_cast<uint8_t>(1U << page);
                    const uint8_t *cur_ptr  = g_oled_fb.page_ptr(page);
                    uint8_t       *prev_ptr = &g_oled_prev_raw[page * static_cast<size_t>(imu::kOledWidth)];

                    if (((valid_pages_mask & page_bit) != 0U) &&
                        (std::memcmp(cur_ptr, prev_ptr, static_cast<size_t>(imu::kOledWidth)) == 0)) {
                        continue;
                    }

                    fw::I2cLockGuard lock(g_i2c_mutex, kOledMutexTimeout);
                    if (!lock.is_locked()) {
                        sat_inc(g_oled_mutex_timeouts);
                        break;
                    }
                    if (!fw::ssd1306_flush_page(i2c0, g_oled_fb, page, g_oled_page_buf)) {
                        sat_inc(g_oled_i2c_errors);
                        // Ensure I2C STOP/recovery before releasing mutex so SSD1306 never stays
                        // in open DATA mode and renders subsequent MPU-6050 bytes (0x3B) as pixels.
                        fw::i2c_bus_init(i2c0);
                        valid_pages_mask &= static_cast<uint8_t>(~page_bit);
                        if (oled_consec_errs < 255U) {
                            ++oled_consec_errs;
                        }
                        if (oled_consec_errs >= 3U) {
                            oled_ready       = false;
                            valid_pages_mask = 0U;
                            last_oled_init   = t_ms;
                        }
                        break;
                    }
                    std::memcpy(prev_ptr, cur_ptr, static_cast<size_t>(imu::kOledWidth));
                    valid_pages_mask |= page_bit;
                    oled_consec_errs = 0U;
                }
            }
        }

        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kOledPeriodMs)) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }
    }
}

// ============================================================================
// Task 4: diag_task (1 Hz, Prio 1) — Integer-only stdio telemetry (ZERO %f!)
// ============================================================================
void diag_task(void *) {
    bool led_on = false;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        led_on = !led_on;
        gpio_put(PICO_DEFAULT_LED_PIN, led_on);

        imu::AttitudeSample s{};
        if (xQueuePeek(g_attitude_mailbox, &s, 0U) == pdTRUE) {
            if (imu::is_sample_stale(now_ms(), s.timestamp_ms)) {
                s.state = imu::SystemState::Fault;
            }

            int16_t p_cdeg = 0;
            int16_t r_cdeg = 0;
            diag_convert_step(s, p_cdeg, r_cdeg);

            const char *p_sign = (p_cdeg < 0) ? "-" : "+";
            const char *r_sign = (r_cdeg < 0) ? "-" : "+";
            const int   p_abs  = (p_cdeg < 0) ? -static_cast<int>(p_cdeg) : static_cast<int>(p_cdeg);
            const int   r_abs  = (r_cdeg < 0) ? -static_cast<int>(r_cdeg) : static_cast<int>(r_cdeg);

            const unsigned long hw_imu   = static_cast<unsigned long>(uxTaskGetStackHighWaterMark(g_imu_handle));
            const unsigned long hw_telem = static_cast<unsigned long>(uxTaskGetStackHighWaterMark(g_telem_handle));
            const unsigned long hw_oled  = static_cast<unsigned long>(uxTaskGetStackHighWaterMark(g_oled_handle));
            const unsigned long hw_diag  = static_cast<unsigned long>(uxTaskGetStackHighWaterMark(g_diag_handle));

            std::printf(
                "[%s] P=%s%d.%02d R=%s%d.%02d | seq=%lu tx=%lu | err(imu=%u rst=%u oled=%u mtx=%u/%u miss=%u) | stk(w):%lu/%lu/%lu/%lu\n",
                state_name(s.state),
                p_sign, p_abs / 100, p_abs % 100,
                r_sign, r_abs / 100, r_abs % 100,
                static_cast<unsigned long>(s.seq),
                static_cast<unsigned long>(g_telem_frames_sent.load(std::memory_order_relaxed)),
                static_cast<unsigned>(s.imu_i2c_errors),
                static_cast<unsigned>(g_imu_resets.load(std::memory_order_relaxed)),
                static_cast<unsigned>(g_oled_i2c_errors.load(std::memory_order_relaxed)),
                static_cast<unsigned>(g_imu_mutex_timeouts.load(std::memory_order_relaxed)),
                static_cast<unsigned>(g_oled_mutex_timeouts.load(std::memory_order_relaxed)),
                static_cast<unsigned>(g_imu_deadline_misses.load(std::memory_order_relaxed)),
                hw_imu, hw_telem, hw_oled, hw_diag);
        }

        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kDiagPeriodMs)) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }
    }
}

}  // namespace

// ============================================================================
// FreeRTOS Static Allocation & Stack Overflow Hooks
// ============================================================================
extern "C" {

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb_buf,
                                   StackType_t **stack_buf,
                                   configSTACK_DEPTH_TYPE *stack_size) {
    static StaticTask_t idle_tcb;
    static StackType_t  idle_stack[configMINIMAL_STACK_SIZE];
    *tcb_buf    = &idle_tcb;
    *stack_buf  = idle_stack;
    *stack_size = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **tcb_buf,
                                    StackType_t **stack_buf,
                                    configSTACK_DEPTH_TYPE *stack_size) {
    static StaticTask_t timer_tcb;
    static StackType_t  timer_stack[configTIMER_TASK_STACK_DEPTH];
    *tcb_buf    = &timer_tcb;
    *stack_buf  = timer_stack;
    *stack_size = configTIMER_TASK_STACK_DEPTH;
}

void vApplicationStackOverflowHook(TaskHandle_t, char *) {
    // Safe halt: disable IRQs and fast-blink LED via direct GPIO (ZERO printf!)
    save_and_disable_interrupts();
    for (;;) {
        gpio_put(PICO_DEFAULT_LED_PIN, true);
        busy_wait_us_32(80000U);
        gpio_put(PICO_DEFAULT_LED_PIN, false);
        busy_wait_us_32(80000U);
    }
}

}  // extern "C"

int main() {
    stdio_init_all();
    gpio_pull_up(kStdioRxPin);  // Prevent floating UART0 RX

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, false);

    // Initialize shared I2C0 (includes 9-clock recovery)
    fw::i2c_bus_init(i2c0);

    // Initialize UART1 for 50 Hz binary telemetry
    uart_init(uart1, kTelemBaud);
    gpio_set_function(kTelemTxPin, GPIO_FUNC_UART);
    gpio_set_function(kTelemRxPin, GPIO_FUNC_UART);
    gpio_pull_up(kTelemRxPin);  // UART idle = HIGH, prevent floating input
    uart_set_format(uart1, 8U, 1U, UART_PARITY_NONE);

    // Create static RTOS sync primitives
    g_i2c_mutex = xSemaphoreCreateMutexStatic(&g_i2c_mutex_buf);
    configASSERT(g_i2c_mutex != nullptr);

    g_attitude_mailbox = xQueueCreateStatic(
        1U, sizeof(imu::AttitudeSample), g_mailbox_storage, &g_mailbox_struct);
    configASSERT(g_attitude_mailbox != nullptr);

    // Seed mailbox before scheduler starts so xQueuePeek never fails
    imu::AttitudeSample init_sample{};
    init_sample.state        = imu::SystemState::Init;
    init_sample.timestamp_ms = now_ms();
    xQueueOverwrite(g_attitude_mailbox, &init_sample);

    // Create 4 static FreeRTOS tasks (strict Rate-Monotonic priorities)
    g_imu_handle = xTaskCreateStatic(
        imu_task, "imu", kImuStackWords, nullptr, kImuPrio, g_imu_stack, &g_imu_tcb);
    g_telem_handle = xTaskCreateStatic(
        telem_task, "telem", kTelemStackWords, nullptr, kTelemPrio, g_telem_stack, &g_telem_tcb);
    g_oled_handle = xTaskCreateStatic(
        oled_task, "oled", kOledStackWords, nullptr, kOledPrio, g_oled_stack, &g_oled_tcb);
    g_diag_handle = xTaskCreateStatic(
        diag_task, "diag", kDiagStackWords, nullptr, kDiagPrio, g_diag_stack, &g_diag_tcb);

    configASSERT(g_imu_handle != nullptr);
    configASSERT(g_telem_handle != nullptr);
    configASSERT(g_oled_handle != nullptr);
    configASSERT(g_diag_handle != nullptr);

    std::printf("=== RP2350 IMU Telemetry & Horizon Node (FreeRTOS Static) ===\n");
    vTaskStartScheduler();

    for (;;) {}
}
