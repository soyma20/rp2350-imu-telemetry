#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include <cstdint>

namespace fw {

constexpr uint     kI2cSdaPin        = 4U;      // GP4 (Pin 6)
constexpr uint     kI2cSclPin        = 5U;      // GP5 (Pin 7)
constexpr uint32_t kI2cBaudHz        = 400000U; // 400 kHz Fast Mode

constexpr uint     kMpuTimeoutUs      = 8000U;  // 14 B burst (~0.5 ms on HW, preemption-safe in Wokwi)
constexpr uint     kOledCharTimeoutUs = 10000U; // Per-byte I2C timeout (prevents mid-frame tear on preemption)

// RAII FreeRTOS mutex lock guard (non-copyable)
class I2cLockGuard {
public:
    I2cLockGuard(SemaphoreHandle_t mutex, TickType_t timeout_ticks) noexcept
        : mutex_(mutex),
          locked_((mutex != nullptr) && (xSemaphoreTake(mutex, timeout_ticks) == pdTRUE)) {}

    ~I2cLockGuard() noexcept {
        if (locked_) {
            xSemaphoreGive(mutex_);
        }
    }

    I2cLockGuard(const I2cLockGuard &)            = delete;
    I2cLockGuard &operator=(const I2cLockGuard &) = delete;

    [[nodiscard]] bool is_locked() const noexcept { return locked_; }

private:
    SemaphoreHandle_t mutex_;
    bool              locked_;
};

// 9-clock SCL bus recovery if a slave is holding SDA LOW after an MCU reset.
inline void i2c_bus_recover(uint sda_pin, uint scl_pin) noexcept {
    gpio_init(sda_pin);
    gpio_init(scl_pin);
    gpio_set_dir(sda_pin, GPIO_IN);
    gpio_pull_up(sda_pin);
    gpio_set_dir(scl_pin, GPIO_IN);
    gpio_pull_up(scl_pin);
    busy_wait_us_32(10U);

    if (!gpio_get(sda_pin)) {
        for (int pulse = 0; pulse < 9; ++pulse) {
            if (gpio_get(sda_pin)) {
                break;
            }
            // Pull SCL LOW (open-drain style)
            gpio_put(scl_pin, false);
            gpio_set_dir(scl_pin, GPIO_OUT);
            busy_wait_us_32(5U);
            // Release SCL HIGH
            gpio_set_dir(scl_pin, GPIO_IN);
            busy_wait_us_32(5U);
        }
        // Manual STOP condition: SDA LOW -> SCL HIGH -> SDA HIGH
        gpio_put(sda_pin, false);
        gpio_set_dir(sda_pin, GPIO_OUT);
        busy_wait_us_32(5U);
        gpio_set_dir(scl_pin, GPIO_IN);
        busy_wait_us_32(5U);
        gpio_set_dir(sda_pin, GPIO_IN);
        busy_wait_us_32(10U);
    }
}

inline void i2c_bus_init(i2c_inst_t *i2c) noexcept {
    i2c_bus_recover(kI2cSdaPin, kI2cSclPin);
    i2c_init(i2c, kI2cBaudHz);
    gpio_set_function(kI2cSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kI2cSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kI2cSdaPin);
    gpio_pull_up(kI2cSclPin);
}

}  // namespace fw
