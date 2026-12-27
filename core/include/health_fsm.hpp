#pragma once

#include "imu_types.hpp"

#include <cstdint>

namespace imu {

class HealthFsm {
public:
    static constexpr uint8_t  kDefaultFaultThreshold     = 5U;     // 50 ms at 100 Hz
    static constexpr uint32_t kDefaultRetryPeriodMs      = 500U;   // 0.5 s recovery cadence
    static constexpr uint8_t  kDefaultStuckZeroThreshold = 25U;    // 250 ms at 100 Hz

    explicit constexpr HealthFsm(uint8_t fault_threshold = kDefaultFaultThreshold,
                                 uint32_t retry_period_ms = kDefaultRetryPeriodMs,
                                 uint8_t stuck_zero_threshold = kDefaultStuckZeroThreshold) noexcept
        : fault_threshold_(fault_threshold == 0U ? 1U : fault_threshold),
          retry_period_ms_(retry_period_ms),
          stuck_zero_threshold_(stuck_zero_threshold),
          state_(SystemState::Init),
          consecutive_errors_(0U),
          consecutive_zero_samples_(0U),
          total_errors_(0U),
          sensor_resets_(0U),
          last_retry_ms_(0U),
          has_attempted_init_(false) {}

    // Call when a valid IMU read succeeds.
    // Returns true if transitioning from Init/Fault into Ok (caller should reset filter).
    // If sample_all_zero persists for stuck_zero_threshold_ reads, escalates to Fault via on_sensor_reset().
    bool on_read_ok(bool sample_all_zero = false, uint32_t now_ms = 0U) noexcept {
        if (sample_all_zero) {
            if ((stuck_zero_threshold_ > 0U) && (consecutive_zero_samples_ < UINT8_MAX)) {
                ++consecutive_zero_samples_;
            }
            if ((stuck_zero_threshold_ > 0U) && (consecutive_zero_samples_ >= stuck_zero_threshold_)) {
                on_sensor_reset(now_ms);
                return false;
            }
        } else {
            consecutive_zero_samples_ = 0U;
        }

        const bool recovered = (state_ == SystemState::Init) || (state_ == SystemState::Fault);
        state_              = SystemState::Ok;
        consecutive_errors_ = 0U;
        has_attempted_init_ = true;
        return recovered;
    }

    // Call when an IMU brownout/SLEEP reset or stuck-zero condition is detected.
    // Escalates immediately to Fault so imu_task re-initializes the bus and sensor after retry_period_ms_.
    void on_sensor_reset(uint32_t now_ms) noexcept {
        if (total_errors_ < UINT16_MAX) {
            ++total_errors_;
        }
        if (sensor_resets_ < UINT16_MAX) {
            ++sensor_resets_;
        }
        consecutive_errors_       = fault_threshold_;
        consecutive_zero_samples_ = 0U;
        state_                    = SystemState::Fault;
        last_retry_ms_            = now_ms;
        has_attempted_init_       = true;
    }

    // Call when an IMU I2C read or init fails.
    void on_read_error(uint32_t now_ms) noexcept {
        if (total_errors_ < UINT16_MAX) {
            ++total_errors_;
        }
        if (consecutive_errors_ < UINT8_MAX) {
            ++consecutive_errors_;
        }

        if (state_ == SystemState::Init) {
            // Boot failure: enter Fault immediately once init attempt fails
            state_                    = SystemState::Fault;
            consecutive_zero_samples_ = 0U;
            last_retry_ms_            = now_ms;
            has_attempted_init_       = true;
            return;
        }

        if (state_ == SystemState::Fault) {
            return;
        }

        if (consecutive_errors_ >= fault_threshold_) {
            state_                    = SystemState::Fault;
            consecutive_zero_samples_ = 0U;
            last_retry_ms_            = now_ms;
        } else {
            state_ = SystemState::Degraded;
        }
    }

    // Wrap-safe check for whether imu_task should attempt bus recovery + MPU re-init.
    [[nodiscard]] bool should_attempt_recovery(uint32_t now_ms) const noexcept {
        if (state_ == SystemState::Init) {
            return !has_attempted_init_;
        }
        if (state_ != SystemState::Fault) {
            return false;
        }
        return static_cast<uint32_t>(now_ms - last_retry_ms_) >= retry_period_ms_;
    }

    // Record timestamp of a recovery attempt (call right before attempting re-init).
    void mark_recovery_attempt(uint32_t now_ms) noexcept {
        last_retry_ms_      = now_ms;
        has_attempted_init_ = true;
    }

    [[nodiscard]] SystemState state() const noexcept { return state_; }
    [[nodiscard]] uint8_t consecutive_errors() const noexcept { return consecutive_errors_; }
    [[nodiscard]] uint8_t consecutive_zero_samples() const noexcept { return consecutive_zero_samples_; }
    [[nodiscard]] uint16_t total_errors() const noexcept { return total_errors_; }
    [[nodiscard]] uint16_t sensor_resets() const noexcept { return sensor_resets_; }

private:
    uint8_t     fault_threshold_;
    uint32_t    retry_period_ms_;
    uint8_t     stuck_zero_threshold_;
    SystemState state_;
    uint8_t     consecutive_errors_;
    uint8_t     consecutive_zero_samples_;
    uint16_t    total_errors_;
    uint16_t    sensor_resets_;
    uint32_t    last_retry_ms_;
    bool        has_attempted_init_;
};

}  // namespace imu
