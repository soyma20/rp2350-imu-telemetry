#pragma once

#include "imu_types.hpp"

#include <cstdint>

namespace imu {

class HealthFsm {
public:
    static constexpr uint8_t  kDefaultFaultThreshold = 5U;     // 50 ms at 100 Hz
    static constexpr uint32_t kDefaultRetryPeriodMs  = 500U;   // 0.5 s recovery cadence

    explicit constexpr HealthFsm(uint8_t fault_threshold = kDefaultFaultThreshold,
                                 uint32_t retry_period_ms = kDefaultRetryPeriodMs) noexcept
        : fault_threshold_(fault_threshold == 0U ? 1U : fault_threshold),
          retry_period_ms_(retry_period_ms),
          state_(SystemState::Init),
          consecutive_errors_(0U),
          total_errors_(0U),
          last_retry_ms_(0U),
          has_attempted_init_(false) {}

    // Call when a valid IMU read succeeds.
    // Returns true if transitioning from Init/Fault into Ok (caller should reset filter).
    bool on_read_ok() noexcept {
        const bool recovered = (state_ == SystemState::Init) || (state_ == SystemState::Fault);
        state_              = SystemState::Ok;
        consecutive_errors_ = 0U;
        has_attempted_init_ = true;
        return recovered;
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
            state_              = SystemState::Fault;
            last_retry_ms_      = now_ms;
            has_attempted_init_ = true;
            return;
        }

        if (state_ == SystemState::Fault) {
            return;
        }

        if (consecutive_errors_ >= fault_threshold_) {
            state_         = SystemState::Fault;
            last_retry_ms_ = now_ms;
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
    [[nodiscard]] uint16_t total_errors() const noexcept { return total_errors_; }

private:
    uint8_t     fault_threshold_;
    uint32_t    retry_period_ms_;
    SystemState state_;
    uint8_t     consecutive_errors_;
    uint16_t    total_errors_;
    uint32_t    last_retry_ms_;
    bool        has_attempted_init_;
};

}  // namespace imu
