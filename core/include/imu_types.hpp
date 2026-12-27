#pragma once

#include <cstdint>

namespace imu {

enum class SystemState : uint8_t {
    Init     = 0U,
    Ok       = 1U,
    Degraded = 2U,  // 1..4 consecutive I2C errors (< 50 ms): brief hold
    Fault    = 3U,  // >= 5 consecutive I2C errors (>= 50 ms) or stale sample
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
    uint16_t    imu_i2c_errors;  // Saturating IMU I2C error counter (single-writer: imu_task)
    SystemState state;           // Current FSM health state
};

static_assert(sizeof(AttitudeSample) == 20U, "AttitudeSample should stay compact (20 bytes)");

// MPU-6050 scaling constants for ±2g and ±250 °/s full-scale ranges
constexpr float kAccelLsbPerG   = 16384.0f;
constexpr float kGyroLsbPerDps  = 131.0f;
constexpr float kDefaultDtSec   = 0.01f;   // 100 Hz
constexpr float kDefaultAlpha   = 0.98f;   // 98% gyro, 2% accel
constexpr uint32_t kStaleDataTimeoutMs = 100U;

[[nodiscard]] constexpr bool is_sample_stale(uint32_t now_ms, uint32_t sample_timestamp_ms) noexcept {
    return static_cast<uint32_t>(now_ms - sample_timestamp_ms) > kStaleDataTimeoutMs;
}

[[nodiscard]] constexpr bool is_raw_sample_all_zero(const RawImuSample &raw) noexcept {
    return (raw.ax == 0) && (raw.ay == 0) && (raw.az == 0) &&
           (raw.gx == 0) && (raw.gy == 0) && (raw.gz == 0);
}

}  // namespace imu
