#pragma once

#include "imu_types.hpp"

#include <cmath>
#include <cstdint>

namespace imu {

namespace detail {

constexpr float kRadToDeg        = 57.29577951308232f;
constexpr float kMinAccelMagSq   = 0.25f;  // (0.5 g)^2
constexpr float kMaxAccelMagSq   = 2.25f;  // (1.5 g)^2
constexpr float kMinRollDenomSq  = 0.01f;  // Guard near pitch = ±90° (gimbal lock)

[[nodiscard]] inline float clamp_float(float v, float lo, float hi) noexcept {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

// Wrap any angle in degrees into (-180, +180]
[[nodiscard]] inline float wrap_deg_180(float deg) noexcept {
    float wrapped = std::fmod(deg + 180.0f, 360.0f);
    if (wrapped <= 0.0f) {
        wrapped += 360.0f;
    }
    return wrapped - 180.0f;
}

// Pure IEEE-754 atan2 in degrees (max error < 0.005 deg across [-180, +180]).
// Avoids RP2350 DCP coprocessor dependency so math matches bit-for-bit on Host, Pico 2, and Wokwi.
[[nodiscard]] inline float atan2_deg(float y, float x) noexcept {
    constexpr float kPi     = 3.14159265358979323846f;
    constexpr float kHalfPi = 1.57079632679489661923f;
    if ((x == 0.0f) && (y == 0.0f)) {
        return 0.0f;
    }
    const float ax   = (x < 0.0f) ? -x : x;
    const float ay   = (y < 0.0f) ? -y : y;
    const bool  swap = (ay > ax);
    const float z    = swap ? (ax / ay) : (ay / ax);  // z in [0, 1]
    const float z2   = z * z;
    float a = ((((-0.0464964749f * z2) + 0.15931422f) * z2 - 0.327622764f) * z2 + 1.0f) * z;
    if (swap) {
        a = kHalfPi - a;
    }
    if (x < 0.0f) {
        a = kPi - a;
    }
    if (y < 0.0f) {
        a = -a;
    }
    return a * kRadToDeg;
}

}  // namespace detail

class ComplementaryFilter {
public:
    explicit constexpr ComplementaryFilter(float alpha = kDefaultAlpha,
                                           float dt_sec = kDefaultDtSec) noexcept
        : alpha_(alpha),
          dt_sec_(dt_sec),
          pitch_deg_(0.0f),
          roll_deg_(0.0f),
          gyro_bias_x_dps_(0.0f),
          gyro_bias_y_dps_(0.0f),
          gyro_bias_z_dps_(0.0f),
          seeded_(false) {}

    void reset() noexcept {
        pitch_deg_ = 0.0f;
        roll_deg_  = 0.0f;
        seeded_    = false;
    }

    void set_gyro_bias(float bx_dps, float by_dps, float bz_dps) noexcept {
        gyro_bias_x_dps_ = bx_dps;
        gyro_bias_y_dps_ = by_dps;
        gyro_bias_z_dps_ = bz_dps;
    }

    void update(const RawImuSample &raw) noexcept {
        // 1. Convert raw counts to float FIRST (avoids int32_t overflow UB on -32768)
        const float ax_g = static_cast<float>(raw.ax) / kAccelLsbPerG;
        const float ay_g = static_cast<float>(raw.ay) / kAccelLsbPerG;
        const float az_g = static_cast<float>(raw.az) / kAccelLsbPerG;

        const float gx_dps = (static_cast<float>(raw.gx) / kGyroLsbPerDps) - gyro_bias_x_dps_;
        const float gy_dps = (static_cast<float>(raw.gy) / kGyroLsbPerDps) - gyro_bias_y_dps_;

        // 2. Check accelerometer magnitude gating (reject free-fall / sharp linear shocks)
        const float yz_sq  = (ay_g * ay_g) + (az_g * az_g);
        const float mag_sq = (ax_g * ax_g) + yz_sq;
        const bool accel_valid = (mag_sq >= detail::kMinAccelMagSq) &&
                                 (mag_sq <= detail::kMaxAccelMagSq);

        float pitch_acc = 0.0f;
        float roll_acc  = 0.0f;
        bool roll_acc_valid = false;

        if (accel_valid) {
            pitch_acc = detail::clamp_float(
                detail::atan2_deg(-ax_g, std::sqrt(yz_sq)),
                -90.0f,
                90.0f);
            if (yz_sq >= detail::kMinRollDenomSq) {
                roll_acc       = detail::wrap_deg_180(detail::atan2_deg(ay_g, az_g));
                roll_acc_valid = true;
            }
        }

        // 3. First valid sample seeds angles directly (avoids slow startup ramp)
        if (!seeded_) {
            if (accel_valid) {
                pitch_deg_ = pitch_acc;
                if (roll_acc_valid) {
                    roll_deg_ = roll_acc;
                }
                seeded_ = true;
            }
            return;
        }

        // 4. Gyro prediction step
        const float pitch_pred = detail::clamp_float(pitch_deg_ + (gy_dps * dt_sec_), -90.0f, 90.0f);
        const float roll_pred  = detail::wrap_deg_180(roll_deg_ + (gx_dps * dt_sec_));

        // 5. Complementary blend (shortest-arc wrap for roll across ±180°)
        if (accel_valid) {
            pitch_deg_ = detail::clamp_float(
                (alpha_ * pitch_pred) + ((1.0f - alpha_) * pitch_acc),
                -90.0f,
                90.0f);
        } else {
            pitch_deg_ = pitch_pred;
        }

        if (roll_acc_valid) {
            const float roll_err = detail::wrap_deg_180(roll_acc - roll_pred);
            roll_deg_ = detail::wrap_deg_180(roll_pred + ((1.0f - alpha_) * roll_err));
        } else {
            roll_deg_ = roll_pred;
        }
    }

    [[nodiscard]] float pitch_deg() const noexcept { return pitch_deg_; }
    [[nodiscard]] float roll_deg() const noexcept { return roll_deg_; }
    [[nodiscard]] bool is_seeded() const noexcept { return seeded_; }

private:
    float alpha_;
    float dt_sec_;
    float pitch_deg_;
    float roll_deg_;
    float gyro_bias_x_dps_;
    float gyro_bias_y_dps_;
    float gyro_bias_z_dps_;
    bool  seeded_;
};

}  // namespace imu
