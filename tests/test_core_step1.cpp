#include "complementary_filter.hpp"
#include "health_fsm.hpp"
#include "imu_types.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdint>

namespace {

constexpr float kPi = 3.14159265358979323846f;

bool approx_eq(float a, float b, float tol = 0.25f) {
    return std::fabs(a - b) <= tol;
}

imu::RawImuSample make_static_sample(float pitch_deg, float roll_deg) {
    // Inverse of accel tilt for flat-reference unit vector (1g)
    const float p = pitch_deg * (kPi / 180.0f);
    const float r = roll_deg * (kPi / 180.0f);
    const float ax_g = -std::sin(p);
    const float ay_g = std::cos(p) * std::sin(r);
    const float az_g = std::cos(p) * std::cos(r);

    imu::RawImuSample s{};
    s.ax = static_cast<int16_t>(std::lround(ax_g * imu::kAccelLsbPerG));
    s.ay = static_cast<int16_t>(std::lround(ay_g * imu::kAccelLsbPerG));
    s.az = static_cast<int16_t>(std::lround(az_g * imu::kAccelLsbPerG));
    return s;
}

void test_filter_seed_and_static_tilt() {
    imu::ComplementaryFilter f;
    assert(!f.is_seeded());

    const auto flat = make_static_sample(0.0f, 0.0f);
    f.update(flat);
    assert(f.is_seeded());
    assert(approx_eq(f.pitch_deg(), 0.0f, 0.05f));
    assert(approx_eq(f.roll_deg(), 0.0f, 0.05f));

    // Reset and seed at tilted orientation (+25° pitch, -35° roll)
    f.reset();
    assert(!f.is_seeded());
    const auto tilted = make_static_sample(25.0f, -35.0f);
    f.update(tilted);
    assert(f.is_seeded());
    assert(approx_eq(f.pitch_deg(), 25.0f, 0.2f));
    assert(approx_eq(f.roll_deg(), -35.0f, 0.2f));

    std::printf("[PASS] test_filter_seed_and_static_tilt\n");
}

void test_filter_gyro_integration_and_bias() {
    imu::ComplementaryFilter f(0.98f, 0.01f);
    f.update(make_static_sample(0.0f, 0.0f));

    // Apply 100 dps roll rate for 0.1 s (10 steps) during free-fall (accel gated out)
    imu::RawImuSample freefall_spin{};
    freefall_spin.gx = static_cast<int16_t>(std::lround(100.0f * imu::kGyroLsbPerDps));
    for (int i = 0; i < 10; ++i) {
        f.update(freefall_spin);
    }
    // 100 dps * 0.1 s = +10.0°
    assert(approx_eq(f.roll_deg(), 10.0f, 0.1f));

    // Gyro bias subtraction: bias = 10 dps, raw = 10 dps -> net 0 dps
    f.reset();
    f.set_gyro_bias(10.0f, -5.0f, 0.0f);
    f.update(make_static_sample(0.0f, 0.0f));
    imu::RawImuSample biased{};
    biased.az = static_cast<int16_t>(imu::kAccelLsbPerG);
    biased.gx = static_cast<int16_t>(std::lround(10.0f * imu::kGyroLsbPerDps));
    biased.gy = static_cast<int16_t>(std::lround(-5.0f * imu::kGyroLsbPerDps));
    for (int i = 0; i < 200; ++i) {
        f.update(biased);
    }
    assert(approx_eq(f.roll_deg(), 0.0f, 0.1f));
    assert(approx_eq(f.pitch_deg(), 0.0f, 0.1f));

    std::printf("[PASS] test_filter_gyro_integration_and_bias\n");
}

void test_filter_roll_wrap_180() {
    imu::ComplementaryFilter f(0.98f, 0.01f);
    // Seed at +179° roll
    f.update(make_static_sample(0.0f, 179.0f));
    assert(approx_eq(f.roll_deg(), 179.0f, 0.3f));

    // Step across +180° -> -179° with positive roll rate (+200 dps * 0.01s = +2°)
    imu::RawImuSample across = make_static_sample(0.0f, -179.0f);
    across.gx = static_cast<int16_t>(std::lround(200.0f * imu::kGyroLsbPerDps));
    f.update(across);

    // Must wrap cleanly to ~ -179°, NOT pull backward toward +173°!
    assert(approx_eq(f.roll_deg(), -179.0f, 0.5f));

    std::printf("[PASS] test_filter_roll_wrap_180\n");
}

void test_filter_int16_extremes_and_shock_gating() {
    imu::ComplementaryFilter f(0.98f, 0.01f);
    f.update(make_static_sample(10.0f, 20.0f));

    // Extreme int16_t (-32768) would overflow int32_t if squared before float cast!
    // Magnitude is ~3.46g (> 1.5g), so accel must be gated out cleanly without NaN/UB.
    imu::RawImuSample shock{-32768, -32768, -32768, 0, 0, 0};
    f.update(shock);
    assert(std::isfinite(f.pitch_deg()));
    assert(std::isfinite(f.roll_deg()));
    assert(approx_eq(f.pitch_deg(), 10.0f, 0.25f));
    assert(approx_eq(f.roll_deg(), 20.0f, 0.25f));

    // Zero accel (0, 0, 0) also gated out cleanly
    imu::RawImuSample zeros{0, 0, 0, 0, 0, 0};
    f.update(zeros);
    assert(std::isfinite(f.pitch_deg()));
    assert(std::isfinite(f.roll_deg()));

    std::printf("[PASS] test_filter_int16_extremes_and_shock_gating\n");
}

void test_health_fsm_transitions_and_rollover() {
    imu::HealthFsm fsm;
    assert(fsm.state() == imu::SystemState::Init);
    assert(fsm.should_attempt_recovery(0U));  // First boot attempt at t = 0 ms

    // First valid read -> Ok (signals caller to seed/reset filter)
    assert(fsm.on_read_ok());
    assert(fsm.state() == imu::SystemState::Ok);
    assert(!fsm.should_attempt_recovery(10U));

    // 1..4 consecutive errors -> Degraded
    for (uint32_t i = 1U; i <= 4U; ++i) {
        fsm.on_read_error(100U + i * 10U);
        assert(fsm.state() == imu::SystemState::Degraded);
    }
    assert(fsm.consecutive_errors() == 4U);
    assert(fsm.total_errors() == 4U);

    // Recovery from Degraded does NOT force filter reset
    assert(!fsm.on_read_ok());
    assert(fsm.state() == imu::SystemState::Ok);
    assert(fsm.consecutive_errors() == 0U);

    // 5 consecutive errors near uint32_t rollover -> Fault
    const uint32_t near_wrap = 0xFFFFFF00U;
    for (uint32_t i = 0U; i < 5U; ++i) {
        fsm.on_read_error(near_wrap + i * 10U);
    }
    assert(fsm.state() == imu::SystemState::Fault);
    // Fault entered at near_wrap + 40 = 0xFFFFFF28
    assert(!fsm.should_attempt_recovery(near_wrap + 40U + 499U));
    assert(fsm.should_attempt_recovery(near_wrap + 40U + 500U));  // Crosses 0xFFFFFFFF cleanly!

    fsm.mark_recovery_attempt(near_wrap + 40U + 500U);
    assert(!fsm.should_attempt_recovery(near_wrap + 40U + 510U));

    // Recovery from Fault -> Ok MUST return true (filter.reset())
    assert(fsm.on_read_ok());
    assert(fsm.state() == imu::SystemState::Ok);
    assert(fsm.consecutive_errors() == 0U);
    assert(fsm.total_errors() == 9U);

    // Stale sample helper across uint32_t rollover
    assert(!imu::is_sample_stale(0x00000010U, 0xFFFFFFC0U));  // elapsed = 80 ms (<= 100)
    assert(imu::is_sample_stale(0x00000030U, 0xFFFFFFC0U));   // elapsed = 112 ms (> 100)

    std::printf("[PASS] test_health_fsm_transitions_and_rollover\n");
}

void test_health_fsm_brownout_and_stuck_zero() {
    // 1. All-zero raw sample predicate
    assert(imu::is_raw_sample_all_zero(imu::RawImuSample{0, 0, 0, 0, 0, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{1, 0, 0, 0, 0, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{0, 1, 0, 0, 0, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{0, 0, 1, 0, 0, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{0, 0, 0, 1, 0, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{0, 0, 0, 0, 1, 0}));
    assert(!imu::is_raw_sample_all_zero(imu::RawImuSample{0, 0, 0, 0, 0, 1}));

    // 2. Reproduce exact bench bug: 3 I2C errors -> Degraded, then brownout/SLEEP detected
    imu::HealthFsm fsm;
    assert(fsm.on_read_ok(false, 0U));
    for (uint32_t i = 0U; i < 3U; ++i) {
        fsm.on_read_error(100U + (i * 10U));
    }
    assert(fsm.state() == imu::SystemState::Degraded);

    fsm.on_sensor_reset(130U);
    assert(fsm.state() == imu::SystemState::Fault);
    assert(fsm.sensor_resets() == 1U);
    assert(fsm.total_errors() == 4U);
    assert(!fsm.should_attempt_recovery(130U + 499U));
    assert(fsm.should_attempt_recovery(130U + 500U));

    // 3. Recovery from Fault with initial 2 settling all-zero reads followed by valid data
    fsm.mark_recovery_attempt(630U);
    assert(fsm.on_read_ok(true, 630U));
    assert(fsm.state() == imu::SystemState::Ok);
    assert(fsm.consecutive_zero_samples() == 1U);
    assert(!fsm.on_read_ok(true, 640U));
    assert(fsm.consecutive_zero_samples() == 2U);
    assert(!fsm.on_read_ok(false, 650U));
    assert(fsm.consecutive_zero_samples() == 0U);
    assert(fsm.sensor_resets() == 1U);

    // 4. Sustained all-zero streak (25 reads) from Ok -> Fault
    for (uint32_t i = 0U; i < 24U; ++i) {
        assert(!fsm.on_read_ok(true, 1000U + (i * 10U)));
        assert(fsm.state() == imu::SystemState::Ok);
        assert(fsm.consecutive_zero_samples() == static_cast<uint8_t>(i + 1U));
    }
    assert(!fsm.on_read_ok(true, 1240U));
    assert(fsm.state() == imu::SystemState::Fault);
    assert(fsm.consecutive_zero_samples() == 0U);
    assert(fsm.sensor_resets() == 2U);
    assert(fsm.total_errors() == 5U);
    assert(!fsm.should_attempt_recovery(1240U + 499U));
    assert(fsm.should_attempt_recovery(1240U + 500U));

    // Next recovery must return true to re-seed filter
    assert(fsm.on_read_ok(false, 1740U));
    assert(fsm.state() == imu::SystemState::Ok);

    std::printf("[PASS] test_health_fsm_brownout_and_stuck_zero\n");
}

}  // namespace

int main() {
    test_filter_seed_and_static_tilt();
    test_filter_gyro_integration_and_bias();
    test_filter_roll_wrap_180();
    test_filter_int16_extremes_and_shock_gating();
    test_health_fsm_transitions_and_rollover();
    test_health_fsm_brownout_and_stuck_zero();
    std::printf("\nALL STEP 1 CORE TESTS PASSED!\n");
    return 0;
}
