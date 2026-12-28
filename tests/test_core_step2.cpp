#include "horizon_renderer.hpp"
#include "telemetry_protocol.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>

namespace {

void test_crc16_standard_vector() {
    const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint16_t crc  = imu::crc16_ccitt_false(vec, sizeof(vec));
    assert(crc == 0x29B1U);
    std::printf("[PASS] test_crc16_standard_vector\n");
}

void test_protocol_roundtrip_and_clamping() {
    imu::AttitudeSample s{};
    s.pitch_deg      = -12.34f;
    s.roll_deg       = 45.67f;
    s.timestamp_ms   = 0x12345678U;
    s.seq            = 42U;
    s.imu_i2c_errors = 7U;
    s.state          = imu::SystemState::Ok;

    std::array<uint8_t, imu::kFrameSize> wire{};
    imu::encode_frame(s, wire);

    imu::FrameDecoder decoder;
    imu::DecodedFrame out{};
    bool got = false;
    for (uint8_t b : wire) {
        got = decoder.feed(b, out);
    }
    assert(got);
    assert(out.state == imu::SystemState::Ok);
    assert(!out.fault_flag);
    assert(out.seq == 42U);
    assert(out.timestamp_ms == 0x12345678U);
    assert(out.pitch_cdeg == -1234);
    assert(out.roll_cdeg == 4567);
    assert(out.imu_i2c_errors == 7U);
    assert(decoder.frames_ok() == 1U);
    assert(decoder.crc_errors() == 0U);

    // Fault flag + NaN/Inf/out-of-range safety (zero UB)
    imu::AttitudeSample bad{};
    bad.pitch_deg = std::numeric_limits<float>::quiet_NaN();
    bad.roll_deg  = 999.0f;
    bad.state     = imu::SystemState::Fault;
    imu::encode_frame(bad, wire);
    for (uint8_t b : wire) {
        got = decoder.feed(b, out);
    }
    assert(got);
    assert(out.state == imu::SystemState::Fault);
    assert(out.fault_flag);
    assert(out.pitch_cdeg == 0);
    assert(out.roll_cdeg == 18000);

    std::printf("[PASS] test_protocol_roundtrip_and_clamping\n");
}

void test_protocol_sliding_resync_false_sync_inside_payload() {
    // Build a valid frame first
    imu::AttitudeSample s{};
    s.pitch_deg    = 15.0f;
    s.roll_deg     = -20.0f;
    s.seq          = 99U;
    s.timestamp_ms = 1000U;
    s.state        = imu::SystemState::Ok;

    std::array<uint8_t, imu::kFrameSize> valid_frame{};
    imu::encode_frame(s, valid_frame);

    // Feed a FALSE sync (0xAA 0x55) + 5 garbage bytes, immediately followed by the REAL frame!
    // Without sliding-resync, the decoder would swallow the real 0xAA 0x55 inside the 20-byte
    // false window and drop the valid frame!
    imu::FrameDecoder decoder;
    imu::DecodedFrame out{};
    const uint8_t prefix[] = {0xAAU, 0x55U, 0x01U, 0x00U, 0x11U, 0x22U, 0x33U};

    bool got = false;
    for (uint8_t b : prefix) {
        assert(!decoder.feed(b, out));
    }
    for (uint8_t b : valid_frame) {
        if (decoder.feed(b, out)) {
            got = true;
        }
    }
    assert(got);
    assert(out.seq == 99U);
    assert(out.pitch_cdeg == 1500);
    assert(out.roll_cdeg == -2000);
    assert(decoder.crc_errors() == 1U);
    assert(decoder.frames_ok() == 1U);

    // Corrupted byte rejection
    valid_frame[10] ^= 0xFFU;
    got = false;
    for (uint8_t b : valid_frame) {
        if (decoder.feed(b, out)) {
            got = true;
        }
    }
    assert(!got);
    assert(decoder.crc_errors() == 2U);

    std::printf("[PASS] test_protocol_sliding_resync_false_sync_inside_payload\n");
}

void test_horizon_renderer_level_tilted_and_fault() {
    imu::HorizonFramebuffer fb;

    // 1. Level horizon (pitch=0, roll=0): horizontal line through y=32
    imu::AttitudeSample level{};
    level.state     = imu::SystemState::Ok;
    level.pitch_deg = 0.0f;
    level.roll_deg  = 0.0f;
    imu::render_horizon(fb, level);
    assert(fb.get_pixel(64, 32));  // center reticle
    assert(fb.get_pixel(20, 32));  // left horizon
    assert(fb.get_pixel(108, 32)); // right horizon

    // 2. Rolled +30°: right end is lower (larger y), left end is higher (smaller y)
    imu::AttitudeSample rolled = level;
    rolled.roll_deg            = 30.0f;
    imu::render_horizon(fb, rolled);
    assert(!fb.get_pixel(20, 32));
    assert(!fb.get_pixel(108, 32));

    // 3. Fault mode: MUST NOT draw horizon line at (20, 32) or (108, 32); renders IMU FAULT banner
    imu::AttitudeSample fault = level;
    fault.state               = imu::SystemState::Fault;
    imu::render_horizon(fb, fault);
    size_t lit_pixels = 0U;
    for (uint8_t byte : fb.raw()) {
        for (int b = 0; b < 8; ++b) {
            if ((byte & (1U << static_cast<unsigned>(b))) != 0U) {
                ++lit_pixels;
            }
        }
    }
    assert(lit_pixels > 500U);  // Border + large "IMU FAULT" banner lit

    std::printf("[PASS] test_horizon_renderer_level_tilted_and_fault\n");
}

void test_horizon_renderer_non_finite_guard() {
    imu::HorizonFramebuffer fb_fault;
    imu::AttitudeSample     fault_ref{};
    fault_ref.state = imu::SystemState::Fault;
    imu::render_horizon(fb_fault, fault_ref);

    imu::HorizonFramebuffer fb;
    const float             nan_val = std::numeric_limits<float>::quiet_NaN();
    const float             inf_val = std::numeric_limits<float>::infinity();

    const imu::AttitudeSample cases[] = {
        {nan_val, 0.0f, 100U, 1U, 0U, imu::SystemState::Ok},
        {0.0f, nan_val, 100U, 2U, 0U, imu::SystemState::Ok},
        {inf_val, 0.0f, 100U, 3U, 0U, imu::SystemState::Ok},
        {0.0f, -inf_val, 100U, 4U, 0U, imu::SystemState::Degraded},
    };

    for (const auto &sample : cases) {
        imu::render_horizon(fb, sample);
        assert(fb.raw() == fb_fault.raw());
    }

    std::printf("[PASS] test_horizon_renderer_non_finite_guard\n");
}

}  // namespace

int main() {
    test_crc16_standard_vector();
    test_protocol_roundtrip_and_clamping();
    test_protocol_sliding_resync_false_sync_inside_payload();
    test_horizon_renderer_level_tilted_and_fault();
    test_horizon_renderer_non_finite_guard();
    std::printf("\nALL STEP 2 CORE TESTS PASSED!\n");
    return 0;
}
