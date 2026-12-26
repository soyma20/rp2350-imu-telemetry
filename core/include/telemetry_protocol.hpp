#pragma once

#include "imu_types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace imu {

constexpr uint8_t kFrameSync0    = 0xAAU;
constexpr uint8_t kFrameSync1    = 0x55U;
constexpr uint8_t kProtoVersion  = 0x01U;
constexpr size_t  kFrameSize     = 20U;
constexpr uint8_t kFlagFaultBit  = 0x04U;  // bit[2] = fault_flag

struct DecodedFrame {
    SystemState state;
    bool        fault_flag;
    uint32_t    seq;
    uint32_t    timestamp_ms;
    int16_t     pitch_cdeg;
    int16_t     roll_cdeg;
    uint16_t    imu_i2c_errors;
};

[[nodiscard]] inline uint16_t crc16_ccitt_false(const uint8_t *data, size_t len) noexcept {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8U);
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((static_cast<uint32_t>(crc) << 1U) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(static_cast<uint32_t>(crc) << 1U);
            }
        }
    }
    return crc;
}

[[nodiscard]] inline int16_t float_deg_to_cdeg(float deg,
                                               int16_t min_cdeg,
                                               int16_t max_cdeg) noexcept {
    if (!std::isfinite(deg)) {
        return 0;
    }
    const float scaled = deg * 100.0f;
    const float lo     = static_cast<float>(min_cdeg);
    const float hi     = static_cast<float>(max_cdeg);
    if (scaled <= lo) {
        return min_cdeg;
    }
    if (scaled >= hi) {
        return max_cdeg;
    }
    return static_cast<int16_t>(std::lround(scaled));
}

inline void write_u16_le(uint8_t *dst, uint16_t val) noexcept {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
}

inline void write_u32_le(uint8_t *dst, uint32_t val) noexcept {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
    dst[2] = static_cast<uint8_t>((val >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((val >> 24U) & 0xFFU);
}

[[nodiscard]] inline uint16_t read_u16_le(const uint8_t *src) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(src[1]) << 8U));
}

[[nodiscard]] inline uint32_t read_u32_le(const uint8_t *src) noexcept {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8U) |
           (static_cast<uint32_t>(src[2]) << 16U) |
           (static_cast<uint32_t>(src[3]) << 24U);
}

inline void encode_frame(const AttitudeSample &sample,
                         std::array<uint8_t, kFrameSize> &out) noexcept {
    const uint8_t state_bits = static_cast<uint8_t>(sample.state) & 0x03U;
    const uint8_t flags = static_cast<uint8_t>(
        state_bits | ((sample.state == SystemState::Fault) ? kFlagFaultBit : 0U));

    const int16_t pitch_cdeg = float_deg_to_cdeg(sample.pitch_deg, -9000, 9000);
    const int16_t roll_cdeg  = float_deg_to_cdeg(sample.roll_deg, -18000, 18000);

    out[0] = kFrameSync0;
    out[1] = kFrameSync1;
    out[2] = kProtoVersion;
    out[3] = flags;
    write_u32_le(&out[4], sample.seq);
    write_u32_le(&out[8], sample.timestamp_ms);
    write_u16_le(&out[12], static_cast<uint16_t>(pitch_cdeg));
    write_u16_le(&out[14], static_cast<uint16_t>(roll_cdeg));
    write_u16_le(&out[16], sample.imu_i2c_errors);

    const uint16_t crc = crc16_ccitt_false(out.data(), 18U);
    write_u16_le(&out[18], crc);
}

class FrameDecoder {
public:
    FrameDecoder() noexcept : buf_{}, count_(0U), crc_errors_(0U), frames_ok_(0U) {}

    void reset() noexcept { count_ = 0U; }

    // Feed one byte from UART RX stream. Returns true and populates `out` when a valid frame completes.
    [[nodiscard]] bool feed(uint8_t byte, DecodedFrame &out) noexcept {
        if (count_ == 0U) {
            if (byte == kFrameSync0) {
                buf_[0] = byte;
                count_  = 1U;
            }
            return false;
        }

        if (count_ == 1U) {
            if (byte == kFrameSync1) {
                buf_[1] = byte;
                count_  = 2U;
            } else if (byte == kFrameSync0) {
                buf_[0] = byte;
                count_  = 1U;
            } else {
                count_ = 0U;
            }
            return false;
        }

        buf_[count_] = byte;
        ++count_;

        if (count_ < kFrameSize) {
            return false;
        }

        // Full 20-byte candidate window received: validate version and CRC-16
        const uint16_t expected_crc = crc16_ccitt_false(buf_.data(), 18U);
        const uint16_t actual_crc   = read_u16_le(&buf_[18]);

        if ((buf_[2] == kProtoVersion) && (expected_crc == actual_crc)) {
            out.state          = static_cast<SystemState>(buf_[3] & 0x03U);
            out.fault_flag     = (buf_[3] & kFlagFaultBit) != 0U;
            out.seq            = read_u32_le(&buf_[4]);
            out.timestamp_ms   = read_u32_le(&buf_[8]);
            out.pitch_cdeg     = static_cast<int16_t>(read_u16_le(&buf_[12]));
            out.roll_cdeg      = static_cast<int16_t>(read_u16_le(&buf_[14]));
            out.imu_i2c_errors = read_u16_le(&buf_[16]);
            count_             = 0U;
            ++frames_ok_;
            return true;
        }

        // Validation failed: perform sliding-resync from index 1 so we never drop a real
        // 0xAA 0x55 header that appeared inside a false sync window.
        ++crc_errors_;
        resync_window();
        return false;
    }

    [[nodiscard]] uint32_t crc_errors() const noexcept { return crc_errors_; }
    [[nodiscard]] uint32_t frames_ok() const noexcept { return frames_ok_; }

private:
    void resync_window() noexcept {
        for (size_t i = 1U; i < kFrameSize; ++i) {
            if (buf_[i] == kFrameSync0) {
                if ((i + 1U) == kFrameSize) {
                    buf_[0] = kFrameSync0;
                    count_  = 1U;
                    return;
                }
                if (buf_[i + 1U] == kFrameSync1) {
                    const size_t remaining = kFrameSize - i;
                    for (size_t j = 0U; j < remaining; ++j) {
                        buf_[j] = buf_[i + j];
                    }
                    count_ = remaining;
                    return;
                }
            }
        }
        count_ = 0U;
    }

    std::array<uint8_t, kFrameSize> buf_;
    size_t                          count_;
    uint32_t                        crc_errors_;
    uint32_t                        frames_ok_;
};

}  // namespace imu
