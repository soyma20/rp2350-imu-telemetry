#pragma once

#include "i2c_bus.hpp"
#include "imu_types.hpp"

#include "hardware/i2c.h"

#include <cstdint>

namespace fw {

constexpr uint8_t kMpu6050Addr       = 0x68U;  // AD0 -> GND
constexpr uint8_t kMpuRegSmplrtDiv   = 0x19U;
constexpr uint8_t kMpuRegConfig      = 0x1AU;
constexpr uint8_t kMpuRegGyroConfig  = 0x1BU;
constexpr uint8_t kMpuRegAccelConfig = 0x1CU;
constexpr uint8_t kMpuRegAccelXoutH  = 0x3BU;
constexpr uint8_t kMpuRegPwrMgmt1       = 0x6BU;
constexpr uint8_t kMpuRegPwrMgmt2       = 0x6CU;
constexpr uint8_t kMpuRegWhoAmI         = 0x75U;
constexpr uint8_t kMpuPwrMgmt1SleepBit  = 0x40U;

enum class MpuAwakeStatus : uint8_t {
    Awake    = 0U,
    Asleep   = 1U,
    I2cError = 2U,
};

inline bool mpu_write_reg(i2c_inst_t *i2c, uint8_t reg, uint8_t val) noexcept {
    const uint8_t buf[2] = {reg, val};
    const bool ok = i2c_write_timeout_us(i2c, kMpu6050Addr, buf, 2U, false, kMpuTimeoutUs) == 2;
    busy_wait_us_32(50U);
    return ok;
}

inline bool mpu_read_regs(i2c_inst_t *i2c, uint8_t start_reg, uint8_t *dst, size_t len) noexcept {
    if (i2c_write_timeout_us(i2c, kMpu6050Addr, &start_reg, 1U, true, kMpuTimeoutUs) != 1) {
        busy_wait_us_32(50U);
        return false;
    }
    const bool ok = i2c_read_timeout_us(i2c, kMpu6050Addr, dst, len, false, kMpuTimeoutUs) ==
                    static_cast<int>(len);
    // DW_apb_i2c returns before STOP settles; wait briefly before another task switches TAR
    busy_wait_us_32(50U);
    return ok;
}

inline MpuAwakeStatus mpu6050_check_awake(i2c_inst_t *i2c) noexcept {
    uint8_t pwr_mgmt_1 = 0U;
    if (!mpu_read_regs(i2c, kMpuRegPwrMgmt1, &pwr_mgmt_1, 1U)) {
        return MpuAwakeStatus::I2cError;
    }
    return ((pwr_mgmt_1 & kMpuPwrMgmt1SleepBit) != 0U)
               ? MpuAwakeStatus::Asleep
               : MpuAwakeStatus::Awake;
}

inline bool mpu6050_init(i2c_inst_t *i2c) noexcept {
    uint8_t who_am_i = 0U;
    if (!mpu_read_regs(i2c, kMpuRegWhoAmI, &who_am_i, 1U)) {
        return false;
    }
    if (who_am_i != kMpu6050Addr) {
        return false;
    }

    // Wake from sleep + X-axis gyro PLL clock
    if (!mpu_write_reg(i2c, kMpuRegPwrMgmt1, 0x01U)) {
        return false;
    }
    // Ensure all 6 accel/gyro axes are active (not in standby)
    if (!mpu_write_reg(i2c, kMpuRegPwrMgmt2, 0x00U)) {
        return false;
    }
    // DLPF ~42 Hz anti-aliasing for 100 Hz sampling
    if (!mpu_write_reg(i2c, kMpuRegConfig, 0x03U)) {
        return false;
    }
    // Sample rate = 1 kHz / (1 + 9) = 100 Hz
    if (!mpu_write_reg(i2c, kMpuRegSmplrtDiv, 0x09U)) {
        return false;
    }
    // Gyro ±250 °/s, Accel ±2g
    if (!mpu_write_reg(i2c, kMpuRegGyroConfig, 0x00U)) {
        return false;
    }
    if (!mpu_write_reg(i2c, kMpuRegAccelConfig, 0x00U)) {
        return false;
    }
    return true;
}

inline bool mpu6050_read_raw(i2c_inst_t *i2c, imu::RawImuSample &out) noexcept {
    uint8_t raw[14] = {};
    if (!mpu_read_regs(i2c, kMpuRegAccelXoutH, raw, sizeof(raw))) {
        return false;
    }
    auto be16 = [](uint8_t hi, uint8_t lo) noexcept -> int16_t {
        return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8U) |
                                    static_cast<uint16_t>(lo));
    };
    out.ax = be16(raw[0], raw[1]);
    out.ay = be16(raw[2], raw[3]);
    out.az = be16(raw[4], raw[5]);
    // raw[6..7] = temperature (unused)
    out.gx = be16(raw[8], raw[9]);
    out.gy = be16(raw[10], raw[11]);
    out.gz = be16(raw[12], raw[13]);
    return true;
}

}  // namespace fw
