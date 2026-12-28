#pragma once

#include "horizon_renderer.hpp"
#include "i2c_bus.hpp"

#include "hardware/i2c.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace fw {

constexpr uint8_t kSsd1306Addr         = 0x3CU;
constexpr uint8_t kSsd1306CtrlCmd      = 0x00U;
constexpr uint8_t kSsd1306CtrlData     = 0x40U;
constexpr size_t  kSsd1306ChunkLen     = 32U;
constexpr size_t  kSsd1306ChunkBufSize = 1U + kSsd1306ChunkLen;  // 33 B (1 ctrl + 32 data)

inline bool ssd1306_write_cmds(i2c_inst_t *i2c, const uint8_t *cmds, size_t count) noexcept {
    if (count > 32U) {
        return false;
    }
    uint8_t buf[33] = {};
    buf[0]          = kSsd1306CtrlCmd;
    std::memcpy(&buf[1], cmds, count);
    const size_t total = count + 1U;
    return i2c_write_timeout_per_char_us(i2c, kSsd1306Addr, buf, total, false, kOledCharTimeoutUs) ==
           static_cast<int>(total);
}

inline bool ssd1306_init(i2c_inst_t *i2c) noexcept {
    static constexpr uint8_t kInitSeq[] = {
        0xAEU,        // Display OFF
        0xD5U, 0x80U, // Clock divide
        0xA8U, 0x3FU, // Multiplex = 64
        0xD3U, 0x00U, // Display offset = 0
        0x40U,        // Start line = 0
        0x8DU, 0x14U, // Enable charge pump
        0x20U, 0x02U, // Page addressing mode (100% proven on HW + Wokwi)
        0xA1U,        // Segment remap
        0xC8U,        // COM scan direction
        0xDAU, 0x12U, // COM pins config
        0x81U, 0xCFU, // Contrast
        0xD9U, 0xF1U, // Pre-charge
        0xDBU, 0x40U, // VCOMH deselect
        0xA4U,        // Resume to RAM content
        0xA6U,        // Normal display (non-inverted)
        0xAFU,        // Display ON
    };
    return ssd1306_write_cmds(i2c, kInitSeq, sizeof(kInitSeq));
}

// Flush a SINGLE page (128 bytes) in 4 x 32-byte I2C packets (< 0.8 ms/packet)
// so no single I2C burst spans multiple RTOS ticks and STOP is emitted cleanly.
inline bool ssd1306_flush_page(i2c_inst_t *i2c,
                               const imu::HorizonFramebuffer &fb,
                               size_t page,
                               uint8_t (&chunk_buf)[kSsd1306ChunkBufSize]) noexcept {
    const uint8_t page_cmds[3] = {
        static_cast<uint8_t>(0xB0U | (page & 0x07U)),
        0x00U,
        0x10U
    };
    if (!ssd1306_write_cmds(i2c, page_cmds, sizeof(page_cmds))) {
        return false;
    }

    const uint8_t *src = fb.page_ptr(page);
    for (size_t offset = 0U; offset < static_cast<size_t>(imu::kOledWidth); offset += kSsd1306ChunkLen) {
        chunk_buf[0] = kSsd1306CtrlData;
        std::memcpy(&chunk_buf[1], &src[offset], kSsd1306ChunkLen);
        if (i2c_write_timeout_per_char_us(
                i2c, kSsd1306Addr, chunk_buf, kSsd1306ChunkBufSize, false, kOledCharTimeoutUs) !=
            static_cast<int>(kSsd1306ChunkBufSize)) {
            return false;
        }
    }
    return true;
}

}  // namespace fw
