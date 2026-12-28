#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#include "telemetry_protocol.hpp"

#include <array>
#include <cstdint>
#include <cstdio>

// Lightweight Pico #2 UART1 Receiver Node sharing core/include/telemetry_protocol.hpp
namespace {

constexpr uint     kStdioRxPin    = 1U;
constexpr uint     kRxUartTxPin   = 8U;
constexpr uint     kRxUartRxPin   = 9U;
constexpr uint     kLedPin        = PICO_DEFAULT_LED_PIN;
constexpr uint32_t kBaudRate      = 115200U;
constexpr uint32_t kLinkTimeoutMs = 200U;
constexpr size_t   kRingCap       = 256U;

struct StaticByteRing {
    std::array<uint8_t, kRingCap> buf{};
    volatile size_t               head{0U};
    volatile size_t               tail{0U};
    volatile uint32_t             drops{0U};

    void push_isr(uint8_t b) noexcept {
        const size_t next = (head + 1U) % kRingCap;
        if (next == tail) {
            drops = drops + 1U;
            return;
        }
        buf[head] = b;
        head      = next;
    }

    bool pop(uint8_t &out) noexcept {
        const uint32_t irq_state = save_and_disable_interrupts();
        if (head == tail) {
            restore_interrupts(irq_state);
            return false;
        }
        out  = buf[tail];
        tail = (tail + 1U) % kRingCap;
        restore_interrupts(irq_state);
        return true;
    }

    [[nodiscard]] uint32_t drops_snapshot() const noexcept {
        const uint32_t irq_state = save_and_disable_interrupts();
        const uint32_t snapshot  = drops;
        restore_interrupts(irq_state);
        return snapshot;
    }
};

StaticByteRing g_rx_ring;

void on_uart1_rx() {
    while (uart_is_readable(uart1)) {
        g_rx_ring.push_isr(static_cast<uint8_t>(uart_getc(uart1)));
    }
}

}  // namespace

int main() {
    stdio_init_all();
    gpio_pull_up(kStdioRxPin);  // Prevent floating UART0 RX

    gpio_init(kLedPin);
    gpio_set_dir(kLedPin, GPIO_OUT);
    gpio_put(kLedPin, false);

    uart_init(uart1, kBaudRate);
    gpio_set_function(kRxUartTxPin, GPIO_FUNC_UART);
    gpio_set_function(kRxUartRxPin, GPIO_FUNC_UART);
    gpio_pull_up(kRxUartRxPin);
    uart_set_format(uart1, 8U, 1U, UART_PARITY_NONE);

    irq_set_exclusive_handler(UART1_IRQ, on_uart1_rx);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(uart1, true, false);

    imu::FrameDecoder decoder;
    imu::DecodedFrame frame{};
    uint32_t          last_print_ms = to_ms_since_boot(get_absolute_time());
    uint32_t          last_rx_ms    = 0U;
    bool              have_frame    = false;

    std::printf("=== RP2350 Telemetry RX Receiver (UART1 GP9, 115200 8N1) ===\n");

    for (;;) {
        uint8_t byte = 0U;
        while (g_rx_ring.pop(byte)) {
            if (decoder.feed(byte, frame)) {
                have_frame = true;
                last_rx_ms = to_ms_since_boot(get_absolute_time());
            }
        }

        const uint32_t now = to_ms_since_boot(get_absolute_time());
        const bool link_alive =
            have_frame && (static_cast<uint32_t>(now - last_rx_ms) <= kLinkTimeoutMs);

        if (!link_alive) {
            gpio_put(kLedPin, false);
        } else {
            gpio_put(kLedPin, !frame.fault_flag);
        }

        if (static_cast<uint32_t>(now - last_print_ms) >= 500U) {
            last_print_ms        = now;
            const uint32_t drops = g_rx_ring.drops_snapshot();

            if (!link_alive) {
                std::printf("[RX] LINK_LOST ok=%lu crc_err=%lu drops=%lu\n",
                            static_cast<unsigned long>(decoder.frames_ok()),
                            static_cast<unsigned long>(decoder.crc_errors()),
                            static_cast<unsigned long>(drops));
            } else {
                const int p_abs = (frame.pitch_cdeg < 0) ? -static_cast<int>(frame.pitch_cdeg)
                                                         : static_cast<int>(frame.pitch_cdeg);
                const int r_abs = (frame.roll_cdeg < 0) ? -static_cast<int>(frame.roll_cdeg)
                                                        : static_cast<int>(frame.roll_cdeg);

                std::printf("[RX] ok=%lu crc_err=%lu drops=%lu | seq=%lu fault=%u P=%s%d.%02d R=%s%d.%02d\n",
                            static_cast<unsigned long>(decoder.frames_ok()),
                            static_cast<unsigned long>(decoder.crc_errors()),
                            static_cast<unsigned long>(drops),
                            static_cast<unsigned long>(frame.seq),
                            static_cast<unsigned>(frame.fault_flag ? 1U : 0U),
                            (frame.pitch_cdeg < 0) ? "-" : "+", p_abs / 100, p_abs % 100,
                            (frame.roll_cdeg < 0) ? "-" : "+", r_abs / 100, r_abs % 100);
            }
        }
    }
}
