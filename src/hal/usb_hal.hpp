// SPDX-License-Identifier: MIT
// OpenMDP — Hardware Abstraction Layer interface for USB CDC-ACM serial
// (bsp/stm32 bare-metal USB-FS CDC on STM32F103VCT6 and sim/sdl mock/TCP on host).

#pragma once

#include <cstddef>
#include <cstdint>

namespace hal {

// Virtual-free function table for non-blocking USB CDC serial transport.
// Backends supply a static constexpr UsbSerialOps instance and an optional ctx pointer.
struct UsbSerialOps {
    // True when USB CDC is enumerated / configured (and/or host DTR asserted).
    bool (*is_connected)(void* ctx) = nullptr;

    // Non-blocking single-byte pop from the RX ring buffer.
    // Returns true and stores the byte in `out` if data was available; false if empty.
    bool (*read_byte)(void* ctx, uint8_t& out) = nullptr;

    // Non-blocking / bounded write of up to `len` bytes into the TX ring buffer.
    // Returns the number of bytes accepted (may be < len if TX ring is full).
    size_t (*write)(void* ctx, const uint8_t* data, size_t len) = nullptr;

    // Hint backend to kick/flush queued TX bytes toward the host.
    void (*flush)(void* ctx) = nullptr;
};

struct UsbSerial {
    const UsbSerialOps* ops = nullptr;
    void* ctx = nullptr;

    [[nodiscard]] bool valid() const noexcept { return ops != nullptr; }

    [[nodiscard]] bool is_connected() const noexcept {
        return (ops && ops->is_connected) ? ops->is_connected(ctx) : false;
    }

    [[nodiscard]] bool read_byte(uint8_t& out) const noexcept {
        return (ops && ops->read_byte) ? ops->read_byte(ctx, out) : false;
    }

    size_t write(const uint8_t* data, size_t len) const noexcept {
        return (ops && ops->write) ? ops->write(ctx, data, len) : 0u;
    }

    void flush() const noexcept {
        if (ops && ops->flush) {
            ops->flush(ctx);
        }
    }
};

}  // namespace hal
