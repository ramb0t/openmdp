// SPDX-License-Identifier: MIT
// OpenMDP — Virtual USB CDC-ACM transport (in-memory loopback + optional localhost TCP server).

#pragma once

#include "hal/usb_hal.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>

namespace sim {

class MockUsbSerial {
public:
    MockUsbSerial() = default;
    ~MockUsbSerial();

    MockUsbSerial(const MockUsbSerial&) = delete;
    MockUsbSerial& operator=(const MockUsbSerial&) = delete;

    [[nodiscard]] hal::UsbSerial usb_serial() noexcept;

    // Loopback / test helpers
    void set_connected(bool connected) noexcept { connected_ = connected; }
    void inject_rx(std::string_view data);
    [[nodiscard]] std::string drain_tx();
    [[nodiscard]] std::string peek_tx() const;
    void clear();
    [[nodiscard]] size_t tx_size() const noexcept { return tx_buf_.size(); }
    [[nodiscard]] size_t rx_size() const noexcept { return rx_buf_.size(); }

    // Optional non-blocking 127.0.0.1 TCP server for live SCPI / NDJSON clients (e.g. nc)
    [[nodiscard]] bool start_tcp_server(uint16_t port);
    void stop_tcp_server();
    void poll_tcp();
    [[nodiscard]] bool tcp_enabled() const noexcept { return listen_fd_ >= 0; }

private:
    static bool ops_is_connected(void* ctx);
    static bool ops_read_byte(void* ctx, uint8_t& out);
    static size_t ops_write(void* ctx, const uint8_t* data, size_t len);
    static void ops_flush(void* ctx);

    void flush_tcp_tx();

    std::deque<uint8_t> rx_buf_{};
    std::string tx_buf_{};
    bool connected_ = true;

    int listen_fd_ = -1;
    int client_fd_ = -1;
};

}  // namespace sim
