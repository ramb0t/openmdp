// SPDX-License-Identifier: MIT
// OpenMDP — Virtual USB CDC-ACM transport (in-memory loopback + optional localhost TCP server).

#include "sim/mock_usb.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace sim {

namespace {

bool set_nonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

}  // namespace

MockUsbSerial::~MockUsbSerial() {
    stop_tcp_server();
}

hal::UsbSerial MockUsbSerial::usb_serial() noexcept {
    static constexpr hal::UsbSerialOps kOps{
        .is_connected = &MockUsbSerial::ops_is_connected,
        .read_byte = &MockUsbSerial::ops_read_byte,
        .write = &MockUsbSerial::ops_write,
        .flush = &MockUsbSerial::ops_flush,
    };
    return hal::UsbSerial{&kOps, this};
}

void MockUsbSerial::inject_rx(std::string_view data) {
    for (char c : data) {
        rx_buf_.push_back(static_cast<uint8_t>(c));
    }
}

std::string MockUsbSerial::drain_tx() {
    std::string out;
    out.swap(tx_buf_);
    return out;
}

std::string MockUsbSerial::peek_tx() const {
    return tx_buf_;
}

void MockUsbSerial::clear() {
    rx_buf_.clear();
    tx_buf_.clear();
}

bool MockUsbSerial::start_tcp_server(uint16_t port) {
    stop_tcp_server();

    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        std::perror("openmdp_sim: socket");
        return false;
    }

    int opt = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
    addr.sin_port = ::htons(port);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::perror("openmdp_sim: bind");
        ::close(fd);
        return false;
    }
    if (::listen(fd, 2) < 0) {
        std::perror("openmdp_sim: listen");
        ::close(fd);
        return false;
    }
    if (!set_nonblocking(fd)) {
        std::perror("openmdp_sim: fcntl(O_NONBLOCK)");
        ::close(fd);
        return false;
    }

    listen_fd_ = fd;
    return true;
}

void MockUsbSerial::stop_tcp_server() {
    if (client_fd_ >= 0) {
        ::close(client_fd_);
        client_fd_ = -1;
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
}

void MockUsbSerial::flush_tcp_tx() {
    if (client_fd_ < 0 || tx_buf_.empty()) {
        return;
    }
    while (!tx_buf_.empty()) {
        const ssize_t n = ::send(client_fd_, tx_buf_.data(), tx_buf_.size(), MSG_NOSIGNAL);
        if (n > 0) {
            tx_buf_.erase(0, static_cast<size_t>(n));
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        } else {
            ::close(client_fd_);
            client_fd_ = -1;
            tx_buf_.clear();
            break;
        }
    }
}

void MockUsbSerial::poll_tcp() {
    if (listen_fd_ < 0) {
        return;
    }

    // Accept pending connection if no active client
    if (client_fd_ < 0) {
        int cfd = ::accept(listen_fd_, nullptr, nullptr);
        if (cfd >= 0) {
            if (set_nonblocking(cfd)) {
                client_fd_ = cfd;
                tx_buf_.clear();
            } else {
                ::close(cfd);
            }
        }
    }

    if (client_fd_ < 0) {
        return;
    }

    // Read available host bytes into RX ring
    uint8_t tmp[256];
    for (;;) {
        const ssize_t n = ::recv(client_fd_, tmp, sizeof(tmp), 0);
        if (n > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                rx_buf_.push_back(tmp[i]);
            }
        } else if (n == 0) {
            // Peer closed cleanly
            ::close(client_fd_);
            client_fd_ = -1;
            break;
        } else {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                ::close(client_fd_);
                client_fd_ = -1;
            }
            break;
        }
    }

    flush_tcp_tx();
}

bool MockUsbSerial::ops_is_connected(void* ctx) {
    if (!ctx) {
        return false;
    }
    const auto& self = *static_cast<const MockUsbSerial*>(ctx);
    return (self.listen_fd_ >= 0) ? (self.client_fd_ >= 0) : self.connected_;
}

bool MockUsbSerial::ops_read_byte(void* ctx, uint8_t& out) {
    if (!ctx) {
        return false;
    }
    auto& self = *static_cast<MockUsbSerial*>(ctx);
    if (self.rx_buf_.empty()) {
        return false;
    }
    out = self.rx_buf_.front();
    self.rx_buf_.pop_front();
    return true;
}

size_t MockUsbSerial::ops_write(void* ctx, const uint8_t* data, size_t len) {
    if (!ctx || (!data && len > 0)) {
        return 0u;
    }
    auto& self = *static_cast<MockUsbSerial*>(ctx);
    self.tx_buf_.append(reinterpret_cast<const char*>(data), len);
    return len;
}

void MockUsbSerial::ops_flush(void* ctx) {
    if (!ctx) {
        return;
    }
    static_cast<MockUsbSerial*>(ctx)->flush_tcp_tx();
}

}  // namespace sim
