/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_tcp.cpp
 * @brief 接收单台 XRoboToolkit 头显的数据，复用 SDK 路径的追踪检查和帧队列
 */

#include "pico_tcp.h"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>

namespace pico_runtime {
namespace {

constexpr uint16_t kPort = 63901;
constexpr int64_t kIdleNs = 30'000'000'000;  // Unity sends a heartbeat every 10 s even with tracking off.
constexpr int64_t kHandshakeNs = 3'000'000'000;
constexpr std::size_t kHeader = 6;
constexpr std::size_t kTrailer = 9;
constexpr std::size_t kMaxPayload = 16351;  // Same upper bound as the SDK's NUL-terminated JSON.

in_addr Address(const std::string &ip) {
    in_addr result{};
    if (inet_pton(AF_INET, ip.c_str(), &result) != 1 || result.s_addr == INADDR_ANY ||
        result.s_addr == INADDR_BROADCAST || IN_MULTICAST(ntohl(result.s_addr))) {
        throw std::runtime_error("PICO TCP requires a specific IPv4 address: " + ip);
    }
    return result;
}

struct Socket {
    int fd = -1;
    Socket() = default;
    Socket(const Socket &) = delete;
    Socket &operator=(const Socket &) = delete;
    ~Socket() { Close(); }
    void Close() {
        if (fd >= 0) close(fd);
        fd = -1;
    }
};

class TcpHeadset final : public DeviceInput {
public:
    TcpHeadset(const std::string &ip, const std::string &peer, const std::string &device, bool legacy)
        : DeviceInput(device, legacy), peer_(peer.empty() ? in_addr{} : Address(peer)), requested_(device) {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr = Address(ip);
        address.sin_port = htons(kPort);
        listener_.fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        const int reuse = 1;
        if (listener_.fd < 0 || setsockopt(listener_.fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) ||
            bind(listener_.fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) || listen(listener_.fd, 2)) {
            throw std::system_error(errno, std::generic_category(), "PICO TCP listen " + ip + ":63901");
        }
        SetServer(true);
        worker_ = std::thread(&TcpHeadset::Run, this);
    }

    ~TcpHeadset() override {
        stopping_ = true;
        worker_.join();
    }

private:
    void Accept() {
        sockaddr_in remote{};
        socklen_t size = sizeof(remote);
        const int fd = accept4(listener_.fd, reinterpret_cast<sockaddr *>(&remote), &size,
            SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (fd < 0) return;
        // Never queue a second headset's old poses for playback after the active one disconnects.
        if (client_.fd >= 0 || (peer_.s_addr && peer_.s_addr != remote.sin_addr.s_addr)) {
            close(fd);
            return;
        }
        client_.fd = fd;
        deadline_ = MonotonicNs() + kHandshakeNs;
    }

    void Disconnect() {
        if (!id_.empty()) SetDevice(id_, false);
        id_.clear();
        client_.Close();
        used_ = 0;
        need_ = kHeader;
    }

    bool Dispatch(uint8_t command, std::string_view text) {
        if (text.empty() || text.find('\0') != text.npos) return false;
        if (id_.empty()) {
            const auto end = text.find('|');
            if (command != 0x19 || end == 0 || end >= 32 || text.substr(end) != "|-1") return false;
            if (!requested_.empty() && text.substr(0, end) != requested_) return false;
            id_ = text.substr(0, end);
            SetDevice(id_, true);
            return true;
        }
        switch (command) {
            case 0x23: return text == id_;  // Heartbeat.
            case 0x6c: return text.find('|') == id_.size() && text.substr(0, id_.size()) == id_;  // Version.
            case 0x6d:
                Receive(id_, text, MonotonicNs());
                return true;
            default: return false;
        }
    }

    // Unity PackageHandle.Pack: 3F, command, LE32 size, UTF-8 payload, timestamp, A5.
    // Read only to the next boundary so a partial or coalesced send cannot mix two frames.
    bool Read() {
        const auto count = recv(client_.fd, bytes_.data() + used_, need_ - used_, 0);
        if (count < 0) return errno == EAGAIN || errno == EINTR;
        if (count == 0) return false;
        if (used_ == 0) deadline_ = MonotonicNs() + kStaleNs;
        used_ += count;
        if (used_ < need_) return true;
        if (need_ == kHeader) {
            const uint32_t n = bytes_[2] | (bytes_[3] << 8) | (bytes_[4] << 16) |
                (static_cast<uint32_t>(bytes_[5]) << 24);
            if (bytes_[0] != 0x3f || n > kMaxPayload) return false;
            need_ += n + kTrailer;
            return true;
        }
        const auto *data = reinterpret_cast<const char *>(bytes_.data() + kHeader);
        if (bytes_[need_ - 1] != 0xa5 || !Dispatch(bytes_[1], {data, need_ - kHeader - kTrailer})) return false;
        used_ = 0;
        need_ = kHeader;
        deadline_ = MonotonicNs() + kIdleNs;
        return true;
    }

    void Run() {
        while (!stopping_) {
            pollfd fds[] = {{listener_.fd, POLLIN, 0}, {client_.fd, POLLIN, 0}};
            if (poll(fds, 2, 50) < 0) {
                if (errno == EINTR) continue;
                break;
            }
            if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) break;
            if (client_.fd >= 0 && (MonotonicNs() >= deadline_ ||
                (fds[1].revents & (POLLERR | POLLHUP | POLLNVAL)) || ((fds[1].revents & POLLIN) && !Read()))) {
                Disconnect();
            }
            if (fds[0].revents & POLLIN) Accept();
        }
        SetServer(false);
    }

    const in_addr peer_;
    const std::string requested_;
    Socket listener_;
    Socket client_;
    std::string id_;
    int64_t deadline_ = 0;
    std::array<uint8_t, kHeader + kMaxPayload + kTrailer> bytes_{};
    std::size_t used_ = 0;
    std::size_t need_ = kHeader;
    std::atomic<bool> stopping_{false};
    std::thread worker_;
};

}  // namespace

std::unique_ptr<BodyInput> OpenTcpHeadset(const std::string &address, const std::string &peer,
        const std::string &device, bool legacy_controllers) {
    return std::make_unique<TcpHeadset>(address, peer, device, legacy_controllers);
}

}  // namespace pico_runtime
