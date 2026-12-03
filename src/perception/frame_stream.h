/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file frame_stream.h
 * @brief Stamped float frames and asynchronous, time-aligned perception input.
 */
#ifndef FRAME_STREAM_H
#define FRAME_STREAM_H

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace perception {
struct FrameStamp {
    double time = 0;
    uint64_t sequence = 0;
    std::string session;
    std::string clock;
};
struct Frame : FrameStamp {
    std::vector<float> values;
};

// A little-endian header length, UTF-8 JSON, then packed float32 values.
// A modality supplies and validates its geometry and coordinate frame.
using Packet = std::vector<unsigned char>;
using Validator = std::function<void(const nlohmann::json &)>;
struct PacketView {
    nlohmann::json header;
    const unsigned char *payload;
    size_t bytes;
};
// The view borrows the input buffer. Each modality enforces its own protocol limits.
PacketView ParsePacket(const void *data, size_t size, size_t max_header);
void WritePacket(const nlohmann::json &header, const void *data, size_t bytes,
    size_t max_header, Packet &packet);
Packet EncodeFrame(const Frame &frame, nlohmann::json header, size_t elements);
Frame DecodeFrame(const void *data, size_t size, size_t elements, const Validator &validate);

// XPUB with an empty subscription prefix; use and destroy it on its owning thread.
class FramePublisher {
public:
    FramePublisher(void *zmq_context, const std::string &endpoint);
    ~FramePublisher();
    FramePublisher(const FramePublisher &) = delete;
    FramePublisher &operator=(const FramePublisher &) = delete;
    bool HasSubscribers();
    void Send(const Packet &packet);

private:
    void *socket_;
    bool subscribed_ = false;
};

// Single-threaded SUB. The callback borrows the message for the duration of Read.
class PacketSubscriber {
public:
    PacketSubscriber(const std::string &endpoint, size_t max_bytes, bool latest_only);
    ~PacketSubscriber();
    PacketSubscriber(const PacketSubscriber &) = delete;
    PacketSubscriber &operator=(const PacketSubscriber &) = delete;
    bool Read(int timeout_ms, const std::function<void(const void *, size_t)> &consume);
private:
    void *context_ = nullptr;
    void *socket_ = nullptr;
    size_t max_bytes_;
    int timeout_ms_ = -1;
};

struct Window {
    size_t count = 1;
    double spacing_s = 0;
};

class FrameReceiver {
public:
    using Clock = std::chrono::steady_clock;
    using Decoder = std::function<Frame(const void *, size_t)>;
    struct Reading {
        std::string error;
        // A recent causal frame may exist even when the requested history has gaps.
        std::optional<Clock::time_point> captured_at;
    };

    FrameReceiver(const std::string &endpoint, Decoder decode, double timeout_s,
        size_t max_packet_bytes = 16384, size_t history_capacity = 128);
    ~FrameReceiver();
    // Writes oldest to newest, only on success. Pass nullptr to check readiness.
    Reading Read(double time, const std::string &clock, Window window,
        std::vector<float> *output = nullptr, FrameStamp *latest = nullptr) const;
    nlohmann::json Status() const;

private:
    struct Sample {
        Frame frame;
        Clock::time_point received_at;
    };
    void Loop(const std::string &endpoint);
    Decoder decode_;
    double timeout_;
    size_t max_packet_bytes_, capacity_;
    std::atomic<bool> stop_{false};
    mutable std::mutex mutex_;
    std::deque<Sample> frames_;
    std::string error_ = "no frames received";
    uint64_t rejected_ = 0;
    std::thread thread_;
};
}  // namespace perception
#endif  // FRAME_STREAM_H
