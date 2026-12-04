/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file frame_stream.cpp
 * @brief Perception packet framing, asynchronous subscription and causal history lookup.
 */
#include "frame_stream.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <zmq.h>

namespace perception {
namespace {
constexpr size_t kHistoryCapacity = 128;
constexpr size_t kHeaderLimit = 4096;
constexpr double kEpsilon = 1e-8;

void CheckStamp(const Frame &f) {
    if (!std::isfinite(f.time) || f.time < 0 || f.session.empty() ||
        (f.clock != "sim" && f.clock != "robot"))
        throw std::runtime_error("invalid perception clock/session");
}
}  // namespace

void WritePacket(const nlohmann::json &header, const void *data, size_t bytes,
    size_t max_header, Packet &packet) {
    const std::string json = header.dump();
    if (json.size() > max_header || json.size() > std::numeric_limits<uint32_t>::max() ||
        bytes > std::numeric_limits<size_t>::max() - 4 - json.size() || (!data && bytes))
        throw std::runtime_error("invalid perception packet size");
    packet.resize(4 + json.size() + bytes);
    for (int i = 0; i < 4; ++i) packet[i] = (json.size() >> (8 * i)) & 255;
    std::memcpy(packet.data() + 4, json.data(), json.size());
    if (bytes) std::memcpy(packet.data() + 4 + json.size(), data, bytes);
}

PacketView ParsePacket(const void *data, size_t size, size_t max_header) {
    if (!data || size < 4) throw std::runtime_error("short perception packet");
    const auto *p = static_cast<const unsigned char *>(data);
    uint32_t n = 0;
    for (int i = 0; i < 4; ++i) n |= uint32_t(p[i]) << (8 * i);
    if (n > max_header || n > size - 4) throw std::runtime_error("invalid perception header size");
    return {nlohmann::json::parse(p + 4, p + 4 + n), p + 4 + n, size - 4 - n};
}

Packet EncodeFrame(const Frame &f, nlohmann::json header, size_t elements) {
    CheckStamp(f);
    if (elements == 0 || f.values.size() != elements)
        throw std::runtime_error("perception frame size mismatch");
    header.update(nlohmann::json{{"clock", f.clock}, {"time", f.time},
        {"sequence", f.sequence}, {"session", f.session}});
    Packet packet;
    WritePacket(header, f.values.data(), elements * sizeof(float), kHeaderLimit, packet);
    return packet;
}

Frame DecodeFrame(const void *data, size_t size, size_t elements, const Validator &validate) {
    const auto packet = ParsePacket(data, size, kHeaderLimit);
    if (packet.bytes % sizeof(float) || packet.bytes / sizeof(float) != elements || !elements)
        throw std::runtime_error("perception packet length mismatch");
    const auto &header = packet.header;
    validate(header);
    if (!header.at("sequence").is_number_unsigned())
        throw std::runtime_error("perception sequence must be unsigned");
    Frame f{{header.at("time").get<double>(), header.at("sequence").get<uint64_t>(),
        header.at("session").get<std::string>(), header.at("clock").get<std::string>()}, {}};
    CheckStamp(f);
    f.values.resize(elements);
    std::memcpy(f.values.data(), packet.payload, packet.bytes);
    return f;
}

FramePublisher::FramePublisher(void *context, const std::string &endpoint)
    : socket_(zmq_socket(context, ZMQ_XPUB)) {
    const int linger = 0, hwm = 2;
    if (!socket_ || zmq_setsockopt(socket_, ZMQ_LINGER, &linger, sizeof(linger)) ||
        zmq_setsockopt(socket_, ZMQ_SNDHWM, &hwm, sizeof(hwm)) || zmq_bind(socket_, endpoint.c_str())) {
        const std::string error = zmq_strerror(zmq_errno());
        if (socket_) zmq_close(socket_);
        throw std::runtime_error("perception publisher bind failed: " + error);
    }
}

FramePublisher::~FramePublisher() { zmq_close(socket_); }

bool FramePublisher::HasSubscribers() {
    unsigned char event;
    int size;
    while ((size = zmq_recv(socket_, &event, 1, ZMQ_DONTWAIT)) >= 0)
        if (size == 1) subscribed_ = event != 0;
    return subscribed_;
}

void FramePublisher::Send(const Packet &packet) {
    zmq_send(socket_, packet.data(), packet.size(), ZMQ_DONTWAIT);
}

PacketSubscriber::PacketSubscriber(const std::string &endpoint, size_t max_bytes, bool latest_only)
    : max_bytes_(max_bytes) {
    if (endpoint.empty() || !max_bytes || max_bytes > static_cast<size_t>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("invalid perception subscription");
    context_ = zmq_ctx_new();
    socket_ = context_ ? zmq_socket(context_, ZMQ_SUB) : nullptr;
    const int linger = 0, queue = latest_only ? 1 : 16;
    const int64_t limit = static_cast<int64_t>(max_bytes);
    if (!socket_ || zmq_setsockopt(socket_, ZMQ_LINGER, &linger, sizeof(linger)) ||
        zmq_setsockopt(socket_, latest_only ? ZMQ_CONFLATE : ZMQ_RCVHWM, &queue, sizeof(queue)) ||
        zmq_setsockopt(socket_, ZMQ_MAXMSGSIZE, &limit, sizeof(limit)) ||
        zmq_setsockopt(socket_, ZMQ_SUBSCRIBE, "", 0) || zmq_connect(socket_, endpoint.c_str())) {
        const std::string error = zmq_strerror(zmq_errno());
        if (socket_) zmq_close(socket_);
        if (context_) zmq_ctx_term(context_);
        throw std::runtime_error("perception subscribe failed: " + error);
    }
}

PacketSubscriber::~PacketSubscriber() {
    zmq_close(socket_);
    zmq_ctx_term(context_);
}

bool PacketSubscriber::Read(int timeout_ms, const std::function<void(const void *, size_t)> &consume) {
    if (timeout_ms < 0) throw std::invalid_argument("negative perception timeout");
    if (timeout_ms != timeout_ms_) {
        if (zmq_setsockopt(socket_, ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms)))
            throw std::runtime_error(zmq_strerror(zmq_errno()));
        timeout_ms_ = timeout_ms;
    }
    zmq_msg_t msg;
    if (zmq_msg_init(&msg)) throw std::runtime_error(zmq_strerror(zmq_errno()));
    struct Close {
        zmq_msg_t &msg;
        ~Close() { zmq_msg_close(&msg); }
    } close{msg};
    if (zmq_msg_recv(&msg, socket_, 0) < 0) {
        if (zmq_errno() == EAGAIN || zmq_errno() == EINTR) return false;
        throw std::runtime_error(zmq_strerror(zmq_errno()));
    }
    if (zmq_msg_size(&msg) > max_bytes_) throw std::runtime_error("oversized perception packet");
    consume(zmq_msg_data(&msg), zmq_msg_size(&msg));
    return true;
}

FrameReceiver::FrameReceiver(const std::string &endpoint, Decoder decode, double timeout_s,
    size_t max_packet_bytes, size_t history_capacity)
    : decode_(std::move(decode)), timeout_(timeout_s), max_packet_bytes_(max_packet_bytes), capacity_(history_capacity) {
    if (!decode_ || !capacity_ || capacity_ > kHistoryCapacity || !std::isfinite(timeout_) || timeout_ <= 0 ||
        !max_packet_bytes_ || max_packet_bytes_ > static_cast<size_t>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("invalid perception receiver settings");
    thread_ = std::thread([this, endpoint] { Loop(endpoint); });
}

FrameReceiver::~FrameReceiver() {
    stop_ = true;
    thread_.join();
}

void FrameReceiver::Loop(const std::string &endpoint) {
    try {
        PacketSubscriber sub(endpoint, max_packet_bytes_, false);
        while (!stop_) {
            sub.Read(25, [this](const void *data, size_t size) {
                try {
                    auto frame = decode_(data, size);
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!frames_.empty()) {
                        const auto &last = frames_.back().frame;
                        if (frame.session != last.session || frame.clock != last.clock || frame.time < last.time - .1)
                            frames_.clear();
                        else if (frame.sequence <= last.sequence || frame.time <= last.time ||
                            frame.values.size() != last.values.size())
                            throw std::runtime_error("inconsistent perception frame");
                    }
                    frames_.push_back({std::move(frame), Clock::now()});
                    if (frames_.size() > capacity_) frames_.pop_front();
                    error_.clear();
                } catch (const std::exception &e) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++rejected_;
                    error_ = e.what();
                }
            });
        }
    } catch (const std::exception &e) {
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = e.what();
    }
}

FrameReceiver::Reading FrameReceiver::Read(double time, const std::string &clock, Window window,
    std::vector<float> *output, FrameStamp *latest) const {
    if (!window.count || window.count > capacity_ || !std::isfinite(window.spacing_s) ||
        window.spacing_s < 0 || (window.count > 1 && window.spacing_s == 0))
        throw std::invalid_argument("invalid perception history window");
    std::lock_guard<std::mutex> lock(mutex_);
    if (!error_.empty()) return {error_, {}};
    if (frames_.empty()) return {"empty perception history", {}};
    if (frames_.back().frame.clock != clock) return {"perception/state clock domains differ", {}};
    if (!std::isfinite(time) || frames_.back().frame.time - time > .1)
        return {"perception/state timestamps differ", {}};
    auto it = std::find_if(frames_.rbegin(), frames_.rend(), [time](const Sample &sample) {
        return sample.frame.time <= time + kEpsilon;
    });
    if (it == frames_.rend() || time - it->frame.time > timeout_)
        return {"perception/state timestamps differ", {}};
    const auto now = Clock::now();
    if (std::chrono::duration<double>(now - it->received_at).count() > timeout_)
        return {"perception stream stale", {}};
    const auto captured = std::min(it->received_at, now - std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(std::max(0.0, time - it->frame.time))));
    std::array<const Sample *, kHistoryCapacity> selected;
    for (size_t i = window.count; i-- > 0;) {
        const double target = time - (window.count - 1 - i) * window.spacing_s;
        while (it != frames_.rend() && it->frame.time > target + kEpsilon) ++it;
        if (it == frames_.rend()) return {"perception history warming up", captured};
        if (target - it->frame.time > timeout_) return {"perception history gap", captured};
        selected[i] = &*it;
    }
    if (output) {
        const size_t width = selected[0]->frame.values.size();
        output->resize(window.count * width);
        for (size_t i = 0; i < window.count; ++i) {
            const auto &v = selected[i]->frame.values;
            std::copy(v.begin(), v.end(), output->begin() + i * width);
        }
    }
    if (latest) *latest = selected[window.count - 1]->frame;
    return {{}, captured};
}

nlohmann::json FrameReceiver::Status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {{"frames", frames_.size()}, {"rejected", rejected_}, {"error", error_},
        {"age_s", frames_.empty() ? -1 : std::chrono::duration<double>(Clock::now() - frames_.back().received_at).count()},
        {"fps", frames_.size() < 2 ? 0 : (frames_.size() - 1) / (frames_.back().frame.time - frames_.front().frame.time)},
        {"capture_time", frames_.empty() ? 0 : frames_.back().frame.time}};
}
}  // namespace perception
