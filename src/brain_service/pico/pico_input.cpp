/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_input.cpp
 * @brief PICO 头显上报的解析、设备选择和帧队列
 */

#include "pico_input.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <limits>
#include <system_error>
#include <utility>

#include <nlohmann/json.hpp>

namespace pico_runtime {

namespace {

using nlohmann::json;

constexpr std::size_t kQueueFrames = 64;  // 0.7 s at 90 Hz

const json *Member(const json &object, const char *key) {
    if (!object.is_object()) return nullptr;
    const auto found = object.find(key);
    return found == object.end() ? nullptr : &*found;
}

int64_t ReadTimestamp(const json *value) {
    if (!value || !value->is_number_integer()) return 0;
    if (value->is_number_unsigned() &&
        value->get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
        return 0;
    }
    return std::max<int64_t>(value->get<int64_t>(), 0);
}

// "x,y,z,qx,qy,qz,qw"
bool ReadPose(const json *value, Pose &pose) {
    if (!value || !value->is_string()) return false;
    const auto &text = value->get_ref<const std::string &>();
    const char *cursor = text.data();
    const char *const end = cursor + text.size();
    const auto skip_spaces = [&] {
        while (cursor < end && *cursor == ' ') ++cursor;
    };
    std::array<double, 7> numbers{};
    for (std::size_t i = 0; i < numbers.size(); ++i) {
        skip_spaces();
        const auto parsed = std::from_chars(cursor, end, numbers[i]);
        if (parsed.ec != std::errc{} || !std::isfinite(numbers[i])) return false;
        cursor = parsed.ptr;
        skip_spaces();
        if (i + 1 < numbers.size()) {
            if (cursor == end || *cursor != ',') return false;
            ++cursor;
        }
    }
    if (cursor != end) return false;
    pose.position = Eigen::Vector3d(numbers[0], numbers[1], numbers[2]);
    pose.orientation = Eigen::Quaterniond(numbers[6], numbers[3], numbers[4], numbers[5]);
    const double norm = pose.orientation.norm();
    if (norm < 0.9 || norm > 1.1) return false;
    pose.orientation.normalize();
    return true;
}

// A and B are on the right controller, X and Y on the left. All four at once are hard to press by accident.
bool FourButtons(const json *controllers) {
    for (const char *side : {"left", "right"}) {
        const json *controller = controllers ? Member(*controllers, side) : nullptr;
        for (const char *button : {"primaryButton", "secondaryButton"}) {
            const json *pressed = controller ? Member(*controller, button) : nullptr;
            if (!pressed || !pressed->is_boolean() || !pressed->get<bool>()) return false;
        }
    }
    return true;
}

InputState ReadController(const json &controller, bool legacy, Pose &pose) {
    const json *tracked = Member(controller, "isTracked");
    const json *flags = Member(controller, "trackingState");
    if (!tracked && !flags) {
        if (!legacy) return InputState::CONTROLLER_UNVERIFIED;
    } else {
        // Unity's InputTrackingState: bit 0 position, bit 1 rotation.
        const bool valid = tracked && tracked->is_boolean() && tracked->get<bool>() &&
            flags && flags->is_number_integer() && flags->get<int64_t>() >= 0 &&
            (flags->get<int64_t>() & 3) == 3;
        if (!valid) return InputState::CONTROLLER_LOST;
    }
    return ReadPose(Member(controller, "pose"), pose) ? InputState::TRACKING : InputState::CONTROLLER_LOST;
}

bool ReadHead(const json *head, Pose &pose) {
    const json *status = head ? Member(*head, "status") : nullptr;
    return status && status->is_number_integer() && status->get<int64_t>() > 0 &&
        ReadPose(Member(*head, "pose"), pose);
}

bool ReadBody(const json *body, BodyFrame &frame) {
    const json *joints = body ? Member(*body, "joints") : nullptr;
    if (!joints || !joints->is_array() || joints->size() != kBodyJoints) return false;
    const int64_t time = ReadTimestamp(Member(*body, "timeStampNs"));
    frame.body_ns = time > 0 ? time : frame.packet_ns;
    for (std::size_t i = 0; i < kBodyJoints; ++i) {
        const json &joint = (*joints)[i];
        const json *pose = Member(joint, "p");
        if (!ReadPose(pose ? pose : Member(joint, "pose"), frame.joints[i])) return false;
        frame.joint_ns[i] = ReadTimestamp(Member(joint, "t"));
    }
    return true;
}

}  // namespace

const char *Describe(InputState state) {
    switch (state) {
        case InputState::TRACKING: return "全身追踪正常";
        case InputState::NO_SERVER: return "未连接 RoboticsService";
        case InputState::NO_DEVICE: return "没有头显接入";
        case InputState::SEVERAL_DEVICES: return "接入了多台头显，请用 --device 指定序列号";
        case InputState::DEVICE_MISSING: return "指定的头显没有接入";
        case InputState::NO_PACKET: return "头显已接入，还没有收到数据";
        case InputState::BAD_PACKET: return "头显数据的格式不符";
        case InputState::WRONG_MODE: return "头显应用没有使用手柄输入";
        case InputState::UNFOCUSED: return "头显应用不在前台";
        case InputState::CONTROLLER_UNVERIFIED:
            return "手柄数据没有追踪状态字段（旧版头显应用），仿真中可加 --legacy-controller-sim";
        case InputState::CONTROLLER_LOST: return "手柄追踪丢失";
        case InputState::HEAD_LOST: return "头部追踪丢失";
        case InputState::BODY_LOST: return "全身追踪没有开启或已丢失";
        case InputState::STALE: return "头显数据中断";
    }
    return "未知状态";
}

Packet ParsePacket(std::string_view text, bool legacy_controllers) {
    Packet packet;
    BodyFrame &frame = packet.frame;
    json root = json::parse(text, nullptr, false);
    if (const json *function = Member(root, "functionName")) {
        const json *value = Member(root, "value");
        if (*function != "Tracking" || !value) return packet;
        json content = value->is_string() ?
            json::parse(value->get_ref<const std::string &>(), nullptr, false) : *value;
        root = std::move(content);
    }
    // Buttons do not depend on tracking: a stop must get through in an otherwise unusable packet.
    const json *controllers = Member(root, "Controller");
    packet.stop = FourButtons(controllers);
    frame.packet_ns = ReadTimestamp(Member(root, "timeStampNs"));
    if (frame.packet_ns == 0) return packet;

    const json *mode = Member(root, "Input");
    if (!mode || !mode->is_number_integer() || *mode != 1) {
        packet.state = InputState::WRONG_MODE;
        return packet;
    }
    const json *application = Member(root, "appState");
    const json *focus = application ? Member(*application, "focus") : nullptr;
    if (!focus || !focus->is_boolean() || !focus->get<bool>()) {
        packet.state = InputState::UNFOCUSED;
        return packet;
    }
    for (std::size_t side = 0; side < 2; ++side) {
        const json *controller = controllers ? Member(*controllers, side == 0 ? "left" : "right") : nullptr;
        packet.state = controller ?
            ReadController(*controller, legacy_controllers, frame.devices[1 + side]) : InputState::CONTROLLER_LOST;
        if (packet.state != InputState::TRACKING) return packet;
    }
    if (!ReadHead(Member(root, "Head"), frame.devices[0])) {
        packet.state = InputState::HEAD_LOST;
    } else if (!ReadBody(Member(root, "Body"), frame)) {
        packet.state = InputState::BODY_LOST;
    }
    return packet;
}

int64_t MonotonicNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

DeviceInput::DeviceInput(std::string device, bool legacy_controllers)
    : requested_(std::move(device)), legacy_controllers_(legacy_controllers) {}

void DeviceInput::Select() {
    selected_since_ = ++generation_;
    frames_.clear();
    selected_.clear();
    if (!server_) {
        state_ = InputState::NO_SERVER;
    } else if (!requested_.empty()) {
        if (devices_.count(requested_)) selected_ = requested_;
        state_ = selected_.empty() ? InputState::DEVICE_MISSING : InputState::NO_PACKET;
    } else {
        if (devices_.size() == 1) selected_ = *devices_.begin();
        state_ = devices_.empty() ? InputState::NO_DEVICE :
            selected_.empty() ? InputState::SEVERAL_DEVICES : InputState::NO_PACKET;
    }
}

void DeviceInput::SetServer(bool connected) {
    std::lock_guard<std::mutex> lock(mutex_);
    server_ = connected;
    // The loss is not reported per device. A new connection announces every headset again.
    if (!connected) devices_.clear();
    Select();
}

void DeviceInput::SetDevice(const std::string &id, bool present) {
    if (id.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const bool changed = present ? devices_.insert(id).second : devices_.erase(id) != 0;
    if (!changed) return;
    // Another headset must not interrupt the requested one.
    if (requested_.empty() || id == requested_) Select();
}

void DeviceInput::Receive(const std::string &id, std::string_view text, int64_t received_ns) {
    uint64_t generation = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (selected_.empty() || id != selected_) return;
        generation = generation_;
    }
    Packet packet = ParsePacket(text, legacy_controllers_);
    std::lock_guard<std::mutex> lock(mutex_);
    // Concurrent SDK callbacks can finish out of order. Honor a stop across a tracking loss
    // on the same connection, but never accept an event from a previous device selection.
    if (generation < selected_since_) return;
    stop_pressed_ = stop_pressed_ || packet.stop;
    if (generation != generation_) return;
    // An explicit loss may be followed by recovery before the consumer wakes up.
    // Discard both queued poses and the tracker's previous calibration, but keep the stop latch.
    if (state_ == InputState::TRACKING && packet.state != InputState::TRACKING) {
        frames_.clear();
        ++generation_;
    }
    state_ = packet.state;
    last_received_ns_ = received_ns;
    if (packet.state != InputState::TRACKING) return;
    packet.frame.received_ns = received_ns;
    packet.frame.generation = generation;
    if (frames_.size() == kQueueFrames) frames_.pop_front();
    frames_.push_back(std::move(packet.frame));
}

void DeviceInput::Restart() {
    std::lock_guard<std::mutex> lock(mutex_);
    frames_.clear();
    stop_pressed_ = false;
}

std::vector<BodyFrame> DeviceInput::Take(int64_t /* now_ns */) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frames_.empty()) taken_generation_ = generation_;
    std::vector<BodyFrame> taken(frames_.begin(), frames_.end());
    frames_.clear();
    return taken;
}

InputState DeviceInput::State(int64_t now_ns) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool receiving = !selected_.empty() && state_ != InputState::NO_PACKET;
    return receiving && now_ns - last_received_ns_ > kStaleNs ? InputState::STALE : state_;
}

bool DeviceInput::CanPublish(int64_t now_ns) const {
    std::lock_guard<std::mutex> lock(mutex_);
    // A disconnect or loss and recovery may also occur between Take and Predict's state check.
    return taken_generation_ == generation_ && state_ == InputState::TRACKING &&
        now_ns - last_received_ns_ <= kStaleNs;
}

bool DeviceInput::StopPressed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stop_pressed_;
}

}  // namespace pico_runtime
