/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file camera_stream.cpp
 * @brief RGB 相机流帧的编解码
 */

#include "camera_stream.h"

#include <cmath>
#include <stdexcept>

#include "frame_stream.h"

namespace perception {
namespace {

constexpr int kVersion = 1;
constexpr const char *kKind = "camera";

constexpr std::size_t kHeaderBytes = 8192;
bool ValidStamp(const CameraFrame &frame) {
    return !frame.name.empty() && !frame.session.empty() && std::isfinite(frame.time) && frame.time >= 0 &&
        (frame.clock == "sim" || frame.clock == "robot");
}

bool ValidShape(int width, int height) {
    return width > 0 && height > 0 &&
        static_cast<std::size_t>(width) <= kCameraMaxPixels / static_cast<std::size_t>(height);
}

}  // namespace

std::size_t CameraMessageMaxBytes() { return 4 + kHeaderBytes + kCameraMaxPixels * 3; }

void EncodeCameraFrame(const CameraFrame &frame, std::vector<unsigned char> &packet) {
    if (!ValidStamp(frame) || !ValidShape(frame.width, frame.height) ||
        frame.rgb.size() != static_cast<std::size_t>(frame.width) * frame.height * 3) {
        throw std::runtime_error("invalid camera frame");
    }
    const nlohmann::json header{
        {"version", kVersion},
        {"kind", kKind},
        {"name", frame.name},
        {"clock", frame.clock},
        {"session", frame.session},
        {"time", frame.time},
        {"sequence", frame.sequence},
        {"width", frame.width},
        {"height", frame.height},
        {"encoding", "rgb8"},
    };
    WritePacket(header, frame.rgb.data(), frame.rgb.size(), kHeaderBytes, packet);
}

CameraFrame DecodeCameraFrame(const void *data, std::size_t size) {
    if (size > CameraMessageMaxBytes()) throw std::runtime_error("oversized camera frame");
    const PacketView parsed = ParsePacket(data, size, kHeaderBytes);
    const auto &header = parsed.header;
    if (header.at("kind") != kKind || header.at("version") != kVersion ||
        !header.at("sequence").is_number_unsigned())
        throw std::runtime_error("invalid camera frame header");
    for (const char *field : {"width", "height"}) {
        const auto &value = header.at(field);
        if (!value.is_number_unsigned() || value.get<uint64_t>() > kCameraMaxPixels)
            throw std::runtime_error("invalid camera dimension");
    }
    CameraFrame frame;
    frame.name = header.at("name").get<std::string>();
    frame.clock = header.at("clock").get<std::string>();
    frame.session = header.at("session").get<std::string>();
    frame.time = header.at("time").get<double>();
    frame.sequence = header.at("sequence").get<uint64_t>();
    frame.width = header.at("width").get<int>();
    frame.height = header.at("height").get<int>();
    if (header.at("encoding").get<std::string>() != "rgb8") {
        throw std::runtime_error("camera frame encoding is not rgb8");
    }
    if (!ValidStamp(frame) || !ValidShape(frame.width, frame.height)) {
        throw std::runtime_error("camera frame header is invalid");
    }
    const std::size_t bytes = static_cast<std::size_t>(frame.width) * frame.height * 3;
    if (parsed.bytes != bytes) throw std::runtime_error("camera frame size does not match its header");
    frame.rgb.assign(parsed.payload, parsed.payload + bytes);
    return frame;
}

CameraInput::CameraInput(const std::string &endpoint)
    : subscriber_(std::make_unique<PacketSubscriber>(endpoint, CameraMessageMaxBytes(), true)) {}

CameraInput::~CameraInput() = default;

bool CameraInput::Read(CameraFrame &frame, int timeout_ms) {
    return subscriber_->Read(timeout_ms, [&](const void *data, size_t size) { frame = DecodeCameraFrame(data, size); });
}

}  // namespace perception
