/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_frame.cpp
 * @brief Encode and validate the existing depth camera profile.
 */
#include "depth_frame.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace perception::depth {
namespace {
void Validate(const nlohmann::json &h, const Profile &p) {
    if (h.at("version") != 1 || h.at("profile") != p.id || h.at("width") != p.width ||
        h.at("height") != p.height || h.at("dtype") != "float32le" || h.at("unit") != "m" ||
        h.at("distance") != "optical_z" || h.at("frame") != p.body + "/" + p.camera)
        throw std::runtime_error("depth profile mismatch");
    // Intrinsics and extrinsics are part of the wire contract, not trusted labels.
    if (!h.at("fovy_deg").is_number() || std::abs(h.at("fovy_deg").get<double>() - p.fovy) > 1e-6)
        throw std::runtime_error("depth FOV mismatch");
    if (h.at("camera_pos").size() != 3 || h.at("camera_xyaxes").size() != 6)
        throw std::runtime_error("depth pose size");
    for (int i = 0; i < 3; ++i)
        if (std::abs(h["camera_pos"][i].get<double>() - p.position[i]) > 1e-8)
            throw std::runtime_error("depth pose mismatch");
    for (int i = 0; i < 6; ++i)
        if (std::abs(h["camera_xyaxes"][i].get<double>() - p.axes[i]) > 1e-8)
            throw std::runtime_error("depth rotation mismatch");
}
}  // namespace

int Profile::Pixels() const {
    const auto finite = [](double x) { return std::isfinite(x); };
    if (width < 1 || height < 1 || width > 4096 || height > 4096 || id.empty() || body.empty() ||
        camera.empty() || !(fovy > 0 && fovy < 180) || !std::all_of(position.begin(), position.end(), finite) ||
        !std::all_of(axes.begin(), axes.end(), finite)) throw std::invalid_argument("invalid depth camera profile");
    return width * height;
}

Packet Encode(const Frame &f, const Profile &p) {
    return EncodeFrame(f, {{"version", 1}, {"profile", p.id}, {"width", p.width}, {"height", p.height},
        {"dtype", "float32le"}, {"unit", "m"}, {"distance", "optical_z"}, {"frame", p.body + "/" + p.camera},
        {"fovy_deg", p.fovy}, {"camera_pos", p.position},
        {"camera_xyaxes", p.axes}}, p.Pixels());
}

Frame Decode(const void *data, size_t size, const Profile &p) {
    return DecodeFrame(data, size, p.Pixels(), [&p](const auto &header) { Validate(header, p); });
}
}  // namespace perception::depth
