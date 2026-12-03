/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_frame.cpp
 * @brief Encode and validate the existing depth camera profile.
 */
#include "depth_frame.h"
#include <cmath>
#include <stdexcept>

namespace perception::depth {
namespace {
constexpr char kProfile[] = "g1-sdk-hiking-v1";
void Validate(const nlohmann::json &h) {
    if (h.at("version") != 1 || h.at("profile") != kProfile || h.at("width") != 64 ||
        h.at("height") != 36 || h.at("dtype") != "float32le" || h.at("unit") != "m" ||
        h.at("distance") != "optical_z" || h.at("frame") != "torso_link/rgbd_camera")
        throw std::runtime_error("depth profile mismatch");
    // Intrinsics and extrinsics are part of the wire contract, not trusted labels.
    const double pos[3] = {.0576235, .01753, .42987};
    const double axes[6] = {0, -1, 0, .738455340625884, 0, .674302387583723};
    if (!h.at("fovy_deg").is_number() || std::abs(h.at("fovy_deg").get<double>() - 58.29) > 1e-6)
        throw std::runtime_error("depth FOV mismatch");
    if (h.at("camera_pos").size() != 3 || h.at("camera_xyaxes").size() != 6)
        throw std::runtime_error("depth pose size");
    for (int i = 0; i < 3; ++i)
        if (std::abs(h["camera_pos"][i].get<double>() - pos[i]) > 1e-8)
            throw std::runtime_error("depth pose mismatch");
    for (int i = 0; i < 6; ++i)
        if (std::abs(h["camera_xyaxes"][i].get<double>() - axes[i]) > 1e-8)
            throw std::runtime_error("depth rotation mismatch");
}
}  // namespace

Packet Encode(const Frame &f) {
    return EncodeFrame(f, {{"version", 1}, {"profile", kProfile}, {"width", kWidth}, {"height", kHeight},
        {"dtype", "float32le"}, {"unit", "m"}, {"distance", "optical_z"}, {"frame", "torso_link/rgbd_camera"},
        {"fovy_deg", 58.29}, {"camera_pos", {.0576235, .01753, .42987}},
        {"camera_xyaxes", {0., -1., 0., .738455340625884, 0., .674302387583723}}}, kPixels);
}

Frame Decode(const void *data, size_t size) {
    return DecodeFrame(data, size, kPixels, Validate);
}
}  // namespace perception::depth
