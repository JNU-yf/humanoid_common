/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file smpl_window.cpp
 * @brief 人体全身姿态窗口的 v1 校验和编解码
 */

#include "smpl_window.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

namespace motion_reference {
namespace {

const auto &schema = Register<SmplWindow>();

constexpr float kUnitTolerance = 1.0e-3F;

}  // namespace

std::string SmplWindow::Validate() const {
    if (joints.size() != kPositionValues || root_quat.size() != kQuaternionValues)
        return "invalid SMPL window shape";
    const auto finite = [](float x) { return std::isfinite(x); };
    if (!std::all_of(joints.begin(), joints.end(), finite) ||
        !std::all_of(root_quat.begin(), root_quat.end(), finite)) return "non-finite SMPL window values";
    for (int frame = 0; frame < kFrames; ++frame) {
        const float *q = &root_quat[frame * 4];
        const float norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (std::abs(norm - 1.0F) > kUnitTolerance) return "SMPL root orientation is not a unit quaternion";
    }
    return {};
}

void SmplWindow::Encode(nlohmann::json &metadata, Bytes &payload) const {
    if (joints.size() != kPositionValues || root_quat.size() != kQuaternionValues)
        throw std::runtime_error("invalid SMPL window shape");
    metadata = {{"frames", kFrames}, {"joints", kJoints}, {"fps", 1.0 / kFrameDt}};
    const auto n = joints.size() * sizeof(float);
    payload.resize(n + root_quat.size() * sizeof(float));
    std::memcpy(payload.data(), joints.data(), n);
    std::memcpy(payload.data() + n, root_quat.data(), root_quat.size() * sizeof(float));
}

SmplWindow SmplWindow::Decode(const nlohmann::json &meta, const unsigned char *data, std::size_t size) {
    if (meta.at("frames") != kFrames || meta.at("joints") != kJoints ||
        std::abs(meta.at("fps").get<double>() * kFrameDt - 1.0) > 1.0e-6)
        throw std::runtime_error("SMPL window shape differs from smpl_window/v1");
    if (size != (kPositionValues + kQuaternionValues) * sizeof(float))
        throw std::runtime_error("SMPL window payload size mismatch");
    SmplWindow result;
    result.joints.resize(kPositionValues);
    result.root_quat.resize(kQuaternionValues);
    const auto n = result.joints.size() * sizeof(float);
    std::memcpy(result.joints.data(), data, n);
    std::memcpy(result.root_quat.data(), data + n, size - n);
    return result;
}

}  // namespace motion_reference
