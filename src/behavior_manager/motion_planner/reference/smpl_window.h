/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file smpl_window.h
 * @brief 人体全身姿态窗口：SMPL 24 关节点位置和根朝向
 */

#ifndef SMPL_WINDOW_H
#define SMPL_WINDOW_H

#include <cstddef>
#include <string>
#include <vector>

#include "reference.h"

namespace motion_reference {

// Ten frames 20 ms apart, oldest first. The tracker follows the oldest one and looks
// ahead at the others, and holds the window until the next one arrives.
// Another window shape or joint order is another version.
struct SmplWindow {
    static constexpr const char *kType = "smpl_window/v1";
    static constexpr int kFrames = 10;
    static constexpr int kJoints = 24;
    static constexpr double kFrameDt = 0.02;
    static constexpr int kPositionValues = kFrames * kJoints * 3;
    static constexpr int kQuaternionValues = kFrames * 4;

    // kFrames x kJoints x 3 [m], in the frame of the root: x forward, y left, z up.
    // SMPL order: 0 pelvis, 1/2 hips, 4/5 knees, 7/8 ankles, 10/11 feet, 15 head,
    // 18/19 elbows, 20/21 wrists, 22/23 thumb tips; the left side comes first.
    // The origin is not the pelvis. As in the encoder's training data, joint i is conj(r) * (p_i - p_0 + o):
    // p are the positions and r is the root orientation in the z-up world frame of the publisher, and
    // o = (-0.351, -0.003, 0.012) is the pelvis of the SMPL rest pose, which does not turn with the root.
    std::vector<float> joints;
    // kFrames x 4 (wxyz), root orientation in the world frame of the robot's base_quat.
    // The identity is an upright root that faces +x.
    std::vector<float> root_quat;

    Timing Schedule() const { return {kFrameDt, 0.1, 1}; }
    std::string Validate() const;
    void Encode(nlohmann::json &metadata, Bytes &payload) const;
    static SmplWindow Decode(const nlohmann::json &metadata, const unsigned char *data, std::size_t size);
};

}  // namespace motion_reference

#endif  // SMPL_WINDOW_H
