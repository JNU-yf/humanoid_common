/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file stride_assist.cpp
 * @brief 后退和侧移时放大脚步，补偿跟踪策略迈步偏小
 */

#include "stride_assist.h"

#include <algorithm>
#include <cmath>

namespace pico_runtime {

namespace {

constexpr int kKnee = 4;  // Left; the right joint follows.
constexpr int kAnkle = 7;
constexpr int kFoot = 10;
constexpr double kLongestShift = 0.15;     // m
constexpr double kMidlineDistance = 0.07;  // m; an ankle is not shifted closer to the midline.
constexpr double kStillSpeed = 0.06;       // m/s

double SmoothStep(double value) {
    const double x = std::clamp(value, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

// Horizontal position of an ankle relative to the pelvis. The joints carry an offset that is constant in the world,
// so in the frame of the root it turns with the heading.
Eigen::Vector2d Ankle(const JointPositions &joints, int leg) {
    return (joints.col(kAnkle + leg) - joints.col(0)).head<2>();
}

// 1 with both ankles at the same height, 0 when one is lifted.
double FeetDown(const JointPositions &joints) {
    return SmoothStep((0.14 - std::abs(joints(2, kAnkle) - joints(2, kAnkle + 1))) / 0.1);
}

}  // namespace

void StrideAssist::Reset() { *this = StrideAssist(limit_); }

void StrideAssist::Update(const SmplPose &pose, int64_t now_ns) {
    if (updated_ns_ != 0 && (now_ns <= updated_ns_ || now_ns - updated_ns_ > kStaleNs)) Reset();
    Eigen::Matrix2d ankles;
    ankles << Ankle(pose.joints, 0), Ankle(pose.joints, 1);
    const Eigen::Vector2d position = pose.pelvis.head<2>();
    if (updated_ns_ == 0) {
        stance_ = ankles;
    } else {
        const double dt = static_cast<double>(now_ns - updated_ns_) * 1.0e-9;
        velocity_ += (1.0 - std::exp(-dt / 0.15)) * ((position - position_) / dt - velocity_);
        if (velocity_.norm() < kStillSpeed && FeetDown(pose.joints) > 0.9) {
            stance_ += (1.0 - std::exp(-dt)) * (ankles - stance_);
        }
    }
    position_ = position;
    updated_ns_ = now_ns;
    const Eigen::Vector2d local = Eigen::Rotation2Dd(-Heading(pose.root)) * velocity_;
    const auto fade = [](double speed) { return SmoothStep((speed - 0.05) / 0.15); };
    gain_ = Eigen::Vector2d(limit_.back * fade(-local.x()), limit_.side * fade(std::abs(local.y())));
}

void StrideAssist::Apply(JointPositions &joints) const {
    if (gain_.isZero(0.0)) return;
    for (int leg = 0; leg < 2; ++leg) {
        const double outward = leg == 0 ? 1.0 : -1.0;
        const Eigen::Vector2d ankle = Ankle(joints, leg);
        Eigen::Vector2d shift = gain_.cwiseProduct(ankle - stance_.col(leg))
            .cwiseMax(-kLongestShift).cwiseMin(kLongestShift);
        const double room = std::max(0.0, outward * ankle.y() - kMidlineDistance);
        shift.y() = outward * std::max(outward * shift.y(), -room);
        joints.block<2, 1>(0, kKnee + leg) += 0.5 * shift;
        joints.block<2, 1>(0, kAnkle + leg) += shift;
        joints.block<2, 1>(0, kFoot + leg) += shift;
    }
}

}  // namespace pico_runtime
