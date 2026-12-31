/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file stride_assist.h
 * @brief 后退和侧移时放大脚步，补偿跟踪策略迈步偏小
 */

#ifndef STRIDE_ASSIST_H
#define STRIDE_ASSIST_H

#include <cstdint>

#include <Eigen/Core>

#include "smpl_skeleton.h"

namespace pico_runtime {

/** @brief 脚踝离开站立位置的距离中，额外放大的比例；0 表示不放大 */
struct StrideGain {
    double back = 0.0;  ///< 后退时的前后方向
    double side = 0.0;  ///< 侧移时的左右方向
};

class StrideAssist {
public:
    explicit StrideAssist(StrideGain gain) : limit_(gain) {}

    void Reset();
    /** @brief 每个窗口调用一次，用最新一帧估计移动速度和站立时的脚踝位置 */
    void Update(const SmplPose &pose, int64_t now_ns);
    /** @brief 平移双腿膝、踝、脚的水平位置，对窗口内每一帧使用同一比例 */
    void Apply(JointPositions &joints) const;
    /** @brief 当前比例：前后、左右 */
    const Eigen::Vector2d &Gain() const { return gain_; }

private:
    StrideGain limit_;
    int64_t updated_ns_ = 0;
    Eigen::Vector2d position_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity_ = Eigen::Vector2d::Zero();
    Eigen::Matrix2d stance_ = Eigen::Matrix2d::Zero();  // Ankles at rest, one column per leg.
    Eigen::Vector2d gain_ = Eigen::Vector2d::Zero();
};

}  // namespace pico_runtime

#endif  // STRIDE_ASSIST_H
