/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file smpl_skeleton.h
 * @brief 由头显上报的关节姿态重建 SMPL 人体姿态，判断操作者是否站直
 */

#ifndef SMPL_SKELETON_H
#define SMPL_SKELETON_H

#include <array>

#include <Eigen/Geometry>

#include "pico_input.h"

namespace pico_runtime {

using JointPositions = Eigen::Matrix<double, 3, kBodyJoints>;

/** @brief 人体姿态，坐标系 x 前、y 左、z 上 */
struct SmplPose {
    Eigen::Quaterniond root = Eigen::Quaterniond::Identity();  ///< 盆骨朝向，单位四元数表示直立且面向 x 轴
    Eigen::Vector3d pelvis = Eigen::Vector3d::Zero();          ///< 盆骨位置 (m)
    /// 盆骨坐标系中的关节位置 (m)，SMPL 顺序，22、23 为拇指指尖；带有 SmplWindow::joints 所述的偏移，0 号不在原点
    JointPositions joints = JointPositions::Zero();
};

/** @brief 用关节朝向和固定骨架重建姿态；上报的关节位置里只用盆骨 */
SmplPose Reconstruct(const std::array<Pose, kBodyJoints> &joints);

/** @brief 水平朝向 (rad) */
double Heading(const Eigen::Quaterniond &orientation);

/** @brief 由上报的关节位置判断的站姿 */
struct Stance {
    bool measurable = false;     ///< 左右腿长合理且接近；不合理时其余字段无意义
    double thigh_upright = 0.0;  ///< 更斜的一侧大腿与竖直方向夹角的余弦
    double pelvis_height = 0.0;  ///< 盆骨高出较低脚踝的高度与腿长之比

    // 实测站立时不低于 0.80 和 1.01，坐姿为 -0.08 和 0.60
    static constexpr double kThighUpright = 0.7;
    static constexpr double kPelvisHeight = 0.9;

    bool Standing() const {
        return measurable && thigh_upright >= kThighUpright && pelvis_height >= kPelvisHeight;
    }
};

Stance MeasureStance(const std::array<Pose, kBodyJoints> &joints);

}  // namespace pico_runtime

#endif  // SMPL_SKELETON_H
