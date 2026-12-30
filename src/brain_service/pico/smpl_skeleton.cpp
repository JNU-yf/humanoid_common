/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file smpl_skeleton.cpp
 * @brief 由头显上报的关节姿态重建 SMPL 人体姿态，判断操作者是否站直
 */

#include "smpl_skeleton.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace pico_runtime {

namespace {

// Rest positions (m, y up) of SMPL-X joints 0-21 and of both thumb tips (39, 54), the skeleton SONIC
// was trained with: gear_sonic/data/human/human_joints_info.pkl in NVIDIA's GR00T-WholeBodyControl.
constexpr double kRest[kBodyJoints][3] = {
    {0.00312326057, -0.351407468, 0.0120365508},
    {0.0613126531, -0.444170952, -0.0139646353},
    {-0.0601442158, -0.455315471, -0.0092138201},
    {0.000360562059, -0.241516858, -0.0155810807},
    {0.11600811, -0.822924376, -0.0233606994},
    {-0.104354173, -0.817695558, -0.0260377023},
    {0.00980826095, -0.109663606, -0.0215210654},
    {0.0725546628, -1.22598386, -0.055236645},
    {-0.0889373645, -1.22842336, -0.0462299734},
    {-0.00152215292, -0.0574284494, 0.00692583201},
    {0.119811967, -1.2839812, 0.0629796833},
    {-0.127749771, -1.28675175, 0.0728190243},
    {-0.0136866113, 0.107738607, -0.0246895105},
    {0.0448420048, 0.0275152735, -0.000294650905},
    {-0.0492170788, 0.0269102231, -0.00647406979},
    {0.0110968733, 0.268190414, -0.00395224523},
    {0.164081037, 0.0852432996, -0.0157555901},
    {-0.151794821, 0.0804346725, -0.0191425979},
    {0.41820389, 0.0130927814, -0.0582144447},
    {-0.422944367, 0.0439421907, -0.0456096828},
    {0.670190632, 0.0363140106, -0.060686525},
    {-0.672211826, 0.0394096449, -0.0609348677},
    {0.748365223, 0.0141535439, 0.005425571},
    {-0.748365939, 0.0141541166, 0.00542560499},
};
constexpr std::array<int, kBodyJoints> kParents = {
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 21};

// Hip to knee to ankle (m), averaged over both sides; 0 when no human has such legs.
double LegLength(const std::array<Pose, kBodyJoints> &joints) {
    std::array<double, 2> length{};
    for (std::size_t side = 0; side < length.size(); ++side) {
        const Eigen::Vector3d &knee = joints[4 + side].position;
        length[side] = (joints[1 + side].position - knee).norm() + (joints[7 + side].position - knee).norm();
    }
    const double mean = 0.5 * (length[0] + length[1]);
    const bool plausible = mean > 0.5 && mean < 1.2 && std::abs(length[0] - length[1]) <= 0.1 * mean;
    return plausible ? mean : 0.0;
}

}  // namespace

SmplPose Reconstruct(const std::array<Pose, kBodyJoints> &joints) {
    // The same steps as compute_human_joints() of the released SONIC teleoperation. The headset's
    // joint frames are turned by 180 degrees about y against SMPL's.
    const Eigen::Quaterniond half_turn(0.0, 0.0, 1.0, 0.0);
    const Eigen::Quaterniond z_up(std::sqrt(0.5), std::sqrt(0.5), 0.0, 0.0);
    const Eigen::Quaterniond smpl_axes(0.5, 0.5, 0.5, 0.5);  // From x forward, z up to SMPL's z forward, y up.
    const Eigen::Quaterniond forward_x(std::sqrt(0.5), 0.0, 0.0, -std::sqrt(0.5));

    std::array<Eigen::Matrix3d, kBodyJoints> rotations;
    JointPositions positions;
    for (std::size_t i = 0; i < kBodyJoints; ++i) {
        const Eigen::Map<const Eigen::Vector3d> rest(kRest[i]);
        rotations[i] = (z_up * joints[i].orientation * half_turn).toRotationMatrix();
        if (kParents[i] < 0) {
            positions.col(i) = rest;  // Not rotated, as in the training data.
        } else {
            const std::size_t parent = static_cast<std::size_t>(kParents[i]);
            const Eigen::Map<const Eigen::Vector3d> parent_rest(kRest[parent]);
            positions.col(i) = positions.col(parent) + rotations[parent] * (rest - parent_rest);
        }
    }

    SmplPose pose;
    const Eigen::Quaterniond root = z_up * joints[0].orientation * half_turn * smpl_axes.conjugate();
    pose.joints = root.conjugate().toRotationMatrix() * positions;
    pose.root = (forward_x * root).normalized();
    const Eigen::Vector3d &pelvis = joints[0].position;
    pose.pelvis = Eigen::Vector3d(-pelvis.z(), -pelvis.x(), pelvis.y());
    return pose;
}

double Heading(const Eigen::Quaterniond &orientation) {
    const Eigen::Vector3d forward = orientation * Eigen::Vector3d::UnitX();
    return std::atan2(forward.y(), forward.x());
}

Stance MeasureStance(const std::array<Pose, kBodyJoints> &joints) {
    Stance stance;
    const double leg = LegLength(joints);
    if (leg == 0.0) return stance;
    double upright = 1.0;
    double ankle = std::numeric_limits<double>::infinity();
    for (std::size_t side = 0; side < 2; ++side) {
        const Eigen::Vector3d thigh = joints[1 + side].position - joints[4 + side].position;
        upright = std::min(upright, thigh.y() / std::max(thigh.norm(), 1.0e-6));
        ankle = std::min(ankle, joints[7 + side].position.y());
    }
    stance.measurable = true;
    stance.thigh_upright = upright;
    stance.pelvis_height = (joints[0].position.y() - ankle) / leg;
    return stance;
}

}  // namespace pico_runtime
