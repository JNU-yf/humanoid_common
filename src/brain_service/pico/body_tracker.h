/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file body_tracker.h
 * @brief 把头显的身体帧变成等间隔的参考窗口：滤波、站直后标定、换算时钟、重采样
 */

#ifndef BODY_TRACKER_H
#define BODY_TRACKER_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

#include "motion_planner/reference/smpl_window.h"
#include "pico_input.h"
#include "smpl_skeleton.h"

namespace pico_runtime {

/** @brief 对关节朝向和盆骨位置做一欧元滤波：静止时抑制抖动，动作快时减小滞后 */
class BodyFilter {
public:
    void Apply(BodyFrame &frame);

private:
    int64_t body_ns_ = 0;
    uint64_t generation_ = 0;
    std::array<Eigen::Quaterniond, kBodyJoints> rotations_;
    std::array<Eigen::Vector3d, kBodyJoints> angular_velocities_;
    Eigen::Vector3d position_;
    Eigen::Vector3d velocity_;
};

/** @brief 把头显时钟的时刻换算到本机时钟，保留采样间隔，去掉到达时刻的抖动 */
class SourceClock {
public:
    /** @return 本机时刻，不晚于 received_ns */
    int64_t Map(int64_t source_ns, int64_t received_ns, uint64_t generation);

private:
    int64_t source_ns_ = 0;
    int64_t received_ns_ = 0;
    int64_t mapped_ns_ = 0;
    uint64_t generation_ = 0;
};

/** @brief 标定原点。标定后的姿态以标定时的盆骨位置为原点、水平朝向为 x 轴 */
class BodyOrigin {
public:
    BodyOrigin() = default;
    explicit BodyOrigin(const SmplPose &pose);
    SmplPose Localize(const SmplPose &pose) const;

private:
    Eigen::Quaterniond to_heading_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
};

class BodyTracker {
public:
    /** @brief 参考窗口的各帧，从早到晚 */
    using Window = std::array<SmplPose, motion_reference::SmplWindow::kFrames>;

    /** @brief 清除标定和历史 */
    void Reset();
    /** @brief 按接收顺序加入一帧。操作者站直半秒后标定；连接序号变化后重新标定 */
    void Add(const BodyFrame &frame);
    bool Calibrated() const { return origin_.has_value(); }
    /** @brief 最近一帧的站姿，标定后不再更新 */
    const Stance &LastStance() const { return stance_; }
    /**
     * @return 身体姿态是否仍在更新。丢失全身标定后数据包会继续到达，但其中的关节停在原处。
     *         关节带时间戳时看时间戳，不带时看姿态是否变化
     */
    bool Updating(int64_t now_ns) const;
    /** @return 当前时刻的窗口；没有标定、历史不够长或姿态不再更新时为空 */
    std::optional<Window> Sample(int64_t now_ns) const;

private:
    struct TimedPose {
        int64_t time_ns;
        SmplPose pose;
    };

    bool StoodLongEnough(const BodyFrame &frame);
    SmplPose At(int64_t time_ns) const;

    uint64_t generation_ = 0;
    int64_t body_ns_ = 0;      // Headset clock of the newest frame.
    int64_t received_ns_ = 0;
    std::array<Pose, kBodyJoints> joint_poses_;             // As reported in the newest frame.
    std::array<int64_t, kBodyJoints> joint_ns_{};           // Headset clock, 0 when not reported.
    std::array<int64_t, kBodyJoints> joint_received_ns_{};  // When the joint was last measured again.
    Stance stance_;
    int64_t standing_since_ns_ = 0;
    BodyFilter filter_;
    SourceClock clock_;
    std::optional<BodyOrigin> origin_;
    std::deque<TimedPose> history_;
};

}  // namespace pico_runtime

#endif  // BODY_TRACKER_H
