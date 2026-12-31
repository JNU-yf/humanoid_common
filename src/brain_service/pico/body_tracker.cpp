/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file body_tracker.cpp
 * @brief 把头显的身体帧变成等间隔的参考窗口：滤波、站直后标定、换算时钟、重采样
 */

#include "body_tracker.h"

#include <algorithm>
#include <cmath>

namespace pico_runtime {

namespace {

// One Euro filter; the cutoff rises with the speed (rad/s or m/s).
constexpr double kDerivativeHz = 1.0;
constexpr double kRotationHz = 2.0;
constexpr double kRotationHzPerSpeed = 4.0;
constexpr double kPositionHz = 1.5;
constexpr double kPositionHzPerSpeed = 20.0;

constexpr int64_t kMaximumClockLagNs = 40'000'000;
constexpr int64_t kStandNs = 500'000'000;
constexpr int64_t kStepNs = 20'000'000;
static_assert(motion_reference::SmplWindow::kFrameDt == 0.02);
constexpr int64_t kWindowNs = kStepNs * static_cast<int64_t>(motion_reference::SmplWindow::kFrames - 1);
// Frames arrive every 11 ms with up to 20 ms of jitter; staying this far behind keeps the window
// between measured frames, so it advances evenly.
constexpr int64_t kDelayNs = 20'000'000;
// Interpolation bridges shorter gaps. The planner ends the run when windows stay away for longer.
constexpr int64_t kLongestGapNs = 250'000'000;

double Smoothing(double cutoff_hz, double dt) {
    return 1.0 / (1.0 + 1.0 / (2.0 * M_PI * cutoff_hz * dt));
}

Eigen::Vector3d RotationVector(Eigen::Quaterniond rotation) {
    if (rotation.w() < 0.0) rotation.coeffs() *= -1.0;
    const double sine = rotation.vec().norm();
    return (sine < 1.0e-9 ? 2.0 : 2.0 * std::atan2(sine, rotation.w()) / sine) * rotation.vec();
}

}  // namespace

void BodyFilter::Apply(BodyFrame &frame) {
    const bool restart = body_ns_ == 0 || generation_ != frame.generation || frame.body_ns <= body_ns_ ||
        frame.body_ns - body_ns_ > kStaleNs;
    const double dt = restart ? 0.0 : static_cast<double>(frame.body_ns - body_ns_) * 1.0e-9;
    body_ns_ = frame.body_ns;
    generation_ = frame.generation;
    if (restart) {
        for (std::size_t i = 0; i < kBodyJoints; ++i) {
            rotations_[i] = frame.joints[i].orientation;
            angular_velocities_[i].setZero();
        }
        position_ = frame.joints[0].position;
        velocity_.setZero();
        return;
    }
    const double derivative = Smoothing(kDerivativeHz, dt);
    for (std::size_t i = 0; i < kBodyJoints; ++i) {
        Eigen::Quaterniond &measured = frame.joints[i].orientation;
        const Eigen::Vector3d change = RotationVector(rotations_[i].conjugate() * measured);
        angular_velocities_[i] += derivative * (change / dt - angular_velocities_[i]);
        const double cutoff = kRotationHz + kRotationHzPerSpeed * angular_velocities_[i].norm();
        rotations_[i] = rotations_[i].slerp(Smoothing(cutoff, dt), measured).normalized();
        measured = rotations_[i];
    }
    const Eigen::Vector3d change = frame.joints[0].position - position_;
    velocity_ += derivative * (change / dt - velocity_);
    position_ += Smoothing(kPositionHz + kPositionHzPerSpeed * velocity_.norm(), dt) * change;
    frame.joints[0].position = position_;
}

int64_t SourceClock::Map(int64_t source_ns, int64_t received_ns, uint64_t generation) {
    const bool restart = source_ns_ == 0 || generation != generation_ || source_ns <= source_ns_ ||
        source_ns - source_ns_ > kStaleNs || received_ns < received_ns_;
    int64_t mapped = received_ns;
    if (!restart) {
        // The fastest arrivals set the offset. Leaking 0.1 % towards later times follows clock drift.
        const int64_t step = source_ns - source_ns_;
        mapped = std::min(received_ns, mapped_ns_ + step + step / 1000);
        mapped = std::max(mapped, received_ns - kMaximumClockLagNs);
        // Packets that arrive in one burst still need distinct times.
        if (mapped <= mapped_ns_) mapped = std::min(received_ns, mapped_ns_ + 1);
    }
    source_ns_ = source_ns;
    received_ns_ = received_ns;
    generation_ = generation;
    mapped_ns_ = mapped;
    return mapped;
}

BodyOrigin::BodyOrigin(const SmplPose &pose)
    : to_heading_(Eigen::AngleAxisd(-Heading(pose.root), Eigen::Vector3d::UnitZ())), position_(pose.pelvis) {}

SmplPose BodyOrigin::Localize(const SmplPose &pose) const {
    SmplPose local = pose;
    local.root = (to_heading_ * pose.root).normalized();
    local.pelvis = to_heading_ * (pose.pelvis - position_);
    return local;
}

void BodyTracker::Reset() { *this = BodyTracker(); }

bool BodyTracker::StoodLongEnough(const BodyFrame &frame) {
    stance_ = MeasureStance(frame.joints);
    // Joints that stopped updating show the pose of an earlier moment.
    if (!stance_.Standing() || !Updating(frame.received_ns)) {
        standing_since_ns_ = 0;
        return false;
    }
    if (standing_since_ns_ == 0) standing_since_ns_ = frame.received_ns;
    return frame.received_ns - standing_since_ns_ >= kStandNs;
}

void BodyTracker::Add(const BodyFrame &raw) {
    if (raw.generation != generation_) Reset();
    if (raw.body_ns <= body_ns_ || raw.received_ns < received_ns_) return;  // Repeated or out of order.
    if (raw.received_ns - received_ns_ > kStaleNs) standing_since_ns_ = 0;
    const bool first = body_ns_ == 0;
    generation_ = raw.generation;
    body_ns_ = raw.body_ns;
    received_ns_ = raw.received_ns;
    for (std::size_t i = 0; i < kBodyJoints; ++i) {
        // The headset reports a time for the head only. Tracking noise changes the pose of every joint it measures.
        const Pose &pose = raw.joints[i];
        const bool moved = first || pose.position != joint_poses_[i].position ||
            pose.orientation.coeffs() != joint_poses_[i].orientation.coeffs();
        const bool measured = raw.joint_ns[i] == 0 ? moved : raw.joint_ns[i] > joint_ns_[i];
        joint_poses_[i] = pose;
        if (!measured) continue;
        joint_ns_[i] = raw.joint_ns[i];
        joint_received_ns_[i] = raw.received_ns;
    }
    if (!origin_ && !StoodLongEnough(raw)) return;

    BodyFrame frame = raw;
    filter_.Apply(frame);
    const SmplPose pose = Reconstruct(frame.joints);
    if (!origin_) origin_ = BodyOrigin(pose);
    const int64_t time_ns = clock_.Map(raw.body_ns, raw.received_ns, raw.generation);
    if (!history_.empty() && time_ns <= history_.back().time_ns) return;
    if (!history_.empty() && time_ns - history_.back().time_ns > kLongestGapNs) history_.clear();
    history_.push_back({time_ns, origin_->Localize(pose)});
    // One frame before the oldest slot stays for the interpolation.
    while (history_.size() > 2 && history_[1].time_ns <= time_ns - kWindowNs - kDelayNs - kStaleNs) {
        history_.pop_front();
    }
}

bool BodyTracker::Updating(int64_t now_ns) const {
    // No joint is newer than the newest frame, so this also covers missing packets.
    return std::all_of(joint_received_ns_.begin(), joint_received_ns_.end(),
        [&](int64_t received_ns) { return now_ns - received_ns <= kStaleNs; });
}

SmplPose BodyTracker::At(int64_t time_ns) const {
    const auto after = std::lower_bound(history_.begin(), history_.end(), time_ns,
        [](const TimedPose &entry, int64_t time) { return entry.time_ns < time; });
    if (after == history_.begin()) return after->pose;
    const auto before = std::prev(after);
    const double weight = static_cast<double>(time_ns - before->time_ns) /
        static_cast<double>(after->time_ns - before->time_ns);
    SmplPose pose;
    pose.joints = before->pose.joints + weight * (after->pose.joints - before->pose.joints);
    pose.pelvis = before->pose.pelvis + weight * (after->pose.pelvis - before->pose.pelvis);
    const double sign = before->pose.root.dot(after->pose.root) < 0.0 ? -1.0 : 1.0;
    pose.root.coeffs() = (1.0 - weight) * before->pose.root.coeffs() + sign * weight * after->pose.root.coeffs();
    pose.root.normalize();
    return pose;
}

std::optional<BodyTracker::Window> BodyTracker::Sample(int64_t now_ns) const {
    if (history_.empty() || !Updating(now_ns)) return std::nullopt;
    const int64_t newest = std::min(now_ns - kDelayNs, history_.back().time_ns);
    if (history_.front().time_ns > newest - kWindowNs) return std::nullopt;
    Window window;
    for (std::size_t i = 0; i < window.size(); ++i) {
        window[i] = At(newest - kStepNs * static_cast<int64_t>(window.size() - 1 - i));
    }
    return window;
}

}  // namespace pico_runtime
