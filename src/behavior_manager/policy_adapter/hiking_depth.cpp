/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file hiking_depth.cpp
 * @brief Prepare 8 causal depth crops and retain the last complete Hiking observation.
 */
#include "hiking_depth.h"
#include "depth/depth_frame.h"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/photo.hpp>
#include <stdexcept>

namespace behavior_manager::policy_adapter::hiking_depth {
namespace {
constexpr perception::Window kWindow{8, .1};
double CheckedTimeout(double timeout) {
    if (timeout > 1) throw std::invalid_argument("depth timeout invalid");
    return timeout;
}
}  // namespace

std::vector<float> Preprocess(const std::vector<float> &raw) {
    if (raw.size() != perception::depth::kPixels)
        throw std::runtime_error("depth size must be 64x36");
    std::vector<float> result(kFrame);
    cv::Mat crop(18, 32, CV_32FC1, result.data());
    for (int y = 0; y < crop.rows; ++y)
        for (int x = 0; x < crop.cols; ++x) {
            const float d = raw[(y + 18) * perception::depth::kWidth + x + 16];
            crop.at<float>(y, x) = std::isfinite(d) ? d : 0.f;
        }
    cv::Mat repaired;
    cv::inpaint(crop, crop < 0.2f, repaired, 3, cv::INPAINT_NS);
    cv::GaussianBlur(repaired, crop, cv::Size(3, 3), 1.0);
    for (auto &d : result) d = std::clamp(d, 0.f, 2.5f) / 2.5f;
    return result;
}

Input::Input(const std::string &endpoint, double timeout)
    : receiver_(endpoint, [](const void *data, size_t size) {
        auto frame = perception::depth::Decode(data, size);
        frame.values = Preprocess(frame.values);
        return frame;
    }, CheckedTimeout(timeout)) {}

std::string Input::Error(double time, const std::string &clock) const {
    return receiver_.Read(time, clock, kWindow).error;
}

std::string Input::PrimeHeldInput(double time, const std::string &clock) {
    std::lock_guard<std::mutex> lock(held_mutex_);
    auto reading = receiver_.Read(time, clock, kWindow, &held_);
    if (reading.error.empty()) last_frame_at_ = last_history_at_ = *reading.captured_at;
    return reading.error;
}

Observation Input::Observe(double time, const std::string &clock, bool hold) {
    if (!hold) {
        Observation observation;
        auto reading = receiver_.Read(time, clock, kWindow, &observation.stack);
        if (!reading.error.empty()) throw std::runtime_error(reading.error);
        return observation;
    }
    std::lock_guard<std::mutex> lock(held_mutex_);
    const auto reading = receiver_.Read(time, clock, kWindow, &held_);
    const auto now = Clock::now();
    if (reading.captured_at) last_frame_at_ = std::max(last_frame_at_, *reading.captured_at);
    if (reading.error.empty()) last_history_at_ = *reading.captured_at;
    if (held_.empty()) throw std::runtime_error("depth has no valid observation to hold");
    return {held_, std::chrono::duration<float>(now - last_frame_at_).count(),
        reading.error.empty() ? 0.f : std::chrono::duration<float>(now - last_history_at_).count()};
}
}  // namespace behavior_manager::policy_adapter::hiking_depth
