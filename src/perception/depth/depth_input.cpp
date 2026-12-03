/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_input.cpp
 * @brief Apply the configured operations on the receive thread and select causal frames.
 */
#include "depth_input.h"
#include "depth_frame.h"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/photo.hpp>
#include <stdexcept>
namespace perception::depth {
namespace {
bool Integer(double v, int min, int max) { return v >= min && v <= max && std::floor(v) == v; }
Window CheckedWindow(const InputConfig &c) {
    c.FrameSize();
    return {static_cast<size_t>(c.frames), c.spacing_s};
}
}  // namespace

int InputConfig::FrameSize() const {
    profile.Pixels();
    int w = profile.width, h = profile.height;
    for (const auto &[kind, a] : steps) {
        if (!std::all_of(a.begin(), a.end(), [](double x) { return std::isfinite(x); }))
            throw std::invalid_argument("non-finite depth operation");
        switch (kind) {
        case Operation::Crop:
            if (a.size() != 4 || !Integer(a[0], 0, w - 1) || !Integer(a[1], 0, h - 1) ||
                !Integer(a[2], 1, w - a[0]) || !Integer(a[3], 1, h - a[1]))
                throw std::invalid_argument("crop requires x, y, width, height inside image");
            w = a[2]; h = a[3]; break;
        case Operation::Resize:
            if (a.size() != 2 || !Integer(a[0], 1, 4096) || !Integer(a[1], 1, 4096))
                throw std::invalid_argument("resize requires positive width and height");
            w = a[0]; h = a[1]; break;
        case Operation::Inpaint:
            if (a.size() != 2 || a[0] < 0 || a[1] <= 0) throw std::invalid_argument("invalid inpaint threshold/radius");
            break;
        case Operation::Blur:
            if (a.size() != 2 || !Integer(a[0], 1, 31) || !(int(a[0]) % 2) || a[1] <= 0)
                throw std::invalid_argument("invalid Gaussian kernel/sigma");
            break;
        case Operation::Normalize:
            if (a.size() != 2 || !(a[0] > 0) || a[1] < 0 || a[1] > a[0])
                throw std::invalid_argument("normalize requires max depth and invalid replacement in metres");
            break;
        }
    }
    if (frames < 1 || frames > 128 || !std::isfinite(spacing_s) || spacing_s < 0 ||
        (frames > 1 && spacing_s == 0) || static_cast<int64_t>(w) * h * frames > 16 * 1024 * 1024)
        throw std::invalid_argument("invalid depth history or observation size");
    return w * h;
}

std::vector<float> Preprocess(const std::vector<float> &raw, const InputConfig &c) {
    if (raw.size() != static_cast<size_t>(c.profile.Pixels())) throw std::runtime_error("wrong depth image size");
    c.FrameSize();
    cv::Mat image(c.profile.height, c.profile.width, CV_32F, const_cast<float *>(raw.data()));
    image = image.clone();
    for (const auto &[kind, a] : c.steps) {
        cv::Mat result;
        switch (kind) {
        case Operation::Crop: image = image(cv::Rect(a[0], a[1], a[2], a[3])).clone(); break;
        case Operation::Resize:
            cv::resize(image, result, cv::Size(a[0], a[1]), 0, 0, cv::INTER_LINEAR);
            image = result; break;
        case Operation::Inpaint:
            for (auto &v : cv::Mat_<float>(image)) if (!std::isfinite(v)) v = 0;
            cv::inpaint(image, image < a[0], result, a[1], cv::INPAINT_NS);
            image = result; break;
        case Operation::Blur:
            cv::GaussianBlur(image, result, cv::Size(a[0], a[0]), a[1]);
            image = result; break;
        case Operation::Normalize:
            for (auto &v : cv::Mat_<float>(image)) {
                if (!std::isfinite(v) || v <= 0) v = static_cast<float>(a[1]);
                v = std::clamp(v, 0.f, static_cast<float>(a[0])) / static_cast<float>(a[0]);
            }
            break;
        }
    }
    return {image.ptr<float>(), image.ptr<float>() + image.total()};
}

Input::Input(const std::string &endpoint, double timeout, const InputConfig &config)
    : window_(CheckedWindow(config)), receiver_(endpoint, [config](const void *data, size_t size) {
        auto f = Decode(data, size, config.profile);
        f.values = Preprocess(f.values, config);
        return f;
    }, timeout, 4100 + sizeof(float) * config.profile.Pixels()) {}

std::string Input::Error(double time, const std::string &clock) const {
    return receiver_.Read(time, clock, window_).error;
}

std::string Input::PrimeHeldInput(double time, const std::string &clock) {
    std::lock_guard<std::mutex> lock(held_mutex_);
    auto reading = receiver_.Read(time, clock, window_, &held_);
    if (reading.error.empty()) last_frame_at_ = last_history_at_ = *reading.captured_at;
    return reading.error;
}

Observation Input::Observe(double time, const std::string &clock, bool hold) {
    if (!hold) {
        Observation observation;
        auto reading = receiver_.Read(time, clock, window_, &observation.stack);
        if (!reading.error.empty()) throw std::runtime_error(reading.error);
        return observation;
    }
    std::lock_guard<std::mutex> lock(held_mutex_);
    const auto reading = receiver_.Read(time, clock, window_, &held_);
    const auto now = Clock::now();
    if (reading.captured_at) last_frame_at_ = std::max(last_frame_at_, *reading.captured_at);
    if (reading.error.empty()) last_history_at_ = *reading.captured_at;
    if (held_.empty()) throw std::runtime_error("depth has no valid observation to hold");
    return {held_, std::chrono::duration<float>(now - last_frame_at_).count(),
        reading.error.empty() ? 0.f : std::chrono::duration<float>(now - last_history_at_).count()};
}
}  // namespace perception::depth
