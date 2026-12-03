/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file hiking_depth.h
 * @brief Depth encoder input and dropout handling for the Hiking policy.
 */
#ifndef HIKING_DEPTH_H
#define HIKING_DEPTH_H
#include "frame_stream.h"

namespace behavior_manager::policy_adapter::hiking_depth {
constexpr int kFrame = 18 * 32, kStack = 8 * kFrame;
std::vector<float> Preprocess(const std::vector<float> &raw);
struct Observation {
    std::vector<float> stack;
    float frame_age_s = 0;
    float history_delay_s = 0;
};

class Input {
public:
    Input(const std::string &endpoint, double timeout_s);
    std::string Error(double time, const std::string &clock) const;
    std::string PrimeHeldInput(double time, const std::string &clock);
    Observation Observe(double time, const std::string &clock, bool hold);
    nlohmann::json Status() const { return receiver_.Status(); }

private:
    using Clock = perception::FrameReceiver::Clock;
    perception::FrameReceiver receiver_;
    std::mutex held_mutex_;
    std::vector<float> held_;
    Clock::time_point last_frame_at_{}, last_history_at_{};
};
}  // namespace behavior_manager::policy_adapter::hiking_depth
#endif  // HIKING_DEPTH_H
