/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_input.h
 * @brief Configured depth image processing and observation history.
 */
#ifndef DEPTH_INPUT_H
#define DEPTH_INPUT_H
#include "frame_stream.h"
#include "depth_config.h"

namespace perception::depth {
std::vector<float> Preprocess(const std::vector<float> &raw, const InputConfig &config);
struct Observation {
    std::vector<float> stack;
    float frame_age_s = 0;
    float history_delay_s = 0;
};

class Input {
public:
    Input(const std::string &endpoint, double timeout_s, const InputConfig &config);
    std::string Error(double time, const std::string &clock) const;
    std::string PrimeHeldInput(double time, const std::string &clock);
    Observation Observe(double time, const std::string &clock, bool hold);
    nlohmann::json Status() const { return receiver_.Status(); }

private:
    using Clock = perception::FrameReceiver::Clock;
    Window window_;
    FrameReceiver receiver_;
    std::mutex held_mutex_;
    std::vector<float> held_;
    Clock::time_point last_frame_at_{}, last_history_at_{};
};
}  // namespace perception::depth
#endif  // DEPTH_INPUT_H
