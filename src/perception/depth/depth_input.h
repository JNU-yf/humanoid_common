/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_input.h
 * @brief Configured depth image processing and observation history.
 */
#ifndef DEPTH_INPUT_H
#define DEPTH_INPUT_H
#include "depth_config.h"

namespace perception::depth {
std::vector<float> Preprocess(const std::vector<float> &raw, const InputConfig &config);
}  // namespace perception::depth
#endif  // DEPTH_INPUT_H
