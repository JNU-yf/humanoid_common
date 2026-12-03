/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_fixture.h
 * @brief Deterministic calibrated stream and processing recipe for depth component tests.
 */
#ifndef DEPTH_FIXTURE_H
#define DEPTH_FIXTURE_H
#include "depth/depth_input.h"
namespace depth_fixture {
constexpr int kPixels = 64 * 36, kFrame = 32 * 18;
inline perception::depth::InputConfig Recipe() {
    using Op = perception::depth::Operation;
    return {{"test-profile", "link", "camera", 64, 36, 58., {0, 0, 0}, {1, 0, 0, 0, 1, 0}},
        {{Op::Crop, {16, 18, 32, 18}}, {Op::Inpaint, {.2, 3}}, {Op::Blur, {3, 1}}, {Op::Normalize, {2.5, 0}}},
        8, .1};
}
}  // namespace depth_fixture
#endif  // DEPTH_FIXTURE_H
