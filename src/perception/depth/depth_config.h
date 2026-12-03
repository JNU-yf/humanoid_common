/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_config.h
 * @brief Camera wire contract and model-selected image processing operations.
 */
#ifndef DEPTH_CONFIG_H
#define DEPTH_CONFIG_H
#include <array>
#include <string>
#include <vector>

namespace perception::depth {
struct Profile {
    std::string id, body, camera;
    int width = 0, height = 0;
    double fovy = 0;
    std::array<double, 3> position{};
    std::array<double, 6> axes{};
    int Pixels() const;
};

// An ordered list: for example, normalization before a resize is not
// equivalent to normalization afterwards when some pixels are invalid.
struct Operation {
    enum Kind { Crop, Resize, Inpaint, Blur, Normalize } kind;
    std::vector<double> args;
};
struct InputConfig {
    Profile profile;
    std::vector<Operation> steps;
    int frames = 1;
    double spacing_s = 0;
    int FrameSize() const;
};
}  // namespace perception::depth
#endif  // DEPTH_CONFIG_H
