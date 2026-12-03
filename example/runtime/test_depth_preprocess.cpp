/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_depth_preprocess.cpp
 * @brief Verify the Hiking depth crop, invalid-pixel repair and normalization.
 */
#include "depth/depth_frame.h"
#include "depth_fixture.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

int main() {
    std::vector<float> raw(depth_fixture::kPixels, 2.5f);
    for (int y = 18; y < 36; ++y)
        for (int x = 16; x < 48; ++x) raw[y * 64 + x] = 1.f;

    // The hole touches the crop boundary. Pixels above the crop must not contribute.
    for (int y = 18; y < 25; ++y)
        for (int x = 26; x < 33; ++x) raw[y * 64 + x] = (x % 2) ? .1f : 0.f;
    raw[21 * 64 + 28] = std::numeric_limits<float>::quiet_NaN();
    const auto repaired = perception::depth::Preprocess(raw, depth_fixture::Recipe());
    assert(repaired.size() == depth_fixture::kFrame);
    for (float d : repaired) assert(std::abs(d - .4f) < 1e-5f);

    // No valid measurement inside the crop: do not invent a far surface.
    for (int y = 18; y < 36; ++y)
        for (int x = 16; x < 48; ++x) raw[y * 64 + x] = 0.f;
    for (float d : perception::depth::Preprocess(raw, depth_fixture::Recipe())) assert(d == 0.f);
    // One optical frame, no encoder: normalize invalid pixels to far, crop two
    // pixels per edge, then resize. Check against the half-pixel sampling formula.
    using Op = perception::depth::Operation;
    auto config = depth_fixture::Recipe();
    config.profile.width = 48;
    config.profile.height = 27;
    config.frames = 1;
    config.spacing_s = 0;
    config.steps = {{Op::Normalize, {2, 2}}, {Op::Crop, {2, 2, 44, 23}}, {Op::Resize, {32, 18}}};
    std::vector<float> optical(48 * 27);
    for (size_t i = 0; i < optical.size(); ++i)
        optical[i] = i % 13 == 0 ? 0.f : float((i % 59) * .045);
    const auto grid = perception::depth::Preprocess(optical, config);
    const auto sample = [&](int y, int x) {
        const float z = optical[y * 48 + x];
        return z > 0 ? std::min(z * .5f, 1.f) : 1.f;
    };
    for (int y = 0; y < 18; ++y) {
        const float sy = 1.5f + (y + .5f) * 23 / 18;
        const int iy = int(sy);
        const float b = sy - iy;
        for (int x = 0; x < 32; ++x) {
            const float sx = 1.5f + (x + .5f) * 44 / 32;
            const int ix = int(sx);
            const float a = sx - ix;
            const float u = (1 - a) * sample(iy, ix) + a * sample(iy, ix + 1);
            const float v = (1 - a) * sample(iy + 1, ix) + a * sample(iy + 1, ix + 1);
            assert(std::abs(grid.at(y * 32 + x) - ((1 - b) * u + b * v)) < 2e-6f);
        }
    }
    return 0;
}
