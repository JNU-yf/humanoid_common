/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_frame.h
 * @brief Depth v1 wire format shared by simulation and hardware.
 */
#ifndef DEPTH_FRAME_H
#define DEPTH_FRAME_H
#include "frame_stream.h"

namespace perception::depth {
constexpr int kWidth = 64, kHeight = 36, kPixels = kWidth * kHeight;
Packet Encode(const Frame &frame);
Frame Decode(const void *data, size_t size);
}  // namespace perception::depth
#endif  // DEPTH_FRAME_H
