/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_frame.h
 * @brief Depth v1 wire format shared by simulation and hardware.
 */
#ifndef DEPTH_FRAME_H
#define DEPTH_FRAME_H
#include "frame_stream.h"
#include "depth_config.h"

namespace perception::depth {
Packet Encode(const Frame &frame, const Profile &profile);
Frame Decode(const void *data, size_t size, const Profile &profile);
}  // namespace perception::depth
#endif  // DEPTH_FRAME_H
