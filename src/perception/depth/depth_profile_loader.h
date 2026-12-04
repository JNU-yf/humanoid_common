/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_profile_loader.h
 * @brief Read the camera geometry shared by a publisher and its consumers.
 */
#ifndef DEPTH_PROFILE_LOADER_H
#define DEPTH_PROFILE_LOADER_H
#include "depth_config.h"
#include "robot_base.h"
#include <algorithm>
#include <stdexcept>
namespace perception::depth {
inline Profile LoadProfile(const robot_base::YamlFile &yaml, const std::string &base) {
    Profile p;
    p.id = yaml.Read<std::string>(base + ".profile").value();
    p.body = yaml.Read<std::string>(base + ".body").value();
    p.camera = yaml.Read<std::string>(base + ".camera").value();
    p.width = yaml.Read<int>(base + ".width").value();
    p.height = yaml.Read<int>(base + ".height").value();
    p.fovy = yaml.Read<double>(base + ".fovy").value();
    const auto pos = yaml.Read<std::vector<double>>(base + ".position").value();
    const auto axes = yaml.Read<std::vector<double>>(base + ".xyaxes").value();
    if (pos.size() != 3 || axes.size() != 6) throw std::invalid_argument("invalid camera extrinsics: " + base);
    std::copy(pos.begin(), pos.end(), p.position.begin());
    std::copy(axes.begin(), axes.end(), p.axes.begin());
    p.Pixels();
    return p;
}
}  // namespace perception::depth
#endif  // DEPTH_PROFILE_LOADER_H
