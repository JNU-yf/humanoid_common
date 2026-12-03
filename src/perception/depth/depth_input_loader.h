/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file depth_input_loader.h
 * @brief Load and validate an ordered image processing pipeline from policy parameters.
 */
#ifndef DEPTH_INPUT_LOADER_H
#define DEPTH_INPUT_LOADER_H
#include "depth_profile_loader.h"
#include <map>

namespace perception::depth {
inline InputConfig LoadInput(const robot_base::YamlFile &yaml, const std::string &stream,
        const std::string &path) {
    InputConfig cfg;
    cfg.profile = LoadProfile(yaml, stream);
    cfg.frames = yaml.Read<int>(path + ".frames").value_or(1);
    cfg.spacing_s = yaml.Read<double>(path + ".spacing_s").value_or(0);
    static const std::map<std::string, Operation::Kind> operations{
        {"crop", Operation::Crop}, {"resize", Operation::Resize}, {"inpaint", Operation::Inpaint},
        {"blur", Operation::Blur}, {"normalize", Operation::Normalize}};
    const auto steps = yaml.Read<std::vector<std::string>>(path + ".steps").value();
    for (const auto &name : steps) {
        const auto it = operations.find(name);
        if (it == operations.end()) throw std::invalid_argument("unknown depth operation: " + name);
        cfg.steps.push_back({it->second, yaml.Read<std::vector<double>>(path + "." + name).value()});
    }
    cfg.FrameSize();
    return cfg;
}
}  // namespace perception::depth
#endif  // DEPTH_INPUT_LOADER_H
