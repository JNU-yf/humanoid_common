/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_bridge.h
 * @brief 把 PICO 头显的全身追踪作为人体姿态窗口发布给跟踪策略
 */

#ifndef PICO_BRIDGE_H
#define PICO_BRIDGE_H

#include <memory>
#include <string>

#include "brain_service/source.h"
#include "robot_base.h"
#include "pico_input.h"
#include "pico_trace.h"
#include "stride_assist.h"

namespace pico_runtime {

struct PicoConfig : brain_runtime::SessionConfig {
    std::string sdk_library;       ///< 见 OpenHeadset
    std::string device;            ///< 见 OpenHeadset
    StrideGain stride_gain;        ///< 默认不放大步幅
    bool simulation_only = false;  ///< 只向仿真中的机器人发布

    static PicoConfig FromYaml(const robot_base::YamlFile &yaml);
};

/**
 * @brief 操作者站直半秒后以当时的位置和朝向为基准，每收到一份机器人状态发布一个窗口
 * @param trace 可为空
 */
brain_runtime::Setup MakeSource(PicoConfig config, std::unique_ptr<BodyInput> input,
    std::unique_ptr<TraceWriter> trace = nullptr);

}  // namespace pico_runtime

#endif  // PICO_BRIDGE_H
