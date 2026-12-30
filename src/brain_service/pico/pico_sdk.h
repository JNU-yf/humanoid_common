/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_sdk.h
 * @brief 通过 PXREARobotSDK 从 RoboticsService 接收头显数据
 */

#ifndef PICO_SDK_H
#define PICO_SDK_H

#include <memory>
#include <string>

#include "pico_input.h"

namespace pico_runtime {

/**
 * @brief 加载 SDK 并连接 RoboticsService。一个进程同时只能有一个连接
 * @param library SDK 动态库路径；留空时先按系统规则查找 libPXREARobotSDK.so，再找 RoboticsService 的安装目录
 * @param device 头显序列号；留空时使用唯一接入的一台
 * @param legacy_controllers 见 ParsePacket
 * @throws std::runtime_error 动态库无法加载或 SDK 初始化失败
 */
std::unique_ptr<BodyInput> OpenHeadset(const std::string &library, std::string device, bool legacy_controllers);

}  // namespace pico_runtime

#endif  // PICO_SDK_H
