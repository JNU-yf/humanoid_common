/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_tcp.h
 * @brief 直接接收 XRoboToolkit 头显应用发送的 TCP 数据
 */

#ifndef PICO_TCP_H
#define PICO_TCP_H

#include <memory>
#include <string>

#include "pico_input.h"

namespace pico_runtime {

/** @brief 在指定本机 IPv4 的 63901 端口接收一台头显。peer 和 device 可分别限定来源 IPv4 和序列号。 */
std::unique_ptr<BodyInput> OpenTcpHeadset(const std::string &address, const std::string &peer,
    const std::string &device, bool legacy_controllers);

}  // namespace pico_runtime

#endif  // PICO_TCP_H
