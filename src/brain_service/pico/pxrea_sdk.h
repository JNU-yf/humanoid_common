/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pxrea_sdk.h
 * @brief PXREARobotSDK（XRoboToolkit）客户端中用到的接口。SDK 不随仓库分发，运行时按路径加载
 */

#ifndef PXREA_SDK_H
#define PXREA_SDK_H

namespace pico_runtime {
namespace pxrea {

enum class Event : unsigned {
    SERVER_CONNECT = 1U << 2,
    SERVER_DISCONNECT = 1U << 3,
    DEVICE_FIND = 1U << 4,
    DEVICE_MISSING = 1U << 5,
    DEVICE_CONNECT = 1U << 9,
    DEVICE_STATE_JSON = 1U << 25,
};

constexpr unsigned kAllEvents = 0xffffffffU;

/** @brief DEVICE_STATE_JSON 的数据；其他设备事件的数据是以 0 结尾的序列号 */
struct DeviceState {
    char device[32];
    char json[16352];
};

using Callback = void (*)(void *context, Event event, int status, void *data);

constexpr const char *kInitSymbol = "PXREAInit";      ///< 返回 0 表示成功；返回前就可能回调
constexpr const char *kDeinitSymbol = "PXREADeinit";
using Init = int (*)(void *context, Callback callback, unsigned events);
using Deinit = int (*)();

}  // namespace pxrea
}  // namespace pico_runtime

#endif  // PXREA_SDK_H
