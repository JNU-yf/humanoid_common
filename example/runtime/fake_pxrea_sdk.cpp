/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file fake_pxrea_sdk.cpp
 * @brief 测试用的 PICO SDK 替身，事件由测试程序触发
 */

#include "pxrea_sdk.h"

namespace {
namespace pxrea = pico_runtime::pxrea;

pxrea::Callback callback = nullptr;
void *callback_context = nullptr;
}  // namespace

extern "C" {

int FakeInitResult = 0;

int PXREAInit(void *context, pxrea::Callback function, unsigned events) {
    if (FakeInitResult != 0 || events != pxrea::kAllEvents) return FakeInitResult;
    callback = function;
    callback_context = context;
    callback(context, pxrea::Event::SERVER_CONNECT, 0, nullptr);
    return 0;
}

int PXREADeinit() { return 0; }

// Also works after PXREADeinit(), like a thread of the SDK that is still running.
void FakeEvent(pxrea::Event event, void *data) { callback(callback_context, event, 0, data); }

}  // extern "C"
