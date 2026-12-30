/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_sdk.cpp
 * @brief 通过 PXREARobotSDK 从 RoboticsService 接收头显数据
 */

#include "pico_sdk.h"

#include <dlfcn.h>

#include <condition_variable>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "pxrea_sdk.h"

namespace pico_runtime {

namespace {

// The SDK keeps one callback per process and its threads may still be inside it after deinit, even
// during static destruction. The gate therefore lives as long as the process.
struct Gate {
    std::mutex mutex;
    std::condition_variable idle;
    DeviceInput *target = nullptr;
    std::size_t active = 0;  // Callbacks that are using the target.
    bool occupied = false;
};

Gate &SdkGate() {
    static Gate *gate = new Gate;
    return *gate;
}

// Empty when the text is not terminated inside its buffer.
std::string_view Bounded(const char *text, std::size_t capacity) {
    const std::size_t length = strnlen(text, capacity);
    return length == capacity ? std::string_view{} : std::string_view(text, length);
}

void Dispatch(DeviceInput &input, pxrea::Event event, const void *data) {
    switch (event) {
        case pxrea::Event::SERVER_CONNECT:
        case pxrea::Event::SERVER_DISCONNECT:
            input.SetServer(event == pxrea::Event::SERVER_CONNECT);
            break;
        case pxrea::Event::DEVICE_FIND:
        case pxrea::Event::DEVICE_CONNECT:
        case pxrea::Event::DEVICE_MISSING:
            if (data) {
                const auto device = Bounded(static_cast<const char *>(data), sizeof(pxrea::DeviceState::device));
                input.SetDevice(std::string(device), event != pxrea::Event::DEVICE_MISSING);
            }
            break;
        case pxrea::Event::DEVICE_STATE_JSON:
            if (data) {
                const auto *state = static_cast<const pxrea::DeviceState *>(data);
                input.Receive(std::string(Bounded(state->device, sizeof(state->device))),
                    Bounded(state->json, sizeof(state->json)), MonotonicNs());
            }
            break;
    }
}

void OnEvent(void * /* context */, pxrea::Event event, int /* status */, void *data) noexcept {
    Gate &gate = SdkGate();
    DeviceInput *target = nullptr;
    {
        std::lock_guard<std::mutex> lock(gate.mutex);
        if (!gate.target) return;
        target = gate.target;
        ++gate.active;
    }
    try {
        Dispatch(*target, event, data);
    } catch (...) {
        // Without the event no frame arrives, which stops the tracking; the SDK must not see exceptions.
    }
    std::lock_guard<std::mutex> lock(gate.mutex);
    --gate.active;
    gate.idle.notify_all();
}

// The handle is never closed, so that a late callback can still return into the library.
void *LoadSdk(const std::string &library) {
    const std::vector<std::string> candidates = library.empty() ?
        std::vector<std::string>{"libPXREARobotSDK.so", "/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so"} :
        std::vector<std::string>{library};
    std::string errors;
    for (const auto &candidate : candidates) {
        if (void *handle = dlopen(candidate.c_str(), RTLD_NOW | RTLD_LOCAL)) return handle;
        errors += std::string("\n  ") + dlerror();
    }
    throw std::runtime_error("无法加载 PICO SDK，请用 --sdk 指定 libPXREARobotSDK.so 的路径:" + errors);
}

template <typename Function>
Function FindSymbol(void *library, const char *name) {
    void *symbol = dlsym(library, name);
    if (!symbol) throw std::runtime_error(std::string("PICO SDK 缺少接口 ") + name);
    return reinterpret_cast<Function>(symbol);
}

class SdkConnection {
public:
    SdkConnection(const std::string &library, DeviceInput &input) {
        void *const handle = LoadSdk(library);
        const auto init = FindSymbol<pxrea::Init>(handle, pxrea::kInitSymbol);
        deinit_ = FindSymbol<pxrea::Deinit>(handle, pxrea::kDeinitSymbol);
        Gate &gate = SdkGate();
        {
            std::lock_guard<std::mutex> lock(gate.mutex);
            if (gate.occupied) throw std::runtime_error("PICO SDK 在一个进程内只能有一个连接");
            gate.occupied = true;
            gate.target = &input;
        }
        const int result = init(nullptr, OnEvent, pxrea::kAllEvents);
        if (result != 0) {
            Close();
            throw std::runtime_error("PICO SDK 初始化失败，返回值 " + std::to_string(result));
        }
    }

    ~SdkConnection() { Close(); }

    SdkConnection(const SdkConnection &) = delete;
    SdkConnection &operator=(const SdkConnection &) = delete;

private:
    void Close() {
        Gate &gate = SdkGate();
        {
            std::lock_guard<std::mutex> lock(gate.mutex);
            gate.target = nullptr;
        }
        deinit_();
        std::unique_lock<std::mutex> lock(gate.mutex);
        gate.idle.wait(lock, [&] { return gate.active == 0; });
        gate.occupied = false;
    }

    pxrea::Deinit deinit_ = nullptr;
};

class Headset final : public DeviceInput {
public:
    Headset(const std::string &library, std::string device, bool legacy_controllers)
        : DeviceInput(std::move(device), legacy_controllers), connection_(library, *this) {}

private:
    SdkConnection connection_;  // Destroyed first, while the input can still take events.
};

}  // namespace

std::unique_ptr<BodyInput> OpenHeadset(const std::string &library, std::string device, bool legacy_controllers) {
    return std::make_unique<Headset>(library, std::move(device), legacy_controllers);
}

}  // namespace pico_runtime
