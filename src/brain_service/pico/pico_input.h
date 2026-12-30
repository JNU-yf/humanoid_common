/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_input.h
 * @brief PICO 头显上报的解析、设备选择和帧队列
 */

#ifndef PICO_INPUT_H
#define PICO_INPUT_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Geometry>

namespace pico_runtime {

constexpr std::size_t kBodyJoints = 24;
constexpr int64_t kStaleNs = 100'000'000;  ///< 超过该时长没有新数据视为中断

/** @brief 位姿，头显坐标系：x 右、y 上、z 后 */
struct Pose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

/** @brief 一次有效上报：头部、两个手柄和 24 个身体关节都在追踪中 */
struct BodyFrame {
    int64_t packet_ns = 0;    ///< 上报时刻，头显时钟
    int64_t body_ns = 0;      ///< 身体姿态的时刻，头显时钟
    int64_t received_ns = 0;  ///< 收到的时刻，本机单调时钟
    uint64_t generation = 0;  ///< 连续追踪的序号，切换设备或报告追踪丢失后更新
    std::array<Pose, kBodyJoints> joints;          ///< SMPL 关节顺序，22、23 为手
    std::array<int64_t, kBodyJoints> joint_ns{};   ///< 各关节的时刻，头显时钟；0 表示没有提供
    std::array<Pose, 3> devices;                   ///< 头部、左手柄、右手柄
};

enum class InputState : uint8_t {
    TRACKING,
    NO_SERVER,
    NO_DEVICE,
    SEVERAL_DEVICES,
    DEVICE_MISSING,
    NO_PACKET,
    BAD_PACKET,
    WRONG_MODE,
    UNFOCUSED,
    CONTROLLER_UNVERIFIED,
    CONTROLLER_LOST,
    HEAD_LOST,
    BODY_LOST,
    STALE,
};

/** @brief 给操作者看的说明 */
const char *Describe(InputState state);

struct Packet {
    InputState state = InputState::BAD_PACKET;
    bool stop = false;  ///< 两个手柄的 A、B、X、Y 四个键都按着；与 state 无关
    BodyFrame frame;  ///< 仅在 state 为 TRACKING 时有效；不含接收时刻和连接序号
};

/**
 * @brief 解析一条 Tracking 上报
 * @param legacy_controllers 接受没有追踪状态字段的手柄数据（旧版头显应用），仅供仿真
 */
Packet ParsePacket(std::string_view text, bool legacy_controllers);

/** @brief 本机单调时钟 (ns) */
int64_t MonotonicNs();

/** @brief 身体姿态的来源：头显或录制文件 */
class BodyInput {
public:
    virtual ~BodyInput() = default;
    /** @brief 丢弃尚未取走的帧；录制文件从头播放 */
    virtual void Restart() = 0;
    /** @brief 按接收顺序取走 now_ns 之前收到的帧 */
    virtual std::vector<BodyFrame> Take(int64_t now_ns) = 0;
    virtual InputState State(int64_t now_ns) const = 0;
    /** @brief 最近取走的帧仍属于当前追踪过程，且输入有效 */
    virtual bool CanPublish(int64_t now_ns) const { return State(now_ns) == InputState::TRACKING; }
    /** @brief 上次 Restart 之后，A、B、X、Y 四个键是否同时按下过；录制文件没有按键 */
    virtual bool StopPressed() const { return false; }
    virtual bool Finished() const { return false; }
};

/** @brief 头显输入。事件来自 SDK 或直连接收线程，帧由推理线程取走 */
class DeviceInput : public BodyInput {
public:
    /** @param device 头显序列号；留空时使用唯一连接的一台 */
    DeviceInput(std::string device, bool legacy_controllers);

    void SetServer(bool connected);
    void SetDevice(const std::string &id, bool present);
    void Receive(const std::string &id, std::string_view text, int64_t received_ns);

    void Restart() override;
    std::vector<BodyFrame> Take(int64_t now_ns) override;
    InputState State(int64_t now_ns) const override;
    bool CanPublish(int64_t now_ns) const override;
    bool StopPressed() const override;

private:
    void Select();

    const std::string requested_;
    const bool legacy_controllers_;
    mutable std::mutex mutex_;
    bool server_ = false;
    std::set<std::string> devices_;
    std::string selected_;
    uint64_t generation_ = 0;
    uint64_t selected_since_ = 0;  ///< 当前设备连接的首个追踪序号
    uint64_t taken_generation_ = 0;
    InputState state_ = InputState::NO_SERVER;
    int64_t last_received_ns_ = 0;
    bool stop_pressed_ = false;
    std::deque<BodyFrame> frames_;
};

}  // namespace pico_runtime

#endif  // PICO_INPUT_H
