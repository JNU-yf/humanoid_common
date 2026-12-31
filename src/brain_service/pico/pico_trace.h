/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_trace.h
 * @brief 全身追踪数据的录制与回放
 */

#ifndef PICO_TRACE_H
#define PICO_TRACE_H

#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>

#include <Eigen/Core>

#include "pico_input.h"
#include "smpl_skeleton.h"

namespace pico_runtime {

/** @brief 一次发布的窗口，只保留最新一帧 */
struct WindowRecord {
    int64_t now_ns = 0;          ///< 取窗口的时刻，本机单调时钟
    int64_t observation_ns = 0;  ///< 对应的机器人状态时刻，机器人时钟
    uint64_t sequence = 0;       ///< 对应的机器人状态序号
    SmplPose pose;               ///< 发布的姿态；朝向在机器人的世界坐标系中，盆骨位置相对标定原点
    Eigen::Vector2d stride_gain = Eigen::Vector2d::Zero();  ///< 见 StrideAssist::Gain
};

/**
 * @brief 把收到的帧和发布的窗口写入 JSONL 文件，格式化和写盘在后台线程
 *
 * 只在队列写满时丢弃并计数。SnapshotWorker 遇到锁被占用也会丢弃，录制会缺帧，因此不用。
 */
class TraceWriter {
public:
    /** @throws std::runtime_error 文件已存在或无法创建 */
    explicit TraceWriter(const std::string &path);
    ~TraceWriter();
    TraceWriter(const TraceWriter &) = delete;
    TraceWriter &operator=(const TraceWriter &) = delete;

    void Write(const BodyFrame &frame) { Push(frame); }
    void Write(const WindowRecord &window) { Push(window); }

private:
    using Record = std::variant<BodyFrame, WindowRecord>;

    void Push(Record record);
    void Run();

    const std::string path_;
    std::unique_ptr<std::FILE, int (*)(std::FILE *)> file_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Record> records_;
    uint64_t dropped_ = 0;
    bool stopped_ = false;
    std::thread thread_;
};

/**
 * @brief 打开录制文件，按原来的节奏播放其中的帧
 *
 * 只有规划器运行时才录制，间隔 200 ms 以上的帧属于两次运行。每次 Restart 后的第一次 Take 从一次运行的
 * 开头播放，到它的末尾为止：上一次已播完时是下一次运行，否则重播中断的那一次。
 *
 * @throws std::runtime_error 文件无法读取、格式不符或没有身体姿态
 */
std::unique_ptr<BodyInput> OpenRecording(const std::string &path);

}  // namespace pico_runtime

#endif  // PICO_TRACE_H
