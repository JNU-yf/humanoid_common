/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file camera_stream.h
 * @brief RGB 相机流的帧格式
 *
 * 相机流由仿真后端或实机相机节点发布，供需要图像的进程订阅。一条消息是一帧：
 * JSON 头给出相机流名、时钟域、采集时刻和分辨率，负载是 RGB8 像素。
 */

#ifndef CAMERA_STREAM_H
#define CAMERA_STREAM_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace perception {

/** @brief 单帧像素数上限（1920 × 1080）。 */
constexpr std::size_t kCameraMaxPixels = 1920U * 1080U;

/** @brief 相机流的一帧 */
struct CameraFrame {
    std::string name;     ///< 相机流名，由机型 YAML 给出
    std::string clock;    ///< time 所在的时钟域："sim"（仿真时间）或 "robot"（机器人时间）
    std::string session;  ///< 时间轴标识；发布端重启或时间轴回退后变化
    double time = 0.0;    ///< 采集时刻 (s)
    uint64_t sequence = 0;
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;  ///< RGB8，width × height × 3，第 0 行是图像最上面一行
};

/** @brief 一帧消息的字节上限，供订阅端设置接收限制。 */
std::size_t CameraMessageMaxBytes();

/** @brief 编码一帧；字段不合法时抛出 std::runtime_error。 */
void EncodeCameraFrame(const CameraFrame &frame, std::vector<unsigned char> &packet);

/** @brief 解码一帧；格式或字段不合法时抛出 std::runtime_error。 */
CameraFrame DecodeCameraFrame(const void *data, std::size_t size);

class PacketSubscriber;

/** @brief Subscribe to uncompressed frames; keep only the newest unread message. */
class CameraInput {
public:
    explicit CameraInput(const std::string &endpoint);
    ~CameraInput();
    CameraInput(const CameraInput &) = delete;
    CameraInput &operator=(const CameraInput &) = delete;
    // False on timeout; malformed packets throw without changing the output.
    bool Read(CameraFrame &frame, int timeout_ms = 0);

private:
    std::unique_ptr<PacketSubscriber> subscriber_;
};

}  // namespace perception

#endif  // CAMERA_STREAM_H
