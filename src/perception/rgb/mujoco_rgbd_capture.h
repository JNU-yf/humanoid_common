/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_rgbd_capture.h
 * @brief 在进程内采集 MuJoCo 具名相机的对齐 RGB-D 帧
 */

#ifndef MUJOCO_RGBD_CAPTURE_H
#define MUJOCO_RGBD_CAPTURE_H

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace perception {

struct RgbdCaptureConfig {
    std::string camera;  ///< 场景模型中的相机名
    int width = 640;
    int height = 480;
    double fps = 30.0;   ///< 采集帧率上限 (Hz)，按仿真时间计
};

/** @brief 同一次渲染得到的彩色图和深度图，第一行是图像顶行，像素紧密排列 */
struct RgbdFrame {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;
    std::vector<float> depth_m;  ///< 光轴方向深度（米），0 表示无效或超出裁剪范围
    uint64_t sequence = 0;       ///< 从 1 开始递增
    double time = 0.0;           ///< 所渲染位姿的仿真时间
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    std::array<double, 3> position = {};  ///< 相机在世界坐标系中的位置
    std::array<double, 9> rotation = {};  ///< 相机到世界的旋转（按行），相机轴 +X 右、+Y 上、-Z 前
};

/**
 * @brief 进程内 RGB-D 采集
 *
 * Observe() 在物理线程每步调用，到达帧间隔时复制一份位姿，不等待渲染。渲染在自己的
 * 线程和离屏 GL 上下文中完成。Prepare() 复制模型并开始首次绘制，首次绘制要上传网格和
 * 纹理，完成后 Ready() 返回 true。
 *
 * 无法创建离屏上下文，或图像尺寸超出 OpenGL 设备上限时，记录一条错误并停止出帧，仿真继续
 * 运行。设备不提供上限查询时不检查尺寸。MuJoCo 自身的渲染错误（例如显存不足）由 mju_error 处理，默认会终止进程。
 *
 * 一个实例只用于首次传入的模型，更换场景后要重新创建。
 */
class MujocoRgbdCapture {
public:
    /** @throws std::invalid_argument 配置不合法 */
    explicit MujocoRgbdCapture(RgbdCaptureConfig config);
    ~MujocoRgbdCapture();

    MujocoRgbdCapture(const MujocoRgbdCapture &) = delete;
    MujocoRgbdCapture &operator=(const MujocoRgbdCapture &) = delete;

    /**
     * @throws std::invalid_argument model 为空，模型中没有该相机，相机不是用 fovy 定义的透视相机，
     *         或模型与首次传入的不同
     * @throws std::system_error 无法启动渲染线程，此后可以重新调用
     */
    void Prepare(const void *model);
    bool Ready() const;
    /** @return 渲染是否已因错误停止 */
    bool Failed() const;

    /**
     * @param model, data 当前物理步的 mjModel / mjData，只在调用期间读取
     * @param visibility 要更新的 geom 编号和不透明度，从下一次采样的位姿起生效并沿用；为空时不变。
     *        与仿真窗口相同，数值写入 geom_rgba 的 alpha 分量，材质颜色按 MuJoCo 的规则取用
     * @throws std::invalid_argument 同 Prepare()，或 data 为空，或 time 不是有限值，或 visibility 含有无效的 geom 编号
     */
    void Observe(double time, const void *model, const void *data,
            const std::vector<std::pair<int, float>> *visibility = nullptr);

    /** @brief 取序号大于 after_sequence 的最新帧；没有新帧时返回 false，frame 不变。 */
    bool Latest(uint64_t after_sequence, RgbdFrame *frame) const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace perception

#endif  // MUJOCO_RGBD_CAPTURE_H
