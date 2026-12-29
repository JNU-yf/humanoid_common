/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_rgbd_capture.cpp
 * @brief MuJoCo 具名相机的离屏 RGB-D 渲染
 */

#include "mujoco_rgbd_capture.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "offscreen_context.h"
#include "robot_base.h"
#include "runtime_logger.h"

namespace perception {
namespace {

constexpr int kMaxSide = 4096;

// Linear optical-axis depth from a window depth that grows with distance.
float MetricDepth(double window, double near, double far) {
    if (!(window >= 0.0 && window < 1.0)) return 0.0f;
    const double z = near * far / (far - window * (far - near));
    return std::isfinite(z) && z >= near && z < far ? static_cast<float>(z) : 0.0f;
}

}  // namespace

class MujocoRgbdCapture::Impl {
public:
    explicit Impl(RgbdCaptureConfig config) : config_(std::move(config)) {
        if (config_.camera.empty() || config_.width < 16 || config_.height < 16 ||
            config_.width > kMaxSide || config_.height > kMaxSide ||
            !std::isfinite(config_.fps) || config_.fps <= 0.0 || config_.fps > 120.0) {
            throw std::invalid_argument("invalid RGB-D capture configuration");
        }
    }

    ~Impl() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_one();
        if (worker_.joinable()) worker_.join();
        ReleaseModel();
    }

    void Prepare(const mjModel *model) {
        if (!model) throw std::invalid_argument("RGB-D capture needs a model");
        if (model_) {
            // An address may be reused by a later model, so the compiled content is compared as well.
            if (model != source_ || model->signature != model_->signature || model->nq != model_->nq ||
                model->nmocap != model_->nmocap || model->ngeom != model_->ngeom) {
                throw std::invalid_argument("the scene model changed, create a new RGB-D capture: " +
                    config_.camera);
            }
            return;
        }
        camera_ = mj_name2id(model, mjOBJ_CAMERA, config_.camera.c_str());
        if (camera_ < 0) {
            throw std::invalid_argument("the scene has no camera named " + config_.camera);
        }
        // Frames carry pinhole intrinsics derived from fovy, which these cameras do not follow.
        if (model->cam_orthographic[camera_] || model->cam_sensorsize[2 * camera_] != 0.0f ||
            model->cam_sensorsize[2 * camera_ + 1] != 0.0f) {
            throw std::invalid_argument("RGB-D capture needs a perspective camera defined by fovy: " +
                config_.camera);
        }
        try {
            Start(model);
        } catch (...) {
            // Without a worker the capture is not prepared, so the caller may try again.
            ReleaseModel();
            throw;
        }
    }

    bool Ready() const { return ready_.load(std::memory_order_acquire); }
    bool Failed() const { return failed_.load(std::memory_order_acquire); }

    void Observe(double time, const mjModel *model, const mjData *data,
            const std::vector<std::pair<int, float>> *visibility) {
        if (!data) throw std::invalid_argument("RGB-D capture needs simulation data");
        if (!std::isfinite(time)) throw std::invalid_argument("RGB-D capture time is not finite");
        Prepare(model);
        if (visibility) {
            for (const auto &item : *visibility) {
                if (item.first < 0 || item.first >= model_->ngeom) {
                    throw std::invalid_argument("invalid geom id in RGB-D visibility: " +
                        std::to_string(item.first));
                }
            }
            // Kept until the next accepted pose, because the worker may be drawing now.
            for (const auto &[id, alpha] : *visibility) geom_alpha_[id] = alpha;
        }
        if (!Ready() || Failed()) return;
        std::unique_lock<std::mutex> lock(mutex_);
        if (time < observed_time_) {
            // The simulation was reset: frames of the previous time axis are void.
            ++epoch_;
            next_due_ = time;
            latest_.reset();
        }
        observed_time_ = time;
        if (pending_ || time + 1.0e-9 < next_due_) return;
        // The private rendering model is idle while pending_ is false.
        for (std::size_t i = 0; i < geom_alpha_.size(); ++i) model_->geom_rgba[4 * i + 3] = geom_alpha_[i];
        std::copy_n(data->qpos, qpos_.size(), qpos_.begin());
        std::copy_n(data->mocap_pos, mocap_pos_.size(), mocap_pos_.begin());
        std::copy_n(data->mocap_quat, mocap_quat_.size(), mocap_quat_.begin());
        pending_time_ = time;
        pending_epoch_ = epoch_;
        pending_ = true;
        next_due_ = time + 1.0 / config_.fps;
        lock.unlock();
        wake_.notify_one();
    }

    bool Latest(uint64_t after_sequence, RgbdFrame *frame) const {
        std::shared_ptr<const RgbdFrame> latest;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest = latest_;
        }
        if (!frame || !latest || latest->sequence <= after_sequence) return false;
        *frame = *latest;
        return true;
    }

private:
    void ReleaseModel() {
        mj_deleteData(data_);
        mj_deleteModel(model_);
        data_ = nullptr;
        model_ = nullptr;
    }

    void Start(const mjModel *model) {
        model_ = mj_copyModel(nullptr, model);
        data_ = model_ ? mj_makeData(model_) : nullptr;
        if (!data_) throw std::runtime_error("cannot allocate the RGB-D rendering model");
        source_ = model;
        // MuJoCo ends the process when it cannot allocate a framebuffer, so request only what is drawn.
        model_->vis.global.offwidth = config_.width;
        model_->vis.global.offheight = config_.height;
        model_->vis.quality.shadowsize = 0;
        geom_alpha_.resize(static_cast<std::size_t>(model_->ngeom));
        for (std::size_t i = 0; i < geom_alpha_.size(); ++i) geom_alpha_[i] = model_->geom_rgba[4 * i + 3];
        qpos_.resize(static_cast<std::size_t>(model_->nq));
        mocap_pos_.resize(static_cast<std::size_t>(model_->nmocap) * 3);
        mocap_quat_.resize(static_cast<std::size_t>(model_->nmocap) * 4);
        worker_ = std::thread([this] { Loop(); });
    }

    void Render(mjvScene *scene, mjrContext *context, const mjvOption &option, mjvCamera *view) {
        // Poses only: positions of bodies, cameras, lights and tendons for drawing.
        mj_kinematics(model_, data_);
        mj_comPos(model_, data_);
        mj_camlight(model_, data_);
        mj_flex(model_, data_);
        mj_tendon(model_, data_);
        mjv_updateScene(model_, data_, &option, nullptr, view, mjCAT_ALL, scene);
        scene->flags[mjRND_SHADOW] = 0;
        scene->flags[mjRND_REFLECTION] = 0;
        const mjrRect viewport{0, 0, config_.width, config_.height};
        mjr_render(viewport, scene, context);
        mjr_readPixels(rgb_.data(), depth_.data(), viewport, context);
    }

    std::shared_ptr<RgbdFrame> MakeFrame(double time) const {
        auto frame = std::make_shared<RgbdFrame>();
        const auto width = static_cast<std::size_t>(config_.width);
        const auto height = static_cast<std::size_t>(config_.height);
        frame->width = config_.width;
        frame->height = config_.height;
        frame->time = time;
        frame->rgb.resize(rgb_.size());
        frame->depth_m.resize(depth_.size());
        const double near = model_->vis.map.znear * model_->stat.extent;
        const double far = model_->vis.map.zfar * model_->stat.extent;
        // OpenGL rows run bottom-up; frames deliver the top row first.
        for (std::size_t row = 0; row < height; ++row) {
            const std::size_t source = (height - 1 - row) * width;
            std::copy_n(rgb_.data() + 3 * source, 3 * width, frame->rgb.data() + 3 * row * width);
            for (std::size_t column = 0; column < width; ++column) {
                frame->depth_m[row * width + column] =
                    MetricDepth(depth_[source + column], near, far);
            }
        }
        frame->fy = 0.5 * config_.height / std::tan(model_->cam_fovy[camera_] * mjPI / 360.0);
        frame->fx = frame->fy;
        frame->cx = 0.5 * (config_.width - 1);
        frame->cy = 0.5 * (config_.height - 1);
        std::copy_n(data_->cam_xpos + 3 * camera_, 3, frame->position.begin());
        std::copy_n(data_->cam_xmat + 9 * camera_, 9, frame->rotation.begin());
        return frame;
    }

    void Loop() {
        mjvScene scene;
        mjv_defaultScene(&scene);
        mjrContext context;
        mjr_defaultContext(&context);
        OffscreenContext gl;
        try {
            robot_base::ThreadLoop::Background("sim_rgbd").Apply();
            const auto pixels = static_cast<std::size_t>(config_.width) * config_.height;
            rgb_.resize(pixels * 3);
            depth_.resize(pixels);
            mjvOption option;
            mjv_defaultOption(&option);
            mjvCamera view;
            mjv_defaultCamera(&view);
            view.type = mjCAMERA_FIXED;
            view.fixedcamid = camera_;
            gl.Create(config_.width, config_.height);
            const int limit = gl.MaxRenderbufferSize();
            // An unknown limit is no reason to refuse the image.
            if (limit > 0 && std::max(config_.width, config_.height) > limit) {
                throw std::runtime_error("the image is larger than this OpenGL device supports");
            }
            mjv_makeScene(model_, &scene, std::max(2000, model_->ngeom + 1000));
            mjr_makeContext(model_, &context, mjFONTSCALE_100);
            mjr_setBuffer(mjFB_OFFSCREEN, &context);
            if (context.currentBuffer != mjFB_OFFSCREEN) {
                throw std::runtime_error("the offscreen framebuffer is unavailable");
            }
            context.readDepthMap = mjDEPTH_ZERONEAR;
            Render(&scene, &context, option, &view);
            ready_.store(true, std::memory_order_release);
            uint64_t sequence = 0;
            while (true) {
                double time = 0.0;
                uint64_t epoch = 0;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    wake_.wait(lock, [this] { return stop_ || pending_; });
                    if (stop_) break;
                    std::copy(qpos_.begin(), qpos_.end(), data_->qpos);
                    std::copy(mocap_pos_.begin(), mocap_pos_.end(), data_->mocap_pos);
                    std::copy(mocap_quat_.begin(), mocap_quat_.end(), data_->mocap_quat);
                    time = pending_time_;
                    epoch = pending_epoch_;
                }
                Render(&scene, &context, option, &view);
                auto frame = MakeFrame(time);
                frame->sequence = sequence + 1;
                // Takes the replaced frame, so its memory is released after the lock.
                std::shared_ptr<const RgbdFrame> exchanged = std::move(frame);
                std::lock_guard<std::mutex> lock(mutex_);
                pending_ = false;
                if (epoch == epoch_) {
                    ++sequence;
                    latest_.swap(exchanged);
                }
            }
        } catch (const std::exception &error) {
            failed_.store(true, std::memory_order_release);
            runtime_logging::Log(runtime_logging::Level::kError,
                "[sim_rgbd] " + config_.camera + ": " + error.what(), false);
        }
        // Released while the GL context is still current.
        mjr_freeContext(&context);
        mjv_freeScene(&scene);
    }

    const RgbdCaptureConfig config_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::atomic<bool> ready_{false};
    std::atomic<bool> failed_{false};
    bool stop_ = false;
    bool pending_ = false;      // A pose is waiting for, or being drawn by, the worker.
    // Any first time is earlier than this, so it starts the time axis like a reset does.
    double observed_time_ = std::numeric_limits<double>::infinity();
    double next_due_ = 0.0;
    double pending_time_ = 0.0;
    uint64_t epoch_ = 0;            // Number of simulation resets seen so far.
    uint64_t pending_epoch_ = 0;    // Value of epoch_ when the pending pose was copied.
    std::shared_ptr<const RgbdFrame> latest_;
    int camera_ = -1;
    const mjModel *source_ = nullptr;   // Compared only, never read after Prepare returns.
    mjModel *model_ = nullptr;
    mjData *data_ = nullptr;    // Used by the worker only once it has started.
    std::vector<float> geom_alpha_;     // Latest opacity of every geom, used by the physics thread.
    std::vector<mjtNum> qpos_;
    std::vector<mjtNum> mocap_pos_;
    std::vector<mjtNum> mocap_quat_;
    std::vector<unsigned char> rgb_;
    std::vector<float> depth_;
    std::thread worker_;
};

MujocoRgbdCapture::MujocoRgbdCapture(RgbdCaptureConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

MujocoRgbdCapture::~MujocoRgbdCapture() = default;

void MujocoRgbdCapture::Prepare(const void *model) {
    impl_->Prepare(static_cast<const mjModel *>(model));
}

bool MujocoRgbdCapture::Ready() const { return impl_->Ready(); }

bool MujocoRgbdCapture::Failed() const { return impl_->Failed(); }

void MujocoRgbdCapture::Observe(double time, const void *model, const void *data,
        const std::vector<std::pair<int, float>> *visibility) {
    impl_->Observe(time, static_cast<const mjModel *>(model), static_cast<const mjData *>(data), visibility);
}

bool MujocoRgbdCapture::Latest(uint64_t after_sequence, RgbdFrame *frame) const {
    return impl_->Latest(after_sequence, frame);
}

}  // namespace perception
