/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_rgbd_capture.cpp
 * @brief 进程内 RGB-D 采集测试：核对深度、标定、朝向、时间戳和仿真重置
 */

#include <mujoco/mujoco.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "rgb/mujoco_rgbd_capture.h"
#include "rgb/offscreen_context.h"

namespace {

constexpr int kSkipped = 77;

void Require(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << std::endl;
        std::exit(1);
    }
}

bool Rejects(const std::function<void()> &operation) {
    try {
        operation();
    } catch (const std::invalid_argument &) {
        return true;
    }
    return false;
}

// The camera looks along +X from (0.1, 0.2, 1). The box front face is 1.5 m away, its center
// is 0.3 m left of the optical axis and 0.2 m above it. Nothing else is in view.
const char *kScene = R"(
<mujoco>
    <visual><global offwidth="320" offheight="240"/></visual>
    <worldbody>
        <light pos="0 0 3"/>
        <camera name="head" pos="0.1 0.2 1" xyaxes="0 -1 0 0 0 1" fovy="60"/>
        <camera name="sensor" pos="0.1 0.2 1" xyaxes="0 -1 0 0 0 1" resolution="64 48"
            sensorsize="0.004 0.003" focal="0.003 0.004"/>
        <camera name="orthographic" pos="0.1 0.2 1" xyaxes="0 -1 0 0 0 1" fovy="2" orthographic="true"/>
        <body name="slider" pos="1.7 0.5 1.2">
            <joint name="slide" type="slide" axis="1 0 0"/>
            <geom type="box" size="0.1 0.1 0.1" rgba="1 0 0 1"/>
        </body>
    </worldbody>
</mujoco>
)";

const char *kOtherScene = R"(
<mujoco>
    <worldbody>
        <camera name="head" pos="0 0 1"/>
        <geom type="sphere" size="0.1"/>
        <geom type="sphere" size="0.1" pos="1 0 0"/>
    </worldbody>
</mujoco>
)";

struct Scene {
    mjModel *model = nullptr;
    mjData *data = nullptr;

    explicit Scene(const char *xml = kScene) {
        char pattern[] = "/tmp/humanoid_rgbd_capture_XXXXXX";
        const char *directory = ::mkdtemp(pattern);
        Require(directory != nullptr, "cannot create a temporary directory");
        const std::string path = std::string(directory) + "/scene.xml";
        std::ofstream(path) << xml;
        char error[512] = "";
        model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        // Removed before any check, because a failed check exits without running destructors.
        ::unlink(path.c_str());
        ::rmdir(directory);
        Require(model != nullptr, std::string("cannot load the test scene: ") + error);
        data = mj_makeData(model);
        mj_forward(model, data);
    }
    ~Scene() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

bool OffscreenRenderingAvailable() {
    try {
        perception::OffscreenContext context;
        context.Create(64, 48);
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

void WaitUntilReady(const perception::MujocoRgbdCapture &capture) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (!capture.Ready()) {
        Require(!capture.Failed(), "the capture failed while it was prepared");
        Require(std::chrono::steady_clock::now() < deadline, "the capture did not become ready");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Waits for a frame newer than `after` and runs `before_poll` ahead of every check.
perception::RgbdFrame WaitForFrame(const perception::MujocoRgbdCapture &capture, uint64_t after,
        const std::function<void()> &before_poll = [] {}) {
    perception::RgbdFrame frame;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (std::chrono::steady_clock::now() < deadline) {
        before_poll();
        if (capture.Latest(after, &frame)) return frame;
        Require(!capture.Failed(), "the capture failed while a frame was awaited");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    Require(false, "no RGB-D frame arrived");
    return frame;
}

// Advances simulated time until a frame newer than `after` arrives.
perception::RgbdFrame NextFrame(perception::MujocoRgbdCapture *capture, const Scene &scene,
        double *time, uint64_t after) {
    return WaitForFrame(*capture, after, [&] {
        *time += 0.002;
        capture->Observe(*time, scene.model, scene.data);
    });
}

void ExpectBox(const perception::RgbdFrame &frame, double front_x) {
    // Project the center of the front face with the frame's own calibration.
    const double z = front_x - frame.position[0];
    const int column = static_cast<int>(std::lround(frame.cx - 0.3 * frame.fx / z));
    const int row = static_cast<int>(std::lround(frame.cy - 0.2 * frame.fy / z));
    const auto index = static_cast<std::size_t>(row) * frame.width + column;
    const uint8_t *p = &frame.rgb[3 * index];
    Require(p[0] > 60 && p[0] > 2 * p[1] && p[0] > 2 * p[2], "the projected pixel is not red");
    Require(std::abs(frame.depth_m[index] - z) < 0.002, "depth is not the optical-axis distance");
    Require(frame.depth_m[0] == 0.0f, "background depth must be zero");
}

void CaptureTest(const Scene &scene) {
    perception::RgbdCaptureConfig config;
    config.camera = "head";
    config.width = 160;
    config.height = 120;
    config.fps = 50.0;
    perception::MujocoRgbdCapture capture(config);
    perception::RgbdFrame untouched;
    Require(!capture.Latest(0, &untouched) && untouched.width == 0, "a frame before Prepare");

    capture.Prepare(scene.model);
    WaitUntilReady(capture);
    // A single pose until the checks below are done, so no second frame can arrive among them.
    double time = 0.0;
    capture.Observe(time, scene.model, scene.data);
    const auto first = WaitForFrame(capture, 0);
    Require(capture.Ready() && !capture.Failed(), "capture state");
    Require(first.width == 160 && first.height == 120 && first.sequence == 1 &&
        first.rgb.size() == 160u * 120 * 3 && first.depth_m.size() == 160u * 120, "frame layout");
    const double focal = 60.0 / std::tan(mjPI / 6.0);
    Require(std::abs(first.fx - focal) < 1e-9 && first.fx == first.fy &&
        first.cx == 79.5 && first.cy == 59.5, "intrinsics");
    Require(std::abs(first.position[0] - 0.1) < 1e-12 && std::abs(first.position[1] - 0.2) < 1e-12 &&
        std::abs(first.rotation[2] + 1.0) < 1e-12 && std::abs(first.rotation[7] - 1.0) < 1e-12,
        "extrinsics");
    ExpectBox(first, 1.6);
    Require(!capture.Latest(first.sequence, &untouched), "an old frame was delivered again");

    // The frame shows the pose of its own timestamp.
    scene.data->qpos[0] = 0.4;
    const double moved_at = time;
    auto moved = first;
    while (moved.time <= moved_at) {
        const auto next = NextFrame(&capture, scene, &time, moved.sequence);
        Require(next.time - moved.time >= 1.0 / config.fps - 1e-6, "frames exceed the configured rate");
        moved = next;
    }
    ExpectBox(moved, 2.0);

    // A reset voids old frames. Sequence numbers keep growing for consumers.
    scene.data->qpos[0] = 0.0;
    time = 0.0;
    capture.Observe(time, scene.model, scene.data);
    // Simulated time stands still, so a slow renderer cannot change the expected timestamp.
    const auto restarted = WaitForFrame(capture, 0,
        [&] { capture.Observe(time, scene.model, scene.data); });
    Require(restarted.time == 0.0 && restarted.sequence > moved.sequence, "reset");
    ExpectBox(restarted, 1.6);

    // A pose submitted just before a reset may still wait for the worker when the reset arrives.
    uint64_t last = restarted.sequence;
    for (int round = 0; round < 20; ++round) {
        time = 100.0;
        capture.Observe(time, scene.model, scene.data);
        time = 0.0;
        capture.Observe(time, scene.model, scene.data);
        const auto next = NextFrame(&capture, scene, &time, last);
        Require(next.time < 100.0, "a pose from before the reset was delivered after it");
        last = next.sequence;
    }

    // Invalid geom ids are refused before anything is written, and the capture keeps working.
    for (const int id : {-1, static_cast<int>(scene.model->ngeom)}) {
        const std::vector<std::pair<int, float>> invalid = {{0, 0.0f}, {id, 0.0f}};
        Require(Rejects([&] { capture.Observe(time + 1.0, scene.model, scene.data, &invalid); }),
            "an invalid geom id was accepted");
    }
    // A time that is not finite must not disturb the pacing of later frames.
    for (const double invalid : {std::nan(""), HUGE_VAL}) {
        Require(Rejects([&] { capture.Observe(invalid, scene.model, scene.data); }),
            "a time that is not finite was accepted");
    }
    const auto intact = NextFrame(&capture, scene, &time, last);
    Require(std::isfinite(intact.time), "a frame time is not finite");
    ExpectBox(intact, 1.6);
    // One update between two samples reaches the next frame, whether or not the worker is still drawing.
    uint64_t sequence = intact.sequence;
    for (const bool drawing : {false, true}) {
        for (const float alpha : {0.0f, 1.0f}) {
            time += 1.0;
            capture.Observe(time, scene.model, scene.data);
            if (!drawing) WaitForFrame(capture, sequence);
            time += 0.001;
            const double updated_at = time;
            const std::vector<std::pair<int, float>> update = {{0, alpha}};
            capture.Observe(time, scene.model, scene.data, &update);
            auto frame = NextFrame(&capture, scene, &time, sequence);
            while (frame.time <= updated_at) frame = NextFrame(&capture, scene, &time, frame.sequence);
            sequence = frame.sequence;
            if (alpha > 0.0f) {
                ExpectBox(frame, 1.6);
            } else {
                Require(std::all_of(frame.depth_m.begin(), frame.depth_m.end(),
                    [](float z) { return z == 0.0f; }), "a hidden geom was drawn");
            }
        }
    }
}

// Simulated time does not have to begin at zero.
void NegativeStartTest(const Scene &scene) {
    perception::MujocoRgbdCapture capture({"head", 64, 48, 50.0});
    capture.Prepare(scene.model);
    WaitUntilReady(capture);
    capture.Observe(-0.5, scene.model, scene.data);
    const auto first = WaitForFrame(capture, 0);
    Require(first.time == -0.5 && first.sequence == 1, "the first pose at a negative time was skipped");
}

// The rendering model is a copy, so a capture must not accept another scene.
void ModelChangeTest(const Scene &scene) {
    const Scene other(kOtherScene);
    perception::MujocoRgbdCapture capture({"head", 64, 48, 30.0});
    capture.Prepare(scene.model);
    capture.Prepare(scene.model);
    Require(Rejects([&] { capture.Prepare(other.model); }), "another model was accepted");
    Require(Rejects([&] { capture.Observe(0.0, other.model, other.data); }), "another model was observed");
    // A later model may be loaded at the address of the first one.
    const uint64_t signature = scene.model->signature;
    scene.model->signature = other.model->signature;
    Require(Rejects([&] { capture.Prepare(scene.model); }), "a model at a reused address was accepted");
    scene.model->signature = signature;
    capture.Prepare(scene.model);
}

bool ThreadCreationFails(const std::function<void()> &operation) {
    try {
        operation();
    } catch (const std::system_error &) {
        return true;
    }
    return false;
}

// A capture whose thread could not start must not look prepared.
void ThreadFailureTest(const Scene &scene) {
    perception::MujocoRgbdCapture capture({"head", 160, 120, 50.0});
    rlimit original{};
    Require(::getrlimit(RLIMIT_NPROC, &original) == 0, "cannot read the thread limit");
    rlimit none = original;
    none.rlim_cur = 0;
    Require(::setrlimit(RLIMIT_NPROC, &none) == 0, "cannot lower the thread limit");
    // The limit does not apply to privileged users.
    const bool limited = ThreadCreationFails([] { std::thread([] {}).join(); });
    const bool failed = limited && ThreadCreationFails([&] { capture.Prepare(scene.model); });
    const bool failed_again = limited && ThreadCreationFails([&] { capture.Prepare(scene.model); });
    ::setrlimit(RLIMIT_NPROC, &original);
    Require(failed == limited && failed_again == limited, "a missing rendering thread was not reported");
    double time = 0.0;
    ExpectBox(NextFrame(&capture, scene, &time, 0), 1.6);
}

// An image beyond the scene's offscreen size is allocated from the capture configuration.
void LargeImageTest(const Scene &scene) {
    perception::MujocoRgbdCapture capture({"head", 640, 480, 30.0});
    double time = 0.0;
    const auto frame = NextFrame(&capture, scene, &time, 0);
    Require(frame.width == 640 && frame.height == 480, "large image layout");
    ExpectBox(frame, 1.6);
}

}  // namespace

int main() {
    Require(Rejects([] { perception::MujocoRgbdCapture capture({}); }), "empty camera name accepted");
    Require(Rejects([] { perception::MujocoRgbdCapture capture({"head", 640, 480, 0.0}); }),
        "zero frame rate accepted");
    const Scene scene;
    perception::MujocoRgbdCapture missing({"not_in_the_scene", 64, 48, 30.0});
    Require(Rejects([&] { missing.Prepare(scene.model); }), "a missing camera was accepted");
    // Null pointers are refused before the first frame as well, whether or not a sample would be due.
    perception::MujocoRgbdCapture unprepared({"head", 64, 48, 30.0});
    Require(Rejects([&] { unprepared.Prepare(nullptr); }), "a null model was accepted");
    Require(Rejects([&] { unprepared.Observe(0.0, nullptr, scene.data); }), "a null model was observed");
    Require(Rejects([&] { unprepared.Observe(0.0, scene.model, nullptr); }), "null data was observed");
    for (const char *name : {"sensor", "orthographic"}) {
        perception::MujocoRgbdCapture unsupported({name, 64, 48, 30.0});
        Require(Rejects([&] { unsupported.Prepare(scene.model); }), "an unsupported camera was accepted");
    }
    if (!OffscreenRenderingAvailable()) {
        std::cout << "rgbd capture: SKIPPED (no offscreen OpenGL through EGL)" << std::endl;
        return kSkipped;
    }
    CaptureTest(scene);
    NegativeStartTest(scene);
    ModelChangeTest(scene);
    LargeImageTest(scene);
    ThreadFailureTest(scene);
    std::cout << "rgbd capture: PASS" << std::endl;
    return 0;
}
