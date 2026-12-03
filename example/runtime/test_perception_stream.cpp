/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_perception_stream.cpp
 * @brief Exercise depth, elevation and RGB inputs over the actual ZMQ transport.
 */
#include "rgb/camera_stream.h"
#include "depth/depth_frame.h"
#include "height_map/height_map.h"
#include "depth_fixture.h"
#include "observation_input.h"
#include "robot_base.h"
#include <fstream>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <unistd.h>
#include <zmq.h>

namespace {
using std::chrono::milliseconds;
using std::chrono::seconds;
using perception::Frame;
using perception::FramePublisher;
using perception::FrameReceiver;
using perception::height_map::Geometry;
namespace depth = perception::depth;
namespace grid = perception::height_map;

template<typename Predicate>
void Wait(Predicate done) {
    const auto end = FrameReceiver::Clock::now() + seconds(3);
    while (!done()) {
        assert(FrameReceiver::Clock::now() < end);
        std::this_thread::sleep_for(milliseconds(1));
    }
}

void CheckColor(void *ctx, const std::string &endpoint) {
    perception::FramePublisher pub(ctx, endpoint);
    perception::CameraInput input(endpoint);
    perception::CameraFrame frame{"test", "sim", "camera-session", .5, 1, 2, 2,
        {255, 0, 0, 0, 255, 0, 0, 0, 255, 1, 2, 3}};
    perception::Packet packet;
    perception::EncodeCameraFrame(frame, packet);
    perception::CameraFrame result;
    assert(!input.Read(result));
    Wait([&] { return pub.HasSubscribers(); });
    pub.Send(packet);
    assert(input.Read(result, 1000));
    assert(result.rgb == frame.rgb && result.width == 2 && result.height == 2 && result.name == frame.name);
    assert(result.time == frame.time && result.sequence == 1 && result.clock == "sim" && result.session == frame.session);
    packet.pop_back();
    pub.Send(packet);
    bool rejected = false;
    try { input.Read(result, 1000); } catch (const std::runtime_error &) { rejected = true; }
    assert(rejected && result.rgb == frame.rgb);
}

void CheckElevation(void *ctx, const std::string &endpoint) {
    const Geometry geometry{"base_yaw", 2, 3, .1, .35, -.1};
    Frame f{{1, 1, "first", "sim"}, {0, .165f, 0, -.165f, 0, std::numeric_limits<float>::quiet_NaN()}};
    FramePublisher pub(ctx, endpoint);
    FrameReceiver sub(endpoint, [&geometry](const void *p, size_t n) { return grid::Decode(p, n, geometry); }, .2);
    Wait([&] { return pub.HasSubscribers(); });
    const auto original = grid::Encode(f, geometry);
    pub.Send(original);
    std::vector<float> values;
    perception::FrameStamp latest;
    Wait([&] { return sub.Read(1, "sim", {}, &values, &latest).error.empty(); });
    assert(latest.time == 1 && latest.sequence == 1 && latest.session == "first" && latest.clock == "sim");
    assert(values.size() == 6 && values[1] == .165f && values[3] == -.165f && std::isnan(values[5]));
    assert(!sub.Read(1, "robot", {}).error.empty());
    assert(!sub.Read(.98, "sim", {}).captured_at);
    f.time = 1.05;
    f.sequence++;
    f.values[0] = 42;
    pub.Send(grid::Encode(f, geometry));
    Wait([&] { return sub.Status()["frames"] == 2; });
    assert(sub.Read(1.03, "sim", {}, &values, &latest).error.empty() && values[0] == 0 && latest.time == 1);
    assert(sub.Read(1.05, "sim", {2, .05}, &values).error.empty() && values.size() == 12 && values[6] == 42);
    pub.Send(original);
    Wait([&] { return sub.Status()["rejected"] == 1; });
    const Geometry wrong{"other_frame", 2, 3, .1, .35, -.1};
    pub.Send(grid::Encode(f, wrong));
    Wait([&] { return sub.Status()["rejected"] == 2; });
    assert(!sub.Read(1.05, "sim", {}, &values).error.empty() && values.size() == 12);
    pub.Send(depth::Encode({{1, 1, "camera", "sim"}, std::vector<float>(depth_fixture::kPixels, 1)}, depth_fixture::Recipe().profile));
    Wait([&] { return sub.Status()["rejected"] == 3; });
    f = {{0, 0, "restart", "robot"}, {1, 2, 3, 4, 5, 6}};
    pub.Send(grid::Encode(f, geometry));
    Wait([&] { return sub.Read(0, "robot", {}, &values, &latest).error.empty(); });
    assert(latest.session == "restart" && sub.Status()["frames"] == 1);
    assert(!sub.Read(0, "robot", {2, .1}, &values).error.empty() && values.size() == 6);
}

robot_base::YamlFile Settings() {
    char path[] = "/tmp/perception-input-XXXXXX";
    const int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    std::ofstream(path) << R"(
camera: {type: rgb, name: test, width: 2, height: 1}
grid: {type: height_map, frame_id: base, rows: 1, cols: 2, resolution_m: 0.1, origin_x_m: 0, origin_y_m: 0}
depth: {type: depth, profile: test-profile, body: link, camera: camera, width: 64, height: 36,
        fovy: 58, position: [0, 0, 0], xyaxes: [1, 0, 0, 0, 1, 0]}
hiking:
    frames: 8
    spacing_s: 0.1
    depth: {steps: [crop, inpaint, blur, normalize], crop: [16, 18, 32, 18], inpaint: [0.2, 3], blur: [3, 1], normalize: [2.5, 0]}
vision: {rgb: {layout: chw, scale: 0.5}}
elevation: {height_map: {unknown_fill_m: -1}}
)";
    auto cfg = robot_base::YamlFile::Load(path);
    unlink(path);
    return cfg;
}

void CheckPolicySources(void *ctx, const std::string &endpoint, const robot_base::YamlFile &yaml) {
    FramePublisher cam(ctx, endpoint + "-camera"), map(ctx, endpoint + "-map");
    const auto config = [&](const char *source, const char *policy) {
        return perception::LoadObservationSpec(yaml, source, policy);
    };
    perception::ObservationInput rgb(endpoint + "-camera", .5, config("camera", "vision"));
    perception::ObservationInput height(endpoint + "-map", .5, config("grid", "elevation"));
    Wait([&] { return cam.HasSubscribers() && map.HasSubscribers(); });
    perception::CameraFrame image{"test", "sim", "run", 1, 1, 2, 1, {20, 40, 60, 10, 30, 50}};
    perception::Packet packet;
    perception::EncodeCameraFrame(image, packet);
    cam.Send(packet);
    const auto grid_packet = grid::Encode({{1, 1, "run", "sim"}, {0.25f, std::numeric_limits<float>::quiet_NaN()}},
        {"base", 1, 2, .1, 0, 0});
    map.Send(grid_packet);
    Wait([&] { return rgb.Error(1, "sim").empty() && height.Error(1, "sim").empty(); });
    assert(rgb.Size() == 6 && rgb.Observe(1, "sim", false).stack == std::vector<float>({10, 5, 20, 15, 30, 25}));
    assert(height.Size() == 2 && height.Observe(1, "sim", false).stack == std::vector<float>({.25f, -1.f}));
    const auto strict = config("grid", "without_options");
    bool unknown_rejected = false;
    try { strict.decode(grid_packet.data(), grid_packet.size()); } catch (const std::runtime_error &) {
        unknown_rejected = true;
    }
    assert(unknown_rejected);
    assert(!height.Error(1, "robot").empty() && !rgb.Error(.99, "sim").empty());
    bool rejected = false;
    try { config("camera", "elevation"); } catch (const std::invalid_argument &) { rejected = true; }
    assert(rejected);
}

void CheckDepth(void *ctx, const std::string &endpoint, const robot_base::YamlFile &yaml) {
    FramePublisher pub(ctx, endpoint);
    perception::ObservationInput input(endpoint, .2, perception::LoadObservationSpec(yaml, "depth", "hiking"));
    Wait([&] { return pub.HasSubscribers(); });
    Frame f{{0, 0, "camera", "robot"}, std::vector<float>(depth_fixture::kPixels)};
    const auto send = [&](int tick) {
        f.time = tick * .1;
        ++f.sequence;
        const float raw = 1.f + .1f * tick;
        std::fill(f.values.begin(), f.values.end(), raw);
        pub.Send(depth::Encode(f, depth_fixture::Recipe().profile));
        Wait([&] { return input.Status()["frames"] == f.sequence; });
    };
    for (int i = 0; i < 7; ++i) send(i);
    assert(!input.PrimeHeldInput(.6, "robot").empty());
    send(7);
    assert(input.PrimeHeldInput(.7, "robot").empty());
    const auto last = input.Observe(.7, "robot", false).stack;
    assert(last.size() == 8 * depth_fixture::kFrame);
    for (int i = 0; i < 8; ++i)
        assert(std::abs(last[i * depth_fixture::kFrame] - (1.f + .1f * i) / 2.5f) < 1e-5f);
    Wait([&] { return input.Observe(.7, "robot", true).frame_age_s > .2f; });
    const auto held = input.Observe(.7, "robot", true);
    assert(held.stack == last && held.history_delay_s > .2f);
    send(13);
    const auto gap = input.Observe(1.3, "robot", true);
    assert(gap.stack == last && gap.frame_age_s < .2f && gap.history_delay_s > .2f);
    for (int i = 14; i <= 20; ++i) send(i);
    const auto recovered = input.Observe(2, "robot", true);
    assert(recovered.history_delay_s == 0 && recovered.stack != last);
}
}  // namespace

int main() {
    void *ctx = zmq_ctx_new();
    assert(ctx);
    const std::string endpoint = "ipc://@perception-test-" + std::to_string(getpid());
    CheckColor(ctx, endpoint + "-color");
    CheckElevation(ctx, endpoint + "-grid");
    const auto yaml = Settings();
    CheckDepth(ctx, endpoint + "-depth", yaml);
    CheckPolicySources(ctx, endpoint + "-policy", yaml);
    zmq_ctx_term(ctx);
}
