/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_pico_bridge.cpp
 * @brief 验证人体姿态的重建、标定与重采样、步幅放大、录制回放，以及从录制文件、头显到跟踪策略的整条链路
 */

#include <dlfcn.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "brain_service/session.h"
#include "motion_planner/planner_binding.h"
#include "motion_planner/reference/smpl_window.h"
#include "policy_adapter/policy_adapter.h"
#include "body_tracker.h"
#include "pico_bridge.h"
#include "pico_trace.h"
#include "pxrea_sdk.h"
#include "runtime_logger.h"
#include "smpl_skeleton.h"
#include "stride_assist.h"

namespace {

namespace planner = behavior_manager::motion_planner;
namespace adapter = behavior_manager::policy_adapter;
using motion_reference::SmplWindow;
using pico_runtime::BodyFrame;
using pico_runtime::BodyTracker;
using pico_runtime::InputState;
using pico_runtime::kBodyJoints;
using pico_runtime::Pose;
using Body = std::array<Pose, kBodyJoints>;

constexpr int64_t kMs = 1'000'000;
constexpr int64_t kFrameNs = 11'111'111;  // 90 Hz

void Require(bool ok, const std::string &message) {
    if (!ok) throw std::runtime_error(message);
}

bool Near(double left, double right, double tolerance) { return std::abs(left - right) <= tolerance; }

template <class F>
void ExpectFailure(F operation, const std::string &expected) {
    try {
        operation();
    } catch (const std::exception &error) {
        Require(std::string(error.what()).find(expected) != std::string::npos, error.what());
        return;
    }
    throw std::runtime_error("not rejected: " + expected);
}

struct TempFile {
    explicit TempFile(const std::string &name) : path("/tmp/pico_bridge_" + std::to_string(::getpid()) + name) {}
    ~TempFile() { std::remove(path.c_str()); }
    const std::string path;
};

/** @brief 把作用域内的日志写入临时目录，供检查 */
class LogCapture {
public:
    LogCapture() : config_(".yaml"), root_(config_.path + "_logs") {
        std::ofstream(config_.path) << "logging:\n  directory: " << root_.string() <<
            "\n  level: info\n  console: {enabled: false}\n  file: {enabled: true}\n";
        session_.emplace(robot_base::YamlFile::Load(config_.path), config_.path, "pico", false);
        directory_ = runtime_logging::GetSessionDirectory();
    }

    ~LogCapture() {
        session_.reset();
        std::filesystem::remove_all(root_);
    }

    std::string Text() const {
        std::string text;
        for (const auto &entry : std::filesystem::directory_iterator(directory_)) {
            if (entry.path().extension() != ".log") continue;
            std::ostringstream content;
            content << std::ifstream(entry.path()).rdbuf();
            text += content.str();
        }
        return text;
    }

    // Repeats the action until the log shows the message. The log is written in the background, and the logger
    // drops a message rather than wait for its queue.
    template <class F>
    bool Shows(const std::string &expected, F action) const {
        for (int attempt = 0; attempt < 5; ++attempt) {
            action();
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
            while (std::chrono::steady_clock::now() < deadline) {
                if (Text().find(expected) != std::string::npos) return true;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        return false;
    }

private:
    const TempFile config_;
    const std::filesystem::path root_;
    std::filesystem::path directory_;
    std::optional<runtime_logging::Session> session_;
};

/**
 * @brief 头显上报的人：双臂平举，站立或坐着
 * @param yaw 向左转的角度
 * @param at 双脚中点，x 向右、y 向上、z 向后
 */
Body Person(bool standing = true, double yaw = 0.0, const Eigen::Vector3d &at = Eigen::Vector3d::Zero()) {
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()));
    Body body;
    body.fill({at, turn});
    const auto place = [&](std::size_t joint, double x, double y, double z) {
        body[joint].position = at + turn * Eigen::Vector3d(x, y, z);
    };
    const double hip = standing ? 0.9 : 0.5;
    const double knee_z = standing ? 0.0 : -0.4;
    place(0, 0.0, hip + 0.05, 0.0);
    for (std::size_t side = 0; side < 2; ++side) {
        const double x = side == 0 ? -0.1 : 0.1;
        place(1 + side, x, hip, 0.0);
        place(4 + side, x, 0.5, knee_z);
        place(7 + side, x, 0.1, knee_z);
    }
    return body;
}

BodyFrame Frame(int64_t time_ns, const Body &body, int64_t delay_ns = 0) {
    BodyFrame frame{};
    frame.packet_ns = frame.body_ns = time_ns;
    frame.received_ns = time_ns + delay_ns;
    frame.generation = 1;
    frame.joints = body;
    frame.joint_ns.fill(time_ns);
    for (Pose &device : frame.devices) device = {Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()};
    return frame;
}

// As the headset reports it: only the head has a time of its own. Tracking noise moves each joint that is measured.
BodyFrame HeadTimed(BodyFrame frame, bool measured = true) {
    const double noise = measured ? 1.0e-9 * static_cast<double>(frame.packet_ns / kMs % 1000) : 0.0;
    for (std::size_t joint = 0; joint < kBodyJoints; ++joint) {
        frame.joints[joint].position.x() += noise;
        if (joint != 15) frame.joint_ns[joint] = 0;
    }
    return frame;
}

void SkeletonTest() {
    const auto straight = pico_runtime::Reconstruct(Person());
    Require(straight.root.angularDistance(Eigen::Quaterniond::Identity()) < 1.0e-9, "forward is not +x");
    // Joint 20 is the left wrist: x forward, y left, z up.
    const Eigen::Vector3d wrist = straight.joints.col(20) - straight.joints.col(0);
    Require((wrist - Eigen::Vector3d(-0.0727, 0.6671, 0.3877)).norm() < 1.0e-3, "rest pose differs");

    const auto turned = pico_runtime::Reconstruct(Person(true, 0.5, {1.0, 0.0, 2.0}));
    Require(Near(pico_runtime::Heading(turned.root), 0.5, 1.0e-9), "left turn is not positive");
    Require((turned.pelvis - Eigen::Vector3d(-2.0, -1.0, 0.95)).norm() < 1.0e-9, "pelvis axes differ");
    const Eigen::Vector3d turned_wrist = turned.joints.col(20) - turned.joints.col(0);
    Require((turned_wrist - wrist).norm() < 1.0e-9, "joints are not relative to the root");
    // The offset of the encoder's training data keeps its direction in the world when the person turns.
    Require((turned.root * turned.joints.col(0) - Eigen::Vector3d(-0.3514, -0.0031, 0.0120)).norm() < 1.0e-3,
        "offset of the root differs");

    Body raised = Person();
    const Eigen::Quaterniond up(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()));
    for (const std::size_t joint : {16, 18, 20, 22}) raised[joint].orientation = up;
    const auto arm = pico_runtime::Reconstruct(raised).joints;
    Require((arm.col(20) - arm.col(16) - Eigen::Vector3d(-0.0449, 0.0489, 0.5061)).norm() < 1.0e-3,
        "raised arm does not point up");

    const auto standing = pico_runtime::MeasureStance(Person());
    const auto sitting = pico_runtime::MeasureStance(Person(false));
    Body broken = Person();
    broken[7].position.y() = -0.4;
    const auto uneven = pico_runtime::MeasureStance(broken);
    Require(standing.Standing() && Near(standing.pelvis_height, 0.85 / 0.8, 1.0e-9), "standing not recognized");
    Require(sitting.measurable && !sitting.Standing(), "sitting accepted");
    Require(!uneven.measurable && !uneven.Standing(), "uneven legs accepted");
}

void CalibrationTest() {
    // During the pause either no frame arrives or one joint is frozen: it keeps its time, or its pose without one.
    const auto calibrated_ms = [](auto person, int64_t from_ms = 0, int64_t to_ms = 0, bool frozen = false,
            bool head_timed = false) {
        BodyTracker tracker;
        for (int64_t time = 1; time < 2500 * kMs; time += kFrameNs) {
            BodyFrame frame = Frame(time, person(time));
            if (head_timed) frame = HeadTimed(frame);
            if (time >= from_ms * kMs && time < to_ms * kMs) {
                if (!frozen) continue;
                if (head_timed) {
                    frame.joints[7] = person(from_ms * kMs)[7];
                } else {
                    frame.joint_ns[7] = from_ms * kMs;
                }
            }
            tracker.Add(frame);
            if (tracker.Calibrated()) return time / kMs;
        }
        return int64_t{-1};
    };
    const auto standing = [](int64_t) { return Person(); };
    Require(calibrated_ms(standing) >= 500 && calibrated_ms(standing) < 520, "must stand for half a second");
    Require(calibrated_ms([](int64_t) { return Person(false); }) < 0, "calibrated while sitting");
    const auto sits_once = [](int64_t time) { return Person(time < 295 * kMs || time > 305 * kMs); };
    Require(calibrated_ms(sits_once) > 800, "sitting does not restart the wait");
    Require(calibrated_ms(standing, 300, 450) > 940, "a gap does not restart the wait");
    Require(calibrated_ms(standing, 100, 1500, true) >= 2000, "calibrated on a frozen joint");
    const int64_t head_timed_ms = calibrated_ms(standing, 0, 0, false, true);
    Require(head_timed_ms >= 500 && head_timed_ms < 520, "joints without a time are not accepted");
    Require(calibrated_ms(standing, 100, 1500, true, true) >= 2000, "calibrated on a frozen joint without a time");

    BodyTracker tracker;
    int64_t time = 1;
    for (; !tracker.Calibrated(); time += kFrameNs) tracker.Add(Frame(time, Person()));
    BodyFrame reconnected = Frame(time, Person());
    ++reconnected.generation;
    tracker.Add(reconnected);
    Require(!tracker.Calibrated(), "calibration survived a reconnection");
}

// The operator stands for a second, then walks forward at 1 m/s. Packets arrive up to 19 ms late.
void ResamplingTest() {
    constexpr int64_t kWalkNs = 1000 * kMs;
    const std::array<int64_t, 6> delays = {2, 14, 5, 19, 0, 8};
    const auto person = [](int64_t time) {
        const double distance = static_cast<double>(std::max<int64_t>(time - kWalkNs, 0)) * 1.0e-9;
        return Person(true, 0.3, Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()) * Eigen::Vector3d(0, 0, -distance));
    };
    // Windows every 20 ms while the frames of [gap_ns, resume_ns) are missing, or one joint is frozen from gap_ns on:
    // it keeps its time, or its pose without one.
    enum class Frozen { NONE, TIME, POSE };
    const auto play = [&](int64_t gap_ns, int64_t resume_ns, Frozen frozen, auto check) {
        BodyTracker tracker;
        std::size_t index = 0;
        int64_t frame = 1;
        int64_t received = 0;
        for (int64_t now = 20 * kMs; now < 3000 * kMs; now += 20 * kMs) {
            for (; frame <= now; frame += kFrameNs, ++index) {
                const int64_t arrival = std::max(received, frame + delays[index % delays.size()] * kMs);
                if (arrival > now) break;
                received = arrival;
                BodyFrame next = Frame(frame, person(frame), arrival - frame);
                if (frozen == Frozen::POSE) next = HeadTimed(next);
                if (frozen == Frozen::POSE && frame >= gap_ns) next.joints[5] = person(gap_ns)[5];
                if (frozen == Frozen::TIME && frame >= gap_ns) next.joint_ns[5] = gap_ns;
                if (frozen != Frozen::NONE || frame < gap_ns || frame >= resume_ns) tracker.Add(next);
            }
            check(now, tracker.Sample(now), tracker.Calibrated());
        }
    };
    play(0, 0, Frozen::NONE, [&](int64_t now, const auto &window, bool) {
        // Half a second of standing and 200 ms of history.
        Require(now > 680 * kMs || !window, "window without a full history");
        Require(now < 760 * kMs || window, "window missing at " + std::to_string(now / kMs) + " ms");
        if (now < kWalkNs + 500 * kMs) return;
        Require(Near(pico_runtime::Heading(window->back().root), 0.0, 1.0e-6), "heading not relative to the start");
        for (std::size_t i = 1; i < window->size(); ++i) {
            const Eigen::Vector3d step = (*window)[i].pelvis - (*window)[i - 1].pelvis;
            Require(Near(step.x(), 0.02, 0.002) && Near(step.y(), 0.0, 1.0e-6), "frames are not 20 ms apart");
        }
        const double lag = static_cast<double>(now - kWalkNs) * 1.0e-9 - window->back().pelvis.x();
        Require(lag > 0.02 && lag < 0.06, "window lags by " + std::to_string(lag) + " s");
    });
    const auto pause = [&](int64_t gap_ms, Frozen frozen = Frozen::NONE) {
        int64_t missing = 0;
        play(2000 * kMs, (2000 + gap_ms) * kMs, frozen, [&](int64_t now, const auto &window, bool calibrated) {
            if (now < kWalkNs) return;
            Require(calibrated, "calibration lost in a gap");
            if (!window) missing += 20;
        });
        return missing;
    };
    // The 177 ms gap of a recorded session. The planner tolerates 220 ms without a new window.
    Require(pause(90) == 0, "short gap interrupts the windows");
    Require(pause(177) > 0 && pause(177) <= 100, "windows must resume with the first frame");
    Require(pause(300) >= 380, "a long gap must not be interpolated");
    Require(pause(0, Frozen::TIME) >= 860, "a frozen joint must stop the windows");
    Require(pause(0, Frozen::POSE) >= 860, "a frozen joint without a time must stop the windows");
}

void StrideTest() {
    const auto walk = [](double speed_x, double speed_y, double step_x) {
        pico_runtime::StrideAssist assist({0.3, 0.5});
        auto pose = pico_runtime::Reconstruct(Person());
        for (int64_t now = 20 * kMs; now < 1000 * kMs; now += 20 * kMs) {
            assist.Update(pose, now);
            pose.pelvis += Eigen::Vector3d(speed_x, speed_y, 0.0) * 0.02;
        }
        auto joints = pose.joints;
        joints(0, 7) += step_x;
        joints(1, 7) += 0.1;
        const auto before = joints;
        assist.Apply(joints);
        return std::make_pair(Eigen::Vector2d(assist.Gain()), pico_runtime::JointPositions(joints - before));
    };
    const auto [still, still_shift] = walk(0.0, 0.0, -0.2);
    const auto [forward, forward_shift] = walk(0.5, 0.0, 0.2);
    Require(still.isZero() && still_shift.isZero() && forward.isZero() && forward_shift.isZero(),
        "standing and walking forward must stay unchanged");
    const auto [back, back_shift] = walk(-0.5, 0.0, -0.2);
    Require(Near(back.x(), 0.3, 1.0e-3) && Near(back.y(), 0.0, 1.0e-9), "no gain while walking back");
    Require(Near(back_shift(0, 7), -0.06, 1.0e-3) && Near(back_shift(0, 10), -0.06, 1.0e-3) &&
        Near(back_shift(0, 4), -0.03, 1.0e-3) && Near(back_shift.col(8).norm(), 0.0, 1.0e-9) &&
        Near(back_shift.row(2).norm(), 0.0, 1.0e-9), "backward step not enlarged");
    const auto [side, side_shift] = walk(0.0, 0.5, 0.0);
    Require(Near(side.y(), 0.5, 1.0e-3) && Near(side_shift(1, 7), 0.05, 1.0e-3), "side step not enlarged");
    Require(Near(walk(-0.5, 0.0, -1.0).second(0, 7), -0.15, 1.0e-9), "shift not limited");

    // A turn after the stance was learned is not a step.
    pico_runtime::StrideAssist assist({0.3, 0.5});
    int64_t now = 20 * kMs;
    for (; now < 1000 * kMs; now += 20 * kMs) assist.Update(pico_runtime::Reconstruct(Person()), now);
    auto turned = pico_runtime::Reconstruct(Person(true, M_PI / 2.0));
    for (; now < 2000 * kMs; now += 20 * kMs) {
        turned.pelvis.y() -= 0.5 * 0.02;
        assist.Update(turned, now);
    }
    auto joints = turned.joints;
    assist.Apply(joints);
    Require(Near(assist.Gain().x(), 0.3, 1.0e-3), "no gain while walking back after a turn");
    Require((joints - turned.joints).norm() < 1.0e-9, "the heading changes the shift");
}

void RecordingTest() {
    const TempFile file(".jsonl");
    std::vector<BodyFrame> frames;
    for (int i = 0; i < 20; ++i) {
        frames.push_back(Frame(1'000'000'000'000'000'000 + i * kFrameNs, Person(true, 0.1 * i), (i % 3) * kMs));
    }
    {
        pico_runtime::TraceWriter trace(file.path);
        for (const auto &frame : frames) trace.Write(frame);
        trace.Write(pico_runtime::WindowRecord{
            7, 8, 9, pico_runtime::Reconstruct(frames[0].joints), Eigen::Vector2d(0.25, 0.5)});
        ExpectFailure([&] { pico_runtime::TraceWriter again(file.path); }, file.path);
    }
    const auto recording = pico_runtime::OpenRecording(file.path);
    for (int round = 0; round < 2; ++round) {
        recording->Restart();
        const int64_t start = 5000 * kMs + round;
        std::vector<BodyFrame> played;
        for (int64_t now = start; !recording->Finished(); now += kMs) {
            for (auto &frame : recording->Take(now)) {
                Require(frame.received_ns <= now && now - frame.received_ns < kMs, "frame not played on time");
                played.push_back(std::move(frame));
            }
            Require(recording->State(now) == InputState::TRACKING, "recording reported as lost");
        }
        Require(played.size() == frames.size(), "frames lost");
        for (std::size_t i = 0; i < frames.size(); ++i) {
            Require(played[i].body_ns == frames[i].body_ns && played[i].joint_ns == frames[i].joint_ns &&
                played[i].received_ns - start == frames[i].received_ns - frames[0].received_ns, "times changed");
            for (std::size_t joint = 0; joint < kBodyJoints; ++joint) {
                const Pose &pose = played[i].joints[joint];
                Require((pose.position - frames[i].joints[joint].position).norm() < 1.0e-6 &&
                    pose.orientation.angularDistance(frames[i].joints[joint].orientation) < 1.0e-6, "pose changed");
            }
        }
        const int64_t end = played.back().received_ns;
        Require(recording->State(end + 101 * kMs) == InputState::STALE, "the end is not visible");
    }

    std::ofstream(file.path, std::ios::app) << "{\"type\":\"body\"}\n";
    ExpectFailure([&] { pico_runtime::OpenRecording(file.path); }, "第 23 行");
    std::ofstream(file.path) << "{\"type\":\"trace_summary\"}\n{\"body\":";
    ExpectFailure([&] { pico_runtime::OpenRecording(file.path); }, "没有身体姿态");
    ExpectFailure([] { pico_runtime::OpenRecording("/nonexistent"); }, "/nonexistent");
}

// A pause that the planner would survive separates two runs as well.
void RecordedRunsTest(int64_t pause_ms) {
    const TempFile file(".jsonl");
    {
        pico_runtime::TraceWriter trace(file.path);
        for (int i = 0; i < 30; ++i) {
            const int64_t pause = i < 20 ? 0 : pause_ms * kMs;
            trace.Write(Frame(1000 * kMs + pause + i * kFrameNs, Person(), 0));
        }
    }
    const auto recording = pico_runtime::OpenRecording(file.path);
    int64_t now = 9000 * kMs;
    // Starts the planner and lets it run until it has `count` frames; returns the recorded time of the first one.
    const auto play = [&](std::size_t count) {
        recording->Restart();
        now += 3000 * kMs;
        std::vector<BodyFrame> played;
        for (const int64_t end = now + 1000 * kMs; played.size() < count && now < end; now += kMs) {
            for (auto &frame : recording->Take(now)) played.push_back(std::move(frame));
            Require(recording->State(now) == InputState::TRACKING, "a restarted recording reported as lost");
        }
        Require(played.size() == count, "the run is not played at once");
        return played.front().body_ns;
    };
    const int64_t first = play(8);
    Require(play(20) == first, "an interrupted run is not repeated");
    for (const int64_t end = now + 6000 * kMs; now < end; now += kMs) {
        Require(recording->Take(now).empty(), "the second run is played without a new start");
    }
    Require(recording->State(now) == InputState::STALE && !recording->Finished(), "the end of a run is not visible");
    const int64_t second = play(4);
    Require(second > first + pause_ms * kMs && !recording->Finished(), "the second run is not played after the first");
    Require(play(10) == second && recording->Finished(), "the last run does not end the recording");
}

void WriteFailureTest() {
    const LogCapture log;
    const TempFile file(".jsonl");
    rlimit unlimited{};
    Require(getrlimit(RLIMIT_FSIZE, &unlimited) == 0, "no limit for the file size");
    // Beyond the limit a write fails as it does on a full disk.
    const rlimit limit{64 * 1024, unlimited.rlim_max};
    const auto handler = std::signal(SIGXFSZ, SIG_IGN);
    Require(setrlimit(RLIMIT_FSIZE, &limit) == 0, "limit for the file size not set");
    std::optional<pico_runtime::TraceWriter> trace;
    const auto record = [&] {
        trace.reset();
        std::remove(file.path.c_str());
        trace.emplace(file.path);
        for (int i = 0; i < 100; ++i) trace->Write(Frame(i * kFrameNs, Person()));
    };
    const bool reported = log.Shows("录制写入失败", record);
    const bool incomplete = log.Shows("录制文件不完整", [&] {
        if (!trace) record();
        trace.reset();
    });
    setrlimit(RLIMIT_FSIZE, &unlimited);
    std::signal(SIGXFSZ, handler);
    Require(reported, "a failed write is not reported while recording");
    Require(incomplete, "an incomplete file is not reported");
}

class FakeInput : public pico_runtime::BodyInput {
public:
    void Restart() override {
        frames.clear();
        stop = false;
    }
    std::vector<BodyFrame> Take(int64_t) override { return std::exchange(frames, {}); }
    InputState State(int64_t) const override { return state; }
    bool StopPressed() const override { return stop; }
    // One second of the given person that ended some time ago. Frozen joints keep the time of an old packet, or
    // their pose if only the head has a time.
    void Show(const Body &body, int64_t ended_ms = 0, bool frozen = false) {
        const int64_t end = pico_runtime::MonotonicNs() - ended_ms * kMs;
        for (int64_t time = end - 1000 * kMs; time <= end; time += kFrameNs) {
            BodyFrame frame = Frame(time, body);
            if (head_timed) {
                frame = HeadTimed(frame, !frozen);
            } else if (frozen) {
                frame.joint_ns.fill(1);
            }
            frames.push_back(frame);
        }
    }

    std::vector<BodyFrame> frames;
    InputState state = InputState::TRACKING;
    bool stop = false;
    bool head_timed = false;
};

void SourceTest() {
    pico_runtime::PicoConfig config;
    config.simulation_only = true;
    auto fake = std::make_unique<FakeInput>();
    FakeInput &input = *fake;
    const auto setup = pico_runtime::MakeSource(config, std::move(fake));
    brain_runtime::Source &source = *setup.source;
    brain_runtime::History history(1);
    auto &robot = history.back();
    robot.clock = "sim";
    robot.base_quat = {std::cos(0.35), 0.0, 0.0, std::sin(0.35)};
    const auto predict = [&] {
        ++robot.sequence;
        robot.time += 0.02;
        return source.Predict(history);
    };

    source.Reset();
    input.Show(Person(false));
    Require(!predict(), "window published for a sitting operator");
    source.Reset();
    input.Show(Person(true, 1.0), 200);
    Require(!predict(), "window published from old frames");
    source.Reset();
    input.Show(Person(true, 1.0));
    const auto prediction = predict();
    Require(prediction && prediction->observation_time == robot.time, "no window for the robot state");
    const auto &window = prediction->reference.Get<SmplWindow>();
    Require(window.Validate().empty(), "invalid window");
    // Both face the same way when the operator is calibrated.
    for (std::size_t i = 0; i < SmplWindow::kFrames; ++i) {
        const float *q = window.root_quat.data() + 4 * i;
        Require(Near(q[0], std::cos(0.35), 1.0e-5) && Near(q[3], std::sin(0.35), 1.0e-5), "robot heading not applied");
    }
    Require(!source.Predict(history), "one robot state answered twice");
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    const auto later = predict();
    Require(later && Near(later->reference.Get<SmplWindow>().root_quat[3], std::sin(0.35), 1.0e-5),
        "the heading must stay the one of the calibration");
    robot.clock = "robot";
    Require(!predict(), "simulation input published to a robot");
    input.stop = true;
    Require(!predict(), "simulation input ended the run of a robot");
}

// The session asks again while the robot sends nothing new. A recording must wait for the robot.
void RepeatedStateTest() {
    const TempFile file(".repeated.jsonl");
    {
        pico_runtime::TraceWriter trace(file.path);
        for (int i = 0; i < 10; ++i) trace.Write(Frame(1000 * kMs + i * kFrameNs, Person()));
    }
    const auto setup = pico_runtime::MakeSource({}, pico_runtime::OpenRecording(file.path));
    brain_runtime::History history(1);
    history.back().base_quat = {1.0, 0.0, 0.0, 0.0};
    history.back().sequence = 1;
    setup.source->Reset();
    for (int i = 0; i < 20; ++i) {  // Twice as long as the recording.
        setup.source->Predict(history);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    Require(!setup.source->Finished(), "a recording played on without the robot");
    ++history.back().sequence;
    setup.source->Predict(history);
    Require(setup.source->Finished(), "a recording does not go on with the next state");
}

// The robot's first states can arrive before the first frame, when there is no stance to describe yet.
void ReminderTest() {
    const LogCapture log;
    auto fake = std::make_unique<FakeInput>();
    FakeInput &input = *fake;
    const auto setup = pico_runtime::MakeSource({}, std::move(fake));
    brain_runtime::History history(1);
    history.back().base_quat = {1.0, 0.0, 0.0, 0.0};
    const auto predict = [&] {
        ++history.back().sequence;
        return setup.source->Predict(history);
    };
    const bool described = log.Shows("盆骨高度 0.56", [&] {
        setup.source->Reset();
        Require(!predict(), "window published without a frame");
        input.Show(Person(false));
        Require(!predict(), "window published for a sitting operator");
    });
    Require(described && log.Text().find("腿长不合理") == std::string::npos,
        "the reminder does not describe the operator: " + log.Text());
}

// After a lost body calibration the packets go on with the last joints, before or while the robot follows. Either
// every joint has a time of its own or only the head.
void FrozenBodyTest(bool head_timed) {
    for (const bool following : {false, true}) {
        const LogCapture log;
        auto fake = std::make_unique<FakeInput>();
        FakeInput &input = *fake;
        input.head_timed = head_timed;
        const auto setup = pico_runtime::MakeSource({}, std::move(fake));
        brain_runtime::History history(1);
        history.back().base_quat = {1.0, 0.0, 0.0, 0.0};
        const auto predict = [&] {
            ++history.back().sequence;
            return setup.source->Predict(history);
        };
        const bool reported = log.Shows("身体数据停止更新", [&] {
            setup.source->Reset();
            if (following) {
                input.Show(Person());
                Require(predict().has_value(), "no window for a standing operator");
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }
            input.Show(Person(), 0, true);
            Require(!predict(), "window published from a frozen body");
        });
        Require(reported && log.Text().find("请站直") == std::string::npos,
            "the frozen body is not reported: " + log.Text());
    }
}

// A loss that the headset reports stops the windows while the last frame is still fresh.
void LostInputTest() {
    auto fake = std::make_unique<FakeInput>();
    FakeInput &input = *fake;
    const auto setup = pico_runtime::MakeSource({}, std::move(fake));
    brain_runtime::History history(1);
    history.back().base_quat = {1.0, 0.0, 0.0, 0.0};
    const auto predict = [&](InputState state) {
        input.Show(Person());
        input.state = state;
        ++history.back().sequence;
        return setup.source->Predict(history);
    };
    setup.source->Reset();
    Require(predict(InputState::TRACKING).has_value(), "no window for a standing operator");
    for (const InputState lost : {InputState::NO_SERVER, InputState::NO_DEVICE, InputState::SEVERAL_DEVICES,
            InputState::DEVICE_MISSING, InputState::NO_PACKET, InputState::BAD_PACKET, InputState::WRONG_MODE,
            InputState::UNFOCUSED, InputState::CONTROLLER_UNVERIFIED, InputState::CONTROLLER_LOST,
            InputState::HEAD_LOST, InputState::BODY_LOST, InputState::STALE}) {
        Require(!predict(lost), std::string("window published despite: ") + pico_runtime::Describe(lost));
        Require(predict(InputState::TRACKING).has_value(), "the robot does not follow again after a short loss");
    }
    input.stop = true;
    const auto prediction = predict(InputState::CONTROLLER_LOST);
    Require(prediction && !prediction->finish_reason.empty(), "a loss hides the operator's stop");
}

// The operator ends the run with the four buttons, before or while the robot follows. Only a new run follows again.
void StopTest() {
    for (const bool following : {false, true}) {
        const LogCapture log;
        auto fake = std::make_unique<FakeInput>();
        FakeInput &input = *fake;
        const auto setup = pico_runtime::MakeSource({}, std::move(fake));
        brain_runtime::History history(1);
        history.back().base_quat = {1.0, 0.0, 0.0, 0.0};
        const auto follows = [&] {
            input.Show(Person());
            ++history.back().sequence;
            const auto prediction = setup.source->Predict(history);
            return prediction && prediction->finish_reason.empty() && !prediction->reference.Empty();
        };
        const bool reported = log.Shows("A+B+X+Y", [&] {
            setup.source->Reset();
            Require(!following || follows(), "no window for a standing operator");
            input.stop = true;
            for (int state = 0; state < 3; ++state) {  // Every state, because a single message can be lost.
                input.Show(Person());
                ++history.back().sequence;
                const auto prediction = setup.source->Predict(history);
                Require(prediction && prediction->reference.Empty() &&
                    prediction->finish_reason.find("A+B+X+Y") != std::string::npos,
                    "the four buttons did not end the run");
            }
        });
        Require(reported, "the stop is not reported: " + log.Text());
        setup.source->Reset();
        Require(follows(), "a new run does not follow the operator");
    }
}

// Keeps the windows that the planner hands to a tracking policy.
class Follower : public adapter::PolicyAdapter, public planner::ReferenceSink {
public:
    explicit Follower(const adapter::Config &config) {
        Bind<SmplWindow>([this](const SmplWindow &window, double, bool, double) {
            ++followed;
            newest = window;
            return std::string();
        });
        binding = std::make_unique<planner::PlannerBinding>(config.planners, *this);
    }
    const char *Type() const override { return "window_follower"; }
    void Reset(const robot_base::RobotData &) override { binding->Reset(); }
    void HandlePlannerRequest(const robot_base::PlannerRequest &r) override { binding->SetRequest(r); }
    const robot_base::PlannerStatus *PlannerStatus() const override { return &binding->Status(); }
    void PrepareInputs(const robot_base::RobotData &robot, double elapsed, rl_policy::PolicyExecutor &) override {
        binding->Step(robot, {}, elapsed, false);
    }
    void OnAction(std::vector<double> &) override {}
    void OnInferenceStopped() override { binding->Suspend(); }

    int followed = 0;
    SmplWindow newest;

private:
    std::string FollowAction(const std::string &, double) override { return "unsupported"; }
    std::string FollowTrajectory(const planner::ReferenceTrajectory &, const planner::InstallReference &,
            bool, bool, double) override { return "unsupported"; }
    planner::PlaybackState Playback(double) const override { return {}; }
    void FollowStandby(double) override {}

    std::unique_ptr<planner::PlannerBinding> binding;
};

std::unique_ptr<adapter::PolicyAdapter> CreateFollower(const std::string &yaml_path) {
    static const bool registered = [] {
        adapter::RegisterAdapter("window_follower",
            {[](const auto &config, const auto &) { return std::make_unique<Follower>(config); }});
        return true;
    }();
    static_cast<void>(registered);
    return adapter::Create(adapter::LoadConfig(yaml_path, "follower", ""), {});
}

std::string Configuration(const std::string &base, const std::string &pico = "") {
    const std::string endpoints =
        "state_endpoint: ipc://" + base + ".state, action_endpoint: ipc://" + base + ".action";
    return "robot_base: {num_dof: 2}\n"
        "brain_runtime: {source: pico, planner: pico_teleop}\n"
        "pico_runtime: {" + endpoints + pico + "}\n"
        "motion_planners:\n"
        "  pico_teleop: {type: brain, category: realtime, display_name: PICO, reference_type: smpl_window/v1,\n"
        "    instruction: follow, max_latency: 0.1, first_chunk_timeout: 10, " + endpoints + "}\n"
        "rl_policy:\n"
        "  onnx_infer:\n"
        "    policies:\n"
        "      follower:\n"
        "        policy_adapter: {type: window_follower, planners: [pico_teleop]}\n";
}

void ConfigTest() {
    const TempFile file(".yaml");
    const auto load = [&](const std::string &text, const brain_runtime::Options &options = {}) {
        std::ofstream(file.path) << text;
        const auto yaml = robot_base::YamlFile::Load(file.path);
        brain_runtime::LoadSource(yaml, options);
        return pico_runtime::PicoConfig::FromYaml(yaml);
    };
    const auto read = [&](const std::string &pico) {
        std::ofstream(file.path) << Configuration(file.path, pico);
        return pico_runtime::PicoConfig::FromYaml(robot_base::YamlFile::Load(file.path));
    };
    const auto defaults = read("");
    Require(defaults.reference_type == SmplWindow::kType && defaults.request_gap_s == 0.0 &&
        defaults.stride_gain.back == 0.0 && defaults.stride_gain.side == 0.0, "wrong defaults");
    const auto chosen = read(
        ", request_gap: 0.05, device: PA7, sdk_library: /sdk.so, stride_gain: {back: 0.3, side: 0.5}");
    Require(chosen.request_gap_s == 0.05 && chosen.device == "PA7" && chosen.sdk_library == "/sdk.so" &&
        chosen.stride_gain.back == 0.3 && chosen.stride_gain.side == 0.5, "configuration not read");
    ExpectFailure([&] { read(", stride_gain: {back: 1.5}"); }, "stride_gain.back");
    ExpectFailure([&] { read(", stride_gain: {side: .nan}"); }, "stride_gain.side");
    ExpectFailure([&] { load("robot_base: {num_dof: 2}\nbrain_runtime: {source: pico}\n"); }, "pico_runtime");
    const std::string valid = Configuration(file.path);
    ExpectFailure([&] { load(valid, {"--sdk"}); }, "--sdk");
    ExpectFailure([&] { load(valid, {"--unknown"}); }, "--unknown");
    ExpectFailure([&] { load(valid, {"--peer", "127.0.0.1"}); }, "--peer");
    ExpectFailure([&] { load(valid, {"--listen", "0.0.0.0"}); }, "IPv4");
    ExpectFailure([&] { load(valid, {"--listen", "127.0.0.1", "--sdk", "x"}); }, "--listen");
    ExpectFailure([&] { load(valid, {"--listen", "127.0.0.1", "--replay", "x"}); }, "--listen");
    ExpectFailure([&] { load(valid, {"--sdk", "/nonexistent/sdk.so"}); }, "/nonexistent/sdk.so");
    ExpectFailure([&] { load(valid, {"--replay", "/nonexistent"}); }, "/nonexistent");
}

// A recording of an operator who stands for a second and then turns left by 0.5 rad.
void EndToEndTest() {
    const TempFile yaml(".e2e.yaml");
    const TempFile recording(".e2e.jsonl");
    const TempFile trace(".e2e.trace.jsonl");
    const TempFile state_socket(".e2e.state");
    const TempFile action_socket(".e2e.action");
    std::ofstream(yaml.path) << Configuration("/tmp/pico_bridge_" + std::to_string(::getpid()) + ".e2e");
    {
        pico_runtime::TraceWriter writer(recording.path);
        for (int64_t time = 1; time < 1800 * kMs; time += kFrameNs) {
            writer.Write(Frame(time, Person(true, time < 1000 * kMs ? 0.2 : 0.7)));
        }
    }
    auto policy = CreateFollower(yaml.path);
    auto &follower = dynamic_cast<Follower &>(*policy);

    std::atomic_bool running{true};
    int exit_code = -1;
    {
        brain_runtime::Session session(brain_runtime::LoadSource(robot_base::YamlFile::Load(yaml.path),
            {"--replay", recording.path, "--trace", trace.path}));
        std::thread brain([&] { exit_code = session.Run([&] { return running.load(); }); });
        auto robot = robot_base::RobotData::Create(2);
        robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
        robot.base_quat = {std::cos(0.45), 0.0, 0.0, std::sin(0.45)};
        policy->Reset(robot);
        policy->HandlePlannerRequest({1, robot_base::PlannerRequest::Operation::START, "pico_teleop", ""});
        rl_policy::PolicyExecutor executor;
        const auto start = std::chrono::steady_clock::now();
        const auto failed = [&] { return policy->PlannerStatus()->phase == robot_base::PlannerStatus::Phase::FAILED; };
        while (!failed() && robot.time < 15.0) {
            robot.time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            policy->PrepareInputs(robot, robot.time, executor);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        running = false;
        brain.join();
        Require(failed() && policy->PlannerStatus()->detail.find("stopped arriving") != std::string::npos,
            "planner ended with: " + policy->PlannerStatus()->detail);
        Require(exit_code == 0 && session.Stats().chunks >= 40 && session.Stats().failures == 0,
            "only " + std::to_string(session.Stats().chunks) + " windows sent");
        policy->OnInferenceStopped();
    }
    const auto heading = [&](std::size_t frame) {
        const float *q = follower.newest.root_quat.data() + 4 * frame;
        return pico_runtime::Heading(Eigen::Quaternionf(q[0], q[1], q[2], q[3]).cast<double>());
    };
    Require(follower.followed >= 40 && Near(heading(9), 0.9 + 0.5, 0.01), "the policy did not follow the operator");

    std::ifstream file(trace.path);
    std::stringstream content;
    content << file.rdbuf();
    const std::string text = content.str();
    Require(text.find("\"type\":\"window\"") != std::string::npos &&
        text.find("\"dropped\":0,\"type\":\"trace_summary\"") != std::string::npos, "windows not recorded");
    Require(pico_runtime::OpenRecording(trace.path) != nullptr, "a trace cannot be replayed");
}

// What the headset sends for this frame.
std::string TrackingPacket(const BodyFrame &frame, bool buttons, bool tracked) {
    using nlohmann::json;
    const auto text = [](const Pose &pose) {
        const Eigen::Vector3d &p = pose.position;
        const Eigen::Quaterniond &q = pose.orientation;
        std::ostringstream out;
        out.precision(15);
        out << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
        return out.str();
    };
    json joints = json::array();
    for (std::size_t i = 0; i < kBodyJoints; ++i) {
        joints.push_back({{"p", text(frame.joints[i])}});
        if (frame.joint_ns[i] != 0) joints.back()["t"] = frame.joint_ns[i];
    }
    const json controller = {{"pose", text(frame.devices[1])}, {"isTracked", tracked}, {"trackingState", 3},
        {"primaryButton", buttons}, {"secondaryButton", buttons}};
    return json({{"timeStampNs", frame.packet_ns}, {"Input", 1}, {"appState", {{"focus", true}}},
        {"Head", {{"pose", text(frame.devices[0])}, {"status", 1}}},
        {"Controller", {{"left", controller}, {"right", controller}}},
        {"Body", {{"timeStampNs", frame.packet_ns}, {"joints", joints}}}}).dump();
}

// With a headset: its operator ends the run, letting go does not resume it, and the next run follows again until the
// headset loses the controllers.
void HeadsetTest() {
    namespace pxrea = pico_runtime::pxrea;
    using Phase = robot_base::PlannerStatus::Phase;
    using Clock = std::chrono::steady_clock;
    const TempFile yaml(".headset.yaml");
    const TempFile state_socket(".headset.state");
    const TempFile action_socket(".headset.action");
    std::ofstream(yaml.path) << Configuration("/tmp/pico_bridge_" + std::to_string(::getpid()) + ".headset");
    auto policy = CreateFollower(yaml.path);
    const auto &follower = dynamic_cast<Follower &>(*policy);
    brain_runtime::Session session(brain_runtime::LoadSource(robot_base::YamlFile::Load(yaml.path),
        {"--sdk", FAKE_PXREA_SDK}));
    void *sdk = dlopen(FAKE_PXREA_SDK, RTLD_NOW | RTLD_LOCAL);
    Require(sdk != nullptr, "fake SDK not loaded");
    const auto send = reinterpret_cast<void (*)(pxrea::Event, void *)>(dlsym(sdk, "FakeEvent"));
    char device[32] = "PA7";
    send(pxrea::Event::DEVICE_FIND, device);

    std::atomic_bool running{true};
    int exit_code = -1;
    std::thread brain([&] { exit_code = session.Run([&] { return running.load(); }); });
    auto robot = robot_base::RobotData::Create(2);
    robot.environment = robot_base::RuntimeEnvironment::SIMULATION;
    robot.base_quat = {1.0, 0.0, 0.0, 0.0};
    policy->Reset(robot);
    rl_policy::PolicyExecutor executor;
    bool buttons = false;
    bool tracked = true;
    const auto packet = std::make_unique<pxrea::DeviceState>();
    const auto start = Clock::now();
    const auto until = [&](const std::function<bool()> &done, int limit_ms = 10000) {
        const auto deadline = Clock::now() + std::chrono::milliseconds(limit_ms);
        while (!done() && Clock::now() < deadline) {
            const BodyFrame frame = HeadTimed(Frame(pico_runtime::MonotonicNs(), Person()));
            const std::string text = TrackingPacket(frame, buttons, tracked);
            *packet = {};
            std::memcpy(packet->device, device, sizeof(device));
            std::memcpy(packet->json, text.data(), text.size());
            send(pxrea::Event::DEVICE_STATE_JSON, packet.get());
            robot.time = std::chrono::duration<double>(Clock::now() - start).count();
            policy->PrepareInputs(robot, robot.time, executor);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return done();
    };
    const auto &status = *policy->PlannerStatus();
    policy->HandlePlannerRequest({1, robot_base::PlannerRequest::Operation::START, "pico_teleop", ""});
    const bool followed = until([&] { return follower.followed >= 10; });
    buttons = true;
    const bool ended = followed && until([&] {
        return status.phase != Phase::RUNNING && status.phase != Phase::STOPPING;
    });
    const std::string reason = status.detail;
    const bool ready = status.phase == Phase::READY;
    buttons = false;
    const int windows = follower.followed;
    const bool resumed = until([&] { return follower.followed != windows || status.phase != Phase::READY; }, 500);
    policy->HandlePlannerRequest({2, robot_base::PlannerRequest::Operation::START, "pico_teleop", ""});
    const bool again = until([&] { return follower.followed >= windows + 10; }) &&
        status.phase == Phase::RUNNING && status.detail.empty();
    const std::string next = status.detail;
    tracked = false;
    const int before = follower.followed;
    const bool lost = until([&] { return status.phase == Phase::FAILED; });
    const int late = follower.followed - before;
    running = false;
    brain.join();
    Require(followed, "the policy did not follow the operator: " + reason);
    Require(ended && ready && reason.find("A+B+X+Y") != std::string::npos, "the four buttons did not end the run: " + reason);
    Require(!resumed, "the run went on by itself");
    Require(again, "the next run failed: " + next);
    // Two windows can still be on their way. The frames before the loss would be good for 100 ms, about ten windows.
    Require(lost && late <= 2 && status.detail.find("stopped arriving") != std::string::npos,
        std::to_string(late) + " windows after the controllers were lost: " + status.detail);
    Require(exit_code == 0 && session.Stats().failures == 0, "the brain process reported a failure");
    policy->OnInferenceStopped();
}

}  // namespace

int main() {
    SkeletonTest();
    CalibrationTest();
    ResamplingTest();
    StrideTest();
    RecordingTest();
    RecordedRunsTest(5000);
    RecordedRunsTest(220);
    WriteFailureTest();
    SourceTest();
    RepeatedStateTest();
    ReminderTest();
    FrozenBodyTest(false);
    FrozenBodyTest(true);
    LostInputTest();
    StopTest();
    ConfigTest();
    EndToEndTest();
    HeadsetTest();
    return 0;
}
