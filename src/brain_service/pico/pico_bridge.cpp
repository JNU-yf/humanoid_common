/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_bridge.cpp
 * @brief 把 PICO 头显的全身追踪作为人体姿态窗口发布给跟踪策略
 */

#include "pico_bridge.h"

#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>

#include "motion_planner/reference/smpl_window.h"
#include "body_tracker.h"
#include "pico_sdk.h"
#include "pico_tcp.h"
#include "runtime_logger.h"

namespace pico_runtime {

namespace {

using motion_reference::SmplWindow;
using runtime_logging::Level;

constexpr const char *kBase = "pico_runtime";
constexpr const char *kStopped = "头显操作者同时按下 A+B+X+Y，遥操已停止；松开后可重新启动";

[[noreturn]] void Invalid(const std::string &path, const std::string &what) {
    throw std::runtime_error("[pico_runtime] " + path + " " + what);
}

double Gain(const robot_base::YamlFile &yaml, const std::string &path) {
    const double value = yaml.Read<double>(path).value_or(0.0);
    if (!(value >= 0.0 && value <= 1.0)) Invalid(path, "须在 0 到 1 之间");
    return value;
}

std::string Describe(const Stance &stance) {
    if (!stance.measurable) return "上报的左右腿长不合理，请检查头显的全身标定";
    std::ostringstream text;
    text << std::fixed << std::setprecision(2)
        << "大腿竖直程度 " << stance.thigh_upright << "（至少 " << Stance::kThighUpright << "），"
        << "盆骨高度 " << stance.pelvis_height << "（至少 " << Stance::kPelvisHeight << "）";
    return text.str();
}

struct PicoSource final : brain_runtime::Source {
    PicoSource(PicoConfig configuration, std::unique_ptr<BodyInput> body, std::unique_ptr<TraceWriter> writer)
        : config(std::move(configuration)), input(std::move(body)), trace(std::move(writer)),
            stride(config.stride_gain) {
        if (!input) throw std::invalid_argument("[pico_runtime] no body input");
    }

    void Reset() override {
        input->Restart();
        tracker.Reset();
        stride.Reset();
        robot_yaw.reset();
        answered = 0;
        asked_at = 0;
        frozen_at = 0;
        stopped_at = 0;
    }

    // The state changes with every packet that is not usable; one message per second is enough.
    void Poll() override {
        const int64_t now = MonotonicNs();
        const InputState state = input->State(now);
        if (state == reported || (reported_at != 0 && now - reported_at < 1'000'000'000)) return;
        reported = state;
        reported_at = now;
        const bool tracking = state == InputState::TRACKING;
        runtime_logging::Log(tracking ? Level::kInfo : Level::kWarning, std::string("pico: ") + Describe(state));
    }

    std::optional<brain_runtime::Prediction> Predict(const brain_runtime::History &history) override {
        const brain_link::RobotStateSample &robot = history.back();
        // The session asks again until the next state arrives. A recording must not play on without the robot.
        if (robot.sequence == answered) return std::nullopt;
        answered = robot.sequence;
        const int64_t now = MonotonicNs();
        if (config.simulation_only && robot.clock != "sim") {
            Remind(refused_at, now, Level::kWarning, "当前头显输入模式只用于仿真，不向实机发布");
            return std::nullopt;
        }
        // Releasing the buttons does not resume: only Reset(), i.e. a new run, clears the stop.
        if (input->StopPressed()) {
            Remind(stopped_at, now, Level::kInfo, kStopped);
            return brain_runtime::Prediction{robot.time, {}, kStopped};
        }
        const std::vector<BodyFrame> frames = input->Take(now);
        for (const BodyFrame &frame : frames) Follow(frame, robot);
        // A reported loss ends the windows at once, not when the last usable frame gets old. Poll() names the reason.
        if (input->State(now) != InputState::TRACKING) return std::nullopt;
        // Poll() reports missing packets, but not joints that stay the same in packets that keep arriving.
        if (!frames.empty() && !tracker.Updating(now)) {
            Remind(frozen_at, now, Level::kWarning, "身体数据停止更新，请检查 Motion Tracker 和全身标定");
            return std::nullopt;
        }
        if (!robot_yaw) {
            // Without a frame there is no stance to describe; Poll() reports why there is no input.
            if (!frames.empty()) {
                Remind(asked_at, now, Level::kInfo,
                    "请站直并保持半秒，站直后才开始跟踪；" + Describe(tracker.LastStance()));
            }
            return std::nullopt;
        }
        std::optional<BodyTracker::Window> window = tracker.Sample(now);
        if (!window) return std::nullopt;

        stride.Update(window->back(), now);
        const Eigen::Quaterniond turn(Eigen::AngleAxisd(*robot_yaw, Eigen::Vector3d::UnitZ()));
        SmplWindow reference;
        for (SmplPose &pose : *window) {
            stride.Apply(pose.joints);
            pose.root = turn * pose.root;
            const Eigen::Matrix<float, 3, kBodyJoints> joints = pose.joints.cast<float>();
            const Eigen::Quaternionf root = pose.root.cast<float>();
            reference.joints.insert(reference.joints.end(), joints.data(), joints.data() + joints.size());
            reference.root_quat.insert(reference.root_quat.end(), {root.w(), root.x(), root.y(), root.z()});
        }
        if (trace) {
            trace->Write(WindowRecord{
                now, std::llround(robot.time * 1.0e9), robot.sequence, window->back(), stride.Gain()});
        }
        return brain_runtime::Prediction{robot.time, motion_reference::Reference::Make(std::move(reference))};
    }

    bool Finished() const override { return input->Finished(); }

    void Follow(const BodyFrame &frame, const brain_link::RobotStateSample &robot) {
        if (trace) trace->Write(frame);
        tracker.Add(frame);
        if (!tracker.Calibrated()) {
            robot_yaw.reset();
        } else if (!robot_yaw) {
            const auto &q = robot.base_quat;
            robot_yaw = Heading(Eigen::Quaterniond(q[0], q[1], q[2], q[3]));
            stride.Reset();
            runtime_logging::Log(Level::kInfo, "pico: 开始跟踪");
        }
    }

    // At most one message every two seconds per call site.
    void Remind(int64_t &last, int64_t now, Level level, const std::string &message) {
        if (last != 0 && now - last < 2'000'000'000) return;
        last = now;
        runtime_logging::Log(level, "pico: " + message);
    }

    const PicoConfig config;
    const std::unique_ptr<BodyInput> input;
    const std::unique_ptr<TraceWriter> trace;
    BodyTracker tracker;
    StrideAssist stride;
    std::optional<double> robot_yaw;  // When the operator was calibrated; both then face the same way.
    uint64_t answered = 0;            // Sequence of the last robot state that was handled.
    std::optional<InputState> reported;
    int64_t reported_at = 0;
    int64_t refused_at = 0;
    int64_t asked_at = 0;
    int64_t frozen_at = 0;
    int64_t stopped_at = 0;
};

brain_runtime::Setup Open(const robot_base::YamlFile &yaml, const brain_runtime::Options &options) {
    PicoConfig config = PicoConfig::FromYaml(yaml);
    std::string listen;
    std::string peer;
    std::string replay;
    std::string trace;
    bool legacy_controllers = false;
    for (std::size_t i = 0; i < options.size(); ++i) {
        const std::string &option = options[i];
        std::string *value = option == "--listen" ? &listen : option == "--peer" ? &peer :
            option == "--sdk" ? &config.sdk_library : option == "--device" ? &config.device :
            option == "--replay" ? &replay : option == "--trace" ? &trace : nullptr;
        if (value && i + 1 < options.size() && !options[i + 1].empty()) {
            *value = options[++i];
        } else if (option == "--legacy-controller-sim") {
            legacy_controllers = true;
        } else {
            throw std::runtime_error("unexpected option: " + option);
        }
    }
    if (!peer.empty() && listen.empty()) Invalid("--peer", "须配合 --listen 使用");
    if (!listen.empty() && (!config.sdk_library.empty() || !replay.empty())) {
        Invalid("--listen", "不能与 --sdk、sdk_library 或 --replay 同时使用");
    }
    config.simulation_only = legacy_controllers || !replay.empty() || !listen.empty();
    std::unique_ptr<BodyInput> input;
    if (!listen.empty()) {
        input = OpenTcpHeadset(listen, peer, config.device, legacy_controllers);
    } else if (!replay.empty()) {
        input = OpenRecording(replay);
    } else {
        input = OpenHeadset(config.sdk_library, config.device, legacy_controllers);
    }
    auto writer = trace.empty() ? nullptr : std::make_unique<TraceWriter>(trace);
    return MakeSource(std::move(config), std::move(input), std::move(writer));
}

const bool registered = [] {
    brain_runtime::RegisterSource("pico", Open,
        "[--listen IPv4 [--peer IPv4] | --sdk FILE | --replay FILE.jsonl] "
        "[--legacy-controller-sim] [--device SERIAL] [--trace FILE.jsonl]");
    return true;
}();

}  // namespace

PicoConfig PicoConfig::FromYaml(const robot_base::YamlFile &yaml) {
    const std::string base = kBase;
    if (!yaml.Contains(base)) Invalid(base, "节点未配置");
    PicoConfig config;
    static_cast<brain_runtime::SessionConfig &>(config) =
        brain_runtime::SessionConfig::FromYaml(yaml, base, SmplWindow::kType);
    if (config.reference_type != SmplWindow::kType) {
        Invalid(base + ".reference_type", std::string("只支持 ") + SmplWindow::kType);
    }
    if (!yaml.Contains(base + ".request_gap")) config.request_gap_s = 0.0;
    config.sdk_library = yaml.Read<std::string>(base + ".sdk_library").value_or("");
    config.device = yaml.Read<std::string>(base + ".device").value_or("");
    config.stride_gain.back = Gain(yaml, base + ".stride_gain.back");
    config.stride_gain.side = Gain(yaml, base + ".stride_gain.side");
    return config;
}

brain_runtime::Setup MakeSource(PicoConfig config, std::unique_ptr<BodyInput> input,
        std::unique_ptr<TraceWriter> trace) {
    const brain_runtime::SessionConfig session = config;
    return {session, std::make_unique<PicoSource>(std::move(config), std::move(input), std::move(trace))};
}

}  // namespace pico_runtime
