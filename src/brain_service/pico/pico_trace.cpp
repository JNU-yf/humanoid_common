/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file pico_trace.cpp
 * @brief 全身追踪数据的录制与回放
 */

#include "pico_trace.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "robot_base.h"
#include "runtime_logger.h"

namespace pico_runtime {

namespace {

// Single precision writes 0.1 instead of 0.10000000149011612 and halves the file.
using Json = nlohmann::basic_json<std::map, std::vector, std::string, bool, int64_t, uint64_t, float>;

constexpr std::size_t kQueuedRecords = 512;  // 3 s
// Frames are recorded only while the planner runs, so a longer gap separates two of its runs.
constexpr int64_t kRunGapNs = 200'000'000;

template <std::size_t N>
Json Flatten(const std::array<Pose, N> &poses) {
    Json values = Json::array();
    for (const Pose &pose : poses) {
        const auto &p = pose.position;
        const auto &q = pose.orientation;
        for (const double value : {p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()}) {
            values.push_back(static_cast<float>(value));
        }
    }
    return values;
}

Json ToJson(const BodyFrame &frame) {
    return {{"type", "body"}, {"received", frame.received_ns}, {"remote", frame.packet_ns},
        {"source", frame.body_ns}, {"generation", frame.generation}, {"joints", Flatten(frame.joints)},
        {"joint_t", frame.joint_ns}, {"devices", Flatten(frame.devices)}};
}

Json ToJson(const WindowRecord &window) {
    const Eigen::Matrix<float, 3, kBodyJoints> joints = window.pose.joints.cast<float>();
    const Eigen::Quaternionf root = window.pose.root.cast<float>();
    const Eigen::Vector3f pelvis = window.pose.pelvis.cast<float>();
    const Eigen::Vector2f gain = window.stride_gain.cast<float>();
    return {{"type", "window"}, {"now", window.now_ns}, {"observation", window.observation_ns},
        {"sequence", window.sequence}, {"root_q", {root.w(), root.x(), root.y(), root.z()}},
        {"pelvis", {pelvis.x(), pelvis.y(), pelvis.z()}}, {"stride_gain", {gain.x(), gain.y()}},
        {"joints", std::vector<float>(joints.data(), joints.data() + joints.size())}};
}

bool WriteLine(std::FILE *file, const Json &record) {
    const std::string line = record.dump() + '\n';
    return std::fwrite(line.data(), 1, line.size(), file) == line.size();
}

template <std::size_t N>
void ReadPoses(const nlohmann::json &values, std::array<Pose, N> &poses) {
    if (values.size() != N * 7) throw std::runtime_error("位姿数量不符");
    for (std::size_t i = 0; i < N; ++i) {
        const auto number = [&](std::size_t offset) { return values[i * 7 + offset].get<double>(); };
        poses[i].position = Eigen::Vector3d(number(0), number(1), number(2));
        poses[i].orientation = Eigen::Quaterniond(number(6), number(3), number(4), number(5));
        if (std::abs(poses[i].orientation.norm() - 1.0) > 0.1) throw std::runtime_error("朝向不是单位四元数");
        poses[i].orientation.normalize();
    }
}

BodyFrame ReadFrame(const nlohmann::json &record) {
    BodyFrame frame;
    frame.packet_ns = record.at("remote").get<int64_t>();
    frame.body_ns = record.at("source").get<int64_t>();
    frame.received_ns = record.at("received").get<int64_t>();
    frame.generation = record.at("generation").get<uint64_t>();
    frame.joint_ns = record.at("joint_t").get<std::array<int64_t, kBodyJoints>>();
    ReadPoses(record.at("joints"), frame.joints);
    ReadPoses(record.at("devices"), frame.devices);
    return frame;
}

class Recording final : public BodyInput {
public:
    explicit Recording(std::vector<BodyFrame> frames) : frames_(std::move(frames)) {}

    // Back to the start of the run that was interrupted, or on to the next one if it was played to its end.
    void Restart() override {
        next_ = std::min(next_, frames_.size() - 1);
        while (!StartsRun(next_)) --next_;
        shift_ns_.reset();
    }

    // Stops at the end of the run: a planner that waits longer than the pause must not go on with the next one.
    std::vector<BodyFrame> Take(int64_t now_ns) override {
        if (!shift_ns_) {
            shift_ns_ = now_ns - frames_[next_].received_ns;
            end_ = next_ + 1;
            while (end_ < frames_.size() && !StartsRun(end_)) ++end_;
        }
        std::vector<BodyFrame> taken;
        for (; next_ < end_ && frames_[next_].received_ns + *shift_ns_ <= now_ns; ++next_) {
            taken.push_back(frames_[next_]);
            taken.back().received_ns += *shift_ns_;
        }
        return taken;
    }

    InputState State(int64_t now_ns) const override {
        const bool stale = shift_ns_ && now_ns - (frames_[next_ - 1].received_ns + *shift_ns_) > kStaleNs;
        return stale ? InputState::STALE : InputState::TRACKING;
    }

    bool Finished() const override { return next_ == frames_.size(); }

private:
    bool StartsRun(std::size_t frame) const {
        return frame == 0 || frames_[frame].received_ns - frames_[frame - 1].received_ns >= kRunGapNs;
    }

    const std::vector<BodyFrame> frames_;
    std::size_t next_ = 0;
    std::size_t end_ = 0;              // First frame after the run that is played.
    std::optional<int64_t> shift_ns_;  // From the recorded clock to the one of this run.
};

}  // namespace

TraceWriter::TraceWriter(const std::string &path) : path_(path), file_(std::fopen(path.c_str(), "wx"), &std::fclose) {
    if (!file_) throw std::runtime_error("无法创建录制文件 " + path + ": " + std::strerror(errno));
    thread_ = std::thread(&TraceWriter::Run, this);
}

TraceWriter::~TraceWriter() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = true;
    }
    ready_.notify_one();
    thread_.join();
}

void TraceWriter::Push(Record record) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (records_.size() == kQueuedRecords) {
            ++dropped_;
            return;
        }
        records_.push_back(std::move(record));
    }
    ready_.notify_one();
}

void TraceWriter::Run() {
    robot_base::ThreadLoop::Background("pico_trace").Apply();
    bool complete = true;
    uint64_t frames = 0;
    uint64_t windows = 0;
    const auto write = [&](const Json &line) {
        if (!complete || WriteLine(file_.get(), line)) return;
        complete = false;
        runtime_logging::Log(runtime_logging::Level::kWarning, "pico: 录制写入失败，后面的数据不再保存: " + path_);
    };
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
        ready_.wait(lock, [this] { return stopped_ || !records_.empty(); });
        if (records_.empty()) break;
        const Record record = std::move(records_.front());
        records_.pop_front();
        lock.unlock();
        ++(std::holds_alternative<BodyFrame>(record) ? frames : windows);
        write(std::visit([](const auto &value) { return ToJson(value); }, record));
        lock.lock();
    }
    write({{"type", "trace_summary"}, {"body", frames}, {"window", windows}, {"dropped", dropped_}});
    complete = std::fclose(file_.release()) == 0 && complete;
    if (!complete) {
        runtime_logging::Log(runtime_logging::Level::kWarning, "pico: 录制文件不完整: " + path_);
    } else if (dropped_ > 0) {
        runtime_logging::Log(runtime_logging::Level::kWarning,
            "pico: 录制来不及写盘，丢弃了 " + std::to_string(dropped_) + " 条记录: " + path_);
    } else {
        runtime_logging::Log(runtime_logging::Level::kInfo, "pico: 录制已保存: " + path_);
    }
}

std::unique_ptr<BodyInput> OpenRecording(const std::string &path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("无法打开录制文件 " + path);
    std::vector<BodyFrame> frames;
    std::string line;
    for (std::size_t number = 1; std::getline(file, line); ++number) {
        if (line.find("\"type\":\"body\"") == std::string::npos) continue;
        try {
            frames.push_back(ReadFrame(nlohmann::json::parse(line)));
        } catch (const std::exception &error) {
            throw std::runtime_error("录制文件 " + path + " 第 " + std::to_string(number) + " 行无效: " + error.what());
        }
    }
    if (frames.empty()) throw std::runtime_error("录制文件 " + path + " 中没有身体姿态");
    std::ostringstream summary;
    summary << "pico: 回放 " << path << "，" << frames.size() << " 帧，" << std::fixed << std::setprecision(1)
        << static_cast<double>(frames.back().received_ns - frames.front().received_ns) * 1.0e-9 << " s";
    runtime_logging::Log(runtime_logging::Level::kInfo, summary.str());
    return std::make_unique<Recording>(std::move(frames));
}

}  // namespace pico_runtime
