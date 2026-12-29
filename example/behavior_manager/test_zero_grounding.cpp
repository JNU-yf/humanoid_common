/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_zero_grounding.cpp
 * @brief ZERO readiness with and without a backend that requires grounding
 */

#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "behavior_fsm.h"
#include "state_factory.h"

namespace {

using behavior_manager::StateName;

void Check(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
}

class PassiveState final : public behavior_manager::State {
public:
    explicit PassiveState(StateName value) : value_(value) {}
    void OnEnter() override {}
    void Run(float, float) override {}
    StateName CheckTransition() override { return value_; }
    void OnExit() override {}

private:
    StateName value_;
};

struct Fixture {
    robot_base::RobotData sensor;
    robot_base::Command command;
    behavior_manager::ControlOutput output;
    behavior_manager::FSM fsm;

    explicit Fixture(bool required = true) {
        sensor.num_dof = 2;
        sensor.joint_pos = {0.0, 0.0};
        sensor.joint_vel = {0.0, 0.0};
        sensor.zero_grounding_required = required;
        behavior_manager::ZeroTransitionConfig config;
        config.move_duration = 0.01;
        config.settle_duration = 0.02;
        config.position_tolerance = 0.05;
        config.velocity_tolerance = 0.1;
        for (StateName state : {StateName::POWER_OFF, StateName::DAMP, StateName::RL}) {
            fsm.AddState(state, std::make_unique<PassiveState>(state));
        }
        fsm.AddState(StateName::ZERO, behavior_manager::CreateStateZero(
            {0.0, 0.0}, config, {10.0, 10.0}, {1.0, 1.0}));
        fsm.SetDataPointers(&sensor, &command, &output);
        fsm.Init();
        fsm.ForceSwitch(StateName::ZERO, "test");
    }

    void Step(double sensor_advance = 0.002) {
        sensor.time += sensor_advance;
        fsm.Step(0.002f, 0.02f);
    }

    void Settle() {
        for (int i = 0; i < 40; ++i) Step();
    }

    void MustBlock(const char *message) {
        command.key = 3;
        Step();
        Check(fsm.CurrentState() == StateName::ZERO, message);
        Check(!fsm.ReadyForRl(), "blocked ZERO still reports ready");
        command.key = 0;
    }
};

void TestGroundingGate() {
    Fixture f;
    f.Settle();
    Check(!f.fsm.ReadyForRl(), "converged pose passed without grounding");
    Check(f.output.zero_pose_ready, "pose readiness must not wait for grounding");
    Check(f.output.zero_pose_time_s == f.sensor.time, "pose readiness has a stale time");
    f.MustBlock("ZERO entered RL without grounding");
    f.sensor.zero_grounding_ready = true;
    f.Settle();
    Check(f.fsm.ReadyForRl(), "converged and grounded ZERO never became ready");
    f.command.key = 3;
    f.Step();
    Check(f.fsm.CurrentState() == StateName::RL, "ready ZERO did not enter RL");
    Check(!f.output.zero_pose_ready, "pose readiness leaked into RL");
}

void TestImmediateInvalidation() {
    for (int fault = 0; fault < 5; ++fault) {
        Fixture f;
        f.sensor.zero_grounding_ready = true;
        f.Settle();
        Check(f.fsm.ReadyForRl(), "fixture did not settle");
        if (fault == 0) f.sensor.joint_pos[0] = 0.051;
        if (fault == 1) f.sensor.joint_vel[0] = 0.101;
        if (fault == 2) f.sensor.joint_pos.clear();
        if (fault == 3) f.sensor.joint_vel[0] = std::numeric_limits<double>::quiet_NaN();
        if (fault == 4) f.sensor.zero_grounding_ready = false;
        // Transitions are checked before Run, so the new feedback must be rejected here.
        f.MustBlock("previous readiness admitted RL on invalid feedback");
        if (fault != 4) Check(!f.output.zero_pose_ready, "invalid pose is still reported ready");
    }
}

void TestRepeatedFrameAndReentry() {
    Fixture f;
    f.sensor.zero_grounding_ready = true;
    f.Settle();
    const double qualified_time = f.output.zero_pose_time_s;
    f.Step(0.0);
    Check(f.fsm.ReadyForRl(), "a repeated frame withdrew readiness");
    Check(f.output.zero_pose_ready && f.output.zero_pose_time_s == qualified_time,
        "a repeated frame must keep the pose ready with its original time");
    for (int i = 0; i < 60; ++i) f.Step(0.0);
    Check(!f.fsm.ReadyForRl() && !f.output.zero_pose_ready, "stopped feedback still reports ready");
    // The clock of the first new frame may have advanced only a little since the last one.
    f.MustBlock("the first frame after stopped feedback reused the old readiness");
    f.Settle();
    Check(f.fsm.ReadyForRl(), "new feedback did not recover");
    f.fsm.ForceSwitch(StateName::DAMP, "exit");
    Check(!f.output.zero_pose_ready, "leaving ZERO did not clear pose readiness");
    f.fsm.ForceSwitch(StateName::ZERO, "reentry");
    Check(!f.fsm.ReadyForRl(), "ZERO reused the previous readiness");
}

void TestRepeatedFrameTransition() {
    Fixture f;
    f.sensor.zero_grounding_ready = true;
    f.Settle();
    Check(f.fsm.ReadyForRl(), "fixture did not settle");
    // The transition is checked before Run, so the first repeated frame must be rejected there.
    f.command.key = 3;
    f.Step(0.0);
    Check(f.fsm.CurrentState() == StateName::ZERO, "a repeated frame admitted RL");
    Check(f.command.key == 3, "a repeated frame dropped the request");
    f.Step(0.0);
    Check(f.fsm.CurrentState() == StateName::ZERO, "a second repeated frame admitted RL");
    f.Step();
    Check(f.fsm.CurrentState() == StateName::RL, "the next new frame did not enter RL");

    Fixture lost;
    lost.sensor.zero_grounding_ready = true;
    lost.Settle();
    lost.sensor.zero_grounding_ready = false;
    lost.Step(0.0);
    lost.sensor.zero_grounding_ready = true;
    lost.command.key = 3;
    lost.Step();
    Check(lost.fsm.CurrentState() == StateName::ZERO, "grounding lost in a repeated frame was forgotten");
}

void TestDefaultUnchanged() {
    Fixture f(false);
    f.Settle();
    Check(f.fsm.ReadyForRl(), "ZERO without grounding never became ready");
    Check(!f.output.zero_pose_ready, "pose readiness is set without a grounding request");
    f.sensor.joint_pos[0] = 1.0;
    f.command.key = 3;
    f.Step();
    Check(f.fsm.CurrentState() == StateName::RL, "default ZERO readiness is no longer latched");
}

// Counts the "settled" messages that ZERO prints while the object is alive.
class SettledMessages {
public:
    SettledMessages() : previous_(std::cout.rdbuf(captured_.rdbuf())) {}
    ~SettledMessages() { std::cout.rdbuf(previous_); }
    int Count() const {
        const std::string text = captured_.str();
        const std::string message = "真实关节已稳定到位";
        int count = 0;
        for (auto at = text.find(message); at != std::string::npos; at = text.find(message, at + 1)) ++count;
        return count;
    }

private:
    std::ostringstream captured_;
    std::streambuf *previous_;
};

void TestSparseFeedbackEntry() {
    // A new frame every 10 ms at 500 Hz. The request arrives at each offset from the new frame.
    for (int offset = 0; offset < 5; ++offset) {
        Fixture f;
        f.sensor.zero_grounding_ready = true;
        const SettledMessages messages;
        int step = 0;
        const auto advance = [&] { f.Step(step++ % 5 == 0 ? 0.01 : 0.0); };
        while (step < 500 + offset) advance();
        Check(messages.Count() == 1, "steady sparse feedback repeated the settled message");
        // The status is sampled on its own schedule and may always meet a repeated frame.
        for (int i = 0; i < 5; ++i) {
            advance();
            Check(f.fsm.ReadyForRl(), "readiness depends on when the status is sampled");
        }
        f.command.key = 3;
        int waited = 0;
        while (f.fsm.CurrentState() == StateName::ZERO && waited < 10) {
            advance();
            ++waited;
        }
        Check(f.fsm.CurrentState() == StateName::RL && waited <= 5, "sparse feedback never entered RL");
        Check((step - 1) % 5 == 0, "sparse feedback entered RL on a repeated frame");
    }
    Fixture f;
    f.sensor.zero_grounding_ready = true;
    const SettledMessages messages;
    f.Settle();
    f.sensor.zero_grounding_ready = false;
    f.Settle();
    f.sensor.zero_grounding_ready = true;
    f.Settle();
    Check(messages.Count() == 2, "ZERO must report again after losing and regaining readiness");
}

// The settle duration is measured in feedback time, whatever the ratio of the two periods is.
void TestSettleDuration() {
    for (const int period : {5, 10, 1}) {
        Fixture f;
        double converged_since = -1.0;
        for (int step = 0; step < 200 && !f.output.zero_pose_ready; ++step) {
            f.Step(step % period == 0 ? 0.002 * period : 0.0);
            // ZERO starts to judge the pose on the first new frame after its 0.01 s motion.
            if (converged_since < 0.0 && step >= 5 && step % period == 0) converged_since = f.sensor.time;
        }
        Check(f.output.zero_pose_ready, "sparse feedback never settled");
        const double settled = f.sensor.time - converged_since;
        Check(settled > 0.02 - 1.0e-9, "ZERO settled before the configured duration");
        Check(settled < 0.02 + 0.002 * period + 1.0e-9, "ZERO settled too late");
    }
}

void TestSparseFeedback() {
    Fixture f;
    // A 500 Hz controller that receives a new frame every 10 ms.
    for (int frame = 0; frame < 100; ++frame) {
        f.Step(0.01);
        if (frame > 30) Check(f.output.zero_pose_ready, "repeated frames erased settling progress");
        for (int repeat = 0; repeat < 4; ++repeat) {
            const bool ready = f.output.zero_pose_ready;
            const double time = f.output.zero_pose_time_s;
            f.Step(0.0);
            Check(!f.fsm.ReadyForRl(), "readiness did not wait for grounding");
            Check(f.output.zero_pose_ready == ready && f.output.zero_pose_time_s == time,
                "a repeated frame changed pose readiness");
        }
    }
    f.Step(0.2);
    Check(!f.output.zero_pose_ready, "a long feedback gap kept pose readiness");
    f.Step(0.01);
    Check(!f.output.zero_pose_ready, "a long feedback gap did not restart settling");
    f.Settle();
    Check(f.output.zero_pose_ready, "pose did not recover after a long gap");
    f.sensor.joint_pos[0] = 0.051;
    f.Step(0.0);
    Check(!f.output.zero_pose_ready, "an invalid pose in a repeated frame is reported ready");
}

}  // namespace

int main() {
    try {
        TestGroundingGate();
        TestImmediateInvalidation();
        TestRepeatedFrameAndReentry();
        TestRepeatedFrameTransition();
        TestDefaultUnchanged();
        TestSettleDuration();
        TestSparseFeedback();
        TestSparseFeedbackEntry();
    } catch (const std::exception &error) {
        std::cerr << "[FAIL] " << error.what() << '\n';
        return 1;
    }
    std::cout << "ZERO grounding readiness passed\n";
    return 0;
}
