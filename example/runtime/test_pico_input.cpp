/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file test_pico_input.cpp
 * @brief 验证头显数据包的解析、设备选择和 TCP 直连与 SDK 回调
 */

#include <arpa/inet.h>
#include <dlfcn.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <thread>

#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "pico_input.h"
#include "pico_sdk.h"
#include "pico_tcp.h"
#include "pxrea_sdk.h"

namespace {

namespace pxrea = pico_runtime::pxrea;
using nlohmann::json;
using pico_runtime::InputState;
using pico_runtime::ParsePacket;

void Require(bool ok, const std::string &message) {
    if (!ok) throw std::runtime_error(message);
}

template <class F>
void ExpectFailure(F operation, const std::string &expected) {
    try {
        operation();
    } catch (const std::runtime_error &error) {
        Require(std::string(error.what()).find(expected) != std::string::npos, error.what());
        return;
    }
    throw std::runtime_error("not rejected: " + expected);
}

json TrackingPacket() {
    const json controller = {{"pose", "0.2,1,-0.3,0,0,0,1"}, {"isTracked", true}, {"trackingState", 3}};
    json joints = json::array();
    for (int i = 0; i < 24; ++i) {
        joints.push_back({{"p", std::to_string(i) + ", 1.5,-2e-1,0.6,0,0,0.8"}, {"t", 900 + i}});
    }
    return {{"timeStampNs", 1000}, {"Input", 1}, {"appState", {{"focus", true}}},
        {"Head", {{"pose", "0,1.6,0,0,0,0,1"}, {"status", 1}}},
        {"Controller", {{"left", controller}, {"right", controller}}},
        {"Body", {{"timeStampNs", 950}, {"joints", joints}}}};
}

// The packet with A, B, X and Y held.
json Pressed(json packet) {
    for (const char *side : {"left", "right"}) {
        packet["Controller"][side]["primaryButton"] = packet["Controller"][side]["secondaryButton"] = true;
    }
    return packet;
}

void PacketTest() {
    const json valid = TrackingPacket();
    const auto packet = ParsePacket(valid.dump());
    const auto &joint = packet.frame.joints[23];
    Require(packet.state == InputState::TRACKING, "valid packet rejected");
    Require(packet.frame.packet_ns == 1000 && packet.frame.body_ns == 950 && packet.frame.joint_ns[23] == 923,
        "timestamps not read");
    Require((joint.position - Eigen::Vector3d(23.0, 1.5, -0.2)).norm() < 1.0e-12 &&
        std::abs(joint.orientation.x() - 0.6) < 1.0e-12 && std::abs(joint.orientation.w() - 0.8) < 1.0e-12,
        "joint pose not read as x,y,z,qx,qy,qz,qw");
    Require(packet.frame.devices[0].position.y() == 1.6 && packet.frame.devices[2].position.z() == -0.3,
        "devices not read");

    const std::vector<json> wrapped = {valid, valid.dump()};
    for (const json &value : wrapped) {
        Require(ParsePacket(json({{"functionName", "Tracking"}, {"value", value}}).dump()).state ==
            InputState::TRACKING, "wrapped packet rejected");
        Require(ParsePacket(json({{"functionName", "Other"}, {"value", value}}).dump()).state ==
            InputState::BAD_PACKET, "other function accepted");
    }
    for (const char *text : {"", "null", "[1]", "{\"timeStampNs\":1000", "{\"functionName\":\"Tracking\"}"}) {
        Require(ParsePacket(text).state == InputState::BAD_PACKET, std::string("accepted: ") + text);
    }

    const struct {
        const char *member;
        json value;
        InputState expected;
    } cases[] = {
        {"/timeStampNs", 0, InputState::BAD_PACKET},
        {"/timeStampNs", "1000", InputState::BAD_PACKET},
        {"/Input", 2, InputState::WRONG_MODE},
        {"/appState/focus", false, InputState::UNFOCUSED},
        {"/Controller", nullptr, InputState::CONTROLLER_LOST},
        {"/Controller/left/isTracked", false, InputState::CONTROLLER_LOST},
        {"/Controller/right/trackingState", 1, InputState::CONTROLLER_LOST},
        {"/Controller/right/pose", "0,0,0,0,0,0,0", InputState::CONTROLLER_LOST},
        {"/Head/status", 0, InputState::HEAD_LOST},
        {"/Head/pose", "0,1.6,0,0,0,0", InputState::HEAD_LOST},
        {"/Body", nullptr, InputState::BODY_LOST},
        {"/Body/joints", json::array(), InputState::BODY_LOST},
        {"/Body/joints/23/p", "0,1,2,0,0,0,nan", InputState::BODY_LOST},
        {"/Body/joints/7/p", "0,1,2,0,0,0,1,5", InputState::BODY_LOST},
        {"/Body/joints/0/p", "0,1,2,0,0,0,0.5", InputState::BODY_LOST},
        {"/Body/timeStampNs", 0, InputState::TRACKING},
    };
    for (const auto &item : cases) {
        json changed = valid;
        changed[json::json_pointer(item.member)] = item.value;
        const auto result = ParsePacket(changed.dump());
        Require(result.state == item.expected, item.member + (": " + std::string(Describe(result.state))));
        if (result.state == InputState::TRACKING) {
            Require(result.frame.body_ns == 1000, "the packet time must replace a missing body time");
        }
        // The buttons still arrive when the packet cannot be followed.
        changed = Pressed(valid);
        changed[json::json_pointer(item.member)] = item.value;
        Require(!result.stop && ParsePacket(changed.dump()).stop == (std::string(item.member) != "/Controller"),
            item.member + std::string(": the four buttons were misread"));
    }

    const auto stop = ParsePacket(Pressed(valid).dump());
    Require(stop.stop && stop.state == InputState::TRACKING && !packet.stop, "the four buttons were not read");
    Require(ParsePacket(json({{"functionName", "Tracking"}, {"value", Pressed(valid).dump()}}).dump()).stop &&
        !ParsePacket(json({{"functionName", "Other"}, {"value", Pressed(valid)}}).dump()).stop,
        "the four buttons of a wrapped packet were misread");
    for (const char *button : {"left/primaryButton", "left/secondaryButton", "right/primaryButton", "right/secondaryButton"}) {
        const json::json_pointer member(std::string("/Controller/") + button);
        for (const json &value : {json(false), json(nullptr), json(1), json("true")}) {
            json three = Pressed(valid);
            three[member] = value;
            Require(!ParsePacket(three.dump()).stop, button + (" as " + value.dump()) + " counted as pressed");
        }
    }

    // The released applications do not report whether a controller is tracked. What is reported still counts.
    json silent = valid;
    silent["Controller"]["left"] = silent["Controller"]["right"] = {{"pose", "0,0,0,0,0,0,1"}};
    const auto followed = ParsePacket(Pressed(silent).dump());
    Require(followed.state == InputState::TRACKING && followed.stop, "controllers without a tracking state rejected");
    for (const json &right : {json({{"pose", nullptr}}), json({{"pose", "0,0,0,0,0,0,1"}, {"isTracked", false}}),
            json({{"pose", "0,0,0,0,0,0,1"}, {"isTracked", true}}), json({{"pose", "0,0,0,0,0,0,1"}, {"trackingState", 3}})}) {
        silent["Controller"]["right"] = right;
        Require(ParsePacket(silent.dump()).state == InputState::CONTROLLER_LOST, "accepted: " + right.dump());
    }
}

void DeviceTest() {
    const std::string packet = TrackingPacket().dump();
    pico_runtime::DeviceInput input("");
    Require(input.State(0) == InputState::NO_SERVER, "server assumed");
    input.SetServer(true);
    Require(input.State(0) == InputState::NO_DEVICE, "device assumed");
    input.SetDevice("A", true);
    Require(input.State(0) == InputState::NO_PACKET, "packet assumed");
    input.Receive("B", packet, 100);
    Require(input.Take(100).empty(), "packet of an unknown device accepted");
    input.Receive("A", packet, 100);
    const auto first = input.Take(100);
    Require(first.size() == 1 && first[0].received_ns == 100 && input.Take(100).empty(), "frame not handed out once");
    Require(input.State(100 + pico_runtime::kStaleNs) == InputState::TRACKING &&
        input.State(101 + pico_runtime::kStaleNs) == InputState::STALE, "stale input not detected");

    // FIND and CONNECT can announce the same device while frames are waiting.
    input.Receive("A", packet, 110);
    input.SetDevice("A", true);
    input.SetDevice("unknown", false);
    input.Receive("A", packet, 120);
    const auto repeated = input.Take(120);
    Require(repeated.size() == 2 && repeated.front().generation == first.front().generation &&
        repeated.back().generation == first.front().generation, "duplicate notification reset tracking");

    // All three packets arrive between consecutive reads by the planner.
    json lost = TrackingPacket();
    lost["appState"]["focus"] = false;
    input.Receive("A", packet, 130);
    input.Receive("A", lost.dump(), 140);
    input.Receive("A", packet, 150);
    Require(!input.CanPublish(150), "recovery exposed a window from before the interruption");
    const auto resumed = input.Take(150);
    Require(resumed.size() == 1 && resumed.front().received_ns == 150 &&
        resumed.front().generation != first.front().generation && input.CanPublish(150),
        "tracking across a focus loss was not isolated");

    input.SetDevice("B", true);
    input.Receive("A", packet, 200);
    Require(input.State(200) == InputState::SEVERAL_DEVICES && input.Take(200).empty(), "picked one of two devices");
    input.SetDevice("B", false);
    input.Receive("A", packet, 300);
    const auto second = input.Take(300);
    Require(second.size() == 1 && second[0].generation > resumed[0].generation, "reconnection not visible");

    input.Receive("A", "{}", 400);
    Require(input.State(400) == InputState::BAD_PACKET && input.Take(400).empty(), "bad packet accepted");
    for (int i = 0; i < 70; ++i) input.Receive("A", packet, 500 + i);
    const auto queued = input.Take(600);
    Require(queued.size() == 64 && queued.back().received_ns == 569, "the oldest frames must be dropped");
    input.Receive("A", packet, 700);
    input.Restart();
    Require(input.Take(700).empty(), "frames survived a restart");

    // A short press between two reads counts until the next run, also in a packet that cannot be followed.
    json stop = Pressed(TrackingPacket());
    stop["appState"]["focus"] = false;
    input.Receive("B", stop.dump(), 710);
    Require(!input.StopPressed(), "the buttons of an unknown device counted");
    input.Receive("A", packet, 715);
    input.Receive("A", stop.dump(), 720);
    input.Receive("A", packet, 730);
    Require(input.StopPressed() && input.Take(730).size() == 1 && input.StopPressed(), "the four buttons were missed");
    input.Restart();
    Require(!input.StopPressed(), "the four buttons survived a restart");
    input.SetServer(false);
    input.SetServer(true);
    input.SetDevice("C", true);
    input.Receive("C", packet, 800);
    Require(input.Take(800).size() == 1, "a headset from before the lost connection still counts");

    pico_runtime::DeviceInput chosen("B");
    chosen.SetServer(true);
    chosen.SetDevice("A", true);
    Require(chosen.State(0) == InputState::DEVICE_MISSING, "requested device assumed");
    chosen.SetDevice("B", true);
    chosen.Receive("A", packet, 100);
    chosen.Receive("B", packet, 100);
    const auto before = chosen.Take(100);
    Require(before.size() == 1, "requested device not selected");
    chosen.SetDevice("A", false);
    chosen.SetDevice("C", true);
    chosen.Receive("B", packet, 200);
    const auto after = chosen.Take(200);
    Require(after.size() == 1 && after[0].generation == before[0].generation,
        "another headset interrupted the requested one");
    chosen.SetDevice("B", false);
    Require(chosen.State(200) == InputState::DEVICE_MISSING, "lost device still selected");
}

std::string Wire(uint8_t command, const std::string &text) {
    std::string packet(1, '?');  // 0x3f
    packet.push_back(static_cast<char>(command));
    for (unsigned shift = 0; shift < 32; shift += 8) {
        packet.push_back(static_cast<char>(text.size() >> shift));
    }
    return packet + text + std::string(8, 0) + static_cast<char>(0xa5);
}

class Client {
public:
    Client() {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(63901);
        Require(connect(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0, "connect failed");
    }
    ~Client() { close(fd_); }
    void Send(const std::string &bytes) {
        std::size_t offset = 0;
        while (offset < bytes.size()) {
            const auto n = send(fd_, bytes.data() + offset, bytes.size() - offset, MSG_NOSIGNAL);
            Require(n > 0, "send failed");
            offset += n;
        }
    }
    void ExpectClosed() {
        pollfd pfd{fd_, POLLIN, 0};
        char byte;
        Require(poll(&pfd, 1, 2000) > 0 && recv(fd_, &byte, 1, 0) <= 0, "connection not closed");
    }

private:
    const int fd_ = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
};

// What the headset application receives at this address when a receiver for this peer starts.
std::string Announcement(const char *at, const std::string &peer) {
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(29888);
    Require(inet_pton(AF_INET, at, &address.sin_addr) == 1 &&
        bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0, "UDP bind failed");
    const auto input = pico_runtime::OpenTcpHeadset("127.0.0.1", peer, "");
    pollfd pfd{fd, POLLIN, 0};
    char bytes[64];
    const auto size = poll(&pfd, 1, 2000) > 0 ? recv(fd, bytes, sizeof(bytes), 0) : 0;
    close(fd);
    return {bytes, static_cast<std::size_t>(size)};
}

void TcpTest() {
    using pico_runtime::MonotonicNs;
    using pico_runtime::OpenTcpHeadset;
    const std::string announcement = std::string("\xcf\x7e\x09\0\0\0", 6) + "127.0.0.1" + std::string(8, 0) + '\xa5';
    Require(Announcement("127.0.0.1", "127.0.0.1") == announcement, "not announced to the requested headset");
    Require(Announcement("127.255.255.255", "") == announcement, "not announced to the subnet");
    {
        auto blocked = OpenTcpHeadset("127.0.0.1", "127.0.0.2", "");
        Client().ExpectClosed();
    }
    auto input = OpenTcpHeadset("127.0.0.1", "127.0.0.1", "PA7");
    const auto wait = [&](InputState expected) {
        for (int i = 0; i < 1000; ++i) {
            if (input->State(MonotonicNs()) == expected) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        throw std::runtime_error("unexpected TCP state");
    };
    const std::string hello = Wire(0x19, "PA7|-1");
    {
        Client other;
        other.Send(Wire(0x19, "PA8|-1"));
        other.ExpectClosed();
    }
    {
        Client client;
        client.Send(hello.substr(0, 2));
        client.Send(hello.substr(2) + Wire(0x6c, "PA7|1|2") + Wire(0x23, "PA7"));
        wait(InputState::NO_PACKET);
        Client().ExpectClosed();
        const json wrapped = {{"functionName", "Tracking"}, {"value", Pressed(TrackingPacket()).dump()}};
        client.Send(Wire(0x6d, wrapped.dump()));
        wait(InputState::TRACKING);
        const auto frames = input->Take(MonotonicNs());
        Require(frames.size() == 1 && frames.front().packet_ns == 1000 && input->StopPressed(),
            "TCP tracking or stop was lost");
        json lost = TrackingPacket();
        lost["Head"] = nullptr;
        client.Send(Wire(0x6d, lost.dump()));
        wait(InputState::HEAD_LOST);
        std::string malformed = Wire(0x6d, "bad");
        malformed.back() = 0;
        client.Send(malformed);
        client.ExpectClosed();
    }
    wait(InputState::DEVICE_MISSING);
    {
        Client oversized;
        oversized.Send(hello + Wire(0x6d, std::string(16352, 'x')).substr(0, 6));
        oversized.ExpectClosed();
    }
    Client reconnect;
    reconnect.Send(hello + Wire(0x6d, TrackingPacket().dump()));
    wait(InputState::TRACKING);
    Require(input->Take(MonotonicNs()).size() == 1, "expected one fresh frame after reconnect");
    reconnect.Send(hello.substr(0, 3));
    input.reset();  // A partial packet must not block shutdown.
    reconnect.ExpectClosed();
}

void SdkTest() {
    const std::string library = FAKE_PXREA_SDK;
    ExpectFailure([] { pico_runtime::OpenHeadset("/nonexistent/sdk.so", ""); }, "--sdk");
    ExpectFailure([] { pico_runtime::OpenHeadset("libm.so.6", ""); }, "PXREAInit");
    void *handle = dlopen(library.c_str(), RTLD_NOW | RTLD_LOCAL);
    Require(handle != nullptr, "fake SDK not loaded");
    int &init_result = *static_cast<int *>(dlsym(handle, "FakeInitResult"));
    const auto send = reinterpret_cast<void (*)(pxrea::Event, void *)>(dlsym(handle, "FakeEvent"));
    init_result = 7;
    ExpectFailure([&] { pico_runtime::OpenHeadset(library, ""); }, "7");
    init_result = 0;

    auto state = std::make_unique<pxrea::DeviceState>();
    char device[32] = "PA7";
    const auto fill = [&](const std::string &text) {
        *state = {};
        std::memcpy(state->device, device, sizeof(device));
        std::memcpy(state->json, text.data(), text.size());
    };
    for (int connection = 0; connection < 2; ++connection) {
        auto headset = pico_runtime::OpenHeadset(library, "");
        Require(headset->State(pico_runtime::MonotonicNs()) == InputState::NO_DEVICE, "event during init lost");
        ExpectFailure([&] { pico_runtime::OpenHeadset(library, ""); }, "只能有一个连接");
        send(pxrea::Event::DEVICE_FIND, device);
        send(pxrea::Event::DEVICE_FIND, nullptr);
        fill(TrackingPacket().dump());
        send(pxrea::Event::DEVICE_STATE_JSON, state.get());
        send(pxrea::Event::DEVICE_CONNECT, device);
        Require(headset->Take(pico_runtime::MonotonicNs()).size() == 1, "packet not received");
        std::memset(state->json, '1', sizeof(state->json));
        send(pxrea::Event::DEVICE_STATE_JSON, state.get());
        Require(headset->State(pico_runtime::MonotonicNs()) == InputState::BAD_PACKET, "unterminated text accepted");
        send(pxrea::Event::DEVICE_MISSING, device);
        Require(headset->State(pico_runtime::MonotonicNs()) == InputState::NO_DEVICE, "lost device still selected");
        send(pxrea::Event::SERVER_DISCONNECT, nullptr);
        Require(headset->State(pico_runtime::MonotonicNs()) == InputState::NO_SERVER, "lost server not visible");
        headset.reset();
        send(pxrea::Event::DEVICE_STATE_JSON, state.get());  // Must not reach the destroyed input.
    }
}

}  // namespace

int main() {
    PacketTest();
    DeviceTest();
    SdkTest();
    TcpTest();
    return 0;
}
