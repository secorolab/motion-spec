// SPDX-License-Identifier: MPL-2.0
// The shipped serial gripper and FT sensor against drivers that record their calls and fail or
// stall when told to.

#include "robotiq_2f85.hpp"
#include "robotiq_ft300s.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using motion_spec::devices::Robotiq2F85;
using motion_spec::devices::RobotiqFT300s;
using namespace std::chrono_literals;

constexpr double kPeriodS = 0.001;

std::atomic<bool> connects{true};
std::atomic<bool> succeeds{true};
std::atomic<bool> stalled{false};
std::atomic<bool> connected{false};
std::atomic<int> updates{0};
std::atomic<int> updates_after_shutdown{0};
std::atomic<int> shutdowns{0};

// The 2F-85 as it answers: it goes where the request says, stops on an object at `object_at`,
// and is pried open by one count per transaction while `prying`.
std::mutex gripper;
int object_at = 255;
bool prying = false;
int position = 100;
std::vector<int> requests;

void reset() {
    connects = true;
    succeeds = true;
    stalled = false;
    connected = false;
    updates = 0;
    updates_after_shutdown = 0;
    shutdowns = 0;
    object_at = 255;
    prying = false;
    position = 100;
    requests.clear();
}

void transact(std::chrono::microseconds duration) {
    while (stalled) std::this_thread::sleep_for(1ms);
    std::this_thread::sleep_for(duration);
    if (!connected) ++updates_after_shutdown;
    ++updates;
}

void expect(bool ok, const std::string &what) {
    if (ok) return;
    std::cout << what << std::endl;
    std::exit(1);
}

std::string reported(const std::function<void()> &run) {
    std::ostringstream out;
    std::streambuf *const cerr = std::cerr.rdbuf(out.rdbuf());
    run();
    std::cerr.rdbuf(cerr);
    return out.str();
}

bool eventually(const std::function<bool()> &holds) {
    for (int i = 0; i < 2000; ++i) {
        if (holds()) return true;
        std::this_thread::sleep_for(1ms);
    }
    return false;
}

// What both devices promise about their connection and their thread.
template <typename Device>
void check_lifecycle(const std::string &kind) {
    const auto says = [](const std::string &all, const std::string &part) {
        return all.find(part) != std::string::npos;
    };

    reset();
    connects = false;
    std::string out = reported([&] {
        Device device{kPeriodS};
        device.name = "agents.x";
        expect(!device.configure(), kind + ": a failed connection counts as made");
        device.deactivate();
        device.cleanup();
    });
    expect(says(out, "device 'agents.x' failed to connect"), kind + ": connect not reported: " + out);
    expect(shutdowns == 0 && updates == 0, kind + ": an unconnected device was touched");

    for (const bool stall : {true, false}) {
        reset();
        stalled = stall;
        succeeds = stall;
        out = reported([&] {
            Device device{kPeriodS};
            device.config.stale_after_ms = 20.0;
            expect(device.configure() && !device.activate(), kind + ": started without a reading");
            stalled = false;
            device.deactivate();
            device.cleanup();
        });
        expect(says(out, "failed to start, no valid reading"), kind + ": start not reported: " + out);
        expect(shutdowns == 1, kind + ": a failed start was not disconnected");
        expect(updates_after_shutdown == 0, kind + ": its thread outlived the connection");
    }

    reset();
    out = reported([&] {
        Device device{kPeriodS};
        expect(device.configure() && device.activate() && device.exchange(), kind + ": did not run");
        // Straight to cleanup: a thread still running must be stopped by it.
        device.cleanup();
        device.deactivate();
        device.cleanup();
    });
    expect(!says(out, "failed"), kind + ": reported a failure that did not happen: " + out);
    std::this_thread::sleep_for(20ms);
    expect(shutdowns == 1 && updates_after_shutdown == 0, kind + ": wrong end");

    reset();
    out = reported([&] {
        Device device{kPeriodS};
        device.config.stale_after_ms = 20.0;
        expect(device.configure() && device.activate(), kind + ": did not start");
        stalled = true;
        std::this_thread::sleep_for(20ms);
        device.exchange();
        int good = 0;
        while (good < 100 && device.exchange()) ++good;
        // One cycle more than the 20 ms: a count is only started by the cycle that sees nothing new.
        expect(good >= 19 && good <= 21, kind + ": stalled, it ran on " + std::to_string(good));
        stalled = false;
        device.cleanup();
    });
    expect(says(out, "completed no transaction in time"), kind + ": stall not reported: " + out);

    reset();
    out = reported([&] {
        Device device{kPeriodS};
        expect(device.configure() && device.activate(), kind + ": did not start");
        succeeds = false;
        expect(eventually([&] { return !device.exchange(); }), kind + ": ran on failed readings");
        device.cleanup();
    });
    expect(says(out, "reported a failed transaction"), kind + ": failure not reported: " + out);
}

void check_gripper() {
    reset();
    Robotiq2F85 device{kPeriodS};
    device.config.gripper_speed_pct = 0.0;
    device.config.gripper_force_pct = 100.0;
    expect(device.configure() && device.activate(), "the gripper did not start");
    expect(std::fabs(device.gripper_pos_rad - 0.8 * 100 / 255.0) < 1e-12, "wrong position");
    expect(device.gripper_cmd_rad == device.gripper_pos_rad, "not commanded to where it is");
    {
        const std::lock_guard lock(gripper);
        expect(requests.front() == 100, "the first request moved the gripper");
    }

    const auto reaches = [&](double command, double at) {
        device.gripper_cmd_rad = command;
        return eventually([&] {
            expect(device.exchange(), "a healthy gripper failed");
            return std::fabs(device.gripper_pos_rad - at) < 1e-12;
        });
    };
    expect(reaches(2.0, 0.8), "a command past the stroke is not clamped");
    expect(reaches(-1.0, 0.0), "a command below the stroke is not clamped");

    // It closes on an object at 150 and is pried open: the request is renewed one count down.
    {
        const std::lock_guard lock(gripper);
        object_at = 150;
    }
    expect(reaches(0.8, 0.8 * 150 / 255.0), "it did not close on the object");
    {
        const std::lock_guard lock(gripper);
        requests.clear();
        prying = true;
    }
    expect(eventually([&] {
               const std::lock_guard lock(gripper);
               return !requests.empty() && requests.back() == 254;
           }),
           "a slipping grip is not renewed");
    device.cleanup();
}

void check_ft_sensor() {
    reset();
    RobotiqFT300s device{kPeriodS};
    device.config.poll_interval_ms = 1.0;
    device.config.invalid_after_ms = 50.0;
    expect(device.configure() && device.activate(), "the sensor did not start");
    for (int i = 0; i < 3; ++i) {
        expect(device.force[i] == -(i + 1.0) && device.moment[i] == -(i + 4.0), "wrong sign");
    }
    const auto before = device.seq;
    expect(eventually([&] { return device.exchange() && device.seq > before; }), "stuck");

    // Failed reads within the grace period are ridden out.
    const std::string out = reported([&] {
        succeeds = false;
        expect(eventually([&] {
                   expect(device.exchange(), "the grace period was not given");
                   return !device.valid;
               }),
               "a failed read is not visible");
        succeeds = true;
        expect(eventually([&] { return device.exchange() && device.valid; }), "no recovery");
    });
    expect(out.find("reported a failed transaction") != std::string::npos, "not reported: " + out);
    device.cleanup();
}

void check_config() {
    using namespace motion_spec::config;
    const std::string address = "[x]\nport = 'tty'\nbaudrate = 115200\nslave_address = 9\n";

    RobotiqFT300sConfig ft;
    read(toml::parse(address), "x", ft);
    expect(ft.port == "tty" && ft.baudrate == 115200 && ft.slave_address == 9, "address not read");
    expect(ft.timeout_ms == 1000.0 && ft.stale_after_ms == 100.0 && ft.poll_interval_ms == 10.0 &&
               ft.invalid_after_ms == 0.0,
           "wrong sensor defaults");
    Robotiq2F85Config gripper_config;
    read(toml::parse(address + "gripper_force_pct = 100\ntimeout_ms = 20"), "x", gripper_config);
    expect(gripper_config.gripper_force_pct == 100.0 && gripper_config.gripper_speed_pct == 50.0 &&
               gripper_config.timeout_ms == 20.0,
           "wrong gripper values");

    const auto refused = [&](const std::string &text, auto config) {
        try {
            read(toml::parse(text), "x", config);
        } catch (const std::runtime_error &) {
            return true;
        }
        return false;
    };
    expect(refused("[x]\nport = 'tty'\nbaudrate = 1", ft), "a missing key is accepted");
    expect(refused(address + "stale_after_ms = 0", ft), "stale_after_ms 0 is accepted");
    expect(refused(address + "invalid_after_ms = -1", ft), "invalid_after_ms -1 is accepted");
    expect(refused(address + "poll_interval_ms = -1", ft), "poll_interval_ms -1 is accepted");
    expect(refused(address + "gripper_speed_pct = 101", gripper_config), "101 % is accepted");
    expect(refused(address + "gripper_force_pct = -1", gripper_config), "-1 % is accepted");
}

}  // namespace

extern "C" {
void robif2b_robotiq_gripper_configure(robif2b_robotiq_gripper_nbx *b) {
    *b->success = connected = connects.load();
    *b->position_msr = static_cast<std::uint8_t>(position);
}
void robif2b_robotiq_gripper_update(robif2b_robotiq_gripper_nbx *b) {
    transact(500us);
    const std::lock_guard lock(gripper);
    const int request = *b->position_cmd;
    requests.push_back(request);
    if (prying && request == 255) {
        --position;
    } else {
        position = std::min(request, object_at);
    }
    const bool held = request > object_at || prying;
    *b->obj_detection_status =
        held ? ROBIF2B_ROBOTIQ_OBJ_DETECTED_CLOSING : ROBIF2B_ROBOTIQ_OBJ_UNKNOWN;
    *b->position_msr = static_cast<std::uint8_t>(position);
    *b->success = succeeds.load();
}
void robif2b_robotiq_gripper_shutdown(robif2b_robotiq_gripper_nbx *) {
    connected = false;
    ++shutdowns;
}

void robif2b_robotiq_ft_configure(robif2b_robotiq_ft_sensor_nbx *b) {
    *b->success = connected = connects.load();
}
void robif2b_robotiq_ft_update(robif2b_robotiq_ft_sensor_nbx *b) {
    transact(100us);
    for (int i = 0; i < 3; ++i) {
        b->force_msr[i] = static_cast<float>(i + 1);
        b->moment_msr[i] = static_cast<float>(i + 4);
    }
    *b->success = succeeds.load();
}
void robif2b_robotiq_ft_shutdown(robif2b_robotiq_ft_sensor_nbx *) {
    connected = false;
    ++shutdowns;
}
}

int main() {
    check_lifecycle<Robotiq2F85>("gripper");
    check_lifecycle<RobotiqFT300s>("sensor");
    check_gripper();
    check_ft_sensor();
    check_config();
    return 0;
}
