// SPDX-License-Identifier: MPL-2.0
// The shipped KELO drives against a bus that records its calls, fails the one it is told to and
// rolls the wheels on until it is told to brake.

#include "kelo_drive.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int kDrives = 4;
constexpr int kAnswers = 3 * kDrives;
using Kelo = motion_spec::devices::KeloDrive<kDrives>;

std::vector<std::string> calls;
std::string failing;
int answers = kAnswers;
int silent_cycles = 0;       // answered by nobody, as the first after a start is
double rate = 0.0;           // of every wheel
double braking = 0.5;        // what a cycle under the brake leaves of the rate
bool sent_brake = false;
bool sent_torque = false;
double sent_current = 0.0;

void reset() {
    calls.clear();
    failing.clear();
    answers = kAnswers;
    silent_cycles = 0;
    rate = 0.0;
    braking = 0.5;
    sent_brake = sent_torque = false;
    sent_current = 0.0;
}

void answer(robif2b_ethercat *b, const std::string &call) {
    if (calls.empty() || calls.back() != call) calls.push_back(call);
    *b->error_code = call == failing ? -7 : 0;
}

void expect(bool ok, const std::string &what) {
    if (ok) return;
    std::cout << failing << ": " << what << "; calls:";
    for (const auto &call : calls) std::cout << ' ' << call;
    std::cout << std::endl;
    std::exit(1);
}

using Calls = std::vector<std::string>;

void address(Kelo &base) {
    base.name = "agents.base";
    base.config.interface = "eth7";
    base.config.slave_index = {2, 3, 5, 6};
    base.config.stop_timeout_ms = 50.0;
}

template <typename Run>
std::string reported(Run run) {
    std::ostringstream out;
    std::streambuf *const cerr = std::cerr.rdbuf(out.rdbuf());
    run();
    std::cerr.rdbuf(cerr);
    return out.str();
}

bool says(const std::string &all, const std::string &part) {
    return all.find(part) != std::string::npos;
}

}  // namespace

extern "C" {
void robif2b_ethercat_configure(robif2b_ethercat *b) {
    expect(std::string(b->ethernet_if) == "eth7" && b->slave_idx[3] == 6, "wrong address");
    answer(b, "configure");
}
void robif2b_ethercat_start(robif2b_ethercat *b) { answer(b, "start"); }
void robif2b_ethercat_update(robif2b_ethercat *b) {
    answer(b, "update");
    *b->num_current_slaves = answers;
    if (silent_cycles > 0) {
        --silent_cycles;
        *b->num_current_slaves = -1;
    }
    sent_brake = sent_torque = true;
    for (int i = 0; i < kDrives; ++i) {
        const auto &cmd = *static_cast<const robif2b_kelo_drive_api_cmd_pdo *>(b->output[i]);
        sent_brake = sent_brake && (cmd.command1 & COM1_MODE_VELOCITY) && cmd.setpoint1 == 0.0f &&
                     cmd.limit1_p == 10.0f;
        sent_torque = sent_torque && !(cmd.command1 & COM1_MODE_VELOCITY);
        sent_current = cmd.setpoint2;
        auto &msr = *static_cast<robif2b_kelo_drive_api_msr_pdo *>(b->input[i]);
        msr.velocity_1 = static_cast<float>(rate);
        msr.velocity_2 = static_cast<float>(-rate);
        msr.encoder_pivot = static_cast<float>(0.1 * (i + 1));
    }
    if (sent_brake) rate *= braking;
}
void robif2b_ethercat_stop(robif2b_ethercat *b) { answer(b, "stop"); }
void robif2b_ethercat_shutdown(robif2b_ethercat *b) { answer(b, "shutdown"); }

void robif2b_kelo_drive_encoder_update(robif2b_kelo_drive_encoder *b) {
    for (int i = 0; i < *b->num_drives; ++i) {
        b->wheel_vel_msr[2 * i] = b->msr_pdo[i].velocity_1;
        b->wheel_vel_msr[2 * i + 1] = b->msr_pdo[i].velocity_2;
        b->pivot_pos_msr[i] = b->msr_pdo[i].encoder_pivot - b->pivot_pos_off[i];
    }
}
void robif2b_kelo_drive_actuator_update(robif2b_kelo_drive_actuator *b) {
    for (int i = 0; i < *b->num_drives; ++i) {
        expect(b->ctrl_mode[i] == ROBIF2B_CTRL_MODE_FORCE, "not driven by torque");
        b->cmd_pdo[i].command1 = COM1_ENABLE1 | COM1_ENABLE2 | COM1_MODE_TORQUE;
        b->cmd_pdo[i].setpoint1 = static_cast<float>(b->act_trq_cmd[2 * i] / b->trq_const[2 * i]);
        b->cmd_pdo[i].setpoint2 =
            static_cast<float>(b->act_trq_cmd[2 * i + 1] / b->trq_const[2 * i + 1]);
    }
}
void robif2b_kelo_drive_actuator_stop(robif2b_kelo_drive_actuator *b) {
    for (int i = 0; i < *b->num_drives; ++i) {
        b->cmd_pdo[i].command1 = COM1_ENABLE1 | COM1_ENABLE2 | COM1_MODE_VELOCITY;
        b->cmd_pdo[i].setpoint1 = b->cmd_pdo[i].setpoint2 = 0.0f;
        b->cmd_pdo[i].limit1_p = static_cast<float>(b->max_current[2 * i]);
    }
}
}

int main() {
    struct Case {
        std::string failing;
        Calls calls;
        std::string reported;
    };
    const std::vector<Case> cases = {
        {"", {"configure", "start", "update", "stop", "shutdown"}, ""},
        {"configure", {"configure"}, "failed to connect, error -7"},
        {"start", {"configure", "start", "update", "stop", "shutdown"}, "failed to start, error -7"},
        {"update", {"configure", "start", "update", "stop", "shutdown"},
         "failed to start, no valid reading"},
        {"stop", {"configure", "start", "update", "stop", "shutdown"}, "failed to stop"},
        {"shutdown", {"configure", "start", "update", "stop", "shutdown"}, "failed to disconnect"},
    };
    for (const Case &c : cases) {
        reset();
        failing = c.failing;
        const std::string out = reported([] {
            Kelo base{0.001};
            address(base);
            if (base.configure() && base.activate()) base.exchange();
            base.brake();
            base.deactivate();
            base.cleanup();
            base.brake();
            base.deactivate();
            base.cleanup();
        });
        expect(calls == c.calls, "wrong order");
        expect(says(out, c.reported), "'" + c.reported + "' is not in: " + out);
        expect(!c.reported.empty() || !says(out, "failed"), "reported a failure: " + out);
    }

    for (const std::vector<int> &index : {std::vector<int>{1, 2, 3}, {0, 1, 2, 3}, {}}) {
        reset();
        Kelo base{0.001};
        address(base);
        base.config.slave_index = index;
        const std::string out = reported([&] {
            expect(!base.configure(), "a wrong slave_index is accepted");
            base.cleanup();
        });
        expect(says(out, "'slave_index'") && calls.empty(), "wrong slave_index: " + out);
    }

    // It starts without torque, past the cycles nobody answers, and then drives.
    reset();
    silent_cycles = 3;
    {
        Kelo base{0.001};
        address(base);
        expect(base.configure() && base.activate(), "a healthy base did not start");
        expect(silent_cycles == 0 && sent_torque && sent_current == 0.0, "torque during the start");
        rate = 2.0;
        std::fill(std::begin(base.trq), std::end(base.trq), 0.58);
        expect(base.exchange(), "a healthy base failed");
        expect(sent_torque && std::fabs(sent_current - 2.0) < 1e-6, "the torque is not sent");
        expect(base.whl_vel[0] == 2.0 && base.whl_vel[7] == -2.0 &&
                   std::fabs(base.pvt_pos[3] - 0.4) < 1e-6,
               "wrong readings");

        // One brake command goes out at once; the bus stops only when the wheels have.
        base.brake();
        expect(sent_brake && calls.back() == "update", "the brake is not sent");
        const std::string out = reported([&] { base.deactivate(); });
        expect(sent_brake && std::fabs(rate) < 0.05 && calls.back() == "stop", "stopped rolling");
        expect(out.empty(), "reported: " + out);
    }

    // Wheels that never stand still do not hold the program.
    reset();
    {
        Kelo base{0.001};
        address(base);
        expect(base.configure() && base.activate(), "a healthy base did not start");
        rate = 2.0;
        braking = 1.0;
        const auto before = std::chrono::steady_clock::now();
        const std::string out = reported([&] { base.deactivate(); });
        const std::chrono::duration<double> took = std::chrono::steady_clock::now() - before;
        expect(took.count() >= 0.05 && took.count() < 0.5, "wrong stop time");
        expect(says(out, "not seen to stand still within 50 ms") && calls.back() == "stop",
               "not given up: " + out);
    }

    // A lost drive, a lost cycle and a bus error each fail the exchange, and still get a brake.
    for (const std::string loss : {"drive", "cycle", "bus"}) {
        reset();
        Kelo base{0.001};
        address(base);
        expect(base.configure() && base.activate() && base.exchange(), "a healthy base failed");
        if (loss == "drive") answers -= 3;
        if (loss == "cycle") silent_cycles = 1;
        if (loss == "bus") failing = "update";
        const std::string out = reported([&] { expect(!base.exchange(), "a lost " + loss); });
        expect(says(out, loss == "bus" ? "failed to exchange a cycle, error -7" : "lost a drive"),
               loss + " not reported: " + out);
        reported([&] { base.deactivate(); });
        expect(sent_brake && calls.back() == "stop", "not braked after a lost " + loss);
    }

    using namespace motion_spec::config;
    KeloDriveConfig config;
    const std::string required = "[x]\ninterface = 'eth0'\nslave_index = [1, 2]\n";
    read(toml::parse(required), "x", config);
    expect(config.interface == "eth0" && config.slave_index == std::vector<int>{1, 2} &&
               config.stop_timeout_ms == 1000.0,
           "wrong config");
    for (const std::string text :
         {"[x]\ninterface = 'eth0'", "[x]\ninterface = 'eth0'\nslave_index = [1, 'b']",
          "[x]\ninterface = 'eth0'\nslave_index = [1]\nstop_timeout_ms = -1"}) {
        bool refused = false;
        try {
            read(toml::parse(text), "x", config);
        } catch (const std::runtime_error &) {
            refused = true;
        }
        expect(refused, "accepted: " + text);
    }
    return 0;
}
