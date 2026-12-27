// SPDX-License-Identifier: MPL-2.0
// The shipped KinovaGen3 device against a driver that records its calls and fails the one it is
// told to.

#include "kinova_gen3.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

std::vector<std::string> calls;
std::string failing;
std::string throwing;

bool runs(const std::string &call) {
    calls.push_back(call);
    if (call == throwing) throw std::runtime_error(call);
    return call != failing;
}

// Every driver call resets the error, as the real ones do.
void answer(robif2b_kinova_gen3_nbx *b, const std::string &call) {
    *b->success = runs(call);
    *b->error = *b->success ? ROBIF2B_KINOVA_NO_ERROR : ROBIF2B_KINOVA_ERR_WRITE;
}

void expect(bool ok, const std::string &what) {
    if (ok) return;
    std::cout << failing << throwing << ": " << what << "; calls:";
    for (const auto &call : calls) std::cout << ' ' << call;
    std::cout << std::endl;
    std::exit(1);
}

using Calls = std::vector<std::string>;

using Clock = std::chrono::steady_clock;

// A gripper moving at a constant rate, as the 2F-85 reports it: in 255 counts, renewed only
// every 10 ms.
bool moving = false;
double rate_rads = 0.0;
Clock::time_point moving_since;

float position_pct() {
    using std::chrono::milliseconds;
    const auto renewed =
        std::chrono::duration_cast<milliseconds>(Clock::now() - moving_since) / milliseconds(10);
    const double position = 0.4 + rate_rads * 0.010 * static_cast<double>(renewed);
    return static_cast<float>(100.0 * std::round(255.0 * position / 0.8) / 255.0);
}

}  // namespace

extern "C" {
void robif2b_kinova_gen3_configure(robif2b_kinova_gen3_nbx *b) {
    for (int i = 0; i < ROBIF2B_KINOVA_GEN3_NR_JOINTS; ++i) b->jnt_pos_msr[i] = 0.1 * i;
    answer(b, "configure");
}
void robif2b_kinova_gen3_recover(robif2b_kinova_gen3_nbx *b) { answer(b, "recover"); }
void robif2b_kinova_gen3_start(robif2b_kinova_gen3_nbx *b) { answer(b, "start"); }
void robif2b_kinova_gen3_update(robif2b_kinova_gen3_nbx *b) { answer(b, "update"); }
void robif2b_kinova_gen3_stop(robif2b_kinova_gen3_nbx *b) { answer(b, "stop"); }
void robif2b_kinova_gen3_shutdown(robif2b_kinova_gen3_nbx *b) { answer(b, "shutdown"); }

void robif2b_kg3_robotiq_gripper_configure(robif2b_kg3_robotiq_gripper_nbx *b,
                                           robif2b_kinova_gen3_nbx *) {
    *b->success = true;
}
void robif2b_kg3_robotiq_gripper_start(robif2b_kg3_robotiq_gripper_nbx *b) {
    *b->success = runs("gripper-start");
}
void robif2b_kg3_robotiq_gripper_stop(robif2b_kg3_robotiq_gripper_nbx *b) {
    *b->success = runs("gripper-stop");
}
void robif2b_kg3_robotiq_gripper_update(robif2b_kg3_robotiq_gripper_nbx *b) {
    *b->gripper_pos_msr = moving ? position_pct() : *b->gripper_pos_cmd;
    *b->success = runs("gripper-update");
}
void publish_gripper_measurement(robif2b_kg3_robotiq_gripper_nbx *b) { *b->gripper_pos_msr = 50.0f; }
}

int main() {
    using motion_spec::devices::KinovaGen3;
    const double period_s = 0.001;

    struct Case {
        std::string failing;
        bool throws;
        Calls calls;
        std::string reported;
    };
    const std::vector<Case> cases = {
        {"", false,
         {"configure", "recover", "start", "gripper-start", "update", "gripper-update",
          "gripper-stop", "stop", "shutdown"},
         ""},
        {"configure", false, {"configure"}, "failed to connect"},
        {"recover", false, {"configure", "recover", "shutdown"}, "failed to clear its faults"},
        {"start", false, {"configure", "recover", "start", "stop", "shutdown"}, "failed to start"},
        {"gripper-start", false,
         {"configure", "recover", "start", "gripper-start", "stop", "shutdown"},
         "the gripper on 'agents.arm1' failed to start"},
        {"gripper-start", true,
         {"configure", "recover", "start", "gripper-start", "stop", "shutdown"},
         ""},
        {"update", false,
         {"configure", "recover", "start", "gripper-start", "update", "gripper-stop", "stop",
          "shutdown"},
         "failed to exchange a cycle"},
        {"stop", false,
         {"configure", "recover", "start", "gripper-start", "update", "gripper-update",
          "gripper-stop", "stop", "shutdown"},
         "failed to stop"},
        {"shutdown", false,
         {"configure", "recover", "start", "gripper-start", "update", "gripper-update",
          "gripper-stop", "stop", "shutdown"},
         "failed to disconnect"},
    };

    for (const Case &c : cases) {
        calls.clear();
        failing = c.throws ? "" : c.failing;
        throwing = c.throws ? c.failing : "";
        std::ostringstream reported;
        std::streambuf *const cerr = std::cerr.rdbuf(reported.rdbuf());
        {
            KinovaGen3 arm{period_s, true};
            arm.name = "agents.arm1";
            try {
                if (arm.configure() && arm.activate()) arm.exchange();
            } catch (const std::exception &) {
            }
            arm.deactivate();
            arm.cleanup();
            arm.deactivate();
            arm.cleanup();
        }
        std::cerr.rdbuf(cerr);
        expect(calls == c.calls, "wrong order");
        expect(reported.str().find(c.reported) != std::string::npos,
               "'" + c.reported + "' is not in: " + reported.str());
        expect(!c.reported.empty() || reported.str().find("failed") == std::string::npos,
               "reported a failure that did not happen: " + reported.str());
    }

    failing.clear();
    throwing.clear();
    calls.clear();
    KinovaGen3 arm{period_s, true};
    expect(arm.configure() && arm.activate(), "a healthy arm did not start");
    expect(arm.pos_cmd[6] == arm.pos_msr[6] && arm.pos_msr[6] > 0.5, "the arm is not held where it stands");
    expect(arm.gripper_cmd_rad == 0.4, "the gripper is not commanded to where it is");
    arm.gripper_cmd_rad = 2.0;
    expect(arm.exchange() && arm.gripper_pos_rad == 0.8, "a command past the stroke is not clamped");
    arm.gripper_cmd_rad = -1.0;
    expect(arm.exchange() && arm.gripper_pos_rad == 0.0, "a command below the stroke is not clamped");

    const std::string required =
        "[agents.arm1]\nip = 'a'\nuser = 'u'\npassword = 'p'\nport = 1\nport_real_time = 2\n"
        "session_timeout_ms = 3\nconnection_timeout_ms = 4\n";
    motion_spec::config::KinovaConfig config;
    motion_spec::config::read(toml::parse(required), "agents.arm1", config);
    expect(config.gripper_velocity_window_ms == 100.0,
           "the velocity window does not default to 100 ms");
    motion_spec::config::read(toml::parse(required + "gripper_velocity_window_ms = 40"),
                              "agents.arm1", config);
    expect(config.gripper_velocity_window_ms == 40.0,
           "the velocity window is not read from the config");
    // Closing, opening and standing still, within the count and the 10 ms the reading lags by.
    for (const double rate : {1.0, -1.0, 0.0}) {
        KinovaGen3 gripping{period_s, true};
        expect(gripping.configure() && gripping.activate(), "a healthy arm did not start");
        moving = true;
        rate_rads = rate;
        moving_since = Clock::now();
        for (int cycle = 1; cycle <= 200; ++cycle) {
            std::this_thread::sleep_until(moving_since + std::chrono::milliseconds(cycle));
            expect(gripping.exchange(), "a moving gripper failed a cycle");
            const double velocity = gripping.gripper_vel_rads;
            if (cycle < 100) expect(velocity == 0.0, "a velocity from a window not yet full");
            if (cycle > 100) {
                expect(std::fabs(velocity - rate) <= 0.15 * std::fabs(rate),
                       "at " + std::to_string(rate) + " rad/s it reads " +
                           std::to_string(velocity));
            }
        }
        moving = false;
    }

    calls.clear();
    KinovaGen3 bare{period_s, false};
    expect(bare.configure() && bare.activate() && bare.exchange(), "an arm without a gripper did not run");
    bare.deactivate();
    expect(calls == Calls{"configure", "recover", "start", "update", "stop"},
           "an arm without a gripper drove one");
    return 0;
}
