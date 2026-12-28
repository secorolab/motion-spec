// SPDX-License-Identifier: MPL-2.0
// One Robotiq 2F-85 on its own serial line. A transaction takes about 22 ms, so a thread makes
// them; the loop leaves a command and takes the last reading.
#pragma once

#include "gripper_2f85.hpp"
#include "robot_config.hpp"
#include "worker.hpp"

#include <robif2b/functions/robotiq_gripper.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>

namespace motion_spec::devices {

class Robotiq2F85 {
public:
    std::string name;  // its section of the robot config
    config::Robotiq2F85Config config;

    double gripper_pos_rad = 0.0;
    double gripper_vel_rads = 0.0;
    double gripper_cmd_rad = 0.0;

    explicit Robotiq2F85(double period_s) : period_s_(period_s) {
        State &state = worker_.state;
        driver_.position_msr = &state.position_msr;
        driver_.current_msr = &state.current_msr;
        driver_.is_gripper_moving = &state.is_moving;
        driver_.obj_detection_status = &state.obj_status;
        driver_.gripper_status = &state.status;
        driver_.position_cmd = &state.position_cmd;
        driver_.speed_cmd = &state.speed_cmd;
        driver_.force_cmd = &state.force_cmd;
        driver_.error = &state.error;
        driver_.success = &state.success;
    }

    // The driver and the thread keep pointers into the object.
    Robotiq2F85(const Robotiq2F85 &) = delete;
    Robotiq2F85 &operator=(const Robotiq2F85 &) = delete;

    // Connects, which also runs the gripper through its own activation: about 2 s.
    bool configure() {
        State &state = worker_.state;
        state.speed_cmd = percent_to_count(config.gripper_speed_pct);
        state.force_cmd = percent_to_count(config.gripper_force_pct);
        driver_.serial.port = config.port.c_str();
        driver_.serial.baudrate = config.baudrate;
        driver_.serial.timeout_ms = config.timeout_ms;
        driver_.serial.slave_address = config.slave_address;
        robif2b_robotiq_gripper_configure(&driver_);
        connected_ = state.success;
        if (!connected_) {
            std::cerr << "[run] device '" << name << "' failed to connect, error " << state.error
                      << std::endl;
        }
        return connected_;
    }

    bool activate() {
        stale_.configure(config.stale_after_ms, 0.0, period_s_);
        // Commanded to where it is, so neither the first transaction nor the first cycle opens
        // anything held.
        wire_cmd_ = worker_.state.position_msr;
        worker_.start(Transaction{*this});
        const auto first = worker_.await_valid(Milliseconds{config.stale_after_ms});
        if (!first.seq || !first.value.success) {
            std::cerr << "[run] device '" << name << "' failed to start, no valid reading"
                      << std::endl;
            return false;
        }
        take(first.value);
        gripper_cmd_rad = gripper_pos_rad;
        return true;
    }

    // No bus transaction: hands over the command and takes the thread's last reading.
    bool exchange() {
        wire_cmd_ = static_cast<std::uint8_t>(
            std::lround(255.0 * gripper_2f85::closed_fraction(gripper_cmd_rad)));
        const auto reading = worker_.read();
        take(reading.value);
        return stale_.acceptable(reading.seq, reading.value.success, name);
    }

    // The gripper holds the last request by itself.
    void deactivate() { worker_.stop(); }

    // The thread must not reach a connection that is gone.
    void cleanup() {
        if (!connected_) return;
        connected_ = false;
        worker_.stop();
        robif2b_robotiq_gripper_shutdown(&driver_);
        std::cerr << "[run] device '" << name << "' disconnected" << std::endl;
    }

private:
    using Milliseconds = std::chrono::duration<double, std::milli>;

    // Position, speed and force in counts of 0-255.
    struct State {
        bool success = false;
        std::uint8_t position_msr = 0;
        // The gripper reports no rate: this is the position differenced over the transaction.
        double velocity_counts_per_s = 0.0;
        double current_msr = 0.0;
        bool is_moving = false;
        robif2b_robotiq_gripper_obj_status obj_status = ROBIF2B_ROBOTIQ_OBJ_UNKNOWN;
        robif2b_robotiq_gripper_status status = ROBIF2B_ROBOTIQ_UNKNOWN;
        std::uint8_t position_cmd = 0;
        std::uint8_t speed_cmd = 0;
        std::uint8_t force_cmd = 0;
        robif2b_robotiq_gripper_error error = ROBIF2B_ROBOTIQ_NO_ERROR;
    };

    // What the thread does each round, and remembers between rounds.
    struct Transaction {
        explicit Transaction(Robotiq2F85 &gripper)
            : gripper_(&gripper),
              last_position_(gripper.worker_.state.position_msr),
              held_cmd_(gripper.wire_cmd_) {}

        // The gripper serves a standing request once: fingers that stopped on an object stay where
        // the object pries them until the request changes. So the count they stopped at is
        // remembered, and a request they have fallen below is renewed one count down.
        void operator()(State &state) {
            const std::uint8_t cmd = gripper_->wire_cmd_;
            if (cmd != held_cmd_) {
                held_cmd_ = cmd;
                held_position_ = -1;
                slipped_ = 0;
            }
            const bool renew = slipped_ >= 2;
            state.position_cmd = renew && cmd > 0 ? cmd - 1 : cmd;
            if (renew) {
                held_position_ = -1;
                slipped_ = 0;
            }
            robif2b_robotiq_gripper_update(&gripper_->driver_);
            if (state.obj_status == ROBIF2B_ROBOTIQ_OBJ_DETECTED_CLOSING) {
                if (state.position_msr >= held_position_) {
                    held_position_ = state.position_msr;
                    slipped_ = 0;
                } else {
                    ++slipped_;
                }
            }
            const auto now = std::chrono::steady_clock::now();
            const double elapsed_s = std::chrono::duration<double>(now - last_read_).count();
            state.velocity_counts_per_s =
                elapsed_s > 0.0
                    ? (static_cast<double>(state.position_msr) - last_position_) / elapsed_s
                    : 0.0;
            last_read_ = now;
            last_position_ = state.position_msr;
        }

    private:
        Robotiq2F85 *gripper_;
        std::chrono::steady_clock::time_point last_read_ = std::chrono::steady_clock::now();
        std::uint8_t last_position_;
        std::uint8_t held_cmd_;
        int held_position_ = -1;
        int slipped_ = 0;
    };

    static std::uint8_t percent_to_count(double percent) {
        return static_cast<std::uint8_t>(std::lround(percent * 255.0 / 100.0));
    }

    void take(const State &reading) {
        gripper_pos_rad = gripper_2f85::kTravel * (reading.position_msr / 255.0);
        gripper_vel_rads = gripper_2f85::kTravel * (reading.velocity_counts_per_s / 255.0);
    }

    double period_s_;
    bool connected_ = false;
    robif2b_robotiq_gripper_nbx driver_{};
    // The loop must never wait to leave a command behind.
    std::atomic<std::uint8_t> wire_cmd_{0};
    static_assert(std::atomic<std::uint8_t>::is_always_lock_free);
    Staleness stale_;
    // Last, so its thread ends before what it uses.
    Worker<State> worker_;
};

}  // namespace motion_spec::devices
