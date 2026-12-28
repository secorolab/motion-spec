// SPDX-License-Identifier: MPL-2.0
// One Robotiq FT 300-S on its own serial line. It streams every 10 ms, so a thread reads it and
// the loop takes the last reading.
#pragma once

#include "robot_config.hpp"
#include "worker.hpp"

#include <robif2b/functions/robotiq_ft_sensor.h>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>

namespace motion_spec::devices {

class RobotiqFT300s {
public:
    std::string name;  // its section of the robot config
    config::RobotiqFT300sConfig config;

    // In the sensor's own frame [N, Nm], as the reaction to the effort applied on its tool side:
    // the sensor reports that effort (manual 5.1, 9.1), and the tare expects the simulator's sign.
    double force[3] = {0.0};
    double moment[3] = {0.0};
    // The reading's place in the stream, and whether its transaction succeeded.
    std::uint64_t seq = 0;
    bool valid = false;

    explicit RobotiqFT300s(double period_s) : period_s_(period_s) {
        State &state = worker_.state;
        driver_.force_msr = state.force;
        driver_.force_offset = state.force_offset;
        driver_.moment_msr = state.moment;
        driver_.moment_offset = state.moment_offset;
        driver_.success = &state.success;
    }

    // The driver and the thread keep pointers into the object.
    RobotiqFT300s(const RobotiqFT300s &) = delete;
    RobotiqFT300s &operator=(const RobotiqFT300s &) = delete;

    bool configure() {
        driver_.serial.port = config.port.c_str();
        driver_.serial.baudrate = config.baudrate;
        driver_.serial.timeout_ms = config.timeout_ms;
        driver_.serial.slave_address = config.slave_address;
        robif2b_robotiq_ft_configure(&driver_);
        connected_ = worker_.state.success;
        if (!connected_) {
            std::cerr << "[run] device '" << name << "' failed to connect" << std::endl;
        }
        return connected_;
    }

    bool activate() {
        stale_.configure(config.stale_after_ms, config.invalid_after_ms, period_s_);
        worker_.start([this](State &) { robif2b_robotiq_ft_update(&driver_); },
                      Milliseconds{config.poll_interval_ms});
        take(worker_.await_valid(Milliseconds{config.stale_after_ms}));
        if (!seq || !valid) {
            std::cerr << "[run] device '" << name << "' failed to start, no valid reading"
                      << std::endl;
            return false;
        }
        return true;
    }

    // No bus transaction: takes the thread's last reading.
    bool exchange() {
        take(worker_.read());
        return stale_.acceptable(seq, valid, name);
    }

    void deactivate() { worker_.stop(); }

    // The thread must not reach a connection that is gone.
    void cleanup() {
        if (!connected_) return;
        connected_ = false;
        worker_.stop();
        robif2b_robotiq_ft_shutdown(&driver_);
        std::cerr << "[run] device '" << name << "' disconnected" << std::endl;
    }

private:
    using Milliseconds = std::chrono::duration<double, std::milli>;

    struct State {
        bool success = false;
        float force[3] = {0.0f};
        float force_offset[3] = {0.0f};
        float moment[3] = {0.0f};
        float moment_offset[3] = {0.0f};
    };

    void take(const typename Sampled<State>::Snapshot &reading) {
        seq = reading.seq;
        valid = reading.value.success;
        for (int i = 0; i < 3; ++i) {
            force[i] = -reading.value.force[i];
            moment[i] = -reading.value.moment[i];
        }
    }

    double period_s_;
    bool connected_ = false;
    robif2b_robotiq_ft_sensor_nbx driver_{};
    Staleness stale_;
    // Last, so its thread ends before what it uses.
    Worker<State> worker_;
};

}  // namespace motion_spec::devices
