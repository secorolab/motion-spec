// SPDX-License-Identifier: MPL-2.0
// The KELO drives of one mobile base and the EtherCAT bus they share: the buffers the drivers work
// through and the order the bus is started and stopped in.
#pragma once

#include "robot_config.hpp"

#include <robif2b/functions/ethercat.h>
#include <robif2b/functions/kelo_drive.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <iterator>
#include <string>
#include <thread>

namespace motion_spec::devices {

template <int Drives>
class KeloDrive {
public:
    static constexpr int kWheels = 2 * Drives;

    std::string name;  // its section of the robot config
    config::KeloDriveConfig config;

    // Two wheels per drive. The drives run them against each other, as the mirrored motors do, and
    // the driver changes no sign: the convention is the same for the rates and the torques.
    double pvt_pos[Drives] = {0.0};
    double whl_vel[kWheels] = {0.0};
    double trq[kWheels] = {0.0};

    explicit KeloDrive(double period_s) : period_s_(period_s) {
        for (int i = 0; i < Drives; ++i) {
            drive_name_[i] = "KELOD105";
            product_code_[i] = 0x02001001;
            input_size_[i] = sizeof(msr_pdo_[i]);
            output_size_[i] = sizeof(cmd_pdo_[i]);
            input_[i] = &msr_pdo_[i];
            output_[i] = &cmd_pdo_[i];
            ctrl_mode_[i] = ROBIF2B_CTRL_MODE_FORCE;
        }
        std::fill(std::begin(max_current_), std::end(max_current_), kMaxCurrent);
        std::fill(std::begin(trq_const_), std::end(trq_const_), kTorqueConstant);

        bus_.num_exposed_slaves = &num_drives_;
        bus_.name = drive_name_;
        bus_.product_code = product_code_;
        bus_.input_size = input_size_;
        bus_.output_size = output_size_;
        bus_.error_code = &error_;
        bus_.num_initial_slaves = &num_found_;
        bus_.num_current_slaves = &answers_;
        bus_.input = input_;
        bus_.output = output_;

        encoder_.num_drives = &num_drives_;
        encoder_.msr_pdo = msr_pdo_;
        encoder_.wheel_vel_msr = whl_vel;
        encoder_.pivot_pos_msr = pvt_pos;
        encoder_.pivot_pos_off = pivot_offset_;

        actuator_.num_drives = &num_drives_;
        actuator_.cmd_pdo = cmd_pdo_;
        actuator_.ctrl_mode = ctrl_mode_;
        actuator_.act_trq_cmd = trq;
        actuator_.max_current = max_current_;
        actuator_.trq_const = trq_const_;
    }

    // The drivers keep pointers into the object.
    KeloDrive(const KeloDrive &) = delete;
    KeloDrive &operator=(const KeloDrive &) = delete;

    // Finds the drives on the bus. A failed attempt leaves nothing the other calls may touch: the
    // driver has freed its state by then.
    bool configure() {
        const auto &index = config.slave_index;
        // The bus counts from 1; the driver only checks the upper end.
        if (index.size() != Drives ||
            std::any_of(index.begin(), index.end(), [](int i) { return i < 1; })) {
            std::cerr << "[run] device '" << name << "' needs " << Drives
                      << " numbers from 1 in 'slave_index', one per drive" << std::endl;
            return false;
        }
        bus_.ethernet_if = config.interface.c_str();
        bus_.slave_idx = index.data();
        robif2b_ethercat_configure(&bus_);
        connected_ = succeeded("connect");
        return connected_;
    }

    // Ends with the first reading, under zero torque.
    bool activate() {
        // Set before the attempt: a start that fails half way still has to be stopped.
        started_ = true;
        robif2b_ethercat_start(&bus_);
        if (!succeeded("start")) return false;
        const auto deadline = Clock::now() + kFirstReading;
        robif2b_kelo_drive_actuator_update(&actuator_);
        do {
            if (cycle()) {
                expected_answers_ = answers_;
                return true;
            }
            std::this_thread::sleep_for(Seconds{period_s_});
        } while (Clock::now() < deadline);
        std::cerr << "[run] device '" << name << "' failed to start, no valid reading" << std::endl;
        return false;
    }

    // Sends the torques and takes the answer to the cycle before.
    bool exchange() {
        robif2b_kelo_drive_actuator_update(&actuator_);
        if (cycle()) return true;
        if (succeeded("exchange a cycle")) {
            std::cerr << "[run] device '" << name << "' lost a drive or a cycle, " << answers_
                      << " answers of " << expected_answers_ << std::endl;
        }
        return false;
    }

    // Commands the wheels to stand still, without waiting for them.
    void brake() {
        if (!started_) return;
        robif2b_kelo_drive_actuator_stop(&actuator_);
        cycle();
    }

    // Brakes, and stops the bus once the wheels stand still: a drive the bus has left is no longer
    // told to brake. Does nothing unless a start was tried.
    void deactivate() {
        if (!started_) return;
        const auto deadline = Clock::now() + Milliseconds{config.stop_timeout_ms};
        robif2b_kelo_drive_actuator_stop(&actuator_);
        bool standing = cycle() && stand_still();
        while (!standing && Clock::now() < deadline) {
            std::this_thread::sleep_for(Seconds{period_s_});
            standing = cycle() && stand_still();
        }
        if (!standing) {
            std::cerr << "[run] device '" << name << "' was not seen to stand still within "
                      << config.stop_timeout_ms << " ms; stopping its bus anyway" << std::endl;
        }
        started_ = false;
        robif2b_ethercat_stop(&bus_);
        succeeded("stop");
    }

    void cleanup() {
        if (!connected_) return;
        connected_ = false;
        robif2b_ethercat_shutdown(&bus_);
        if (succeeded("disconnect")) {
            std::cerr << "[run] device '" << name << "' disconnected" << std::endl;
        }
    }

private:
    using Clock = std::chrono::steady_clock;
    using Seconds = std::chrono::duration<double>;
    using Milliseconds = std::chrono::duration<double, std::milli>;

    static constexpr double kMaxCurrent = 10.0;      // while braking [A]
    static constexpr double kTorqueConstant = 0.29;  // [Nm/A]
    static constexpr double kStandstill = 0.05;      // wheel rate [rad/s]
    static constexpr std::chrono::milliseconds kFirstReading{100};

    // One bus cycle. The number of answers is the only sign of a lost drive: the driver's
    // `is_connected` stays true, and a cycle without an answer is no error to it.
    bool cycle() {
        robif2b_ethercat_update(&bus_);
        if (error_ < 0 || answers_ < std::max(1, expected_answers_)) return false;
        robif2b_kelo_drive_encoder_update(&encoder_);
        return true;
    }

    bool stand_still() const {
        return std::all_of(std::begin(whl_vel), std::end(whl_vel),
                           [](double rate) { return std::fabs(rate) < kStandstill; });
    }

    // Every bus call sets the error, so each one is checked, and reported, on its own.
    bool succeeded(const char *action) const {
        if (error_ < 0) {
            std::cerr << "[run] device '" << name << "' failed to " << action << ", error "
                      << error_ << std::endl;
        }
        return error_ >= 0;
    }

    double period_s_;
    bool connected_ = false;
    bool started_ = false;

    robif2b_ethercat bus_{};
    int error_ = 0;
    int num_drives_ = Drives;
    int num_found_ = 0;
    int answers_ = 0;
    int expected_answers_ = 0;
    const char *drive_name_[Drives] = {nullptr};
    unsigned int product_code_[Drives] = {0U};
    std::size_t input_size_[Drives] = {0U};
    std::size_t output_size_[Drives] = {0U};
    void *input_[Drives] = {nullptr};
    const void *output_[Drives] = {nullptr};
    robif2b_kelo_drive_api_msr_pdo msr_pdo_[Drives]{};
    robif2b_kelo_drive_api_cmd_pdo cmd_pdo_[Drives]{};

    robif2b_kelo_drive_encoder encoder_{};
    double pivot_offset_[Drives] = {0.0};
    robif2b_kelo_drive_actuator actuator_{};
    enum robif2b_ctrl_mode ctrl_mode_[Drives];
    double max_current_[kWheels] = {0.0};
    double trq_const_[kWheels] = {0.0};
};

}  // namespace motion_spec::devices
