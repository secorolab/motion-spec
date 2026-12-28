// SPDX-License-Identifier: MPL-2.0
// One Kinova Gen3, with the 2F-85 on its tool connector when fitted: the buffers its driver works
// through and the order it is started and stopped in.
#pragma once

#include "gripper_2f85.hpp"
#include "robot_config.hpp"

#include <robif2b/functions/kinova_gen3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>
#include <vector>

namespace motion_spec::devices {

class KinovaGen3 {
public:
    static constexpr int kJoints = ROBIF2B_KINOVA_GEN3_NR_JOINTS;

    std::string name;  // its section of the robot config
    config::KinovaConfig config;

    // The driver's update switches every actuator when ctrl_mode changes.
    using Mode = enum robif2b_ctrl_mode;
    static constexpr Mode kTorque = ROBIF2B_CTRL_MODE_FORCE;
    static constexpr Mode kPosition = ROBIF2B_CTRL_MODE_POSITION;

    Mode ctrl_mode = kTorque;
    double pos_msr[kJoints] = {0.0};
    double vel_msr[kJoints] = {0.0};
    double eff_msr[kJoints] = {0.0};  // in the sign of eff_cmd
    double pos_cmd[kJoints] = {0.0};
    double eff_cmd[kJoints] = {0.0};

    // The gripper closes under its own speed and force loop; the model commands position only.
    double gripper_pos_rad = 0.0;
    double gripper_vel_rads = 0.0;
    double gripper_cmd_rad = 0.0;

    // The driver reads PERIOD_S on every update, so it must outlive the device.
    explicit KinovaGen3(const double &period_s, bool has_gripper = false)
        : has_gripper_(has_gripper) {
        arm_.cycle_time = &period_s;
        arm_.ctrl_mode = &ctrl_mode;
        arm_.jnt_pos_msr = pos_msr;
        arm_.jnt_vel_msr = vel_msr;
        arm_.jnt_trq_msr = trq_msr_;
        arm_.act_cur_msr = cur_msr_;
        arm_.imu_ang_vel_msr = imu_ang_vel_msr_;
        arm_.imu_lin_acc_msr = imu_lin_acc_msr_;
        arm_.jnt_pos_cmd = pos_cmd;
        arm_.jnt_vel_cmd = vel_cmd_;
        arm_.jnt_trq_cmd = eff_cmd;
        arm_.act_cur_cmd = cur_cmd_;
        arm_.error = &error_;
        arm_.success = &success_;

        gripper_.gripper_pos_msr = &gripper_pos_msr_;
        gripper_.gripper_vel_msr = &gripper_vel_msr_;
        gripper_.gripper_cur_msr = &gripper_cur_msr_;
        gripper_.gripper_pos_cmd = &gripper_pos_cmd_;
        gripper_.gripper_vel_cmd = &gripper_vel_cmd_;
        gripper_.gripper_frc_cmd = &gripper_frc_cmd_;
        gripper_.success = &gripper_success_;
    }

    // The driver keeps pointers into the object.
    KinovaGen3(const KinovaGen3 &) = delete;
    KinovaGen3 &operator=(const KinovaGen3 &) = delete;

    // Connects. A failed connection leaves nothing the other calls may touch.
    bool configure() {
        arm_.conf.ip_address = config.ip.c_str();
        arm_.conf.port = config.port;
        arm_.conf.port_real_time = config.port_real_time;
        arm_.conf.user = config.user.c_str();
        arm_.conf.password = config.password.c_str();
        arm_.conf.session_timeout = config.session_timeout_ms;
        arm_.conf.connection_timeout = config.connection_timeout_ms;
        robif2b_kinova_gen3_configure(&arm_);
        connected_ = succeeded("connect");
        if (connected_) read_torque();
        return connected_;
    }

    bool activate() {
        robif2b_kinova_gen3_recover(&arm_);
        if (!succeeded("clear its faults")) return false;
        // Set before the attempt: a start that fails half way still has to be stopped.
        started_ = true;
        robif2b_kinova_gen3_start(&arm_);
        if (!succeeded("start")) return false;
        // Held where it stands until a position command moves it; torque ignores it.
        std::copy(std::begin(pos_msr), std::end(pos_msr), std::begin(pos_cmd));
        return !has_gripper_ || activate_gripper();
    }

    // Sends the commands and reads the answer.
    bool exchange() {
        robif2b_kinova_gen3_update(&arm_);
        if (!succeeded("exchange a cycle")) return false;
        read_torque();
        if (!has_gripper_) return true;
        gripper_pos_cmd_ =
            static_cast<float>(100.0 * gripper_2f85::closed_fraction(gripper_cmd_rad));
        robif2b_kg3_robotiq_gripper_update(&gripper_);
        if (!gripper_succeeded("exchange a cycle")) return false;
        read_gripper();
        return true;
    }

    // Back to position mode, so the arm holds where it is. Does nothing unless a start was tried.
    void deactivate() {
        if (!started_) return;
        started_ = false;
        if (gripper_started_) robif2b_kg3_robotiq_gripper_stop(&gripper_);
        gripper_started_ = false;
        robif2b_kinova_gen3_stop(&arm_);
        succeeded("stop; it may still be in torque mode");
    }

    void cleanup() {
        if (!connected_) return;
        connected_ = false;
        robif2b_kinova_gen3_shutdown(&arm_);
        if (succeeded("disconnect")) {
            std::cerr << "[run] device '" << name << "' disconnected" << std::endl;
        }
    }

private:
    // Kortex feedback torque has the opposite sign to the command it answers.
    void read_torque() {
        std::transform(std::begin(trq_msr_), std::end(trq_msr_), std::begin(eff_msr),
                       [](double torque) { return -torque; });
    }

    bool activate_gripper() {
        gripper_vel_cmd_ = static_cast<float>(config.gripper_speed_pct);
        gripper_frc_cmd_ = static_cast<float>(config.gripper_force_pct);
        robif2b_kg3_robotiq_gripper_configure(&gripper_, &arm_);
        robif2b_kg3_robotiq_gripper_start(&gripper_);
        gripper_started_ = gripper_succeeded("start");
        if (!gripper_started_) return false;
        // Commanded to where it is, so the first cycle opens nothing held.
        publish_gripper_measurement(&gripper_);
        const double slots =
            std::round(config.gripper_velocity_window_ms / 1000.0 / *arm_.cycle_time);
        readings_.assign(static_cast<std::size_t>(std::max(1.0, slots)), GripperReading{});
        next_reading_ = 0;
        window_full_ = false;
        read_gripper();
        gripper_cmd_rad = gripper_pos_rad;
        return true;
    }

    // Kortex states the gripper's velocity as an unsigned percentage of an undocumented maximum, so
    // the rate is the measured position's over the window: one count of the 2F-85's 8-bit position
    // over a single cycle would read as more than its top speed. Zero until the window has filled.
    void read_gripper() {
        const auto now = std::chrono::steady_clock::now();
        gripper_pos_rad = gripper_2f85::kTravel * (gripper_pos_msr_ / 100.0);
        GripperReading &oldest = readings_[next_reading_];
        const std::chrono::duration<double> elapsed = now - oldest.time;
        gripper_vel_rads =
            window_full_ ? (gripper_pos_rad - oldest.position) / elapsed.count() : 0.0;
        oldest = {now, gripper_pos_rad};
        next_reading_ = (next_reading_ + 1) % readings_.size();
        window_full_ = window_full_ || next_reading_ == 0;
    }

    // Every driver call resets the error, so each one is checked, and reported, on its own.
    bool succeeded(const char *action) const {
        if (!success_) {
            std::cerr << "[run] device '" << name << "' failed to " << action << ", error "
                      << error_ << std::endl;
        }
        return success_;
    }

    bool gripper_succeeded(const char *action) const {
        if (!gripper_success_) {
            std::cerr << "[run] the gripper on '" << name << "' failed to " << action << std::endl;
        }
        return gripper_success_;
    }

    robif2b_kinova_gen3_nbx arm_{};
    robif2b_kg3_robotiq_gripper_nbx gripper_{};
    bool has_gripper_;
    bool connected_ = false;
    bool started_ = false;
    bool gripper_started_ = false;

    bool success_ = false;
    enum robif2b_kinova_gen3_error error_ = ROBIF2B_KINOVA_NO_ERROR;
    double trq_msr_[kJoints] = {0.0};
    double cur_msr_[kJoints] = {0.0};
    double vel_cmd_[kJoints] = {0.0};
    double cur_cmd_[kJoints] = {0.0};
    // The driver writes the base IMU on every measurement and asserts on the buffers.
    double imu_ang_vel_msr_[3] = {0.0};
    double imu_lin_acc_msr_[3] = {0.0};

    // Percentages of travel, speed and force.
    bool gripper_success_ = false;
    float gripper_pos_msr_ = 0.0f;
    float gripper_vel_msr_ = 0.0f;
    float gripper_cur_msr_ = 0.0f;
    float gripper_pos_cmd_ = 0.0f;
    float gripper_vel_cmd_ = 0.0f;
    float gripper_frc_cmd_ = 0.0f;

    struct GripperReading {
        std::chrono::steady_clock::time_point time;
        double position = 0.0;
    };
    // One per cycle of the window, the oldest overwritten next.
    std::vector<GripperReading> readings_;
    std::size_t next_reading_ = 0;
    bool window_full_ = false;
};

class KinovaGen3With2F85 : public KinovaGen3 {
public:
    explicit KinovaGen3With2F85(const double &period_s) : KinovaGen3(period_s, true) {}
};

}  // namespace motion_spec::devices
