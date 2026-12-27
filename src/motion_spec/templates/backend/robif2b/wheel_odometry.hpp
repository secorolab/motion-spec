// SPDX-License-Identifier: MPL-2.0
// Where a mobile base is, from what its wheels measure: the platform's velocity added up from the
// start of the run. Nothing corrects it, so it drifts, and a slipping wheel counts as motion.
#pragma once

#include <kdl/frames.hpp>

#include <optional>

namespace motion_spec::devices {

class WheelOdometry {
public:
    // Of the root the platform stands on, in the world. A run starts at the world's origin.
    KDL::Frame root_pose = KDL::Frame::Identity();

    // The wheels state the velocity of the platform, which its tree holds fixed on its root.
    explicit WheelOdometry(const KDL::Frame &platform_in_root)
        : root_in_platform_(platform_in_root.Inverse()), platform_pose_(platform_in_root) {}

    // TWIST is x, y [m/s] and yaw rate [rad/s] in the platform's own axes. It is applied over the
    // time since the last call, halfway through the turn made in that time.
    void advance(const double (&twist)[3], double now_s) {
        const double dt = now_s - last_s_.value_or(now_s);
        last_s_ = now_s;
        const KDL::Rotation half_turn = KDL::Rotation::RotZ(0.5 * twist[2] * dt);
        platform_pose_.p += platform_pose_.M * half_turn * KDL::Vector(twist[0] * dt, twist[1] * dt, 0.0);
        platform_pose_.M = platform_pose_.M * half_turn * half_turn;
        root_pose = platform_pose_ * root_in_platform_;
    }

private:
    KDL::Frame root_in_platform_;
    KDL::Frame platform_pose_;
    std::optional<double> last_s_;
};

}  // namespace motion_spec::devices
