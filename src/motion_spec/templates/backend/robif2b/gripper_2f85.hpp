// SPDX-License-Identifier: MPL-2.0
// What a Robotiq 2F-85 is, whichever connection it is driven over.
#pragma once

#include <algorithm>

namespace motion_spec::devices::gripper_2f85 {

// Driver joint, fully open to fully closed [rad]
inline constexpr double kTravel = 0.8;

// 0 fully open, 1 fully closed. Clamped: a controller may overshoot the authored range, and past
// its stroke a real gripper closes on whatever is between its fingers.
inline double closed_fraction(double joint_position) {
    return std::clamp(joint_position / kTravel, 0.0, 1.0);
}

}  // namespace motion_spec::devices::gripper_2f85
