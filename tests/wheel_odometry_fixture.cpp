// SPDX-License-Identifier: MPL-2.0
// The shipped odometry against the circle a constant velocity drives, whose end is known exactly.

#include "wheel_odometry.hpp"

#include <kdl/frames_io.hpp>

#include <cmath>
#include <iostream>

namespace {

bool near(const KDL::Frame &a, const KDL::Frame &b, double eps, const char *what) {
    if (KDL::Equal(a, b, eps)) return true;
    std::cout << what << ": " << a << "\nis not\n" << b << std::endl;
    return false;
}

}  // namespace

int main() {
    // The platform stands ahead of, above and turned against its root.
    const KDL::Frame mounted(KDL::Rotation::RotZ(0.3), KDL::Vector(0.2, -0.1, 0.25));
    const double twist[3] = {0.4, 0.1, 0.5};

    motion_spec::devices::WheelOdometry odometry(mounted);
    odometry.advance(twist, 100.0);
    bool ok = near(odometry.root_pose, KDL::Frame::Identity(), 1e-12, "moved before any time passed");

    // Uneven ticks, one of them fifty late.
    double t = 0.0;
    for (int i = 0; t < 4.0; ++i) {
        t = std::fmin(4.0, t + (i == 1000 ? 0.05 : i % 2 ? 0.0008 : 0.0012));
        odometry.advance(twist, 100.0 + t);
    }
    const double turned = twist[2] * 4.0;
    const double s = std::sin(turned) / twist[2], c = (1.0 - std::cos(turned)) / twist[2];
    const KDL::Frame driven(KDL::Rotation::RotZ(turned),
                            KDL::Vector(s * twist[0] - c * twist[1], c * twist[0] + s * twist[1], 0.0));
    ok = near(odometry.root_pose, mounted * driven * mounted.Inverse(), 1e-5, "off the circle") && ok;

    const KDL::Frame stopped = odometry.root_pose;
    odometry.advance({0.0, 0.0, 0.0}, 110.0);
    ok = near(odometry.root_pose, stopped, 1e-12, "moved while standing") && ok;
    return ok ? 0 : 1;
}
