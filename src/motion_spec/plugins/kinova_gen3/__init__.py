# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The Kinova Gen3 arm, alone or with a 2F-85 on its tool connector."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from motion_spec_dsl.vocab import KC_STAT

from motion_spec.backends.device import Device
from motion_spec.plugins.common import PERCENT
from motion_spec.plugins.robotiq_2f85 import GRIPPER_2F85


@dataclass(frozen=True)
class KinovaConfig:
    """How a Kinova arm is reached, and how the 2F-85 on its tool connector closes.

    The gripper's velocity is measured over `gripper_velocity_window_ms`: over 100 ms one count of
    its position is 0.03 rad/s, well under its slowest 0.19 rad/s, for 50 ms of delay.
    """

    ip: str
    user: str
    password: str
    port: int
    port_real_time: int
    session_timeout_ms: int
    connection_timeout_ms: int
    gripper_speed_pct: float = field(default=50.0, metadata=PERCENT)
    gripper_force_pct: float = field(default=50.0, metadata=PERCENT)
    gripper_velocity_window_ms: float = field(default=100.0, metadata={"above": 0.0})


class KinovaGen3(Device):
    """The Gen3 arm."""

    cpp_class = "motion_spec::devices::KinovaGen3"
    header = Path(__file__).parent / "kinova_gen3.hpp"
    shared_headers = (GRIPPER_2F85,)
    cmake_package = "robif2b"
    cmake = "robif2b::kinova_gen3"
    config = KinovaConfig
    state = frozenset(
        {
            KC_STAT.JointPositionCoordinate,
            KC_STAT.JointVelocityCoordinate,
            KC_STAT.JointForceCoordinate,
        }
    )
    command = frozenset({KC_STAT.JointPositionCoordinate, KC_STAT.JointForceCoordinate})


class KinovaGen3With2F85(KinovaGen3):
    """The Gen3 arm with a 2F-85 on its tool connector, driven over the arm's connection."""

    cpp_class = "motion_spec::devices::KinovaGen3With2F85"
    gripper = True
