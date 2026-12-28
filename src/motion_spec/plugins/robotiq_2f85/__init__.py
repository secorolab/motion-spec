# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The Robotiq 2F-85 gripper on its own serial line."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from motion_spec.backends.device import Device
from motion_spec.plugins.common import PERCENT, WORKER, SerialConfig

# the gripper's own travel, whichever connection drives it
GRIPPER_2F85 = Path(__file__).parent / "gripper_2f85.hpp"


@dataclass(frozen=True)
class Robotiq2F85Config(SerialConfig):
    """Speed and force are the deployment's to state, not the model's: they depend on what the
    gripper may touch. 50 % keeps up with a motion without crushing."""

    gripper_speed_pct: float = field(default=50.0, metadata=PERCENT)
    gripper_force_pct: float = field(default=50.0, metadata=PERCENT)


class Robotiq2F85(Device):
    """The 2F-85 on its own serial line."""

    cpp_class = "motion_spec::devices::Robotiq2F85"
    header = Path(__file__).parent / "robotiq_2f85.hpp"
    shared_headers = (GRIPPER_2F85, WORKER)
    cmake_package = "robif2b"
    cmake = "robif2b::robotiq_gripper"
    config = Robotiq2F85Config
    gripper = True
