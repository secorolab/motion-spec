# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The Robotiq FT 300-S force/torque sensor on its own serial line."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from motion_spec.backends.device import Device
from motion_spec.plugins.common import WORKER, SerialConfig


@dataclass(frozen=True)
class RobotiqFT300sConfig(SerialConfig):
    """`poll_interval_ms` is the quiet time between reads. Failed reads may persist for
    `invalid_after_ms`, the time the driver needs to reconnect; 0 stops on the first one."""

    poll_interval_ms: float = field(default=10.0, metadata={"min": 0.0})
    invalid_after_ms: float = field(default=0.0, metadata={"min": 0.0})


class RobotiqFT300s(Device):
    """The FT 300-S force/torque sensor on its own serial line."""

    cpp_class = "motion_spec::devices::RobotiqFT300s"
    header = Path(__file__).parent / "robotiq_ft300s.hpp"
    shared_headers = (WORKER,)
    cmake_package = "robif2b"
    cmake = "robif2b::robotiq_ft_sensor"
    config = RobotiqFT300sConfig
    wrench = True
