# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The KELO drives of a mobile base, on one EtherCAT bus."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from motion_spec.backends.device import Device


@dataclass(frozen=True)
class KeloDriveConfig:
    """The network interface the EtherCAT bus is on and each drive's place on that bus, from 1.

    At the end of a run the wheels are commanded to stand still, and the bus is stopped once they
    do, or after `stop_timeout_ms`.
    """

    interface: str
    slave_index: list[int]
    stop_timeout_ms: float = field(default=1000.0, metadata={"min": 0.0})


class KeloDrive(Device):
    """All KELO drives of one mobile base, on one EtherCAT bus."""

    cpp_class = "motion_spec::devices::KeloDrive"
    header = Path(__file__).parent / "kelo_drive.hpp"
    cmake_package = "robif2b"
    cmake = "robif2b::kelo robif2b::ethercat"
    config = KeloDriveConfig
    mobile_base = True
