# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The devices a program on the real robot drives: the driver each links, the C++ header that
holds its behaviour and the keys its section of the robot config states."""

from __future__ import annotations

from abc import ABC
from dataclasses import MISSING, dataclass, field, fields
from pathlib import Path


class Device(ABC):
    """One connection to a robot's hardware.

    Attributes:
        cmake: the CMake target its program links
        header: the C++ header its program includes, under the templates
        shared_headers: the further headers that one includes
        config: the dataclass its section of the robot config is read as. A key with a default is
            optional; its metadata bounds it: `min` and `max` inclusive, `above` exclusive
    """

    cmake: str
    header: Path
    shared_headers: tuple[Path, ...] = ()
    config: type

    def template_facts(self) -> dict:
        """What the templates ask of the device."""
        return {
            "cmake": self.cmake,
            "header": self.header.name,
            "config": {
                "name": self.config.__name__,
                "fields": [
                    {
                        "name": key.name,
                        "type": key.type,
                        "default": None if key.default is MISSING else repr(key.default),
                        **{bound: repr(value) for bound, value in key.metadata.items()},
                    }
                    for key in fields(self.config)
                ],
                "required": [key.name for key in fields(self.config) if key.default is MISSING],
            },
        }


PERCENT = {"min": 0.0, "max": 100.0}
WORKER = Path("backend/robif2b/worker.hpp")
GRIPPER_2F85 = Path("backend/robif2b/gripper_2f85.hpp")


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


@dataclass(frozen=True)
class SerialConfig:
    """How a device on a serial line is reached, and how long the loop goes without it.

    A device that answers a request has `timeout_ms` for the answer, one that streams has it for
    the next frame. The run stops after `stale_after_ms` without a completed transaction.
    """

    port: str
    baudrate: int
    slave_address: int
    timeout_ms: float = 1000.0
    stale_after_ms: float = field(default=100.0, metadata={"above": 0.0})


@dataclass(frozen=True)
class Robotiq2F85Config(SerialConfig):
    """Speed and force are the deployment's to state, not the model's: they depend on what the
    gripper may touch. 50 % keeps up with a motion without crushing."""

    gripper_speed_pct: float = field(default=50.0, metadata=PERCENT)
    gripper_force_pct: float = field(default=50.0, metadata=PERCENT)


@dataclass(frozen=True)
class RobotiqFT300sConfig(SerialConfig):
    """`poll_interval_ms` is the quiet time between reads. Failed reads may persist for
    `invalid_after_ms`, the time the driver needs to reconnect; 0 stops on the first one."""

    poll_interval_ms: float = field(default=10.0, metadata={"min": 0.0})
    invalid_after_ms: float = field(default=0.0, metadata={"min": 0.0})


@dataclass(frozen=True)
class KeloDriveConfig:
    """The network interface the EtherCAT bus is on and each drive's place on that bus, from 1.

    At the end of a run the wheels are commanded to stand still, and the bus is stopped once they
    do, or after `stop_timeout_ms`.
    """

    interface: str
    slave_index: list[int]
    stop_timeout_ms: float = field(default=1000.0, metadata={"min": 0.0})


class KinovaGen3(Device):
    """The Gen3 arm, with the 2F-85 driven over its connection when one is fitted."""

    cmake = "robif2b::kinova_gen3"
    header = Path("backend/robif2b/kinova_gen3.hpp")
    shared_headers = (GRIPPER_2F85,)
    config = KinovaConfig


class Robotiq2F85(Device):
    """The 2F-85 on its own serial line."""

    cmake = "robif2b::robotiq_gripper"
    header = Path("backend/robif2b/robotiq_2f85.hpp")
    shared_headers = (GRIPPER_2F85, WORKER)
    config = Robotiq2F85Config


class RobotiqFT300s(Device):
    """The FT 300-S force/torque sensor on its own serial line."""

    cmake = "robif2b::robotiq_ft_sensor"
    header = Path("backend/robif2b/robotiq_ft300s.hpp")
    shared_headers = (WORKER,)
    config = RobotiqFT300sConfig


class KeloDrive(Device):
    """All KELO drives of one mobile base, on one EtherCAT bus."""

    cmake = "robif2b::kelo robif2b::ethercat"
    header = Path("backend/robif2b/kelo_drive.hpp")
    shared_headers = (Path("backend/robif2b/wheel_odometry.hpp"),)
    config = KeloDriveConfig


KINOVA_GEN3 = KinovaGen3()

# by the kind a model binds
DEVICES = {
    "KinovaGen3": KINOVA_GEN3,
    "KinovaGen3-2F85": KINOVA_GEN3,
    "Robotiq2F85": Robotiq2F85(),
    "RobotiqFT300s": RobotiqFT300s(),
    "KeloDrive": KeloDrive(),
}
