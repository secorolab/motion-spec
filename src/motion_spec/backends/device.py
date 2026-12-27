# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The devices a program on the real robot drives: the driver each links, the C++ header that
holds its behaviour and the keys its section of the robot config states."""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass, fields
from pathlib import Path


class Device(ABC):
    """One connection to a robot's hardware.

    Attributes:
        cmake: the CMake target its program links
        header: the C++ header its program includes, under the templates
        config: the dataclass its section of the robot config is read as
    """

    cmake: str
    header: Path
    config: type

    def template_facts(self) -> dict:
        """What the templates ask of the device."""
        return {
            "cmake": self.cmake,
            "config": [{"name": field.name, "type": field.type} for field in fields(self.config)],
        }


@dataclass(frozen=True)
class KinovaConfig:
    """How a Kinova arm is reached."""

    ip: str
    user: str
    password: str
    port: int
    port_real_time: int
    session_timeout_ms: int
    connection_timeout_ms: int


class KinovaGen3(Device):
    """The Gen3 arm, with the 2F-85 driven over its connection when one is fitted."""

    cmake = "robif2b::kinova_gen3"
    header = Path("backend/robif2b/kinova_gen3.hpp")
    config = KinovaConfig


# by the kind a model binds; the other kinds still state themselves in the templates
DEVICES = {"KinovaGen3": KinovaGen3(), "KinovaGen3-2F85": KinovaGen3()}
