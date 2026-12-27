# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What only a device's vendor knows of it. What a device is in the model -- the arm, a tool or
a sensor -- is what it realizes there; how it is connected is its backend's to know."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from motion_spec.rdf_parser.quantities import JOINT_QUANTITY_TYPES


class DeviceKind(StrEnum):
    """The grammar's `DeviceKind` rule (motion-spec-dsl `model.tx`)."""

    KINOVA_GEN3 = "KinovaGen3"
    KINOVA_GEN3_2F85 = "KinovaGen3-2F85"
    ROBOTIQ_2F85 = "Robotiq2F85"
    ROBOTIQ_FT300S = "RobotiqFT300s"
    KELO_DRIVE = "KeloDrive"


@dataclass(frozen=True)
class Device:
    """`robot_model` is the model a chain the kind realizes is driven as, `joint_state` the
    joint quantities the kind reports when it is that model, `gripper` whether it reports and
    drives a gripper's joint, and `mobile_base` whether it drives a mobile base."""

    robot_model: DeviceKind
    joint_state: frozenset[str] = frozenset()
    gripper: bool = False
    mobile_base: bool = False


DEVICES = {
    DeviceKind.KINOVA_GEN3: Device(
        DeviceKind.KINOVA_GEN3, frozenset(JOINT_QUANTITY_TYPES.values())
    ),
    # the 2F85 on the arm's tool connector, driven through the arm
    DeviceKind.KINOVA_GEN3_2F85: Device(DeviceKind.KINOVA_GEN3, gripper=True),
    DeviceKind.ROBOTIQ_2F85: Device(DeviceKind.ROBOTIQ_2F85, gripper=True),
    DeviceKind.ROBOTIQ_FT300S: Device(DeviceKind.ROBOTIQ_FT300S),
    DeviceKind.KELO_DRIVE: Device(DeviceKind.KELO_DRIVE, mobile_base=True),
}
