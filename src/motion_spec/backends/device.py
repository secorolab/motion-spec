# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What a device a program on the real robot drives states: what it measures and accepts, the
driver it links, the C++ class that holds its behaviour and the keys its section of the robot
config states. What a device is in the model -- the arm, a tool or a sensor -- is what it realizes
there.

Any installed package adds a device by naming its class in the entry-point group
`motion_spec.devices`; the ones in `motion_spec.plugins` are named there too."""

from __future__ import annotations

from abc import ABC
from dataclasses import MISSING, fields
from functools import cache
from importlib.metadata import entry_points
from inspect import formatannotation
from pathlib import Path

from rdflib import URIRef


class Device(ABC):
    """One connection to a robot's hardware.

    Attributes:
        cpp_class: its C++ class. Built with the control period in seconds, it has `name`,
            `config`, `configure`, `activate`, `exchange`, `deactivate` and `cleanup`
        header: the C++ header that defines the class
        shared_headers: the further headers that one includes
        cmake_package: the CMake package its driver is in
        cmake: the CMake target its program links
        config: the dataclass its section of the robot config is read as. A key with a default is
            optional; its metadata bounds it: `min` and `max` inclusive, `above` exclusive
        state: the joint coordinates an arm measures
        command: the joint coordinates an arm accepts
        gripper: whether it reports and drives a gripper's joint
        wrench: whether it reports a wrench
        mobile_base: whether it drives a mobile base. Its class takes the number of drives
    """

    cpp_class: str
    header: Path
    shared_headers: tuple[Path, ...] = ()
    cmake_package: str
    cmake: str
    config: type
    state: frozenset[URIRef] = frozenset()
    command: frozenset[URIRef] = frozenset()
    gripper: bool = False
    wrench: bool = False
    mobile_base: bool = False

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
                        # text only where the class's module postpones its annotations
                        "type": key.type
                        if isinstance(key.type, str)
                        else formatannotation(key.type),
                        "default": None if key.default is MISSING else repr(key.default),
                        **{bound: repr(value) for bound, value in key.metadata.items()},
                    }
                    for key in fields(self.config)
                ],
                "required": [key.name for key in fields(self.config) if key.default is MISSING],
            },
        }


REQUIRED = ("cpp_class", "header", "cmake_package", "cmake", "config")


@cache
def known_devices() -> dict[str, Device]:
    """Every installed device, by the kind a model names in `realized by`.

    Loaded on the first call, not on import: a package that defines a device imports this module.

    Raises:
        RuntimeError: a device fails to load, is no complete `Device`, names a header that is no
            file, or has the name of another.
    """
    devices = {}
    for entry in entry_points(group="motion_spec.devices"):
        origin = f"device '{entry.name}' ({entry.value})"
        if entry.name in devices:
            other = type(devices[entry.name])
            raise RuntimeError(
                f"{origin} has the name of another installed device, "
                f"{other.__module__}:{other.__name__}"
            )
        try:
            kind = entry.load()
        except Exception as problem:
            raise RuntimeError(f"{origin} failed to load: {problem}") from problem
        if not (isinstance(kind, type) and issubclass(kind, Device)):
            raise RuntimeError(f"{origin} is no subclass of {Device.__module__}.Device")
        if missing := [name for name in REQUIRED if not hasattr(kind, name)]:
            raise RuntimeError(f"{origin} does not state {', '.join(missing)}")
        if absent := [
            str(header) for header in (kind.header, *kind.shared_headers) if not header.is_file()
        ]:
            raise RuntimeError(f"{origin} names headers that are no files: {', '.join(absent)}")
        devices[entry.name] = kind()
    return devices
