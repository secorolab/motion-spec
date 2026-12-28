# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What the devices of a real robot promise, checked on the shipped headers against fake drivers:
whole readings in publication order, a thread that ends before its connection does, a run that
stops on a device gone quiet, and an arm that is always stopped once its start was tried."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

from motion_spec.backends.device import known_devices
from motion_spec.generation.codegen import TEMPLATES, render_template
from motion_spec.setup import find_stst

TESTS = Path(__file__).resolve().parent
PLUGINS = TESTS.parent / "src" / "motion_spec" / "plugins"
ROBIF2B = TESTS.parents[2] / "install" / "robif2b" / "include"
KDL = TESTS.parents[2] / "install" / "orocos_kdl"
COMPILER = shutil.which("g++") or shutil.which("c++")
STST = find_stst()

pytestmark = pytest.mark.skipif(COMPILER is None, reason="no C++ compiler")


def run_fixture(fixture: str, build: Path, times: int = 1, flags: tuple[str, ...] = ()) -> None:
    binary = build / "fixture"
    subprocess.run(
        [
            COMPILER,
            "-std=c++20",
            "-O2",
            "-Wall",
            "-Wextra",
            "-pthread",
            f"-I{build}",
            f"-I{TEMPLATES / 'backend' / 'robif2b'}",
            *(f"-I{folder}" for folder in PLUGINS.iterdir()),
            f"-I{ROBIF2B}",
            str(TESTS / fixture),
            *flags,
            "-o",
            str(binary),
        ],
        check=True,
    )
    for _ in range(times):
        done = subprocess.run([str(binary)], capture_output=True, text=True, check=False)
        assert done.returncode == 0, done.stdout + done.stderr


def test_a_reader_never_sees_a_torn_measurement(tmp_path: Path) -> None:
    """A delayed reader still sees one complete publication, never a reused slot."""
    run_fixture("sampled_fixture.cpp", tmp_path, times=10)


@pytest.mark.skipif(not KDL.is_dir(), reason="orocos_kdl is not built in this workspace")
def test_wheel_odometry_follows_the_driven_circle(tmp_path: Path) -> None:
    """The base's root is placed, not the platform the wheels state the velocity of, and a late
    tick loses no distance."""
    run_fixture(
        "wheel_odometry_fixture.cpp",
        tmp_path,
        flags=(
            f"-I{KDL / 'include'}",
            "-I/usr/include/eigen3",
            f"-L{KDL / 'lib'}",
            f"-Wl,-rpath,{KDL / 'lib'}",
            "-lorocos-kdl",
        ),
    )


@pytest.mark.parametrize(
    ("fixture", "kinds"),
    [
        ("kinova_gen3_fixture.cpp", ["KinovaGen3-2F85"]),
        ("serial_devices_fixture.cpp", ["Robotiq2F85", "RobotiqFT300s"]),
        ("kelo_drive_fixture.cpp", ["KeloDrive"]),
    ],
    ids=["kinova", "serial", "kelo"],
)
@pytest.mark.skipif(STST is None, reason="no stst; run `motion-spec setup`")
@pytest.mark.skipif(not ROBIF2B.is_dir(), reason="robif2b is not built in this workspace")
def test_a_device_keeps_its_promises_when_its_driver_fails(
    tmp_path: Path, fixture: str, kinds: list[str]
) -> None:
    facts = {kind: known_devices()[kind].template_facts() for kind in kinds}
    payload = tmp_path / "ir.json"
    payload.write_text(
        json.dumps(
            {
                "configuration": {},
                "composition": {},
                "resources": {
                    "by_kind": {},
                    "device_kinds": facts,
                    "devices": list(facts.values()),
                },
            }
        )
    )
    render_template(
        STST,
        "backend/robif2b/main",
        "robot_config_header",
        payload,
        tmp_path / "robot_config.hpp",
    )
    run_fixture(fixture, tmp_path)
