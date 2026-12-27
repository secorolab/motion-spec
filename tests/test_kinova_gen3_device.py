# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What the Kinova device promises when a driver call fails: an arm whose start was tried is
always stopped, one that never connected is never touched, and each failure is reported."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

from motion_spec.backends.device import DEVICES
from motion_spec.generation.codegen import TEMPLATES, render_template
from motion_spec.setup import find_stst

TESTS = Path(__file__).resolve().parent
ROBIF2B = TESTS.parents[2] / "install" / "robif2b" / "include"
COMPILER = shutil.which("g++") or shutil.which("c++")
STST = find_stst()

KIND = "KinovaGen3-2F85"
PAYLOAD = {
    "configuration": {},
    "composition": {},
    "resources": {"by_kind": {}, "device_kinds": {KIND: DEVICES[KIND].template_facts()}},
}


@pytest.mark.skipif(STST is None, reason="no stst; run `motion-spec setup`")
@pytest.mark.skipif(COMPILER is None, reason="no C++ compiler")
@pytest.mark.skipif(not ROBIF2B.is_dir(), reason="robif2b is not built in this workspace")
def test_a_failed_driver_call_never_leaves_the_arm_running(tmp_path: Path) -> None:
    payload = tmp_path / "ir.json"
    payload.write_text(json.dumps(PAYLOAD))
    render_template(
        STST,
        "backend/robif2b/main",
        "robot_config_header",
        payload,
        tmp_path / "robot_config.hpp",
    )
    binary = tmp_path / "kinova_gen3"
    subprocess.run(
        [
            COMPILER,
            "-std=c++20",
            "-Wall",
            "-Wextra",
            f"-I{tmp_path}",
            f"-I{(TEMPLATES / DEVICES[KIND].header).parent}",
            f"-I{ROBIF2B}",
            str(TESTS / "kinova_gen3_fixture.cpp"),
            "-o",
            str(binary),
        ],
        check=True,
    )
    done = subprocess.run([str(binary)], capture_output=True, text=True, check=False)
    assert done.returncode == 0, done.stdout + done.stderr
