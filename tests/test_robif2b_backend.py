# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What the robif2b templates promise about hardware they cannot be run against here: the
gripper command scaling, and one writer per sensor reading."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest
from rdf_utils.constraints import ConstraintViolation
from support import EXAMPLES

from motion_spec.classes.bindings import DeviceBinding
from motion_spec.classes.dynamics import JointQuantity
from motion_spec.generation.pipeline import generate_model, load_model
from motion_spec.rdf_parser.ir import generate_ir
from motion_spec.rdf_parser.runtime import split_gripper_outputs
from motion_spec.setup import find_stst

TEMPLATES = Path(__file__).resolve().parents[1] / "src" / "motion_spec" / "templates"


def test_a_commanded_joint_position_reaches_each_route_as_that_devices_units(tmp_path) -> None:
    """Compile the shipped helper and check both ends of the stroke.

    An inverted or off-by-one mapping here closes a real gripper on whatever is between its
    fingers, so the endpoints, the middle and the clamp are checked against the real code
    rather than a reimplementation of it.
    """
    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.skip("no C++ compiler")
    source = tmp_path / "gripper.cpp"
    source.write_text(
        '#include "gripper_2f85.hpp"\n#include <cassert>\n#include <cmath>\n#include <cstdint>\n'
        "using namespace motion_spec::devices::gripper_2f85;\n"
        # The driver joint opens over 0.8 rad; another value re-scales every gripper command.
        "static_assert(kTravel == 0.8);\n"
        "int main() {\n"
        "    assert(closed_fraction(0.0) == 0.0);\n"
        "    assert(closed_fraction(kTravel) == 1.0);\n"
        "    assert(std::fabs(closed_fraction(0.5 * kTravel) - 0.5) < 1e-12);\n"
        "    assert(closed_fraction(2.0 * kTravel) == 1.0);\n"
        "    assert(closed_fraction(-1.0) == 0.0);\n"
        # the interconnect route sends a percentage of travel, the serial route a byte
        "    assert(static_cast<float>(100.0 * closed_fraction(kTravel)) == 100.0f);\n"
        "    assert(static_cast<uint8_t>(std::lround(255.0 * closed_fraction(kTravel))) == 255);\n"
        "    assert(static_cast<uint8_t>(std::lround(255.0 * closed_fraction(0.5 * kTravel))) == 128);\n"
        "    return 0;\n"
        "}\n"
    )
    binary = tmp_path / "gripper"
    include = f"-I{TEMPLATES / 'backend' / 'robif2b'}"
    subprocess.run(
        [compiler, "-std=c++20", "-O0", include, str(source), "-o", str(binary)], check=True
    )
    subprocess.run([str(binary)], check=True)


@pytest.mark.parametrize(
    ("kind", "realizes"), [("KinovaGen3-2F85", "arm"), ("Robotiq2F85", "tool")]
)
def test_a_gripper_joint_is_reported_by_the_device_that_holds_the_gripper(
    kind: str, realizes: str
) -> None:
    """The 2F-85 on the arm's connection comes with the arm, so no second device is bound."""
    reading = JointQuantity("gripper_pos", "left_driver_joint", "JointPosition", "app:driver")
    device = DeviceBinding(kind=kind, config_key="agents.arm1", realizes=realizes)
    solver = SimpleNamespace(
        id="arm_solver", chain=SimpleNamespace(joints=[]), devices=[device], output=[reading]
    )
    split_gripper_outputs(solver)
    assert device.joint_outputs == [reading]
    assert solver.output == []


def test_a_gripper_joint_no_device_holds_is_rejected() -> None:
    solver = SimpleNamespace(
        id="arm_solver",
        chain=SimpleNamespace(joints=[]),
        devices=[DeviceBinding(kind="KinovaGen3", config_key="agents.arm1", realizes="arm")],
        output=[JointQuantity("gripper_pos", "left_driver_joint", "JointPosition", "app:driver")],
    )
    with pytest.raises(ConstraintViolation, match="no gripper device is bound"):
        split_gripper_outputs(solver)


@pytest.mark.parametrize(
    ("bindings", "refused"),
    [
        ("{ <agents.eddie> realized by KeloDrive }", None),
        ("", "'eddie' is realized by no device"),
        ("{ <agents.eddie> realized by KinovaGen3 }", "'eddie' is realized by KinovaGen3"),
        (
            "{ <agents.eddie> realized by KeloDriv }",
            "'eddie' is realized by 'KeloDriv', which is no known device. Known: KeloDrive, ",
        ),
    ],
    ids=["bound", "unbound", "an arm's device", "unknown"],
)
def test_a_mobile_base_on_hardware_runs_on_the_device_the_model_binds(
    bindings: str, refused: str | None, tmp_path: Path
) -> None:
    """No base is assumed to be a KELO: one the model binds no mobile-base device on is refused."""
    name = "mobile_base_driving"
    source = tmp_path / name
    shutil.copytree(EXAMPLES[name], source)
    robmot = source / f"{name}.robmot"
    simulated = "simulation { name: MuJoCo }"
    assert simulated in robmot.read_text()
    robmot.write_text(robmot.read_text().replace(simulated, f"real-world {bindings}"))
    # without the simulation clock it configures
    (source / "robot.toml").write_text(
        '[agents.eddie]\ninterface = "eth0"\nslave_index = [1, 2, 3, 4]\n'
    )
    loaded = load_model(robmot)
    if refused:
        with pytest.raises(ConstraintViolation, match=refused):
            generate_ir(loaded.model, loaded.fsm)
        return
    resources = generate_ir(loaded.model, loaded.fsm)[0]["resources"]
    device = resources["by_kind"]["mobile_base"]["device"]
    assert (device.kind, device.config_key) == ("KeloDrive", "agents.eddie")
    assert list(resources["device_kinds"]) == ["KeloDrive"]
    # its own wheels place it: the root on the ground, the platform they carry above that
    (root,) = resources["world_ports"]["free_roots"]
    assert root.name == "eddie_base_footprint"
    platform = resources["by_kind"]["mobile_base"]["platform_in_root"]
    assert platform["position"] == pytest.approx([0.0, 0.0, 0.2164224])


def test_an_unknown_simulator_is_refused_with_the_known_ones(tmp_path: Path) -> None:
    name = "mobile_base_driving"
    source = tmp_path / name
    shutil.copytree(EXAMPLES[name], source)
    robmot = source / f"{name}.robmot"
    robmot.write_text(robmot.read_text().replace("name: MuJoCo", "name: Gazebo"))
    loaded = load_model(robmot)
    with pytest.raises(ConstraintViolation, match="'Gazebo' is no known simulator. Known: mujoco"):
        generate_ir(loaded.model, loaded.fsm)


@pytest.mark.skipif(find_stst() is None, reason="no stst; run `motion-spec setup`")
@pytest.mark.parametrize(
    ("name", "ft_required_by_motion"),
    [("real_gripper_cycle_ft_monitoring", [0, 1]), ("real_arm_pose_hold", None)],
)
def test_a_sensor_reading_has_one_writer_and_only_its_readers_need_it(
    name: str, ft_required_by_motion: list[int] | None, tmp_path: Path
) -> None:
    """A second writer of a sensor reading neither fails to compile nor fails a run: it silently
    replaces the reading -- one such copy left the external wrench at zero for whole runs. And
    only motions whose computation reads the FT wrench depend on FT health."""
    generated = generate_model(EXAMPLES[name] / f"{name}.robmot", tmp_path)
    ir = json.loads((generated / "model" / "ir.json").read_text())
    readings = {
        output["id"]
        for solver in ir["resources"]["by_kind"]["serial_chain"]
        for output in solver["output"]
        if output["type"] == "Wrench" and output["sensor_name"]
    }
    assert readings, "the real-world models carry an FT sensor; this checks nothing without one"
    for motion in ir["coordination"]["motions"]:
        header = generated / "code" / "headers" / f"{motion['id']}.hpp"
        text = header.read_text()
        for reading in readings:
            assert f"shared.{reading} =" not in text, f"{header.name} writes '{reading}'"
    (ft,) = [
        device
        for solver in ir["resources"]["by_kind"]["serial_chain"]
        if solver["runtime"]["owner"]
        for device in solver["devices"]
        if device["kind"] == "RobotiqFT300s"
    ]
    assert ft["required_by_motion"] == ft_required_by_motion
