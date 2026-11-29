# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The runtimes a generated program drives. The shared readers ask whether a backend simulates
the world and which devices it drives, never its name; what a measurement comes from is the bound
device's fact, or the simulator's."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from motion_spec.backends.mj_kdl import (
    mj_kdl_build_checks,
    mj_kdl_toolchain,
    mj_kdl_view,
    mjcf_scene,
)
from motion_spec.generation.codegen import CONFIG_CHECK


@dataclass(frozen=True)
class Backend:
    """A runtime the generated program drives.

    Parameters:
        target: what it is selected by: a simulation platform's authored name (case aside), and
            a health or setup target
        simulated: it owns the world -- knows every body's and joint's state, places the scene's
            bodies, applies perturbations and renders the cameras
        devices: the device kinds it has drivers for; None for a simulator, which drives none
        tree_entity_is_root: a tree mapping's entity is what its model names the tree's root
            body, so the root is known by it
        extra_renders: the further (template, file) pairs its program is generated with
        runtime_package: the package its runtime is, recorded as a run's agent
        compose: lowers the common scene to what its templates build, or None to hand them the
            common scene as is
        build_packages: the CMake packages its program builds against
        optional_build_packages: those of them a build may go without
        build_checks: further build checks, `(checks, env, on_progress)`, or None
        runtime_targets: the `(package, CMake target, enable flag)` its program loads; a flag
            names the option that builds a target, or is None
        view: composes a scene and opens its viewer, `(model, poses, title, headless)`, or None
        toolchain: the platform version its runtime package's CMake config directory names, or
            None
        package_details: per package it needs, what health reports it is for
    """

    name: str
    target: str
    simulated: bool
    devices: frozenset | None
    tree_entity_is_root: bool
    extra_renders: tuple
    runtime_package: str
    compose: Callable | None
    build_packages: tuple
    optional_build_packages: frozenset
    build_checks: Callable | None
    runtime_targets: tuple
    view: Callable | None
    toolchain: Callable | None
    package_details: dict


BACKENDS = {
    "mj_kdl": Backend(
        name="mj_kdl",
        target="mujoco",
        simulated=True,
        devices=None,
        tree_entity_is_root=True,
        extra_renders=(),
        runtime_package="mj_kdl_wrapper",
        compose=mjcf_scene,
        build_packages=(),
        optional_build_packages=frozenset(),
        build_checks=mj_kdl_build_checks,
        runtime_targets=(("mj_kdl_wrapper", "mj_kdl_wrapper::mj_kdl_wrapper", None),),
        view=mj_kdl_view,
        toolchain=mj_kdl_toolchain,
        package_details={
            "OpenGL": {
                "why": "mj_kdl_wrapper renders the scene through it, on screen and off",
                "source": "https://www.khronos.org/opengl",
            },
            "EGL": {
                "why": "the headless context mj_kdl_wrapper's video recorder renders into",
                "source": "https://www.khronos.org/egl",
            },
            "ffmpeg": {
                "why": "encodes the recorder's frames and the ROS camera recordings into MP4",
                "source": "https://ffmpeg.org",
            },
            "mj_kdl_wrapper": {
                "why": "the MuJoCo simulation the generated controller drives, and its camera "
                "publisher"
            },
        },
    ),
    "robif2b": Backend(
        name="robif2b",
        target="robif2b",
        simulated=False,
        devices=frozenset({"KinovaGen3", "KinovaGen3-2F85", "Robotiq2F85", "RobotiqFT300s"}),
        tree_entity_is_root=False,
        extra_renders=(("config_check", CONFIG_CHECK),),
        runtime_package="robif2b",
        compose=None,
        build_packages=("robif2b", "urdfdom_headers", "urdfdom", "serial", "robotiq_driver_noros"),
        optional_build_packages=frozenset({"serial", "robotiq_driver_noros"}),
        build_checks=None,
        runtime_targets=(
            ("robif2b", "robif2b::kinova_gen3", "ENABLE_KORTEX"),
            ("robif2b", "robif2b::robotiq_gripper", "ENABLE_ROBOTIQ_GRIPPER"),
            ("robif2b", "robif2b::robotiq_ft_sensor", "ENABLE_ROBOTIQ_FT"),
        ),
        view=None,
        toolchain=None,
        package_details={
            "robif2b": {
                "why": "the real-robot hardware drivers the robif2b backend generates against"
            },
            "urdfdom": {
                "why": "parses the robot's URDF for the real-platform chain",
                "source": "https://github.com/ros/urdfdom",
            },
            "urdfdom_headers": {
                "why": "parses the robot's URDF for the real-platform chain",
                "source": "https://github.com/ros/urdfdom_headers",
            },
            "serial": {"why": "the serial line the Robotiq devices are driven over"},
            "robotiq_driver_noros": {
                "why": "drives the Robotiq gripper and force-torque sensor on a real platform"
            },
        },
    ),
}
BACKEND_BY_TARGET = {backend.target: backend for backend in BACKENDS.values()}
