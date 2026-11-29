# SPDX-License-Identifier: MPL-2.0
"""Load a .robmot and view its scene in a simulator, without generating or building anything.

The model states what composing the scene needs -- the timestep, the gravity field, the robot
config -- and the simulator composes it as the generated program would, so what this shows is
what a run of the model composes: robots, attachments, objects and placement, every driven chain
at the home its declared robot config states, which is what makes it useful for checking a mount.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

from motion_spec.generation.pipeline import load_model
from motion_spec.rdf_parser import agents, deployment


def view(model_path: Path, headless: bool, backend) -> None:
    """Compose MODEL_PATH's scene in BACKEND, describe it, and open its viewer unless HEADLESS."""
    with tempfile.TemporaryDirectory(prefix="motion-spec-view-") as scratch:
        model = load_model(model_path, Path(scratch)).model
    robot_config = deployment.platform_config(deployment.read_platform(model))
    poses = []
    for assembly in agents.agent_assemblies(model):
        section = robot_config
        for key in assembly.config_key.split("."):
            section = section.get(key, {}) if isinstance(section, dict) else {}
        home = section.get("home") if isinstance(section, dict) else None
        if home and assembly.tip_body is not None:
            poses.append((assembly.root_body, assembly.tip_body, [float(v) for v in home]))
    backend.view(model, poses, model_path.name, headless)
