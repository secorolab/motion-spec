# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The world a generated program runs in, a simulator or the real one: what the model selects it
by, the templates its program is rendered through and the scene they build."""

from __future__ import annotations

from abc import ABC
from pathlib import Path


class World(ABC):
    """What a generated program runs in.

    Attributes:
        name: what it is selected by: a simulation platform's authored name (case aside), and a
            health or setup target
        simulated: it knows every body's and joint's state, places the scene's bodies, applies
            perturbations and renders the cameras
        template: the root group its program is rendered through, under the templates and
            without `.stg`
    """

    name: str
    simulated: bool
    template: Path

    def compose(self, model, scene, trees=(), bodies=(), joints=()):
        """SCENE as the templates build it, able to find the BODIES and JOINTS the program looks
        up; the common scene as is unless the world has a format of its own."""
        return scene


class HardwareWorld(World):
    """The real world, reached through the devices robif2b drives."""

    name = "robif2b"
    simulated = False
    template = Path("backend/robif2b/main")
