# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The scene as the model states it: the control timestep, the gravity field, the cameras and the
objects, each by the IRIs of what it is. A backend composes its own scene from these.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from motion_spec.classes.bindings import CameraBinding


class MissingAssets(RuntimeError):
    """The model files a scene names that are not on this machine.

    Carries them, so a caller can report them its own way; the message is what the CLI prints
    after the model's path, and needs no stack beside it.
    """

    def __init__(self, paths: list[str]) -> None:
        self.paths = paths
        super().__init__(
            "the scene names model files that are not there:\n"
            + "\n".join(f"  {path}" for path in paths)
        )


@dataclass
class SceneObject:
    """A scene object: the body it spawns, the model that body maps to, and where it stands.

    `pos`/`quat` are its placement against the scene's anchor; a drawn object has none and is
    placed at run time by `draw_uri`'s sample instead.
    """

    id: str
    body_iri: str
    asset_iri: str
    fixed: bool
    attach_kind: str
    attach_name: str
    parent_iri: str | None = None
    pos: list[float] | None = None
    quat: list[float] | None = None
    draw: str | None = None
    draw_uri: str = ""
    draw_rotation: list[float] | None = None
    draw_base_pos: list[float] | None = None
    draw_base_quat: list[float] | None = None
    secondary_entities: dict[str, str] = field(default_factory=dict)


@dataclass
class Scene:
    """The scene: the control timestep, the field in the anchor's axes, the cameras and the
    objects."""

    timestep_s: float
    # the model's field in the anchor's axes, which the simulator's world shares
    gravity: list[float]
    cameras: list[CameraBinding] = field(default_factory=list)
    objects: list[SceneObject] = field(default_factory=list)
    type: str = field(default="Scene")
