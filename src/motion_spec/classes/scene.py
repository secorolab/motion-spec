# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The MJCF scene the model runs in: robots, objects, attachments and the control timestep.

Renamed `Mjcf*`: these records carry MJCF asset paths, prefixes and scalar fan-out, and the
name should say so.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from motion_spec.classes.base import INTERNAL
from motion_spec.classes.bindings import CameraBinding


@dataclass
class MjcfSceneAttachment:
    """An asset attached to a robot or object in the scene."""

    id: str
    path: str
    attach_to: str
    attach_kind: str = "Body"
    prefix: str = ""
    pos: list[float] | None = None
    quat: list[float] | None = None
    actuator: str = ""
    pos_x: float | None = None
    pos_y: float | None = None
    pos_z: float | None = None
    quat_x: float | None = None
    quat_y: float | None = None
    quat_z: float | None = None
    quat_w: float | None = None
    type: str = field(default="MjcfSceneAttachment")


@dataclass
class MjcfSceneRobot:
    """A robot placed in the scene, with its attachments."""

    id: str
    # The scene's agent node, which provenance names the robot by.
    agent: str
    path: str
    prefix: str = ""
    attach_kind: str = "World"
    attach_name: str = ""
    pos: list[float] | None = None
    quat: list[float] | None = None
    attachments: list[MjcfSceneAttachment] = field(default_factory=list)
    pos_x: float | None = None
    pos_y: float | None = None
    pos_z: float | None = None
    quat_x: float | None = None
    quat_y: float | None = None
    quat_z: float | None = None
    quat_w: float | None = None
    type: str = field(default="MjcfSceneRobot")


@dataclass
class MjcfSceneObject:
    """A scene object's placement and (procedural or asset) geometry."""

    id: str
    body: str
    path: str = ""
    attach_kind: str = "World"
    attach_name: str = ""
    pos: list[float] | None = None
    quat: list[float] | None = None
    # Placed by a drawn position instead of pos/quat: the draw's id, the rotation the pose states
    # with it, and where the frame it is drawn against sits.
    draw: str | None = None
    draw_rotation: list[float] | None = None
    draw_base_pos: list[float] | None = None
    draw_base_quat: list[float] | None = None
    fixed: bool = False
    shape: str | None = None
    size: list[float] | None = None
    color: list[float] | None = None
    mass: float | None = None
    # [slide, torsion, roll]: dimensionless, then two lengths in metres.
    friction: list[float] | None = None
    # A procedural object's contact dimensionality and geom bitmasks and group, as mj_kdl names
    # them. The defaults are what a procedural object always had; an object built from a scene
    # body takes them from its collision shape's friction and roles.
    condim: str = "Rolling"
    contype: int = 1
    conaffinity: int = 1
    group: int = 0
    # Folded scalar expansions (pos/quat always; geometry only for non-path objects).
    pos_x: float | None = None
    pos_y: float | None = None
    pos_z: float | None = None
    quat_x: float | None = None
    quat_y: float | None = None
    quat_z: float | None = None
    quat_w: float | None = None
    has_path: bool = False
    size_x: float | None = None
    size_y: float | None = None
    size_z: float | None = None
    color_r: float | None = None
    color_g: float | None = None
    color_b: float | None = None
    color_a: float | None = None
    friction_slide: float | None = None
    friction_torsion: float | None = None
    friction_roll: float | None = None
    # Every body of this asset the model maps beyond the one the object is spawned as, by body
    # uri, named the way the composed scene names it: the object's own name and the mapped
    # body's, since only the asset's root body is renamed to the object.
    secondary_bodies: dict[str, str] = field(default_factory=dict, metadata=INTERNAL)
    # The scene body this object is spawned as, so a world tree rooted on it finds its provider.
    body_iri: str = field(default="", metadata=INTERNAL)
    # The drawn position quantity, so sampling knows the scene places its object by it.
    draw_uri: str = field(default="", metadata=INTERNAL)
    # For an object built from a scene body: the collision shape its geom is made from, so
    # `read_shapes` does not add that shape a second time.
    geom_shape: str = field(default="", metadata=INTERNAL)
    type: str = field(default="MjcfSceneObject")


@dataclass
class MjcfSceneFrame:
    """A frame the scene declares, marked on the body that carries it.

    The runtime draws and addresses these as sites, so what the model states about where
    things are is visible in the scene rather than only inside the placement arithmetic.
    """

    body: str
    name: str
    # The scene node this marks, kept so a pose stated of this frame resolves to the site name
    # minted here rather than minting a second one that could drift from it.
    uri: str = field(default="", metadata=INTERNAL)
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    quat_w: float = 1.0
    # A frame the run draws the position of is placed from the built tree, not from numbers.
    segment: str | None = None
    body_segment: str | None = None
    tree: str | None = None
    type: str = field(default="MjcfSceneFrame")


@dataclass
class MjcfSceneCamera:
    """A camera on a static scene frame, built into the composed scene on that frame's body."""

    name: str
    body: str
    fovy_deg: float
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    quat_w: float = 1.0
    type: str = field(default="MjcfSceneCamera")


@dataclass
class MjcfSceneShape:
    """One scene-authored shape, built as a fixed, massless mj_kdl SceneObject.

    It is welded to its mapped scene object's body, or to the world for a shape on a static
    body no object maps. Its role in the scene sets its contact bitmasks and geom group.
    """

    name: str
    # The mj_kdl::Shape enumerator: BOX, SPHERE, CYLINDER, ELLIPSOID or MESH.
    shape: str
    attach_kind: str
    attach_name: str
    pos: list[float]
    # [x, y, z, w]
    quat: list[float]
    # SceneObject::size: half extents, radii or a mesh's scale, padded to three.
    size: list[float]
    # SceneObject::contype, conaffinity and group, from the shape's role.
    contype: int
    conaffinity: int
    group: int
    # None leaves MuJoCo's default colour: the scene stated none.
    rgba: list[float] | None = None
    # MESH only: the STL file. None, not "", on every other shape: a template's `<if()>` holds
    # an empty string true.
    path: str | None = None


@dataclass
class MjcfSceneSpec:
    """The scene: robots, objects, cameras and the control timestep."""

    robots: list[MjcfSceneRobot] = field(default_factory=list)
    objects: list[MjcfSceneObject] = field(default_factory=list)
    shapes: list[MjcfSceneShape] = field(default_factory=list)
    # Cameras are rendered against the composed scene, not read by a solver, so they belong here
    # and not on the agent that hosts them.
    cameras: list[CameraBinding] = field(default_factory=list)
    # Every frame the kgraph declares, as a site on its body.
    frames: list[MjcfSceneFrame] = field(default_factory=list)
    # Cameras whose frame is a static scene frame; robot-asset cameras ride their MJCF instead.
    static_cameras: list[MjcfSceneCamera] = field(default_factory=list)
    # Physics/control timestep from ENVIRONMENT.timestep; defaults to the backend
    # interval when the model omits it.
    timestep_s: float = 0.002
    type: str = field(default="MjcfSceneSpec")
