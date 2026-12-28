# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What a serial-chain solver runs on: the chain, the hardware bound to it, the runtime slot
it occupies, and what the scene mounts on it -- split out of the flat solver record so each
fact is named once, by the concept that owns it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from rdflib import URIRef


@dataclass
class Joint:
    """A joint: the name the runtime knows it by, and which joint it is -- two grippers declare
    the same local names."""

    name: str
    iri: str

@dataclass
class ChainBinding:
    """The chain a solver runs on, as the scene declares it."""

    root: str
    end: str
    tip: str
    # identifier-safe: ST4 cannot sanitize
    tree: str
    namespace: str
    name: str
    joints: list[Joint]
    frames: dict = field(default_factory=dict)
    bodies: dict = field(default_factory=dict)
    tip_segment: int = 0
    joint_segments: list[str] = field(default_factory=list)
    world_root: str = ""
    world_tip: str = ""
    tree_root: str = ""
    world_segments: dict = field(default_factory=dict)
    root_uri: str = ""

    def placement(self, uri: str) -> dict | None:
        """Where the chain carries a frame or body: its segment `index`, and the `offset` a frame
        hanging off that segment sits at; None when the chain reaches neither."""
        if uri in self.frames:
            return self.frames[uri]
        if uri in self.bodies:
            return {"index": self.bodies[uri], "offset": None}
        return None


@dataclass
class HardwareBinding:
    """The hardware asset a solver's chain is built from."""

    urdf: str
    model: str
    tool_body: str
    tcp_frame: str


@dataclass
class WorldPort:
    """One port of the world model's table: a physical variable, its provider mapping, its slot.

    `kind` is the variable; `segment` the world-model segment it moves or places, empty for a
    body-only port; `mapping` the name the backend resolves its provider by; `name` what a free
    body's pose is called in the program.
    """

    kind: str
    segment: str
    mapping: str
    slot: int
    owner_id: str = ""
    iri: str = field(default="")
    name: str = ""
    type: str = field(default="WorldPort")


@dataclass
class RuntimeBinding:
    """Which runtime this solver's chain is driven by, and the deployment slot it fills."""

    id: str
    owner: bool
    prefix: str
    owned_trees: list
    config_key: str
    owner_id: str = ""
    command_mode: str | None = "torque"


@dataclass
class SensorBinding:
    """A sensor mounted on this chain, as the runtime names it."""

    id: str
    type: str
    frame: str
    local_frame: str
    config_key: str = ""
    # each observed quantity, with the model entity measuring it when the scene maps one
    observes: dict[str, str | None] = field(default_factory=dict)
    uri: str = ""


@dataclass
class CameraBinding:
    """A camera declared in the scene: what it is called, what it renders, how often.

    Separate from `SensorBinding` because nothing a camera carries is a field a mounted sensor
    carries -- a resolution is not a tare length, and no solver reads a camera.
    """

    id: str
    width: int
    height: int
    rate_hz: float
    uri: str
    frame_uri: str = ""
    fovy_deg: float = 45.0
    # None without a channel; never guessed from the name
    topic: str | None = None
    message: str | None = None


@dataclass
class DeviceBinding:
    """Hardware bound on a chain or a mobile base: what it is, where it is configured, what it
    drives.

    `realizes` is what the model has it realize: "arm" for the chain's own agent, "tool" for
    another agent mounted on the chain, "base" for a mobile base, or a sensor's metamodel class
    IRI. `cpp_class`, `gripper` and `wrench` are its `Device`'s, which the templates declare it by.
    """

    kind: str
    config_key: str
    realizes: str
    cpp_class: str = ""
    gripper: bool = False
    wrench: bool = False
    drives: str = ""
    required_by_motion: list[int] = field(default_factory=list)
    health_index: int | None = None
    joint_outputs: list = field(default_factory=list)


@dataclass(frozen=True)
class JointSpaceChannel:
    """One joint-space signal a runtime mirrors into the frame log.

    Declared in one place so the writer and the template's mirror expression cannot drift. All
    chain joints are revolute, so a position is an angle. A signal that `measures` a joint
    coordinate is carried only where the arm measures it.
    """

    name: str
    writer: str
    quantity_kind: URIRef
    unit: URIRef
    measures: URIRef | None = None
