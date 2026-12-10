# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""Solver families, the per-axis driver record they derive, and the solvers built on them.

The term -> family table lives in `rdf_parser/constraint_handler.py`: `classes/` is RDF-free.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from rdf_utils.namespace import NS_MM_QUDT_QTY, NS_MM_QUDT_UNIT

from motion_spec.classes.bindings import (
    ChainBinding,
    DeviceBinding,
    HardwareBinding,
    RuntimeBinding,
    SensorBinding,
)
from motion_spec.classes.dynamics import Saturation
from motion_spec.classes.geometry import (
    Axis,
    Direction,
    Frame,
    SimplicialComplex,
    Subspace,
    VelocityTwist,
    Wrench,
)
from motion_spec.classes.handlers import ImpedanceController
from motion_spec.classes.qudt import Quantity, QuantityKind, Unit


@dataclass
class AccelerationConstraint:
    """An acceleration constraint (axis- or direction-aligned) on a solver.

    One driver record for every driven family: `acceleration_energy` and `saturation` are set
    only by ACHD, `acceleration` only by RNE, `velocity` only by IVK. Absent means another family
    built this record -- no sentinel, the family that built it is the fact.
    """

    id: str
    subspace: Subspace
    axis: Axis | None
    acceleration_energy: Quantity | None = None
    acceleration: Quantity | None = None
    velocity: Quantity | None = None
    as_seen_by: Frame | None = None
    base_aligned: bool = True
    direction: Direction | None = None
    moment_direction: Direction | None = None
    saturation: Saturation | None = None
    type: str = field(default="AccelerationConstraint")


@dataclass(frozen=True, eq=False)
class SolverFamily:
    """What a solver algorithm accepts: the slot its acceleration drivers fill and their payload
    per subspace, its axis limits, whether it is only read or only forwards commands, and what
    it commands the joints with.
    """

    name: str = ""
    driver_field: str | None = None
    payload_field: str | None = None
    payload_kinds: dict = field(default_factory=dict)
    max_axes: int | None = None
    axes_must_be_distinct: bool = False
    read_only: bool = False
    forwards_commands: bool = False
    command_mode: str = "torque"

    def payload(self, id: str, subspace: Subspace) -> Quantity:
        """The quantity one axis's driver carries, in this family's kind and unit."""
        kind, unit = self.payload_kinds[subspace]
        return Quantity(
            id,
            QuantityKind(kind, str(NS_MM_QUDT_QTY[kind])),
            Unit(unit.replace("-", "_"), str(NS_MM_QUDT_UNIT[unit])),
            None,
        )


@dataclass
class CartesianForceSpecification:
    """A Cartesian force applied to a body, and the controller commanding it."""

    id: str
    force: Wrench
    attached_to: SimplicialComplex
    controller: str
    type: str = field(default="CartesianForceSpecification")


@dataclass
class JointForceSpecification:
    """A joint-space force for a named joint, and the joint impedance commanding it inside an
    IPK solver."""

    id: str
    force_id: str
    joint_name: str
    joint_iri: str = field(default="")
    joint_index: int | None = None
    controller: ImpedanceController | None = None
    type: str = field(default="JointForceSpecification")


@dataclass
class PoseTarget:
    """What inverse position kinematics solves for: the chain tip's measured pose and the pose it
    is held equal to, both in one frame.
    """

    id: str
    measured: str
    reference: str
    type: str = field(default="PoseTarget")


@dataclass
class VelocityIk:
    """The KDL inverse velocity solver (ChainIkSolverVel_*) an IVK solver runs, and its settings.

    A setting the model leaves out takes KDL's constructor default, which the defaults here are
    (chainiksolvervel_pinv/_pinv_nso/_wdls.hpp). Per-joint settings are in the chain's joint
    order, empty when unstated; task-space weights linear x, y, z then angular x, y, z.
    """

    method: str
    singular_value_threshold: float = 1e-5
    max_iterations: int = 150
    damping_factor: float = 0.0
    task_space_weights: list[float] = field(default_factory=list)
    joint_space_weights: list[float] = field(default_factory=list)
    posture_target: list[float] = field(default_factory=list)
    posture_weights: list[float] = field(default_factory=list)
    posture_gain: float = 0.25
    type: str = field(default="VelocityIk")


@dataclass
class NormSaturation:
    """One controller's signals along several axes of one subspace, bounded together: scaled by
    one factor so their norm, written by the NORM function, is at most MAXIMUM, which keeps the
    direction they command."""

    id: str
    signals: list[str]
    norm: dict
    maximum: Quantity
    type: str = field(default="NormSaturation")


@dataclass
class AxisSaturation:
    """One controller's signals along several axes of one subspace, each with its own bound,
    scaled by one factor so each stays within its bound and the direction is kept."""

    id: str
    signals: list[str]
    maxima: list[Quantity]
    type: str = field(default="AxisSaturation")


@dataclass
class MotionDrivers:
    """The physically distinct inputs accepted by a solver pipeline, for the handler whose
    controllers state them."""

    id: str
    acceleration_constraint: list[AccelerationConstraint]
    cartesian_force: list[CartesianForceSpecification]
    handler: str
    cartesian_acceleration: list[AccelerationConstraint] = field(default_factory=list)
    cartesian_velocity: list[AccelerationConstraint] = field(default_factory=list)
    pose_target: PoseTarget | None = None
    joint_force: list[JointForceSpecification] = field(default_factory=list)
    has_cartesian_force: bool = False
    norm_saturations: list[NormSaturation] = field(default_factory=list)
    axis_saturations: list[AxisSaturation] = field(default_factory=list)
    type: str = field(default="MotionDrivers")


@dataclass
class SolverWithInputAndOutput:
    """A full arm solver: chain, algorithm, drivers and outputs."""

    id: str
    motion_drivers: list[MotionDrivers]
    output: list
    chain: ChainBinding
    hardware: HardwareBinding
    runtime: RuntimeBinding
    algorithm: SolverFamily
    algorithm_name: str | None = None
    velocity_ik: VelocityIk | None = None
    sensors: list[SensorBinding] = field(default_factory=list)
    devices: list[DeviceBinding] = field(default_factory=list)
    # the world's field in the root's axes; Vereshchagin takes its opposite, the root's acceleration
    gravity: list[float] | None = None
    derived_root_acceleration: list[float] | None = None
    gravity_source: str | None = field(default=None)
    # the scene body the chain is rooted in: what a frame is compared with, by identity
    root_body_iri: str = field(default="")
    # the robot the chain belongs to: solvers of one agent share its runtime
    agent_iri: str = field(default="")
    # per frame IRI, the world-model read's name, from its segment: two arms carry one frame name
    world_index_names: dict = field(default_factory=dict)
    torque_saturation: Saturation | None = None
    # widest motion's rows; narrower motions zero the rest
    constraint_rows: int = 0
    # world outputs run every tick; state outputs only while a motion drives the chain
    world_output: list = field(default_factory=list)
    state_output: list = field(default_factory=list)
    joint_space_samples: list = field(default_factory=list)
    joint_space_cmd_samples: list = field(default_factory=list)
    kind: str = field(default="serial_chain")
    type: str = field(default="SolverWithInputAndOutput")


@dataclass
class VelocityCompositionSolver:
    """A base velocity-composition solver."""

    id: str
    configuration: str
    velocity: VelocityTwist
    agent_iri: str
    kind: str = field(default="mobile_base")
    type: str = field(default="VelocityCompositionSolver")


@dataclass
class ForceDistributionSolver:
    """A base force-distribution solver."""

    id: str
    configuration: str
    force: Wrench
    agent_iri: str
    forces: tuple = field(default=())
    handlers: tuple = field(default=())
    world_index_names: dict = field(default_factory=dict)
    kind: str = field(default="mobile_base")
    type: str = field(default="ForceDistributionSolver")
