# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What values exist: the readers of every quantity, pose, frame, constraint and placement.

The views onto these values are ``views.py``'s, and who writes and reads each one is ``data_access.py``'s.
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import chain
from typing import NamedTuple

import rdflib
from motion_spec_dsl.policies import COMPONENT_LINKS
from motion_spec_dsl.vocab import (
    AGN,
    ALGO_EXT,
    CSTR,
    CSTR_EXT,
    CSTR_HDL,
    EST,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_OP,
    GEOM_OP_EXT,
    GEOM_REL,
    KC_STAT,
    MAP,
    MAP_EXT,
    QUDT_SCHEMA,
    RBDYN_COORD,
    RBDYN_ENT,
    SENSORS,
    SLV,
    SOSA,
    TIME,
)
from rdf_utils.collection import load_list_re
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import ModelBase, get_node_types
from rdf_utils.models.geom_coord import (
    OrientCoordModel,
    PoseCoordModel,
    PositionCoordModel,
    get_coord_vectorxyz,
    get_euler_angles_params,
    get_orientation_coord_vals,
    to_metres,
)
from rdf_utils.models.geom_rel import OrientationModel, PositionModel
from rdf_utils.models.vocab import (
    URI_DISTRIB_TYPE_SAMPLED_QUANTITY,
    URI_EXEC_PRED_HAS_MAPPING,
    URI_EXEC_TYPE_SCENE_INST,
    URI_GEOM_PRED_ALPHA,
    URI_GEOM_PRED_AXES_SEQ,
    URI_GEOM_PRED_BETA,
    URI_GEOM_PRED_DIRECTION_COSINE_X,
    URI_GEOM_PRED_DIRECTION_COSINE_Y,
    URI_GEOM_PRED_DIRECTION_COSINE_Z,
    URI_GEOM_PRED_GAMMA,
    URI_GEOM_PRED_OF_POSE,
    URI_GEOM_PRED_ORIGIN,
    URI_GEOM_PRED_W,
    URI_GEOM_PRED_X,
    URI_GEOM_PRED_Y,
    URI_GEOM_PRED_Z,
    URI_GEOM_TYPE_ANGLES_ABG,
    URI_GEOM_TYPE_DIRECTION_COSINE_XYZ,
    URI_GEOM_TYPE_EULER_ANGLES,
    URI_GEOM_TYPE_KTREE,
    URI_GEOM_TYPE_ORIENT,
    URI_GEOM_TYPE_ORIENT_COORD,
    URI_GEOM_TYPE_POSE,
    URI_GEOM_TYPE_POSE_COORD,
    URI_GEOM_TYPE_POSITION,
    URI_GEOM_TYPE_POSITION_COORD,
    URI_GEOM_TYPE_QUATERNION,
    URI_QUDT_UNIT_DEG,
    URI_QUDT_UNIT_RAD,
    URI_TIME_PRED_AFTER_EVT,
    URI_TIME_PRED_OF_CONSTRAINT,
    URI_TIME_TYPE_AFTER_EVT,
)
from rdf_utils.namespace import NS_MM_QUDT_QTY, NS_MM_QUDT_UNIT
from rdflib import Graph, URIRef
from rdflib.namespace import DCTERMS, PROV, RDF
from rdflib.term import Node
from scene_dsl.rdf_parser.common import ensure_one_obj_uri, ensure_one_typed_subject_uri
from scene_dsl.rdf_parser.kinematics import (
    KinematicMapping,
    SampledPose,
    get_kinematic_mappings,
    root_frame_of,
    sampled_pose_of,
)
from scene_dsl.rdf_parser.scenex import SceneInstanceModel
from scene_dsl.rdf_parser.vocab import NS_MM_ROS
from scipy.spatial.transform import RigidTransform

from motion_spec.classes.constraints import (
    BandConstraint,
    Constraint,
    EqualityConstraint,
    GoalStatus,
    UnilateralConstraint,
    UnilateralConstraintType,
)
from motion_spec.classes.dynamics import JointQuantity
from motion_spec.classes.geometry import (
    AccelerationTwist,
    Axis,
    Direction,
    Frame,
    Orientation,
    Point,
    Pose,
    PoseDifference,
    Position,
    SimplicialComplex,
    Subspace,
    VelocityTwist,
    Wrench,
    WrenchEstimator,
)
from motion_spec.classes.qudt import (
    Provenance,
    Quantity,
    QuantityKind,
    Unit,
    Vector,
)
from motion_spec.rdf_parser.model import (
    length_unit,
    local_name,
    reader,
    seconds,
    si,
    si_unit,
)


def duration_seconds(model, node) -> float:
    """The value in seconds of a Duration node, converting from the unit it was written in."""
    graph = model.graph
    return seconds(
        float(graph.value(node, QUDT_SCHEMA["value"])), graph.value(node, QUDT_SCHEMA["unit"])
    )


def optional_float(model, subject, predicate) -> float | None:
    """A float-valued property, or None when the subject does not carry it.

    A model may state the number directly or wrap it in a qudt node; both read the same here.

    Raises:
        ConstraintViolation: the property is present but carries neither a literal nor a
            qudt:value.
    """
    value = model.graph.value(subject, predicate)
    if value is None:
        return None
    literal = (
        value if isinstance(value, rdflib.Literal) else model.graph.value(value, QUDT_SCHEMA.value)
    )
    if literal is None:
        raise ConstraintViolation(
            "quantity",
            f"Controller '{model.id(subject)}' property '{model.id(predicate)}' must be a "
            "literal or a node with qudt:value.",
        )

    return float(literal.value)


def required_float(model, subject, predicate) -> float:
    """A float-valued property the model must author.

    Raises:
        ConstraintViolation: the property is absent, or present without a readable number.
    """
    value = optional_float(model, subject, predicate)
    if value is None:
        raise ConstraintViolation(
            "quantity",
            f"Controller '{model.id(subject)}' is missing required property "
            f"'{model.id(predicate)}'.",
        )
    return value


def is_constraint_aggregate(model, node) -> bool:
    """True for an until/when group node: a conjunction or disjunction of constraints."""
    types = get_node_types(model.graph, node)
    return bool({CSTR_EXT.ConstraintDisjunction, CSTR_EXT.ConstraintConjunction} & types)


SUBSPACE_BY_TERM = {
    MAP["position"]: Subspace.Linear,
    MAP_EXT["position"]: Subspace.Linear,
    MAP_EXT["orientation"]: Subspace.Angular,
    MAP["angular-velocity"]: Subspace.Angular,
    MAP["linear-velocity"]: Subspace.Linear,
    MAP["angular-acceleration"]: Subspace.Angular,
    MAP["linear-acceleration"]: Subspace.Linear,
    MAP["torque"]: Subspace.Angular,
    MAP["force"]: Subspace.Linear,
    SLV["angular-acceleration"]: Subspace.Angular,
    SLV["linear-acceleration"]: Subspace.Linear,
    MAP_EXT["linear"]: Subspace.Linear,
    MAP_EXT["angular"]: Subspace.Angular,
}
AXIS_BY_TERM = {
    MAP["x"]: Axis.X,
    MAP["y"]: Axis.Y,
    MAP["z"]: Axis.Z,
    MAP["w"]: Axis.W,
    SLV["x"]: Axis.X,
    SLV["y"]: Axis.Y,
    SLV["z"]: Axis.Z,
}
AXIS_BY_NAME = {"x": Axis.X, "y": Axis.Y, "z": Axis.Z}


@dataclass(frozen=True)
class SpatialAxis:
    """One ordered linear or angular Cartesian direction.

    A path-following direction is known only at runtime, so it names the shared vector carrying it
    instead of a fixed frame axis.
    """

    subspace: Subspace
    axis: str
    direction: str | None = None
    # a body-fixed primitive's scalar moves with both halves of the twist
    moment: str | None = None

    @property
    def suffix(self) -> str:
        """The fragment this direction contributes to a derived id."""
        prefix = "lin" if self.subspace == Subspace.Linear else "ang"
        return f"{prefix}_{self.axis}"

    @property
    def frame_axis(self) -> str | None:
        """The fixed frame axis this direction is, or None when it is a runtime vector."""
        return None if self.direction is not None else self.axis


LINEAR_AXES = tuple(SpatialAxis(Subspace.Linear, name) for name in "xyz")
ANGULAR_AXES = tuple(SpatialAxis(Subspace.Angular, name) for name in "xyz")
POSE_AXES = (*LINEAR_AXES, *ANGULAR_AXES)


def spatial_axes(
    *,
    controller_type: URIRef | None,
    subspace: str | None,
    axis: str | None,
    command_type: str | None,
    relation: URIRef | None,
    target_type: URIRef | None,
) -> tuple[SpatialAxis, ...]:
    """The ordered Cartesian directions an authored command controls.

    Parameters:
        controller_type: the controller's RDF type the decision distinguishes, when it has one
        subspace: local name of the view's subspace predicate, when it has a view
        axis: local name of the view's axis predicate, when it selects one
        command_type: the authored `app:command-type`, when there is one
        relation: `cstr:EqualityConstraint` when the constraint is one
        target_type: `PoseCoordinate` or `JointPositionCoordinate` when the target is one

    Returns:
        the directions, empty when nothing Cartesian is commanded
    """
    if controller_type == CSTR_HDL.ImpedanceController and command_type not in ("Force", "Torque"):
        raise ConstraintViolation(
            "control", f"an impedance controller states command type {command_type!r}, not a force or a torque"
        )
    if command_type == "Force" or subspace == "force":
        return ()
    if command_type == "Torque" and target_type == KC_STAT.JointPositionCoordinate:
        return ()
    if (
        target_type == GEOM_COORD.PoseCoordinate
        and subspace in {None, "pose"}
        and relation == CSTR.EqualityConstraint
    ):
        return POSE_AXES
    if subspace in {"position", "linear-velocity"}:
        return (SpatialAxis(Subspace.Linear, axis),) if axis else LINEAR_AXES
    if subspace in {"orientation", "angular-velocity"}:
        return (SpatialAxis(Subspace.Angular, axis),) if axis else ANGULAR_AXES
    if subspace == "distance":
        return (SpatialAxis(Subspace.Linear, axis),)
    if subspace == "rotation" and axis is not None:
        return (SpatialAxis(Subspace.Angular, axis),)

    return ()


XYZ_PREDICATES = (URI_GEOM_PRED_X, URI_GEOM_PRED_Y, URI_GEOM_PRED_Z)


def subspace(node) -> Subspace:
    """The linear or angular half a view predicate selects."""
    if node not in SUBSPACE_BY_TERM:
        raise ConstraintViolation("geometry", f"unknown subspace {node}")
    return SUBSPACE_BY_TERM[node]


def axis(node) -> Axis:
    """The Cartesian axis a view predicate selects."""
    if node not in AXIS_BY_TERM:
        raise ConstraintViolation("geometry", f"unknown axis {node}")
    return AXIS_BY_TERM[node]


def position_values(model, coordinate) -> list[float] | None:
    """xyz of a position coordinate in metres, or None when it carries no vector.

    Parameters:
        coordinate: a `PositionCoordModel`, or the position half of a `PoseCoordModel`

    Raises:
        ConstraintViolation: the coordinate's unit is not a length.
    """
    values = get_coord_vectorxyz(coordinate, model.graph)
    return None if values is None else to_metres(values, coordinate.unit, coordinate.id)


def orientation_quaternion(model, coordinate) -> list[float] | None:
    """Rotation of an orientation coordinate as [x, y, z, w], or None.

    `get_orientation_coord_vals` is what normalizes the representations -- Euler with its axes
    sequence and intrinsic flag, quaternion, direction cosines -- so there is nothing to dispatch
    on here. (`get_quaternion_xyzw` is the quaternion-only reader and rejects the others.)
    """
    rotation = get_orientation_coord_vals(coordinate, model.graph)
    return None if rotation is None else [float(value) for value in rotation.as_quat()]


def parse_xyz(model, node) -> list[float] | None:
    """The x/y/z scalars authored on a node, on SI, or None when it carries no vector.

    Not `get_coord_vectorxyz`, which requires a VectorXYZ-typed coordinate model: this reads the
    same predicates off a plain node -- a direction, a vector, a gravity triple.
    """
    graph = model.graph
    values = [graph.value(node, predicate) for predicate in XYZ_PREDICATES]
    if any(value is None for value in values):
        return None
    unit = graph.value(node, QUDT_SCHEMA["unit"])
    return [si(float(value.value), unit) for value in values]


@reader
def position(model, node) -> Position:
    """A Position quantity: of a point with respect to another, in metres."""
    graph = model.graph
    if URI_GEOM_TYPE_POSITION_COORD in get_node_types(graph, node):
        coordinate = PositionCoordModel(node, graph)
        relation = coordinate.position
    else:
        relation = PositionModel(node, graph)
        if len(relation.coordinate_ids) != 1:
            raise ConstraintViolation("geometry", f"Position '{node}' needs exactly one coordinate")
        coordinate = PositionCoordModel(next(iter(relation.coordinate_ids)), graph, relation)
    kind_node = graph.value(node, QUDT_SCHEMA["hasQuantityKind"])

    return Position(
        model.id(node),
        position_reference(model, relation.of_id),
        position_reference(model, relation.wrt_id),
        QuantityKind(model.id(kind_node), str(kind_node)),
        frame(model, coordinate.as_seen_by),
        Unit(model.id(si_unit(length_unit(coordinate)))),
        position_values(model, coordinate),
    )


def position_reference(model, node) -> Point | None:
    """A Position is of a Point with respect to a Point (geometry metamodel)."""
    if node is None:
        return None
    if GEOM_ENT.Point in get_node_types(model.graph, node):
        return point(model, node)
    raise ConstraintViolation("geometry", f"Position reference must be a Point, got: {node}")


@reader
def orientation(model, node) -> Orientation:
    """An Orientation quantity of a frame or object with respect to another."""
    graph = model.graph
    if URI_GEOM_TYPE_ORIENT_COORD in get_node_types(graph, node):
        coordinate = OrientCoordModel(node, graph)
        relation = coordinate.relation
    else:
        relation = OrientationModel(node, graph)
        if len(relation.coordinate_ids) != 1:
            raise ConstraintViolation(
                "geometry", f"Orientation '{node}' needs exactly one coordinate"
            )
        coordinate = OrientCoordModel(next(iter(relation.coordinate_ids)), graph, relation)

    axes = graph.value(coordinate.id, URI_GEOM_PRED_AXES_SEQ)
    if orientation_composition(model, coordinate.id) is not None or (
        coordinate.types & RESOLVED_ROTATION_TYPES
    ):
        unit = model.id(NS_MM_QUDT_UNIT.UNITLESS)
    else:
        angular = set(graph.objects(coordinate.id, QUDT_SCHEMA["unit"])) & {
            URI_QUDT_UNIT_RAD,
            URI_QUDT_UNIT_DEG,
        }
        if len(angular) != 1:
            raise ConstraintViolation(
                "geometry",
                f"OrientationCoordinate '{coordinate.id}' needs exactly one angular unit, "
                f"found {angular}",
            )
        unit = model.id(si_unit(next(iter(angular))))
    kind_node = graph.value(node, QUDT_SCHEMA["hasQuantityKind"])

    return Orientation(
        model.id(node),
        frame(model, relation.of_id) if relation.of_id is not None else None,
        frame(model, relation.wrt_id) if relation.wrt_id is not None else None,
        QuantityKind(model.id(kind_node), str(kind_node)),
        frame(model, coordinate.as_seen_by.id),
        Unit(unit),
        str(axes) if axes is not None else None,
        provenance=value_provenance(model, node),
    )


RESOLVED_ROTATION_TYPES = {URI_GEOM_TYPE_QUATERNION, URI_GEOM_TYPE_DIRECTION_COSINE_XYZ}
LITERAL_ROTATION_TYPES = RESOLVED_ROTATION_TYPES | {URI_GEOM_TYPE_ANGLES_ABG}


def orientation_composition(model, node):
    """The `geom-op-ext:ComposeOrientation` operator writing into this orientation, if any."""
    if node is None:
        return None

    return ensure_one_typed_subject_uri(
        model.graph, node, GEOM_OP["composite"], GEOM_OP_EXT.ComposeOrientation
    )


def orientation_representation(model, node) -> str:
    """How an orientation's components arrive, not how the model wrote them.

    All-literal rotations resolve to the same quaternion however they were authored. What cannot
    be resolved ahead of time keeps its own shape: `euler` is a triple whose angles arrive at
    runtime, `relative` composes around a runtime pose.
    """
    if node is None:
        return "quaternion"
    types = get_node_types(model.graph, node)
    if (
        orientation_composition(model, node) is not None
        or model.graph.value(node, CSTR["reference-value"]) is not None
    ):
        return "relative"
    if URI_GEOM_TYPE_EULER_ANGLES in types and URI_GEOM_TYPE_ANGLES_ABG not in types:
        return "euler"
    return "quaternion"


def relative_orientation(model, node) -> list[dict]:
    """The composition's two operands, in `geom-op:in1`/`in2` order: each is either
    `{"pose": <id>}` (the base, by id) or `{"delta": [...], "representation": ...}` (the delta's
    ordered component values and rotation representation).
    """
    graph = model.graph
    reference = graph.value(node, CSTR["reference-value"])
    if reference is not None:
        pose = graph.value(reference, MAP.superobject)
        if (
            pose is None
            or graph.value(reference, MAP.subspace) != MAP_EXT.orientation
            or URI_GEOM_TYPE_POSE_COORD not in get_node_types(graph, pose)
        ):
            raise ConstraintViolation(
                "geometry", f"Orientation '{node}' refers to '{reference}', no pose's orientation."
            )
        return [{"pose": model.id(pose)}]
    composition = orientation_composition(model, node)
    if composition is None:
        raise ConstraintViolation(
            "geometry", f"Relative orientation '{node}' has no composition operator."
        )
    in1 = ensure_one_obj_uri(graph, composition, GEOM_OP["in1"])
    in2 = ensure_one_obj_uri(graph, composition, GEOM_OP["in2"])
    if in1 is None or in2 is None:
        raise ConstraintViolation(
            "geometry", f"Orientation composition '{composition}' must declare both operands."
        )

    operands = []
    for operand_node in (in1, in2):
        types = get_node_types(graph, operand_node)
        if URI_GEOM_TYPE_POSE_COORD in types:
            operands.append({"pose": model.id(operand_node)})
            continue
        if not types & LITERAL_ROTATION_TYPES:
            raise ConstraintViolation(
                "geometry",
                f"Relative orientation operand '{operand_node}' is neither a pose nor an "
                "orientation",
            )
        rotation = orientation_quaternion(model, ModelBase(node_id=operand_node, graph=graph))
        if rotation is None:
            raise ConstraintViolation(
                "geometry", f"Relative orientation delta '{operand_node}' has no literal components"
            )
        operands.append(
            {"delta": [{"value": value} for value in rotation], "representation": "quaternion"}
        )
    if sum("pose" in op for op in operands) != 1 or sum("delta" in op for op in operands) != 1:
        raise ConstraintViolation(
            "geometry",
            f"Relative orientation '{node}' must compose exactly one base pose "
            "and one delta rotation.",
        )

    return operands


def view_of(graph, operand):
    """The MAP view an operand resolves through. A constraint names the view itself (relations
    are pooled per frame pair); an operand that is a subobject still finds the view sampling it.
    """
    if (operand, MAP.subobject, None) in graph:
        return operand
    return graph.value(predicate=MAP.subobject, object=operand)


class ReferenceFrames(NamedTuple):
    """The three frames a spatial quantity is stated against."""

    of: Node | None
    with_respect_to: Node | None
    as_seen_by: Node | None


def derived_reference_frames(model, node) -> ReferenceFrames:
    """A reference value's frames, taken from its snapshot source or from its RDF use.

    A snapshot or reference pose carries no frames of its own: it inherits them from what it
    captures, or from the quantity whose constraint names it.
    """
    graph = model.graph
    source = graph.value(node, PROV.wasDerivedFrom)
    if source is None:
        owner = graph.value(predicate=CSTR["reference-value"], object=node)
        quantity_node = graph.value(owner, CSTR.quantity) if owner is not None else None
        view = view_of(graph, quantity_node) if quantity_node is not None else None
        source = graph.value(view, MAP.superobject) if view is not None else quantity_node
    if source is None:
        return ReferenceFrames(None, None, None)

    return ReferenceFrames(
        graph.value(source, GEOM_REL.of),
        graph.value(source, GEOM_REL["with-respect-to"]),
        graph.value(source, GEOM_COORD["as-seen-by"]),
    )


@reader
def pose(model, node) -> Pose:
    """A Pose quantity: its endpoints, its position and how its orientation arrives."""
    graph = model.graph
    coordinate = PoseCoordModel(node, graph)
    relation = coordinate.relation
    orientation_node = coordinate.orientation_coord.id
    representation = orientation_representation(model, orientation_node)

    derived = (node, PROV.wasDerivedFrom, None) in graph
    # a config pose is read whole from the deployment config, not composed per axis
    euler_axes_sequence = None
    euler_intrinsic = False
    if representation == "euler" and not derived:
        euler_axes_sequence, euler_intrinsic = get_euler_angles_params(
            coordinate.orientation_coord, graph
        )

    units = list(
        {
            model.id(si_unit(unit))
            for component in (coordinate.position_coord.id, coordinate.orientation_coord.id)
            for unit in graph[component : QUDT_SCHEMA["unit"]]
        }
    )
    if derived:
        authored = False
    else:
        components = (coordinate.position_coord, coordinate.orientation_coord)
        literal_rotation = coordinate.orientation_coord.types & (
            RESOLVED_ROTATION_TYPES | {URI_GEOM_TYPE_EULER_ANGLES}
        )
        composed_and_viewed = orientation_composition(
            model, coordinate.orientation_coord.id
        ) is not None and any(
            (view, MAP["axis"], None) in graph for view in graph.subjects(MAP["superobject"], node)
        )
        authored = (
            any(is_authored(model, component.id) for component in components)
            or bool(literal_rotation)
            or composed_and_viewed
        )

    return Pose(
        model.id(node),
        frame(model, relation.of_id) if relation.of_id is not None else None,
        frame(model, relation.wrt_id) if relation.wrt_id is not None else None,
        [
            QuantityKind(model.id(kind), str(kind))
            for kind in graph[relation.id : QUDT_SCHEMA["hasQuantityKind"]]
        ],
        frame(model, coordinate.as_seen_by.id),
        units,
        position_values(model, coordinate.position_coord),
        euler_axes_sequence,
        euler_intrinsic,
        representation,
        orientation_operands=(
            relative_orientation(model, orientation_node) if representation == "relative" else None
        ),
        provenance=Provenance(authored=authored),
    )


@reader
def direction(model, node) -> Direction:
    """A Direction quantity: a unit vector as seen by a frame."""
    graph = model.graph

    return Direction(
        model.id(node),
        [
            QuantityKind(model.id(kind), str(kind))
            for kind in graph[node : QUDT_SCHEMA["hasQuantityKind"]]
        ],
        frame(model, graph.value(node, GEOM_COORD["as-seen-by"])),
        [Unit(model.id(graph.value(node, QUDT_SCHEMA["unit"])))],
        parse_xyz(model, node),
    )


def spatial_fields(model, node) -> dict:
    """The `SpatialCoordinate` base fields, shared by the 6D coordinate quantities and read off
    one node the same way regardless of which one subclasses it.
    """
    graph = model.graph
    units = list(graph[node : QUDT_SCHEMA["unit"]])
    # a twist part carries its own unit; a wrench's lists take the node's unit of their SI base
    members = {}
    for member, predicate in TWIST_PART_PREDICATES:
        part = graph.value(node, predicate)
        if part is not None and (values := parse_xyz(model, part)) is not None:
            members[member] = values
    for member, predicate, si_base in WRENCH_PART_PREDICATES:
        head = graph.value(node, predicate)
        if head is None:
            continue
        [unit] = [unit for unit in units if si_unit(unit) == si_base]
        members[member] = [si(float(value), unit) for value in load_list_re(graph, head, parse_uri=False)]
    return {
        "id": model.id(node),
        "quantity_kind": [
            QuantityKind(model.id(kind), str(kind))
            for kind in graph[node : QUDT_SCHEMA["hasQuantityKind"]]
        ],
        "reference_point": reference_point(model, graph.value(node, GEOM_REL["reference-point"])),
        "as_seen_by": frame(model, graph.value(node, GEOM_COORD["as-seen-by"])),
        "unit": [model.id(unit) for unit in units],
        "members": members,
        "provenance": value_provenance(model, node),
    }


# the members a literal's parts are sampled by (`communication.TWIST_AXIS_DESCRIPTORS`)
TWIST_PART_PREDICATES = (
    ("vel", GEOM_COORD["linear-velocity"]),
    ("rot", GEOM_COORD["angular-velocity"]),
    ("vel", GEOM_COORD["linear-acceleration"]),
    ("rot", GEOM_COORD["angular-acceleration"]),
)
WRENCH_PART_PREDICATES = (
    ("force", RBDYN_COORD.force, NS_MM_QUDT_UNIT.N),
    ("torque", RBDYN_COORD.torque, NS_MM_QUDT_UNIT["N-M"]),
)


@reader
def velocity_twist(model, node) -> VelocityTwist:
    """A VelocityTwist quantity: of a body with respect to another, about a reference point."""
    return VelocityTwist(
        of=simplicial_complex(model, model.graph.value(node, GEOM_REL["of"])),
        with_respect_to=simplicial_complex(
            model, model.graph.value(node, GEOM_REL["with-respect-to"])
        ),
        **spatial_fields(model, node),
    )


@reader
def acceleration_twist(model, node) -> AccelerationTwist:
    """An AccelerationTwist quantity."""
    return AccelerationTwist(**spatial_fields(model, node))


@reader
def pose_difference(model, node) -> PoseDifference:
    """A PoseDifference quantity."""
    return PoseDifference(**spatial_fields(model, node))


@reader
def wrench(model, node) -> Wrench:
    """A Wrench quantity, with the force/torque sensor measuring it when there is one."""
    graph = model.graph
    relation = graph.value(node, RBDYN_COORD["of-wrench"])
    if relation is None or RBDYN_ENT.Wrench not in get_node_types(graph, relation):
        raise ConstraintViolation(
            "dynamics", f"WrenchCoordinate '{node}' has no valid of-wrench relation"
        )
    reference = graph.value(relation, RBDYN_ENT["reference-point"])
    seen_by = graph.value(node, RBDYN_COORD["as-seen-by"])
    if reference is None or seen_by is None:
        raise ConstraintViolation(
            "dynamics", f"WrenchCoordinate '{node}' is missing reference-point/as-seen-by"
        )
    observation = ensure_one_typed_subject_uri(graph, node, SOSA.observedProperty, SOSA.Observation)
    sensor = graph.value(observation, SOSA.madeBySensor) if observation is not None else None
    sensor_frame_node = graph.value(sensor, SENSORS.frame) if sensor is not None else None
    if sensor is not None and sensor_frame_node is None:
        raise ConstraintViolation(
            "dynamics", f"WrenchCoordinate '{node}' sensor '{sensor}' has no physical frame"
        )
    observer = graph.value(node, EST["estimated-by"])
    estimator = None
    if observer is not None:
        agent_node = graph.value(observer, AGN["of-agent"])
        if agent_node is None:
            raise ConstraintViolation(
                "dynamics", f"momentum observer '{observer}' names no agent to run on"
            )
        gain = graph.value(observer, EST["estimation-gain"])
        filter_constant = graph.value(observer, EST["filter-constant"])
        estimator = WrenchEstimator(
            agent=model.id(agent_node),
            estimation_gain_hz=float(graph.value(gain, QUDT_SCHEMA["value"])),
            filter_constant=float(graph.value(filter_constant, QUDT_SCHEMA["value"])),
        )

    return Wrench(
        id=model.id(node),
        quantity_kind=[
            QuantityKind(model.id(kind), str(kind))
            for kind in graph[relation : QUDT_SCHEMA["hasQuantityKind"]]
        ],
        reference_point=reference_point(model, reference),
        as_seen_by=frame(model, seen_by),
        unit=[model.id(unit) for unit in graph[node : QUDT_SCHEMA["unit"]]],
        provenance=value_provenance(model, node),
        sensor_frame=frame(model, sensor_frame_node) if sensor_frame_node is not None else None,
        sensor_name=model.id(sensor) if sensor is not None else "",
        estimator=estimator,
        retare_event_uris=tuple(
            str(event)
            for schedule in graph.subjects(URI_TIME_PRED_OF_CONSTRAINT, node)
            for event in graph.objects(schedule, URI_TIME_PRED_AFTER_EVT)
        ),
    )


def is_duration(model, node) -> bool:
    """Authored durations carry the OWL-Time type; runtime elapsed time is a Time-kind quantity
    the clock fills, so it has a kind but no value.
    """
    if TIME["Duration"] in get_node_types(model.graph, node):
        return True
    return (node, QUDT_SCHEMA.hasQuantityKind, NS_MM_QUDT_QTY["Time"]) in model.graph


def observed_at_id(model, pose_node) -> str | None:
    """The slot holding when this pose was last observed, when an age constraint asked for it."""
    instant = model.graph.value(pose_node, SOSA.phenomenonTime)
    return model.id(instant) if instant is not None else None


@reader
def perceived_written_poses(model) -> dict[str, list[dict]]:
    """For each detect act, the world poses it writes and the frame each pose must arrive in.

    A detect act names the objects it observes, and each object has one world pose. Other ROS
    actions (a served action, a monitor's answer) observe nothing, so they get an empty list and
    callers need not filter them out.

    Raises:
        ConstraintViolation: a source observes an object no world pose is stated of, so a
            detection has nowhere to land.
    """
    graph = model.graph
    world_poses_of: dict[URIRef, list] = {}
    for node in graph.subjects(RDF["type"], GEOM_COORD["PoseCoordinate"]):
        if (node, RDF["type"], SOSA.ObservableProperty) in graph:
            item = pose(model, node)
            if item.of is not None:
                world_poses_of.setdefault(body_or_self(model, URIRef(item.of.uri)), []).append((node, item))
    written: dict[str, list[dict]] = {}
    for act in graph.subjects(RDF["type"], NS_MM_ROS["Action"]):
        rows = []
        for target in graph.objects(act, SOSA.hasFeatureOfInterest):
            located = body_or_self(model, target)
            matched = world_poses_of.get(located, [])
            if not matched:
                raise ConstraintViolation(
                    "communication",
                    f"source '{model.id(act)}' observes '{model.id(located)}', but no world pose is stated "
                    "of it, so a detection has nowhere to land",
                )
            rows.extend(
                {
                    "target_iri": str(target),
                    "pose_id": item.id,
                    "frame_id": item.with_respect_to.id,
                    "frame_iri": item.with_respect_to.uri,
                    "observed_at_id": observed_at_id(model, node),
                }
                for node, item in matched
            )
        written[str(act)] = rows

    return written


def goal_status_act(model, node):
    """The action node whose goal status this node holds, or None if it holds no status."""
    if node is None:
        return None
    acts = [
        act
        for act in model.graph.objects(node, PROV.wasDerivedFrom)
        if NS_MM_ROS["Action"] in get_node_types(model.graph, act)
    ]
    if len(acts) > 1:
        raise ConstraintViolation(
            "communication",
            f"'{node}' holds the goal status of {len(acts)} actions -- it holds one",
        )
    return acts[0] if acts else None


def viewed_node(model, node):
    """The node a quantity is read from: a MAP view's subobject, or its sampling, else NODE itself.

    A view onto a pooled relation's position or orientation half reads the sampling its
    superobject selects; a single-axis view names its own scalar.
    """
    graph = model.graph
    viewed = graph.value(node, MAP.subobject)
    if viewed is None:
        return node
    # the superobject pins which sampling of a pooled relation is meant
    superobject = graph.value(node, MAP.superobject)
    subspace = graph.value(node, MAP.subspace)
    if superobject is None or (node, MAP.axis, None) in graph:
        return viewed
    if (
        subspace == MAP_EXT.position
        and URI_GEOM_TYPE_POSITION_COORD in get_node_types(graph, superobject)
        or subspace == MAP_EXT.orientation
        and URI_GEOM_TYPE_ORIENT_COORD in get_node_types(graph, superobject)
    ):
        return superobject
    if subspace not in (MAP_EXT.position, MAP_EXT.orientation):
        return viewed
    chosen = graph.value(superobject, COMPONENT_LINKS[local_name(subspace)], any=False)
    return chosen if chosen is not None else viewed


@reader
def reference_pose(model, node) -> Pose:
    """A snapshot or reference pose: its frames, stated or derived, and no authored values."""
    graph = model.graph
    of_node = graph.value(node, GEOM_REL["of"])
    wrt_node = graph.value(node, GEOM_REL["with-respect-to"])
    seen_node = graph.value(node, GEOM_COORD["as-seen-by"])
    if of_node is None or wrt_node is None or seen_node is None:
        inherited_of, inherited_wrt, inherited_seen = derived_reference_frames(model, node)
        of_node = of_node or inherited_of
        wrt_node = wrt_node or inherited_wrt
        seen_node = seen_node or inherited_seen

    return Pose(
        model.id(node),
        frame(model, of_node) if of_node is not None else None,
        frame(model, wrt_node) if wrt_node is not None else None,
        [
            QuantityKind(model.id(kind), str(kind))
            for kind in graph[node : QUDT_SCHEMA["hasQuantityKind"]]
        ],
        frame(model, seen_node) if seen_node is not None else None,
        [model.id(unit) for unit in graph[node : QUDT_SCHEMA["unit"]]],
        None,
        provenance=value_provenance(model, node),
    )


# first match wins
GEOMETRY_READERS = (
    (URI_GEOM_TYPE_POSE_COORD, pose),
    (URI_GEOM_TYPE_POSE, reference_pose),
    (URI_GEOM_TYPE_POSITION, position),
    (URI_GEOM_TYPE_ORIENT, orientation),
    (GEOM_COORD["VelocityTwistCoordinate"], velocity_twist),
)


@reader
def quantity(model, node):
    """The quantity at a node, dispatching on its RDF type."""
    graph = model.graph
    node = viewed_node(model, node)
    if goal_status_act(model, node) is not None:
        return GoalStatus(model.id(node))
    if is_duration(model, node):
        return duration_quantity(model, node)
    types = get_node_types(graph, node)
    read = next((read for type_, read in GEOMETRY_READERS if type_ in types), None)
    if read is not None:
        return read(model, node)

    kind_node = graph.value(node, QUDT_SCHEMA.hasQuantityKind)
    kind = QuantityKind(model.id(kind_node), str(kind_node))
    unit_node = graph.value(node, QUDT_SCHEMA["unit"])
    si_node = si_unit(unit_node)
    unit = Unit(model.id(si_node), str(si_node))
    provenance = value_provenance(model, node)

    vector_types = {GEOM_ENT.Vector, RBDYN_COORD.UniformGravitationalFieldCoordinate}
    if vector_types & types and GEOM_COORD["VectorXYZ"] in types:
        return Vector(model.id(node), kind, unit, parse_xyz(model, node), provenance=provenance)

    authored = graph.value(node, QUDT_SCHEMA["value"])
    value = si(float(authored), unit_node) if authored is not None else None
    reference = graph.value(node, CSTR["reference-value"])

    return Quantity(
        model.id(node),
        kind,
        unit,
        value,
        provenance=provenance,
        reference_value=model.id(reference) if reference is not None else None,
        sampled=URI_DISTRIB_TYPE_SAMPLED_QUANTITY in types,
    )


@reader
def duration_quantity(model, node) -> Quantity:
    """An authored duration or a runtime elapsed-duration coordinate, in seconds."""
    # an elapsed coordinate is filled by the clock at runtime
    authored = model.graph.value(node, QUDT_SCHEMA["value"])
    value = (
        None
        if authored is None
        else seconds(float(authored), model.graph.value(node, QUDT_SCHEMA["unit"]))
    )

    return Quantity(
        model.id(node),
        QuantityKind("Duration", str(NS_MM_QUDT_QTY["Time"])),
        Unit("Second", str(NS_MM_QUDT_UNIT["SEC"])),
        value,
        provenance=value_provenance(model, node),
        sampled=URI_DISTRIB_TYPE_SAMPLED_QUANTITY in get_node_types(model.graph, node),
    )


JOINT_QUANTITY_TYPES = {
    KC_STAT.JointPositionCoordinate: "JointPosition",
    KC_STAT.JointVelocityCoordinate: "JointVelocity",
    KC_STAT.JointForceCoordinate: "JointForce",
}


@reader
def joint_quantity(model, node) -> JointQuantity:
    """A joint position, velocity or force, named by the joint it reads."""
    joint = model.graph.value(node, KC_STAT["of-joint"])
    if not isinstance(joint, URIRef):
        raise ConstraintViolation("kinematic-chain", f"joint quantity '{node}' has no of-joint URI")
    types = get_node_types(model.graph, node)
    return JointQuantity(
        model.id(node),
        model.graph.compute_qname(joint)[2],
        next(kind for rdf_type, kind in JOINT_QUANTITY_TYPES.items() if rdf_type in types),
        joint_uri=str(joint),
        normalization=normalization(model, node),
    )


def normalization(model, node) -> dict | None:
    """The interval a measurement is read into, as its world block stated it."""
    graph = model.graph
    interval = graph.value(node, ALGO_EXT["normalization"])
    if interval is None:
        return None
    bounds = {}
    for edge in ("lower", "upper"):
        bound = graph.value(interval, ALGO_EXT[f"{edge}-bound"])
        value = graph.value(bound, QUDT_SCHEMA.value) if bound is not None else None
        if value is None:
            return None
        bounds[edge] = float(value.toPython())
    return bounds


AUTHORED_VALUE_PREDICATES = (
    QUDT_SCHEMA["value"],
    CSTR["reference-value"],
    URI_GEOM_PRED_X,
    URI_GEOM_PRED_Y,
    URI_GEOM_PRED_Z,
    URI_GEOM_PRED_W,
    URI_GEOM_PRED_ALPHA,
    URI_GEOM_PRED_BETA,
    URI_GEOM_PRED_GAMMA,
    URI_GEOM_PRED_DIRECTION_COSINE_X,
    URI_GEOM_PRED_DIRECTION_COSINE_Y,
    URI_GEOM_PRED_DIRECTION_COSINE_Z,
)


def is_authored(model, node) -> bool:
    """True when a quantity's value was authored by the user rather than computed."""
    # a path parameter's value is only its start; the traversal drives it
    if (None, GEOM_OP_EXT["path-parameter"], node) in model.graph:
        return False
    return any((node, predicate, None) in model.graph for predicate in AUTHORED_VALUE_PREDICATES)


def value_provenance(model, node) -> Provenance:
    """Whether a quantity's value was authored: never for a runtime sample-and-hold capture
    target, whose literal is only its value before the first capture.

    The capture targets are `snapshot_targets`'.
    """
    snapshot = model.id(node) in snapshot_targets(model)
    return Provenance(authored=not snapshot and is_authored(model, node))


@reader
def snapshot_targets(model) -> dict[str, tuple]:
    """Every sample-and-hold capture target, by id, as `(source id, owner id, trigger IRI)`.

    A snapshot derives from its source (`prov:wasDerivedFrom`) and is sampled on a scheduled
    event (a time constraint stated `of-constraint` the quantity); a sensor tare carries the
    schedule but no derivation, and a derived slot the derivation but no schedule. Snapshots
    share one slot, so each names its owner -- the block whose context declares it: a motion, a
    handler or a shared context -- or a motion would retarget another's. The trigger is None when
    the schedule states no event.
    """
    graph = model.graph
    targets = {}
    for schedule in graph.subjects(RDF.type, URI_TIME_TYPE_AFTER_EVT):
        target = graph.value(schedule, URI_TIME_PRED_OF_CONSTRAINT)
        source = graph.value(target, PROV.wasDerivedFrom)
        if source is None:
            continue
        (declaring_block,) = graph.subjects(PROV.hadMember, target)
        trigger = graph.value(schedule, URI_TIME_PRED_AFTER_EVT)
        targets[model.id(target)] = (
            model.id(source),
            model.id(declaring_block),
            str(trigger) if trigger is not None else None,
        )

    return targets


@reader
def simplicial_complex(model, node) -> SimplicialComplex:
    """A rigid body, mapping a body-origin frame to the body itself."""
    types = get_node_types(model.graph, node)
    if not {GEOM_ENT.SimplicialComplex, GEOM_ENT.Frame} & types:
        raise ConstraintViolation("geometry", f"Expected a rigid body or frame, got: {node}")
    return SimplicialComplex(model.id(body_or_self(model, node)), uri=str(node))


@reader
def frame(model, node) -> Frame:
    """A reference frame, mapping a scene-dsl body-origin frame to its runtime body."""
    return Frame(model.id(body_or_self(model, node)), uri=str(node))


def body_or_self(model, node) -> URIRef:
    """The body a frame is the root of, or the node itself.

    The body states its root in the graph, so that relation answers this rather than the
    frame's name: a root named anything but `<body>_origin` stands for its body just as much.
    """
    body = ensure_one_typed_subject_uri(model.graph, node, GEOM_ENT.simplices, GEOM_ENT.RigidBody)
    if body is not None and root_frame_of(body, model.graph).id == node:
        return body

    return node


def reference_point(model, node) -> Point:
    """The point a twist or wrench is stated about, as the runtime's world model names it: a
    frame's origin point is that frame, which `geom:origin` states. A line through the point
    states it too, so only the frame is taken."""
    frame = (
        ensure_one_typed_subject_uri(model.graph, node, URI_GEOM_PRED_ORIGIN, GEOM_ENT.Frame)
        if node is not None
        else None
    )
    return point(model, frame if frame is not None else node)


@reader
def point(model, node) -> Point:
    """A Point, such as a frame origin."""
    if not {GEOM_ENT.Point, GEOM_ENT.Frame} & get_node_types(model.graph, node):
        raise ConstraintViolation("geometry", f"Expected a point or frame, got: {node}")
    return Point(model.id(node), uri=str(node))




@reader
def scene_instance(model) -> SceneInstanceModel:
    """The scene instance the model runs in, with the models of its objects and agents.

    Raises:
        ConstraintViolation: the graph states no scene instance, or several.
    """
    instances = set(model.graph.subjects(RDF.type, URI_EXEC_TYPE_SCENE_INST))
    if len(instances) != 1:
        raise ConstraintViolation(
            "scene", f"the model needs exactly one scene instance, found {len(instances)}"
        )
    return SceneInstanceModel(instances.pop(), model.graph)


@dataclass
class MappedModel:
    """A kinematic mapping, the model stating it, and the object or agent the model is of;
    None for a model of the scene instance itself."""

    element: URIRef | None
    model: ModelBase
    mapping: KinematicMapping


@reader
def instance_mappings(model) -> list[MappedModel]:
    """Every kinematic mapping the scene instance's loaded models state, with its model and
    owner."""
    instance = scene_instance(model)
    return [
        MappedModel(element, mapped, mapping)
        for element, models in chain(
            [(None, instance.models)], instance.object_models.items(), instance.agent_models.items()
        )
        for mapped in models.values()
        if mapped.has_attr(URI_EXEC_PRED_HAS_MAPPING)
        for mapping in get_kinematic_mappings(mapped)
    ]


@reader
def located_models(model) -> set[URIRef]:
    """The scene instance's mapping models that state a file: only those describe the bodies
    they map."""
    return {
        each.model.id
        for each in instance_mappings(model)
        if (each.model.id, DCTERMS.source, None) in model.graph
    }


def mapped_model(model, body, kgraph) -> MappedModel | None:
    """The mapping of BODY among the scene instance's models, else its composing model's; None
    when no model describes the body."""
    own = next(
        (each for each in instance_mappings(model) if each.mapping.target_id == body), None
    )
    return own if own is not None else composing_model(model, body, kgraph)


def composing_model(model, body, kgraph) -> MappedModel | None:
    """The tree mapping, among models stating a file, of the innermost tree holding BODY: the
    model BODY is composed from. A mapping of BODY itself names it but composes nothing, and a
    model with no file describes nothing, so neither hides a tree further out."""
    tree = next((tree for tree in kgraph.trees if body in tree.bodies), None)
    if tree is None:
        return None
    holding = [
        each
        for each in instance_mappings(model)
        if each.mapping.target_type == URI_GEOM_TYPE_KTREE
        and each.model.id in located_models(model)
        and tree.holds(each.mapping.target_id, body)
    ]
    # trees holding one body nest, so the innermost is held by all the others
    return next(
        (
            inner
            for inner in holding
            if all(
                tree.holds(outer.mapping.target_id, inner.mapping.target_id) for outer in holding
            )
        ),
        None,
    )


def world_segment(segment_by_iri: dict, frame, reader: str) -> str:
    """The world-model segment SEGMENT_BY_IRI names for FRAME, which READER reads.

    Resolved while generating, so a frame no built tree carries is a model error rather than a
    read that silently misses at run time.
    """
    segment = segment_by_iri.get(str(frame))
    if segment is None:
        raise ConstraintViolation(
            "geometry",
            f"'{frame}' is absent from every tree the world model holds, so {reader} cannot "
            "read it",
        )
    return segment


def spawned_unit(model, body, kgraph) -> URIRef | None:
    """What the simulator spawns BODY as part of: the scene object whose model maps it, else the
    tree a model composes it from; None for a body of the scene itself."""
    mapped = mapped_model(model, body, kgraph)
    if mapped is not None and mapped.element in scene_instance(model).object_models:
        return mapped.element
    composing = composing_model(model, body, kgraph)
    return composing.mapping.target_id if composing is not None else None


def mounted_on(model, body, kgraph) -> tuple[URIRef | None, URIRef, URIRef] | None:
    """What BODY is mounted on in the simulator: the spawned unit of its mount's host, the host
    and the host's frame. None when BODY stands in the world, or a joint inside its own unit
    holds it."""
    mount = scene_instance(model).mount(body, kgraph)
    hosted = mount_host(model, mount, kgraph) if mount is not None else None
    if hosted is None:
        return None
    host, host_frame = hosted
    host_unit = spawned_unit(model, host, kgraph)
    if host_unit == spawned_unit(model, body, kgraph):
        return None
    return host_unit, host, host_frame


def mount_host(model, mount, kgraph) -> tuple[URIRef, URIRef] | None:
    """The body a MOUNT attaches to in the simulator, and the frame on it the mount is hosted
    by: the nearest body up the fixed joints that a model describes, since only those have a
    model element to attach to. None where a moving joint or the tree's root comes first.
    """
    instance = scene_instance(model)
    host, host_frame = mount.parent, mount.parent_frame
    while mapped_model(model, host, kgraph) is None:
        above = instance.mount(host, kgraph)
        if above is None:
            return None
        host, host_frame = above.parent, above.parent_frame
    return host, host_frame


def placement_of(model, body, mount, kgraph) -> RigidTransform | SampledPose | None:
    """Where BODY, hanging by MOUNT, sits in the frame of whatever it is bolted to: a transform,
    or the sampled pose a scene object standing in the world spawns at; None when nothing
    places it.

    A body standing in the world -- free, or bolted to bodies no model describes -- resolves
    against the anchor the runtime is built on, and only a scene object standing so may have its
    position sampled. One bolted to another model resolves against the frame its site stands at: a
    body a model maps by itself carries its site at its root frame, a body inside a mapped tree
    at the frame it hosts the mount by. Resolving further would count the site's own offset twice.

    Raises:
        ConstraintViolation: anything but a scene object standing in the world is placed by a
            sampled position, or anything by a sampled orientation, which the runtime does not
            sample.
    """
    graph = placement_graph(model)
    instance = scene_instance(model)
    hosted = mount_host(model, mount, kgraph) if mount is not None else None
    if hosted is None:
        frame, wrt = root_frame_of(body, graph).id, kgraph.anchor.id
        mapped = mapped_model(model, body, kgraph)
        sampleable = mapped is not None and mapped.element in instance.object_models
    else:
        host, host_frame = hosted
        if mapped_model(model, host, kgraph).mapping.target_id == host:
            frame, wrt, sampleable = host_frame, root_frame_of(host, graph).id, False
        else:
            frame, wrt, sampleable = mount.child_frame, host_frame, False
    sampled = sampled_pose_of(frame, graph)
    if sampled is not None:
        if isinstance(sampled.orientation, URIRef):
            raise ConstraintViolation(
                "geometry",
                f"'{frame}' is oriented in '{wrt}' by the sampled coordinate "
                f"'{sampled.orientation}': the runtime samples positions only",
            )
        if not sampleable:
            raise ConstraintViolation(
                "geometry",
                f"'{frame}' is placed in '{wrt}' by the sampled coordinate '{sampled.position}':"
                " only a free scene object's position can be sampled",
            )
        return sampled
    if hosted is None:
        return kgraph.pose_in_anchor(frame, graph)
    host_tree = next(tree for tree in kgraph.trees if host in tree.bodies)
    return host_tree.pose_through_fixed_joints(frame, wrt, graph)


@reader
def placement_graph(model):
    """The poses that place something, which is not every pose the graph relates.

    A context quantity relates two frames the scene has already placed: a world pose the run
    computes each cycle, a spec pose it aims at. Both are the shortest way between their frames,
    so a search left to walk them answers where a body sits with a target the arm is moving to,
    or with a coordinate that holds no value until the first cycle.
    """
    graph = Graph()
    graph += model.graph.triples((None, None, None))
    # relations are pooled per frame pair: keep one unless nothing places it any more
    for type_ in (URI_GEOM_TYPE_POSE, URI_GEOM_TYPE_POSE_COORD):
        for node in model.graph.subjects(RDF["type"], type_):
            if next(model.graph.subjects(PROV.hadMember, node), None) is not None:
                graph.remove((node, None, None))
    # computed each cycle: no coordinates until the run
    for predicate in (GEOM_OP.composite, GEOM_OP.out):
        for node in model.graph.objects(None, predicate):
            graph.remove((node, None, None))
    for relation in list(graph.subjects(RDF["type"], URI_GEOM_TYPE_POSE)):
        if next(graph.subjects(URI_GEOM_PRED_OF_POSE, relation), None) is None:
            graph.remove((relation, None, None))

    return graph


@reader
def constraint(model, node) -> Constraint:
    """A Constraint: the quantity it bounds, together with its parameter.

    A goal status is not measured against an operand of its own kind: the status it must reach
    rides on the evaluator, so the constraint states the slot and nothing else.
    """
    graph = model.graph
    quantity_node = graph.value(node, CSTR["quantity"])
    if goal_status_act(model, quantity_node) is not None:
        return Constraint(model.id(node), quantity(model, quantity_node), None)
    types = get_node_types(graph, node)
    if CSTR["EqualityConstraint"] in types:
        parameter = EqualityConstraint(quantity(model, graph.value(node, CSTR["reference-value"])))
    elif CSTR["GreaterThanConstraint"] in types or CSTR["LessThanConstraint"] in types:
        type_ = (
            UnilateralConstraintType.GreaterThan
            if CSTR["GreaterThanConstraint"] in types
            else UnilateralConstraintType.LessThan
        )
        parameter = UnilateralConstraint(
            type_, quantity(model, graph.value(node, CSTR["threshold"]))
        )
    elif CSTR["BilateralConstraint"] in types or CSTR_EXT["OutsideConstraint"] in types:
        outside = CSTR_EXT["OutsideConstraint"] in types
        parameter = BandConstraint(
            quantity(model, graph.value(node, CSTR["lower-threshold"])),
            quantity(model, graph.value(node, CSTR["upper-threshold"])),
            "OutsideConstraint" if outside else "BilateralConstraint",
        )
    else:
        raise ConstraintViolation(
            "constraint",
            f"constraint '{model.id(node)}' states no relation: not an equality, greater-than, "
            "less-than, bilateral or outside constraint",
        )

    return Constraint(model.id(node), quantity(model, quantity_node), parameter)
