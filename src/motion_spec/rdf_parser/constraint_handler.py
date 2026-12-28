# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The control law: authored controllers become per-axis control records.

In order: the solver families and what each may be driven by, the derived ids and the IRIs they
register, the controller records themselves, the functions and data they imply, and last
the tables that say what state and which gains a controller type carries.

This is the seam a controller DSL replaces. Its inputs are the model, the functions and the data
structures; its outputs are the `SolverDerivationContext` and the controller and driver records.
No other module derives a controller, and nothing here appends to the frame log: what a controller
contributes to telemetry is exported as a table for `communication.py` to read.
"""

from __future__ import annotations

import collections
import itertools
from dataclasses import dataclass, field, replace
from typing import NamedTuple

from motion_spec_dsl.vocab import (
    AGN,
    ALGO_EXT,
    APP,
    CSTR,
    CSTR_EXT,
    CSTR_HDL,
    CSTR_HDL_EXT,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_EXT,
    GEOM_OP,
    GEOM_OP_EXT,
    KC_OP,
    KC_OP_EXT,
    KC_STAT,
    MAP,
    MAP_EXT,
    MOT,
    QUDT_SCHEMA,
    RBDYN_COORD,
    RBDYN_ENT,
    RBDYN_OP,
    RBDYN_OP_EXT,
    SIM,
    SLV,
    SLV_EXT,
)
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import ModelBase, get_node_types
from rdf_utils.models.geom_coord import get_coord_vectorxyz
from rdf_utils.models.vocab import URI_GEOM_PRED_ORIGIN
from rdf_utils.namespace import NS_MM_QUDT_QTY, NS_MM_QUDT_UNIT
from rdflib import URIRef
from rdflib.collection import Collection
from rdflib.namespace import PROV, RDF
from scene_dsl.rdf_parser.common import ensure_one_obj_uri, ensure_one_typed_subject_uri
from scene_dsl.rdf_parser.kinematics import root_frame_of

from motion_spec.classes.dynamics import Saturation
from motion_spec.classes.geometry import Point, PoseDifference, Subspace, View
from motion_spec.classes.handlers import (
    FeedForwardController,
    ImpedanceController,
    PIDController,
    StateField,
)
from motion_spec.classes.motion import DataValue
from motion_spec.classes.qudt import Provenance, Quantity, QuantityKind, Unit
from motion_spec.classes.solvers import (
    AccelerationConstraint,
    AxisSaturation,
    CartesianForceSpecification,
    JointForceSpecification,
    MotionDrivers,
    NormSaturation,
    PoseTarget,
    SolverFamily,
    VelocityIk,
)
from motion_spec.rdf_parser import operations, quantities
from motion_spec.rdf_parser.model import Model, identifier, local_name, reader
from motion_spec.rdf_parser.operations import OPS_GENERIC, bound_ids
from motion_spec.rdf_parser.scene import scene_kinematics

MOBILE_PLATFORM_FAMILY = SolverFamily()
# the runtime's own damped least squares, or the KDL method the solver names
VELOCITY_IK_FAMILY = SolverFamily(
    name="IVK",
    driver_field="cartesian_velocity",
    payload_field="velocity",
    payload_kinds={
        Subspace.Linear: ("LinearVelocity", "M-PER-SEC"),
        Subspace.Angular: ("AngularVelocity", "RAD-PER-SEC"),
    },
    command_mode="position",
)

SOLVER_FAMILIES = {
    SLV["AccelerationConstrainedHybridDynamicsAlgorithm"]: SolverFamily(
        name="ACHD",
        driver_field="acceleration_constraint",
        payload_field="acceleration_energy",
        payload_kinds={
            Subspace.Linear: ("AccelerationEnergy", "N-M2-PER-SEC2"),
            Subspace.Angular: ("AccelerationEnergy", "N-M2-PER-SEC2"),
        },
        max_axes=6,
        axes_must_be_distinct=True,
    ),
    SLV["RecursiveNewtonEulerAlgorithm"]: SolverFamily(
        name="RNE",
        driver_field="cartesian_acceleration",
        payload_field="acceleration",
        payload_kinds={
            Subspace.Linear: ("AccelerationEnergy", "N-M2-PER-SEC2"),
            Subspace.Angular: ("AccelerationEnergy", "N-M2-PER-SEC2"),
        },
    ),
    KC_OP.ForwardPositionKinematics: SolverFamily(name="FPK", read_only=True),
    KC_OP_EXT.ForwardVelocityKinematics: SolverFamily(name="FVK", read_only=True),
    KC_OP_EXT.InverseVelocityKinematics: VELOCITY_IK_FAMILY,
    KC_OP_EXT.InversePositionKinematics: SolverFamily(name="IPK", command_mode="position"),
    SLV_EXT.CommandForwardingSolver: SolverFamily(forwards_commands=True),
    SLV.VelocityCompositionSolver: MOBILE_PLATFORM_FAMILY,
    SLV.ForceDistributionSolver: MOBILE_PLATFORM_FAMILY,
    SLV_EXT.VelocityDistributionSolver: MOBILE_PLATFORM_FAMILY,
    SLV_EXT.ForceCompositionSolver: MOBILE_PLATFORM_FAMILY,
}


def solver_algorithm(model, solver: URIRef) -> SolverFamily:
    """The family a solver belongs to, and so what may be derived against it.

    Raises:
        ConstraintViolation: the solver names an algorithm no backend implements.
    """
    for type_ in get_node_types(model.graph, solver):
        if type_ in SOLVER_FAMILIES:
            return SOLVER_FAMILIES[type_]
    algorithm = model.graph.value(solver, SLV["solver"])
    if algorithm is None:
        raise ConstraintViolation("solver", f"solver '{solver}' names no algorithm")
    if algorithm not in SOLVER_FAMILIES:
        raise ConstraintViolation(
            "solver", f"Solver '{solver}' has unsupported algorithm '{algorithm}'."
        )

    return SOLVER_FAMILIES[algorithm]


@dataclass(frozen=True)
class SolverIdFactory:
    """The ids one authored controller implies. Each id registers its IRI as it is minted -- the
    id leads with its tag (`eacc_<ctrl>_<axis>`), the IRI with the controller
    (`<ctrl-iri>/eacc-<axis>`) -- so an id nothing asks for names nothing.
    """

    model: Model
    controller: URIRef

    def component_controller(self, axis: quantities.SpatialAxis) -> str:
        id_ = f"{self.model.id(self.controller)}_{axis.suffix}"
        types = tuple(get_node_types(self.model.graph, self.controller))
        self.model.register_derived(
            id_, str(self.controller), axis.suffix, PROV.specializationOf, types=types
        )
        return id_

    def component_error(self, axis: quantities.SpatialAxis) -> str:
        id_ = f"{self.model.id(self.controller)}_err_{axis.suffix}"
        self.model.register_derived(
            id_, str(self.controller), f"err-{axis.suffix}", PROV.wasDerivedFrom
        )
        return id_

    def component_measured_derivative(self, axis: quantities.SpatialAxis) -> str:
        id_ = f"{self.model.id(self.controller)}_measured_derivative_{axis.suffix}"
        self.model.register_derived(
            id_,
            str(self.controller),
            f"measured-derivative-{axis.suffix}",
            PROV.wasDerivedFrom,
        )
        return id_

    def pose_evaluator(self) -> str:
        id_ = f"eval_pose_diff_{self.model.id(self.controller)}"
        self.model.register_derived(
            id_, str(self.controller), "eval-pose-diff", PROV.wasDerivedFrom
        )
        return id_

    def pose_difference(self) -> str:
        id_ = f"pose_diff_{self.model.id(self.controller)}"
        self.model.register_derived(
            id_,
            str(self.controller),
            "pose-diff",
            PROV.wasDerivedFrom,
            types=(GEOM_COORD.PoseDifferenceCoordinate,),
        )
        return id_


CONTROLLER_TYPES = (
    CSTR_HDL.ImpedanceController,
    CSTR_HDL.ProportionalIntegralDerivative,
    CSTR_HDL_EXT.FeedForwardController,
)
TARGET_TYPES = (GEOM_COORD.PoseCoordinate, KC_STAT.JointPositionCoordinate)


class ControlDirections(NamedTuple):
    """What one controller's constraint contributes to its solver: the Cartesian directions, the
    view they are taken in, the shared norm its error is divided by, and the frame its gradient is
    stated in. Only an expression constraint sets the last two.
    """

    axes: tuple
    view: URIRef | None = None
    gradient_norm: URIRef | None = None
    gradient_frame: URIRef | None = None


# a commutative operation repeats one operand predicate
EXPRESSION_OPERATIONS = {
    ALGO_EXT.Addition: ("add", (ALGO_EXT["in"],)),
    ALGO_EXT.Subtraction: ("subtract", (ALGO_EXT["minuend"], ALGO_EXT["subtrahend"])),
    ALGO_EXT.Multiplication: ("multiply", (ALGO_EXT["in"],)),
    ALGO_EXT.Division: ("divide", (ALGO_EXT["dividend"], ALGO_EXT["divisor"])),
}


def expression_operation(graph, node):
    """The arithmetic operation writing `node`, as `(name, operands)`, or None when `node` is an
    ordinary quantity nothing computes.
    """
    written = [
        (op, kinds)
        for op in graph.subjects(ALGO_EXT.out, node)
        if (kinds := get_node_types(graph, op) & EXPRESSION_OPERATIONS.keys())
    ]
    if not written:
        return None
    if len(written) > 1 or len(written[0][1]) > 1:
        raise ConstraintViolation(
            "control",
            f"'{node}' is written by {len(written)} arithmetic operations -- an expression node "
            "has one operation of one kind",
        )
    op, (type_,) = written[0]
    name, predicates = EXPRESSION_OPERATIONS[type_]
    if len(predicates) == 1:
        return name, list(graph.objects(op, predicates[0]))
    return name, [graph.value(op, predicate) for predicate in predicates]


def expression_subspace(model, node) -> str | None:
    """The half an expression's moved terms lie in, read off the first one it reaches: `distance`
    along a line, `rotation` about an axis; None where nothing under NODE moves.

    The model states one half per controlled expression, so the first term speaks for all.
    """
    graph = model.graph
    operation = expression_operation(graph, node)
    if operation is not None:
        return next(
            (half for operand in operation[1] if (half := expression_subspace(model, operand))),
            None,
        )
    subspace = operator_gradient(model, node)[1]
    if subspace is not None:
        return subspace
    view = quantities.view_of(graph, node)
    if view is None:
        return None
    subspace_node = graph.value(view, MAP.subspace)
    angular = subspace_node is not None and quantities.subspace(subspace_node) == Subspace.Angular
    return SUBSPACE_BY_GRADIENT_OPERATOR[GEOM_OP["angle"] if angular else GEOM_OP["distance"]]


def view_axes(model, controller, constraint, view_node, target_node, *, subspace=None, axis=None):
    """The Cartesian directions one view of a driven quantity contributes to `controller`.

    Every branch of the axis decision asks the same question of one view; an expression asks it
    once per measured leaf instead of once for the whole constraint. `subspace`/`axis` name the
    half a quantity is driven in when it has no view to read them off, and are ignored otherwise.
    """
    graph = model.graph
    target = target_node
    if view_node is not None:
        target = graph.value(view_node, MAP.superobject)
        subspace_term = graph.value(view_node, MAP.subspace)
        # the axis decision reads the map term's local name
        if subspace_term is not None and subspace_term not in MAP and subspace_term not in MAP_EXT:
            raise ConstraintViolation(
                "control", f"view '{model.id(view_node)}' selects '{subspace_term}', no map subspace"
            )
        subspace = local_name(subspace_term) if subspace_term is not None else None
        axis_term = graph.value(view_node, MAP.axis)
        if axis_term is not None and axis_term not in quantities.AXIS_BY_TERM:
            raise ConstraintViolation(
                "control", f"view '{model.id(view_node)}' selects '{axis_term}', no map axis"
            )
        axis = local_name(axis_term) if axis_term is not None else None
    command_type = graph.value(controller, APP["command-type"])
    controller_types = get_node_types(graph, controller)
    target_types = get_node_types(graph, target)

    return quantities.spatial_axes(
        controller_type=next(
            (type_ for type_ in CONTROLLER_TYPES if type_ in controller_types), None
        ),
        subspace=subspace,
        axis=axis,
        command_type=str(command_type) if command_type is not None else None,
        relation=(
            CSTR.EqualityConstraint
            if CSTR.EqualityConstraint in get_node_types(graph, constraint)
            else None
        ),
        target_type=next((type_ for type_ in TARGET_TYPES if type_ in target_types), None),
    )


# a distance moves along its gradient, an angle turns about it
SUBSPACE_BY_GRADIENT_OPERATOR = {GEOM_OP["distance"]: "distance", GEOM_OP["angle"]: "rotation"}


def operator_gradient(model, quantity):
    """`(gradient, subspace, moment, norm)`: the direction `quantity` is driven along, the
    subspace that row sits in, its angular companion, and the shared norm its error is divided by.

    Written by the operator that writes the scalar itself; for a direction pair held off zero,
    whose angle comes from a `PlanarAngleFromDirections` with no gradient output of its own, by the
    `AngleGradientFromDirections` op paired with it; for a `PoseToLinearDistance`, which writes no
    gradient either, by the `PoseToDirection` reading the same pose; for a speed along a direction,
    by the direction its `TwistToLinearVelocityAlong` reads. A controlled expression's top
    operator names the unit gradient its terms combine to, and the division writing that unit
    names the norm it divided by; a geometric operator's gradient is unit already, so it has none.
    """
    graph = model.graph
    written = [
        (op, subspace)
        for predicate, subspace in SUBSPACE_BY_GRADIENT_OPERATOR.items()
        for op in graph.subjects(predicate, quantity)
        if (op, GEOM_OP_EXT["gradient"], None) in graph
    ]
    expression = [
        op
        for op in graph.subjects(ALGO_EXT.out, quantity)
        if (op, GEOM_OP_EXT["gradient"], None) in graph
    ]
    if len(written) + len(expression) > 1:
        raise ConstraintViolation(
            "control",
            f"'{quantity}' is written by {len(written) + len(expression)} operators with a "
            "gradient -- one writes it",
        )
    if expression:
        op = expression[0]
        gradient = graph.value(op, GEOM_OP_EXT["gradient"])
        return (
            gradient,
            expression_subspace(model, quantity),
            graph.value(op, GEOM_OP_EXT["gradient-moment"]),
            graph.value(graph.value(predicate=ALGO_EXT.out, object=gradient), ALGO_EXT.divisor),
        )
    if written:
        op, subspace = written[0]
        return (
            graph.value(op, GEOM_OP_EXT["gradient"]),
            subspace,
            graph.value(op, GEOM_OP_EXT["gradient-moment"]),
            None,
        )
    op = alignment_op(model, GEOM_OP_EXT.AngleGradientFromDirections, quantity)
    if op is not None:
        return (
            graph.value(op, GEOM_OP_EXT["gradient"]),
            SUBSPACE_BY_GRADIENT_OPERATOR[GEOM_OP["angle"]],
            None,
            None,
        )
    # the distance a pose's position spans grows along the direction read off the same pose
    distance_op = ensure_one_typed_subject_uri(
        graph, quantity, GEOM_OP.distance, GEOM_OP.PoseToLinearDistance
    )
    if distance_op is not None:
        pose = graph.value(distance_op, GEOM_OP.pose)
        directions = {
            op
            for op in graph.subjects(GEOM_OP.pose, pose)
            if (op, RDF.type, GEOM_OP.PoseToDirection) in graph
        }
        if len(directions) > 1:
            raise ConstraintViolation(
                "control",
                f"{len(directions)} 'PoseToDirection' ops read the pose of '{quantity}' -- one "
                "pairs with its distance",
            )
        if directions:
            return (
                graph.value(directions.pop(), GEOM_OP.direction),
                SUBSPACE_BY_GRADIENT_OPERATOR[GEOM_OP["distance"]],
                None,
                None,
            )
    # a speed along a direction grows along that direction
    along_op = ensure_one_typed_subject_uri(
        graph, quantity, GEOM_OP_EXT["along-speed"], GEOM_OP_EXT.TwistToLinearVelocityAlong
    )
    if along_op is not None:
        return (
            graph.value(along_op, GEOM_OP.direction),
            SUBSPACE_BY_GRADIENT_OPERATOR[GEOM_OP["distance"]],
            None,
            None,
        )
    return None, None, None, None


def authored_controller_axes(model) -> dict:
    """Cartesian directions per authored controller, derived only from authored facts."""
    graph = model.graph
    speed_by_direction = {
        graph.value(op, GEOM_OP["direction"]): graph.value(op, GEOM_OP_EXT["along-speed"])
        for op in graph.subjects(RDF.type, GEOM_OP_EXT.TwistToLinearVelocityAlong)
    }
    projections = {}
    for frame in graph.subjects(RDF.type, GEOM_OP_EXT.PathTangentFrame):
        roles = {
            role: graph.value(frame, GEOM_OP_EXT[role])
            for role in ("tangent", "normal-a", "normal-b")
        }
        roles["along-speed"] = speed_by_direction.get(roles["tangent"])
        projections[graph.value(frame, GEOM_OP_EXT.path)] = roles
    result = {}
    for controller in set(graph.objects(None, CSTR_HDL.controllers)):
        constraint = graph.value(controller, CSTR_HDL.constraint)
        quantity = graph.value(constraint, CSTR.quantity) if constraint is not None else None
        if constraint is None or quantity is None:
            continue
        result[controller] = controller_directions(
            model, controller, constraint, quantity, projections
        )

    return result


def controller_directions(
    model, controller, constraint, quantity, projections: dict
) -> ControlDirections:
    """The directions one authored controller drives, by the first authored fact that states them.

    In order: a rotation alignment with a full reference axis, a path-following constraint, an
    operator gradient, and last the view the quantity is read through.

    Raises:
        ConstraintViolation: a path constraint drives none of its path's outputs, or the quantity
            is an expression that names no gradient.
    """
    graph = model.graph
    view = quantities.view_of(graph, quantity)
    subspace = graph.value(view, MAP.subspace) if view is not None else None
    rotation_op = alignment_op(model, GEOM_OP_EXT.RotationVectorFromDirections, quantity)
    if rotation_op is not None:
        reference = graph.value(rotation_op, GEOM_OP.in2)
        components = [graph.value(reference, GEOM_COORD[axis]) for axis in "xyz"]
        stated = [
            index for index, value in enumerate(components)
            if value is not None and float(value) != 0.0
        ]
        # the error is orthogonal to the reference: an axis-aligned one frees exactly its axis
        if all(value is not None for value in components) and len(stated) == 1:
            free = stated[0]
            return ControlDirections(
                tuple(
                    quantities.SpatialAxis(
                        subspace=quantities.Subspace.Angular, axis=axis, direction=None
                    )
                    for index, axis in enumerate("xyz")
                    if index != free
                ),
                view,
            )
        if all(value is not None for value in components):
            return ControlDirections(quantities.ANGULAR_AXES, view)
    path = graph.value(constraint, GEOM_OP_EXT.path)
    if path is not None:
        # tangent is timing; the normals hold the frame on the path
        outputs = projections[path]
        if quantity == outputs["along-speed"]:
            axes = (quantities.SpatialAxis(Subspace.Linear, "tangent", outputs["tangent"]),)
        elif subspace == MAP_EXT.position:
            axes = (
                quantities.SpatialAxis(Subspace.Linear, "normal_a", outputs["normal-a"]),
                quantities.SpatialAxis(Subspace.Linear, "normal_b", outputs["normal-b"]),
            )
        elif subspace == MAP_EXT.orientation:
            axes = quantities.ANGULAR_AXES
        else:
            raise ConstraintViolation(
                "control",
                f"Path-following constraint on '{quantity}' must control the speed along the "
                "path, its position, or its orientation.",
            )
        return ControlDirections(axes, view)
    gradient, gradient_subspace, moment, norm = operator_gradient(model, quantity)
    if gradient is not None:
        # recomputed every cycle, so the row names the shared vector
        axes = view_axes(
            model,
            controller,
            constraint,
            None,
            quantity,
            subspace=gradient_subspace,
            axis="gradient",
        )
        return ControlDirections(
            tuple(replace(axis, direction=gradient, moment=moment) for axis in axes),
            None,
            norm,
            graph.value(gradient, GEOM_COORD["as-seen-by"]),
        )
    if expression_operation(graph, quantity) is not None:
        raise ConstraintViolation(
            "control",
            f"controller '{model.id(controller)}' drives an expression that names no "
            "gradient -- there is no direction to drive it along",
        )
    return ControlDirections(view_axes(model, controller, constraint, view, quantity), view)


@dataclass(frozen=True)
class ControllerDerivation:
    """The authored facts one controller's solver IR is derived from."""

    handler: URIRef
    motion: URIRef
    controller: URIRef
    solver: URIRef
    constraint: URIRef
    quantity: URIRef
    view: URIRef | None
    axes: tuple[quantities.SpatialAxis, ...]
    # error = gradient_norm * error along the driven direction
    gradient_norm: URIRef | None = None
    gradient_frame: URIRef | None = None
    command_type: str = ""
    # target: the view's superobject, else the quantity
    target: URIRef | None = None
    commands_moment: bool = False
    # line of action and moment axis
    gradients: tuple[URIRef, ...] = ()


@dataclass(frozen=True)
class SolverDerivationContext:
    """Immutable indexes for solver expansion, built once before any IR record is emitted.

    Carries the model rather than threading it through six signatures: every site that mints a
    derived id reaches the context, and those are the only places the parent node is still known.
    """

    model: Model
    motion_by_handler: dict
    controllers_by_handler: dict
    solvers_by_handler: dict
    controllers_by_solver: dict
    algorithm_by_solver: dict
    joint_impedance_by_handler: dict = field(default_factory=dict)
    _derived: dict = field(default_factory=dict, compare=False, repr=False)

    def controllers_for(self, plan: ControllerDerivation) -> tuple:
        """The derived per-axis controllers for one authored controller, computed once.

        Memoized so every consumer sees the same records: the controller dataclasses compare by
        identity, and a motion, its handler and the telemetry rows must agree on which object
        each id names.
        """
        if plan not in self._derived:
            self._derived[plan] = (
                tuple(derived_controller(self.model, self, plan, axis) for axis in plan.axes)
                if len(plan.axes) > 1
                else (derived_controller(self.model, self, plan),)
            )
        return self._derived[plan]


def check_solver_axes(solver, family: SolverFamily, plans: list) -> None:
    """Reject controllers a solver's family cannot run.

    Raises:
        ConstraintViolation: the solver only reads its chain, repeats an axis its family needs
            distinct, or has more axes than its family supports.
    """
    if family.read_only:
        raise ConstraintViolation(
            "solver",
            f"Solver '{solver}' only reads its chain, but controller "
            f"'{plans[0].controller}' drives it.",
        )
    # moment axes are f_ext directions, not solver rows
    axes = [axis for plan in plans if not plan.commands_moment for axis in plan.axes]
    if family.axes_must_be_distinct:
        duplicates = [axis for axis, count in collections.Counter(axes).items() if count > 1]
        if duplicates:
            rendered = ", ".join(f"{axis.subspace}.{axis.axis}" for axis in duplicates)
            raise ConstraintViolation(
                "solver", f"{family.name} solver '{solver}' repeats acceleration axis: {rendered}."
            )
    if family.max_axes is not None and len(axes) > family.max_axes:
        raise ConstraintViolation(
            "solver",
            f"{family.name} solver '{solver}' has {len(axes)} axes; at most "
            f"{family.max_axes} are supported.",
        )


def check_handler_domains(model, handler, plans: tuple, algorithms: dict) -> None:
    """Reject a handler that drives one domain, force or pose, with both ACHD and RNE.

    Raises:
        ConstraintViolation: the handler's ACHD and RNE controllers share a domain.
    """
    domains = collections.defaultdict(set)
    for plan in plans:
        command = plan.command_type
        subspace = model.graph.value(plan.view, MAP.subspace) if plan.view else None
        domains[algorithms[plan.solver].name].add(
            "force"
            if command in {"Force", "Torque"} or subspace in {MAP.force, MAP.torque}
            else "pose"
        )
    overlap = domains["ACHD"] & domains["RNE"]
    if overlap:
        raise ConstraintViolation(
            "solver",
            f"Handler '{handler}' assigns ACHD and RNE to the same domain(s): "
            f"{', '.join(overlap)}.",
        )


def input_controllers(graph, solver: URIRef) -> set:
    """The controllers a solver's constraint and force specifications derive from."""
    specifications = (
        SLV["acceleration-constraint"] | SLV["joint-force"] | SLV["cartesian-force"]
    )
    return {
        source
        for source in graph.objects(
            solver, SLV["motion-drivers"] / specifications / PROV.wasDerivedFrom
        )
        if (source, CSTR_HDL_EXT.solver, None) in graph
    }


def is_log_only(graph, solver: URIRef) -> bool:
    """Whether a solver is computed and logged but commands nothing: its inputs come from
    controllers, and every one of them is routed to another solver."""
    controllers = input_controllers(graph, solver)
    return bool(controllers) and not any(
        (controller, CSTR_HDL_EXT.solver, solver) in graph for controller in controllers
    )


def solver_derivation_context(model) -> SolverDerivationContext:
    """Resolve controller ownership and command shape, before any solver node is generated.

    The handlers are keyed in their `app:order`, the one order solvers and motions are built in.

    Raises:
        ConstraintViolation: a controller lacks its solver, constraint or quantity, or a handler's
            controllers cannot be assigned to solvers that can run them.
    """
    graph = model.graph
    axes_by_controller = authored_controller_axes(model)
    motion_by_handler = {}
    by_handler = {}
    by_solver = collections.defaultdict(list)
    joint_impedances = {}
    for handler in sorted(
        graph.subjects(RDF.type, CSTR_HDL.ConstraintHandler),
        key=lambda node: int(graph.value(node, APP.order).value),
    ):
        motion = ensure_one_obj_uri(graph, handler, CSTR_HDL.motion)
        if motion is None:
            raise ConstraintViolation(
                "control", f"Constraint handler '{handler}' is missing its motion."
            )
        motion_by_handler[handler] = motion
        authored = sorted(
            set(graph.objects(handler, CSTR_HDL.controllers)),
            key=lambda node: int(graph.value(node, APP.order).value),
        )
        plans = []
        for controller in authored:
            solver = ensure_one_obj_uri(graph, controller, CSTR_HDL_EXT.solver)
            constraint = ensure_one_obj_uri(graph, controller, CSTR_HDL.constraint)
            quantity = (
                ensure_one_obj_uri(graph, constraint, CSTR.quantity)
                if constraint is not None
                else None
            )
            if solver is None or constraint is None or quantity is None:
                raise ConstraintViolation(
                    "control",
                    f"Authored controller '{controller}' needs explicit solver, constraint, "
                    "and constraint quantity relations.",
                )
            if solver_algorithm(model, solver).name == "IPK":
                joint_impedances[(handler, solver)] = controller
                continue
            directions = axes_by_controller[controller]
            view = directions.view
            command_type = str(graph.value(controller, APP["command-type"]) or "")
            target = graph.value(view, MAP.superobject) if view is not None else quantity
            plan = ControllerDerivation(
                handler,
                motion,
                controller,
                solver,
                constraint,
                quantity,
                view,
                directions.axes,
                directions.gradient_norm,
                directions.gradient_frame,
                command_type=command_type,
                target=target,
                # a torque on a Cartesian quantity is an `f_ext` couple, not a solver row
                commands_moment=command_type == "Torque"
                and KC_STAT.JointPositionCoordinate not in get_node_types(graph, target),
                gradients=tuple(
                    gradient
                    for op in graph.subjects(ALGO_EXT.out, quantity)
                    for predicate in (GEOM_OP_EXT.gradient, GEOM_OP_EXT["gradient-moment"])
                    if (gradient := graph.value(op, predicate)) is not None
                ),
            )
            plans.append(plan)
            by_solver[solver].append(plan)
        by_handler[handler] = tuple(plans)
        for solver in graph.objects(handler, CSTR_HDL_EXT["runs-solver"]):
            if is_log_only(graph, solver):
                controllers = input_controllers(graph, solver)
                by_solver[solver] = [plan for plan in plans if plan.controller in controllers]

    solver_nodes = set(by_solver) | set(graph.subjects(RDF.type, SLV.SolverWithInputAndOutput))
    algorithms = {solver: solver_algorithm(model, solver) for solver in solver_nodes}

    for solver, plans in by_solver.items():
        check_solver_axes(solver, algorithms[solver], plans)

    for handler, plans in by_handler.items():
        check_handler_domains(model, handler, plans, algorithms)

    return SolverDerivationContext(
        model=model,
        motion_by_handler=motion_by_handler,
        controllers_by_handler=by_handler,
        solvers_by_handler={
            handler: tuple(graph.objects(handler, CSTR_HDL_EXT["runs-solver"]))
            for handler in by_handler
        },
        controllers_by_solver={node: tuple(plans) for node, plans in by_solver.items()},
        algorithm_by_solver=algorithms,
        joint_impedance_by_handler=joint_impedances,
    )


def derived_quantity(id_: str, kind: URIRef, unit: URIRef) -> Quantity:
    """A runtime scalar the model implies rather than authors, of a QUDT kind and unit."""
    return Quantity(
        id_,
        QuantityKind(identifier(local_name(kind)), str(kind)),
        Unit(identifier(local_name(unit)), str(unit)),
        None,
        provenance=Provenance(),
    )


def controller_signal_id(model, context, plan) -> tuple[str, bool]:
    """The scalar output id a controller writes, from its authored command type.

    The id is registered here because this is where it is minted, and the only place that knows
    which of the forms below it took -- and so what the signal derives from. An acceleration
    payload is the id the controller's one acceleration driver mints for its axis.

    Returns:
        the id, and whether it was minted as a joint torque command
    """
    graph = model.graph
    controller_id = model.id(plan.controller)
    types = get_node_types(graph, plan.controller)
    command_type = plan.command_type

    authored = graph.value(plan.controller, CSTR_HDL["control-signal"])
    if authored is not None:
        return model.id(authored), False
    target = plan.target
    family = context.algorithm_by_solver[plan.solver]
    signal_id = None
    joint_torque = False
    if plan.commands_moment:
        signal_id = f"moment_{controller_id}"
    # only a command straight to a device is named `cmd_`
    elif CSTR_HDL.ImpedanceController in types or command_type == "Force":
        signal_id = f"force_{controller_id}"
    elif CSTR_HDL_EXT.FeedForwardController in types and family.payload_field != "velocity":
        signal_id = f"cmd_{controller_id}"
    elif command_type == "Torque" and KC_STAT.JointPositionCoordinate in get_node_types(
        graph, target
    ):
        signal_id = f"tau_{controller_id}"
        joint_torque = True
    if signal_id is not None:
        model.register_derived(signal_id, str(plan.controller), "output", PROV.wasDerivedFrom)
        return signal_id, joint_torque
    if family.driver_field is None:
        raise ConstraintViolation(
            "solver", f"Solver '{plan.solver}' does not accept acceleration signals."
        )
    if not plan.axes:
        raise ConstraintViolation(
            "controller", f"'{plan.controller}' drives no axis for its acceleration to act along"
        )

    return driver_constraint(model, plan.controller, plan.axes[0])[1], False


def axis_error(ids: SolverIdFactory, axis: quantities.SpatialAxis) -> Quantity:
    """The per-axis component of a pose difference the controller drives to zero."""
    linear = axis.subspace == Subspace.Linear
    return derived_quantity(
        ids.component_error(axis),
        NS_MM_QUDT_QTY["Length" if linear else "Angle"],
        NS_MM_QUDT_UNIT["M" if linear else "RAD"],
    )


def axis_derivative(ids: SolverIdFactory, axis: quantities.SpatialAxis) -> Quantity:
    """The per-axis component of the measured velocity feeding a derivative term."""
    linear = axis.subspace == Subspace.Linear
    return derived_quantity(
        ids.component_measured_derivative(axis),
        NS_MM_QUDT_QTY["LinearVelocity" if linear else "AngularVelocity"],
        NS_MM_QUDT_UNIT["M-PER-SEC" if linear else "RAD-PER-SEC"],
    )


def axis_view(model, superobject, subobject, axis: quantities.SpatialAxis) -> View:
    return View(
        f"view_{subobject.id}",
        superobject,
        subobject,
        axis.subspace,
        quantities.AXIS_BY_NAME.get(axis.frame_axis) if axis.frame_axis is not None else None,
        direction=(
            quantities.direction(model, axis.direction) if axis.direction is not None else None
        ),
    )


SATURATION_BOUNDS = (
    ALGO_EXT["maximum-absolute-value"],
    ALGO_EXT["lower-bound"],
    ALGO_EXT["upper-bound"],
)


def saturation_bounds(model, node) -> list:
    """The maximum-absolute, lower and upper bound a saturation states, None where it states none."""
    bounds = []
    for predicate in SATURATION_BOUNDS:
        bound = model.graph.value(node, predicate)
        bounds.append(quantities.quantity(model, bound) if bound is not None else None)
    return bounds


def saturation_for_signal(model, node, signal) -> Saturation | None:
    if node is None:
        return None
    return Saturation(model.id(node), signal, *saturation_bounds(model, node))


def whole_controller_signal(model, context, plan, types):
    """The control signal a scalar (non-per-axis) controller writes."""
    graph = model.graph
    signal_id, joint_torque = controller_signal_id(model, context, plan)
    command_type = plan.command_type
    if CSTR_HDL_EXT.FeedForwardController in types:
        return replace(
            quantities.quantity(model, plan.quantity),
            id=signal_id,
            value=None,
            provenance=Provenance(),
            reference_value=None,
        )
    if plan.commands_moment:
        return derived_quantity(signal_id, NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"])
    if CSTR_HDL.ImpedanceController in types or command_type == "Force":
        return derived_quantity(signal_id, NS_MM_QUDT_QTY["Force"], NS_MM_QUDT_UNIT["N"])
    signal = graph.value(plan.controller, CSTR_HDL["control-signal"])
    if joint_torque or (
        signal is not None
        and graph.value(signal, QUDT_SCHEMA.hasQuantityKind) == NS_MM_QUDT_QTY["Torque"]
    ):
        return derived_quantity(signal_id, NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"])
    family = context.algorithm_by_solver[plan.solver]
    if family.driver_field is not None and plan.axes:
        return family.payload(signal_id, plan.axes[0].subspace)

    return derived_quantity(
        signal_id, NS_MM_QUDT_QTY["AccelerationEnergy"], NS_MM_QUDT_UNIT["N-M2-PER-SEC2"]
    )


def derived_controller(model, context, plan, axis: quantities.SpatialAxis | None = None):
    """One controller record: per axis when the command is a pose, singular otherwise."""
    graph = model.graph
    ids = SolverIdFactory(model, plan.controller)
    types = get_node_types(graph, plan.controller)
    measured_source = graph.value(plan.controller, CSTR_HDL["measured-velocity"])
    if axis is not None:
        controller_id = ids.component_controller(axis)
        if plan.commands_moment:
            unit_vector = tuple(float(axis.axis == name) for name in "xyz")
            moments = [
                signal
                for signal in graph.objects(plan.controller, CSTR_HDL["control-signal"])
                for op in graph.subjects(RBDYN_OP_EXT.moment, signal)
                if get_coord_vectorxyz(ModelBase(graph.value(op, RBDYN_OP.direction), graph), graph)
                == unit_vector
            ]
            if len(moments) != 1:
                raise ConstraintViolation(
                    "controller",
                    f"'{plan.controller}' states {len(moments)} moment signals along {axis.suffix}",
                )
            signal = derived_quantity(
                model.id(moments[0]), NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"]
            )
        else:
            family = context.algorithm_by_solver[plan.solver]
            signal = family.payload(driver_constraint(model, plan.controller, axis)[1], axis.subspace)
        error = axis_error(ids, axis)
        measured_derivative = axis_derivative(ids, axis) if measured_source is not None else None
    else:
        controller_id = model.id(plan.controller)
        signal = whole_controller_signal(model, context, plan, types)
        error_node = graph.value(plan.controller, CSTR_HDL["error-signal"])
        error = quantities.quantity(model, error_node) if error_node is not None else None
        measured_derivative = (
            quantities.quantity(model, measured_source) if measured_source is not None else None
        )

    limits = set(graph.objects(plan.controller, ALGO_EXT.limits))
    integral_state = graph.value(plan.controller, CSTR_HDL_EXT["integral-state"])
    integral_limits = {
        node
        for node in limits
        if integral_state is not None and graph.value(node, ALGO_EXT["in"]) == integral_state
    }
    control_signals = set(graph.objects(plan.controller, CSTR_HDL["control-signal"]))
    unbound = {
        bounded
        for node in limits - integral_limits
        for bounded in graph.objects(node, ALGO_EXT["in"])
        if bounded not in control_signals
    }
    if unbound:
        raise ConstraintViolation(
            "control",
            f"controller '{model.id(plan.controller)}' states bounds on "
            f"{', '.join(model.id(bounded) for bounded in unbound)}, which is neither its control "
            "signal nor its integral state",
        )
    output_limits = {
        node
        for node in limits - integral_limits
        if signal.id in {model.id(bounded) for bounded in graph.objects(node, ALGO_EXT["in"])}
    }
    if len(output_limits) > 1 or len(integral_limits) > 1:
        raise ConstraintViolation(
            "control",
            f"controller '{model.id(plan.controller)}' states {len(output_limits)} output bounds "
            f"on '{signal.id}' and {len(integral_limits)} integral bounds -- it states at most one "
            "of each",
        )
    # a bound on several signals is a norm, and bounds on several axes of one subspace share a
    # scale: the solver's driver applies both to all their signals at once
    member_subspace = subspace_by_signal(graph)
    single = {
        node: bounded[0]
        for node in limits - integral_limits
        if len(bounded := list(graph.objects(node, ALGO_EXT["in"]))) == 1
    }
    output_limit = next((node for node in output_limits if node in single), None)
    if output_limit is not None and any(
        member_subspace.get(bounded) is not None
        and member_subspace.get(bounded) == member_subspace.get(single[output_limit])
        for node, bounded in single.items()
        if node != output_limit
    ):
        output_limit = None
    output_saturation = saturation_for_signal(model, output_limit, signal)
    integral_saturation = saturation_for_signal(model, next(iter(integral_limits), None), signal)
    # the logged verdict must match the monitor's
    band = graph.value(plan.constraint, CSTR_EXT["tolerance"])
    tolerance_id = model.id(band) if band is not None else ""
    gradient_norm = model.id(plan.gradient_norm) if plan.gradient_norm is not None else None

    if CSTR_HDL.ProportionalIntegralDerivative in types:
        decay = graph.value(plan.controller, CSTR_HDL["decay-rate"])

        return PIDController(
            id=controller_id,
            control_signal=signal,
            error_signal=error,
            measured_derivative=measured_derivative,
            proportional_gain=quantities.required_float(
                model, plan.controller, CSTR_HDL["proportional-gain"]
            ),
            integral_gain=quantities.required_float(
                model, plan.controller, CSTR_HDL["integral-gain"]
            ),
            derivative_gain=quantities.required_float(
                model, plan.controller, CSTR_HDL["derivative-gain"]
            ),
            decay_rate=decay.value if CSTR_HDL.DecayingIntegralTerm in types else None,
            output_saturation=output_saturation,
            integral_saturation=integral_saturation,
            tolerance_id=tolerance_id,
            gradient_norm=gradient_norm,
            constraint=model.id(plan.constraint),
            constraint_uri=str(plan.constraint),
        )
    if CSTR_HDL.ImpedanceController in types:
        return ImpedanceController(
            id=controller_id,
            control_signal=signal,
            error_signal=error,
            stiffness=quantities.required_float(model, plan.controller, CSTR_HDL.stiffness),
            damping=quantities.required_float(model, plan.controller, CSTR_HDL.damping),
            integral_gain=quantities.optional_float(
                model, plan.controller, CSTR_HDL["integral-gain"]
            ),
            output_saturation=output_saturation,
            tolerance_id=tolerance_id,
            gradient_norm=gradient_norm,
            constraint=model.id(plan.constraint),
            constraint_uri=str(plan.constraint),
        )
    reference_node = graph.value(plan.controller, CSTR_HDL_EXT["reference-signal"])

    return FeedForwardController(
        id=controller_id,
        control_signal=signal,
        reference_signal=(
            quantities.quantity(model, reference_node) if reference_node is not None else None
        ),
        output_saturation=output_saturation,
        tolerance_id=tolerance_id,
        constraint=model.id(plan.constraint),
        constraint_uri=str(plan.constraint),
    )


SUBSPACE_BY_CONSTRAINT_TERM = {
    SLV["linear-acceleration"]: Subspace.Linear,
    SLV["angular-acceleration"]: Subspace.Angular,
    MAP["linear-velocity"]: Subspace.Linear,
    MAP["angular-velocity"]: Subspace.Angular,
}
CONSTRAINT_PAYLOADS = (SLV["acceleration-energy"], SLV.velocity)


def subspace_by_signal(graph) -> dict:
    """The subspace each control signal drives, from the constraint member that carries it."""
    return {
        signal: graph.value(member, SLV.subspace)
        for payload in CONSTRAINT_PAYLOADS
        for member, signal in graph.subject_objects(payload)
    }


def driver_constraint(model, controller: URIRef, axis: quantities.SpatialAxis) -> tuple[str, str]:
    """The ids of the member of CONTROLLER's constraint specification that drives AXIS, and of the
    control signal it carries: the member aligned with AXIS's frame axis, or acting along the
    direction AXIS is recomputed from.

    Raises:
        ConstraintViolation: not exactly one member drives the axis.
    """
    graph = model.graph
    members = [
        member
        for specification in graph.subjects(PROV.wasDerivedFrom, controller)
        for member in graph.objects(specification, SLV.constraints)
        if SUBSPACE_BY_CONSTRAINT_TERM.get(graph.value(member, SLV.subspace)) == axis.subspace
        and (
            graph.value(member, SLV.axis) == SLV[axis.frame_axis]
            if axis.frame_axis is not None
            else str(graph.value(member, GEOM_EXT.direction)) == str(axis.direction)
        )
    ]
    if len(members) != 1:
        raise ConstraintViolation(
            "solver",
            f"'{model.id(controller)}' states {len(members)} constraints driving {axis.suffix} -- "
            "each driven axis is one member of its constraint specification",
        )
    signal = next(
        value
        for predicate in CONSTRAINT_PAYLOADS
        if (value := graph.value(members[0], predicate)) is not None
    )
    return model.id(members[0]), model.id(signal)


def motion_drivers(model, context, solver: URIRef, chain) -> list:
    """A solver's drivers: the accelerations or velocities its controllers imply, the pose an
    IPK solver solves for, plus its authored forces.

    Parameters:
        solver: the `slv:SolverWithInputAndOutput` node whose drivers these are
        chain: the `ChainBinding` it runs on, which an IPK target must be the tip of

    Returns:
        one `MotionDrivers` record per authored `slv:motion-drivers` node
    """
    plans = context.controllers_by_solver.get(solver, ())
    family = context.algorithm_by_solver[solver]
    # `MotionDrivers.acceleration_constraint` has no default
    driver_slots = {"acceleration_constraint": [], "cartesian_acceleration": [], "cartesian_velocity": []}
    if family.driver_field is not None:
        for plan in plans:
            if plan.commands_moment:
                continue
            frame_node = (
                model.graph.value(plan.target, GEOM_COORD["as-seen-by"]) or plan.gradient_frame
            )
            frame = quantities.frame(model, frame_node) if frame_node is not None else None
            for axis in plan.axes:
                spec_id, payload_id = driver_constraint(model, plan.controller, axis)
                driver_slots[family.driver_field].append(
                    AccelerationConstraint(
                        id=spec_id,
                        subspace=axis.subspace,
                        axis=quantities.AXIS_BY_NAME.get(axis.frame_axis),
                        as_seen_by=frame,
                        direction=(
                            quantities.direction(model, axis.direction)
                            if axis.direction is not None
                            else None
                        ),
                        moment_direction=(
                            quantities.direction(model, axis.moment)
                            if axis.moment is not None
                            else None
                        ),
                        **{family.payload_field: family.payload(payload_id, axis.subspace)},
                    )
                )

    euclidean_norm = next(op for op in OPS_GENERIC if op.type_ == GEOM_OP_EXT.EuclideanNorm)
    norm_saturations = {
        model.id(limit): NormSaturation(
            model.id(limit),
            [model.id(signal) for signal in signals],
            euclidean_norm.function_step(
                model,
                model.graph.value(predicate=GEOM_OP_EXT["norm"], object=model.graph.value(limit, ALGO_EXT.norm)),
            )[0],
            quantities.quantity(model, model.graph.value(limit, ALGO_EXT["maximum-absolute-value"])),
        )
        for plan in plans
        for limit in model.graph.objects(plan.controller, ALGO_EXT.limits)
        if len(signals := list(model.graph.objects(limit, ALGO_EXT["in"]))) > 1
    }
    # bounds of one controller on several axes of one subspace, each its own: one shared scale
    member_subspace = subspace_by_signal(model.graph)
    axis_groups: dict[tuple, dict] = {}
    for plan in plans:
        for limit in model.graph.objects(plan.controller, ALGO_EXT.limits):
            bounded = list(model.graph.objects(limit, ALGO_EXT["in"]))
            if len(bounded) == 1 and (subspace := member_subspace.get(bounded[0])) is not None:
                axis_groups.setdefault((plan.controller, subspace), {})[bounded[0]] = limit
    axis_saturations = [
        AxisSaturation(
            model.id(next(iter(group.values()))),
            [model.id(signal) for signal in group],
            [
                quantities.quantity(model, model.graph.value(limit, ALGO_EXT["maximum-absolute-value"]))
                for limit in group.values()
            ],
        )
        for group in axis_groups.values()
        if len(group) > 1
    ]

    return [
        MotionDrivers(
            id=model.id(node),
            norm_saturations=list(norm_saturations.values()),
            axis_saturations=axis_saturations,
            cartesian_force=[
                cartesian_force_specification(model, force)
                for force in model.graph.objects(node, SLV["cartesian-force"])
            ],
            joint_force=joint_forces(model, context, solver, node, chain),
            handler=model.id(model.graph.value(node, PROV.wasDerivedFrom)),
            pose_target=(
                pose_target(model, context, solver, node, chain) if family.name == "IPK" else None
            ),
            acceleration_constraint=driver_slots["acceleration_constraint"],
            cartesian_acceleration=driver_slots["cartesian_acceleration"],
            cartesian_velocity=driver_slots["cartesian_velocity"],
        )
        for node in model.graph.objects(solver, SLV["motion-drivers"])
    ]


def velocity_ik(model, solver: URIRef, chain) -> VelocityIk | None:
    """The KDL method an IVK solver's composed types select, and its settings; None for the
    runtime's own solve.

    Raises:
        ConstraintViolation: damped least squares with a null-space projection, which KDL has no
            solver for, or a per-joint setting that does not name each chain joint once.
    """
    graph = model.graph
    types = get_node_types(graph, solver)
    if SLV_EXT.InverseVelocitySolver not in types:
        return None
    if SLV_EXT.DampedLeastSquares in types:
        if SLV_EXT.NullSpaceProjection in types:
            raise ConstraintViolation(
                "solver",
                f"solver '{model.id(solver)}' composes damped least squares with a null-space "
                "projection -- KDL projects into the null space of a pseudo-inverse only",
            )
        method = "wdls"
    else:
        method = "nso" if SLV_EXT.NullSpaceProjection in types else "pinv"
    stated = {}
    for key, setting in (
        ("singular-value-threshold", "singular_value_threshold"),
        ("damping-factor", "damping_factor"),
        ("gain", "posture_gain"),
    ):
        node = graph.value(solver, SLV_EXT[key])
        if node is not None:
            stated[setting] = float(graph.value(node, QUDT_SCHEMA.value))
    iterations = graph.value(solver, SLV_EXT["max-iterations"])
    if iterations is not None:
        stated["max_iterations"] = int(iterations)
    per_joint = {}
    chain_joints = {joint.iri for joint in chain.joints}
    for key in ("joint-space-weights", "target", "weights"):
        nodes = list(graph.objects(solver, SLV_EXT[key]))
        by_joint = {
            str(graph.value(node, KC_STAT["of-joint"])): float(graph.value(node, QUDT_SCHEMA.value))
            for node in nodes
        }
        if nodes and (len(nodes) != len(chain.joints) or set(by_joint) != chain_joints):
            raise ConstraintViolation(
                "solver",
                f"solver '{model.id(solver)}' states {key} for {len(nodes)} joints -- chain "
                f"'{chain.name}' articulates {[joint.name for joint in chain.joints]}, each once",
            )
        per_joint[key] = [by_joint[joint.iri] for joint in chain.joints] if nodes else []
    task_space_weights = graph.value(solver, SLV_EXT["task-space-weights"])
    return VelocityIk(
        method=method,
        task_space_weights=(
            [float(weight) for weight in Collection(graph, task_space_weights)]
            if task_space_weights is not None
            else []
        ),
        joint_space_weights=per_joint["joint-space-weights"],
        posture_target=per_joint["target"],
        posture_weights=per_joint["weights"],
        **stated,
    )


def pose_target(model, context, solver: URIRef, driver: URIRef, chain) -> PoseTarget:
    """What an IPK solver solves for in its handler's motion.

    The target is the pose its driver's pose constraint specification states; what is solved is
    the world pose the motion holds equal to it.

    Raises:
        ConstraintViolation: the driver states no single pose constraint, no world pose is held
            to its target, or the pose is not of the chain tip.
    """
    graph = model.graph
    handler = graph.value(driver, PROV.wasDerivedFrom)
    specifications = [
        specification
        for specification in graph.objects(driver, SLV["acceleration-constraint"])
        if (specification, RDF.type, SLV_EXT.PoseConstraintSpecification) in graph
    ]
    if len(specifications) != 1:
        raise ConstraintViolation(
            "solver",
            f"IPK solver '{model.id(solver)}' has {len(specifications)} pose constraint "
            f"specifications in handler '{model.id(handler)}' -- it solves for exactly one pose",
        )
    target = graph.value(specifications[0], SLV.constraints)
    held = {
        graph.value(graph.value(constraint, CSTR.quantity), MAP.superobject)
        for constraint in graph.objects(context.motion_by_handler[handler], MOT["while"])
        if graph.value(graph.value(constraint, CSTR["reference-value"]), MAP.superobject) == target
    }
    if len(held) != 1:
        raise ConstraintViolation(
            "solver",
            f"IPK solver '{model.id(solver)}' solves for '{model.id(target)}', which "
            f"{len(held)} world poses are held to in handler '{model.id(handler)}' -- exactly one is",
        )
    (measured,) = held
    of = quantities.pose(model, measured).of
    placement = chain.placement(of.uri) if of is not None else None
    if placement is None or placement["index"] != chain.tip_segment or placement["offset"] is not None:
        raise ConstraintViolation(
            "solver",
            f"IPK solver '{model.id(solver)}' solves for '{model.id(measured)}', which is not the "
            f"pose of its chain tip '{chain.tip}' -- inverse kinematics solves for the tip",
        )
    return PoseTarget(
        id=f"pose_target_{model.id(driver)}", measured=model.id(measured), reference=model.id(target)
    )


def set_alignment_band(model, rotation_function: dict | None, constraint) -> None:
    """Record the band a constraint states on its alignment's rotation-vector function.

    Raises:
        ConstraintViolation: another motion already banded the same alignment differently.
    """
    if rotation_function is None:
        return
    upper = model.graph.value(constraint, CSTR["upper-threshold"])
    band = model.id(upper) if upper is not None else None
    # the ops are shared across motions
    if "band" in rotation_function and rotation_function["band"] != band:
        raise ConstraintViolation(
            "constraint-handler",
            f"alignment '{rotation_function['id']}' is banded differently by two "
            f"motions ('{rotation_function['band']}' and '{band}'); state one band "
            "for it.",
        )
    rotation_function["band"] = band


def augment_functions(model, context, functions: dict, accesses: dict) -> None:
    """Replace the graph-expanded controller functions with the authored semantic derivations.

    In place, on the functions and what they read and write (`build_functions`): the controller
    nodes the operator walk found are removed, and one function per derived controller takes
    their place, plus the pose-difference evaluator a per-axis command needs.
    """
    graph = model.graph
    # a joint impedance runs inside the IPK solver
    for controller in context.joint_impedance_by_handler.values():
        functions.pop(model.id(controller), None)
        accesses.pop(model.id(controller), None)
    for plan in itertools.chain.from_iterable(context.controllers_by_handler.values()):
        functions.pop(model.id(plan.controller), None)
        accesses.pop(model.id(plan.controller), None)
        for controller in context.controllers_for(plan):
            functions.pop(controller.id, None)
            error = controller.error_signal
            reference = (
                controller.reference_signal
                if isinstance(controller, FeedForwardController)
                else None
            )
            derivative = (
                controller.measured_derivative if isinstance(controller, PIDController) else None
            )
            function = functions[controller.id] = {
                "id": controller.id,
                "type": "Controller",
                "error_signal": error.id if isinstance(error, Quantity) else None,
                "reference_signal": reference.id if isinstance(reference, Quantity) else None,
                "measured_derivative": derivative.id if derivative is not None else None,
                "control_signal": controller.control_signal.id,
                "gradient_norm": controller.gradient_norm,
            }
            accesses[controller.id] = {
                "read": {
                    port: [function[port]]
                    for port in (
                        "error_signal",
                        "reference_signal",
                        "measured_derivative",
                        "gradient_norm",
                    )
                    if function[port] is not None
                },
                "write": {"control_signal": [function["control_signal"]]},
            }
        if len(plan.axes) <= 1:
            continue
        # a banded alignment's op returns only the rotation beyond the cone
        rotation_op = alignment_op(model, GEOM_OP_EXT.RotationVectorFromDirections, plan.quantity)
        if rotation_op is not None:
            set_alignment_band(model, functions.get(model.id(rotation_op)), plan.constraint)
            continue
        target = plan.target
        reference = graph.value(plan.constraint, CSTR["reference-value"])
        reference_view = quantities.view_of(graph, reference)
        if reference_view is not None:
            reference = graph.value(reference_view, MAP.superobject)
        ids = SolverIdFactory(model, plan.controller)
        evaluator_id = ids.pose_evaluator()
        function = functions[evaluator_id] = {
            "id": evaluator_id,
            "type": "PoseDiffEvaluator",
            "in1": model.id(target),
            "in2": model.id(reference),
            "out": ids.pose_difference(),
            # unmaterialized axis views would read a never-written 0.0
            "errors": [ids.component_error(axis) for axis in plan.axes],
        }
        accesses[evaluator_id] = {
            "read": {"in1": [function["in1"]], "in2": [function["in2"]]},
            "write": {"out": [function["out"]]},
        }


def add_pose_errors_and_control_signals(model, context, data: list, views: dict) -> None:
    """Add the runtime quantities and views a pose command implies, without RDF materialization.

    In place, on both lists: the pose differences and their per-axis error and measured-derivative
    components, the views selecting each axis, and every controller's control signal.
    """
    graph = model.graph
    differences, errors, derivatives, signals = [], [], [], []
    derived_ids = set()
    for plan in itertools.chain.from_iterable(context.controllers_by_handler.values()):
        controllers = context.controllers_for(plan)
        signals.extend(controller.control_signal for controller in controllers)
        derived_ids.update(controller.control_signal.id for controller in controllers)
        if len(plan.axes) <= 1:
            continue
        ids = SolverIdFactory(model, plan.controller)
        rotation_op = alignment_op(model, GEOM_OP_EXT.RotationVectorFromDirections, plan.quantity)
        if rotation_op is not None:
            superobject = quantities.quantity(model, graph.value(rotation_op, GEOM_OP.out))
        else:
            target = plan.target
            superobject = PoseDifference(
                id=ids.pose_difference(),
                quantity_kind=[
                    QuantityKind("Angle", str(NS_MM_QUDT_QTY.Angle)),
                    QuantityKind("Length", str(NS_MM_QUDT_QTY.Length)),
                ],
                reference_point=Point(f"point_{ids.pose_difference()}_origin"),
                as_seen_by=quantities.frame(model, graph.value(target, GEOM_COORD["as-seen-by"])),
                unit=["M", "RAD"],
                provenance=Provenance(),
            )
            differences.append(superobject)
            derived_ids.add(superobject.id)
        measured_source = graph.value(plan.controller, CSTR_HDL["measured-velocity"])
        for axis in plan.axes:
            error = axis_error(ids, axis)
            errors.append(error)
            derived_ids.add(error.id)
            # re-inserted: position in `views` is the emission order
            if rotation_op is None:
                views.pop(error.id, None)
            views[error.id] = axis_view(model, superobject, error, axis)
            if measured_source is None:
                continue
            derivative = axis_derivative(ids, axis)
            derivatives.append(derivative)
            derived_ids.add(derivative.id)
            views.pop(derivative.id, None)
            views[derivative.id] = axis_view(
                model, quantities.velocity_twist(model, measured_source), derivative, axis
            )

    data[:] = [item for item in data if item.id not in derived_ids]
    wrench_index = next(
        (index for index, item in enumerate(data) if item.type == "Wrench"), len(data)
    )
    data[wrench_index:wrench_index] = differences
    data.extend(errors)
    data.extend(derivatives)
    data.extend(signals)


def annotate_controller_signals(controllers, functions: dict, evaluators=()) -> None:
    """Fold the measured and setpoint signal ids onto each controller record.

    Abstract ids only, taken from the error-evaluator function that feeds the controller; the C++
    access expression is the view's to render.
    """
    error_sources = {
        function["error"]: function
        for function in functions.values()
        if function.get("type") == "ErrorEvaluator" and function.get("error")
    }
    # a deduplicated constraint shares its id across motions
    sources_by_constraint = {
        constraint_id: function
        for evaluator in evaluators
        if evaluator.constraint is not None
        and (constraint_id := evaluator.constraint.id)
        and (function := functions.get(evaluator.id))
    }
    for controller in controllers:
        error = controller.error_signal
        error_id = error.id if isinstance(error, Quantity) else error
        source = error_sources.get(error_id)
        if source is None:
            # a feed-forward controller still logs its evaluator's values
            source = sources_by_constraint.get(controller.constraint)
            if source is not None and error is None and source.get("error"):
                controller.error_signal = source["error"]
        source = source or {}
        reference = (
            controller.reference_signal if isinstance(controller, FeedForwardController) else None
        )
        reference_id = reference.id if isinstance(reference, Quantity) else None
        setpoint_id = reference_id or source.get("reference_value")
        if source.get("quantity"):
            controller.measured_signal = source["quantity"]
        if setpoint_id:
            controller.setpoint_signal = setpoint_id


# a controller type absent here is stateless
PID_STATE_FIELDS = (
    StateField("error_integral", "Quantity", "error_integral"),
    StateField("previous_error", "Quantity", "previous_error"),
    StateField("first_sample", "Bool", "is_first_sample"),
)
CONTROLLER_STATE_FIELDS = {
    "ProportionalIntegralDerivative": PID_STATE_FIELDS,
    "ImpedanceController": PID_STATE_FIELDS,
}

# (step-call field, record field); order is the struct's field order
CONTROLLER_GAIN_FIELDS = {
    "ProportionalIntegralDerivative": (
        ("kp", "proportional_gain"),
        ("ki", "integral_gain"),
        ("kd", "derivative_gain"),
        ("decay_rate", "decay_rate"),
    ),
    "ImpedanceController": (
        ("stiffness", "stiffness"),
        ("damping", "damping"),
        ("integral_gain", "integral_gain"),
    ),
}


def add_controller_state(model, computation, algorithm_data: list, motions) -> None:
    """Give each stateful controller the D-blocks it keeps between ticks.

    A value the controller integrates is a runtime value like any other: without a slot it cannot
    be reported, and its step call has nowhere to keep it. The controller writes each, from what
    its control signal is computed from.
    """
    indexes = computation.indexes
    state_by_controller = {
        controller.id: CONTROLLER_STATE_FIELDS[controller.type]
        for motion in motions
        for controller in motion.controllers
        if controller.type in CONTROLLER_STATE_FIELDS
    }
    present = {item.id for item in algorithm_data}
    for function in computation.functions.values():
        fields = (
            state_by_controller.get(function["id"])
            if function.get("type") == "Controller"
            else None
        )
        if not fields:
            continue
        # a per-axis controller is itself derived
        parent = model.iri_of(function["id"])
        if parent is None:
            raise RuntimeError(
                f"controller internal state: '{function['id']}' has no IRI to derive from"
            )
        samples = []
        for state in fields:
            member_id = f"{function['id']}_{state.name}"
            if member_id not in present:
                present.add(member_id)
                algorithm_data.append(
                    DataValue(
                        id=member_id,
                        type=state.type,
                        role="controller_internal_state",
                        controller=function["id"],
                        state=state.name,
                    )
                )
            model.register_derived(member_id, parent, state.name, PROV.wasDerivedFrom)
            samples.append({"id": member_id, "getter": state.getter})
            indexes.function_output[member_id] = {function["id"]}
            indexes.function_input[member_id] = indexes.function_input[function["control_signal"]]
        function["internal_state_samples"] = samples
        computation.accesses[function["id"]]["write"]["internal_state_samples"] = [
            sample["id"] for sample in samples
        ]


def add_control_parameters(model, computation, algorithm_data: list, motions) -> None:
    """Give every authored control parameter a D-block the step call reads.

    A gain baked into a constructor can neither be reported nor vary; as a D-block it has a
    producer -- authored, so written once -- and is recorded once for the run.
    """
    controller_by_id = {
        controller.id: controller for motion in motions for controller in motion.controllers
    }
    present = {item.id for item in algorithm_data}
    for function in computation.functions.values():
        controller = controller_by_id.get(function.get("id"))
        # admittance parameters are already D-blocks
        if (
            function.get("type") != "Controller"
            or controller is None
            or controller.type not in CONTROLLER_GAIN_FIELDS
        ):
            continue
        gains = CONTROLLER_GAIN_FIELDS[controller.type]
        owner_id = function["id"]
        parent = model.iri_of(owner_id)
        if parent is None:
            raise RuntimeError(f"control parameter: '{owner_id}' has no IRI to derive from")
        reads = computation.accesses[owner_id]["read"]
        function["controller_type"] = controller.type
        function["gains"] = {}
        for name, source in gains:
            value = getattr(controller, source)
            member_id = f"{owner_id}_{name}"
            if member_id not in present:
                present.add(member_id)
                algorithm_data.append(
                    DataValue(
                        id=member_id,
                        type="Quantity",
                        value=float(value) if value is not None else 0.0,
                        role="control_parameter",
                        owner=owner_id,
                        parameter=name,
                    )
                )
            model.register_derived(member_id, parent, name, PROV.wasDerivedFrom)
            function["gains"][name] = member_id
            reads[f"gains.{name}"] = [member_id]
        # a bound left on the controller record never reaches the robot
        function["integral_saturation"] = (
            controller.integral_saturation if isinstance(controller, PIDController) else None
        )
        function["output_saturation"] = controller.output_saturation
        for bound in ("integral_saturation", "output_saturation"):
            for value, port in bound_ids(function[bound], bound):
                reads.setdefault(port, []).append(value)


def saturation(model, node) -> Saturation:
    """An authored `algo-ext:Saturation`: the signal it limits and the bounds it applies.

    Raises:
        ConstraintViolation: the node is not a Saturation.
    """
    return Saturation(
        model.id(node),
        quantities.quantity(model, model.graph.value(node, ALGO_EXT.out)),
        *saturation_bounds(model, node),
    )


def joint_forces(model, context, solver: URIRef, driver: URIRef, chain) -> list:
    """A driver's joint-space forces: the signal each applies and the joint it acts on, with the
    joint impedance commanding it inside an IPK solver.

    Raises:
        ConstraintViolation: a joint impedance does not command each joint of the chain once, or
            states no stiffness for one of them.
    """
    graph = model.graph
    impedance = context.joint_impedance_by_handler.get((graph.value(driver, PROV.wasDerivedFrom), solver))
    if impedance is not None:
        gains = {
            predicate: {
                graph.value(node, KC_STAT["of-joint"]): float(graph.value(node, QUDT_SCHEMA.value))
                for node in graph.objects(impedance, predicate)
            }
            for predicate in (CSTR_HDL.stiffness, CSTR_HDL.damping)
        }
    forces = []
    for node in graph.objects(driver, SLV["joint-force"]):
        signal = graph.value(node, SLV.force)
        joint = graph.value(node, SLV["attached-to"])
        controller = None
        if impedance is not None and (impedance, CSTR_HDL["control-signal"], signal) in graph:
            control_signal = quantities.quantity(model, signal)
            limit = next(
                (
                    limit
                    for limit in graph.objects(impedance, ALGO_EXT.limits)
                    if (limit, ALGO_EXT["in"], signal) in graph
                ),
                None,
            )
            controller = ImpedanceController(
                id=model.id(impedance),
                control_signal=control_signal,
                output_saturation=saturation_for_signal(model, limit, control_signal),
                stiffness=gains[CSTR_HDL.stiffness].get(joint),
                damping=gains[CSTR_HDL.damping].get(joint),
            )
        forces.append(
            JointForceSpecification(
                model.id(node),
                model.id(signal) if signal is not None else "",
                local_name(joint) if joint is not None else "",
                joint_iri=str(joint) if joint is not None else "",
                controller=controller,
            )
        )
    commanded = [force for force in forces if force.controller is not None]
    if impedance is not None and (
        len(commanded) != len(chain.joints)
        or {force.joint_iri for force in commanded} != {joint.iri for joint in chain.joints}
        or any(force.controller.stiffness is None for force in commanded)
    ):
        raise ConstraintViolation(
            "controller",
            f"joint impedance '{model.id(impedance)}' commands joints "
            f"{[force.joint_name for force in commanded]} -- chain '{chain.name}' articulates "
            f"{[joint.name for joint in chain.joints]}, each commanded once with its own stiffness",
        )
    return forces


def materialize_wrench_conversions(model, setups) -> list[URIRef]:
    """Re-express each applied wrench in the axes, and about the point, its consumer reads it in.

    An arm's external force goes to the attached segment's origin, in the chain root's axes for
    ACHD and the segment's own for RNE. A platform force only turns into the platform's axes: it
    is meant to act through the platform, not to pick up a moment arm. A perturbation turns into
    the world's axes.

    Parameters:
        setups: the assembly of each agent that drives a chain, by agent node

    Returns:
        the poses the conversions read, each relative and answered by the world model
    """
    graph = model.graph
    poses: dict[tuple, URIRef] = {}

    def convert(owner, name, operator, pose_of, wrench, point, axes) -> URIRef:
        """State OPERATOR turning WRENCH by the pose of the frames POSE_OF, (of, wrt)."""
        if pose_of not in poses:
            poses[pose_of] = model.derived_node(owner, f"{name}-pose")
            operations.emit_derived_pose(model, poses[pose_of], *pose_of)
        converted = model.derived_node(owner, f"{name}-wrench")
        operations.emit_derived_wrench(model, converted, point, axes)
        operations.convert(
            model, owner, name, RBDYN_OP, operator, poses[pose_of], wrench, converted
        )
        return converted

    applied = [
        (solver, spec)
        for solver, driver in graph.subject_objects(SLV["motion-drivers"])
        for spec in graph.objects(driver, SLV["cartesian-force"])
    ]
    for solver, spec in applied:
        authored = wrench = graph.value(spec, SLV.force)
        axes = graph.value(wrench, RBDYN_COORD["as-seen-by"])
        point = graph.value(wrench, RBDYN_COORD["of-wrench"] / RBDYN_ENT["reference-point"])
        platform_force = graph.value(solver, SLV.force)
        if platform_force is not None:
            target_axes = graph.value(platform_force, RBDYN_COORD["as-seen-by"])
        else:
            setup = setups.get(graph.value(solver, AGN["of-agent"]))
            if setup is None:
                continue
            attached = graph.value(spec, SLV["attached-to"])
            if (attached, RDF.type, GEOM_ENT.Frame) not in graph:
                attached = root_frame_of(attached, graph).id
            target_axes = (
                attached if solver_algorithm(model, solver).name == "RNE" else setup.root_frame
            )
            segment_origin = graph.value(attached, URI_GEOM_PRED_ORIGIN)
            if point != segment_origin:
                at_point = (
                    axes
                    if graph.value(axes, URI_GEOM_PRED_ORIGIN) == point
                    else ensure_one_typed_subject_uri(
                        graph, point, URI_GEOM_PRED_ORIGIN, GEOM_ENT.Frame
                    )
                )
                if axes != at_point:
                    wrench = convert(
                        spec,
                        "axes-to-reference",
                        RBDYN_OP.RotateWrenchToProximalWithPose,
                        (axes, at_point),
                        wrench,
                        point,
                        at_point,
                    )
                wrench = convert(
                    spec,
                    "reference-to-segment",
                    RBDYN_OP.TransformWrenchToProximal,
                    (at_point, attached),
                    wrench,
                    segment_origin,
                    attached,
                )
                axes, point = attached, segment_origin
        if axes != target_axes:
            wrench = convert(
                spec,
                "axes-to-solver",
                RBDYN_OP.RotateWrenchToProximalWithPose,
                (axes, target_axes),
                wrench,
                point,
                target_axes,
            )
        if wrench != authored:
            graph.remove((spec, SLV.force, authored))
            model.derived.add((spec, SLV.force, wrench))

    world = scene_kinematics(model).anchor.id
    for node in list(graph.subjects(RDF.type, SIM.Perturbation)):
        wrench = graph.value(node, SLV.force)
        axes = graph.value(wrench, RBDYN_COORD["as-seen-by"])
        if axes is not None and axes != world:
            convert(
                node,
                "axes-to-world",
                RBDYN_OP.RotateWrenchToDistalWithPose,
                (world, axes),
                wrench,
                graph.value(wrench, RBDYN_COORD["of-wrench"] / RBDYN_ENT["reference-point"]),
                world,
            )
    return list(poses.values())


def cartesian_force_specification(model, node) -> CartesianForceSpecification:
    """An authored Cartesian force: the wrench it applies, the body it acts on, and the
    controller it derives from."""
    return CartesianForceSpecification(
        model.id(node),
        quantities.wrench(model, model.graph.value(node, SLV["force"])),
        quantities.simplicial_complex(model, model.graph.value(node, SLV["attached-to"])),
        model.id(model.graph.value(node, PROV.wasDerivedFrom)),
    )


def alignment_chain_ops(model, quantity):
    """The rotate-direction and angle ops producing the alignment angle `quantity`, in
    dependency order, or `[]` when `quantity` is not an alignment angle."""
    graph = model.graph
    angle_op = ensure_one_typed_subject_uri(
        graph, quantity, GEOM_OP.angle, GEOM_OP.PlanarAngleFromDirections
    )
    if angle_op is None:
        return []
    rotate_ops = [
        op
        for direction in graph.objects(angle_op, GEOM_OP["from-directions"])
        for op in graph.subjects(GEOM_OP.to, direction)
        if GEOM_OP.RotateDirectionDistalToProximalWithPose in get_node_types(graph, op)
    ]
    return [*rotate_ops, angle_op]


@reader
def alignment_op(model, type_, quantity):
    """The `type_` op paired with `quantity`'s `PlanarAngleFromDirections` angle op -- the one
    reading the same two rotated/reference directions -- or None when `quantity` is not one.
    `RotationVectorFromDirections` drives `quantity` pointwise onto its reference, the 2-DOF row
    shape a cone or a zero target takes; `AngleGradientFromDirections` drives it to a target off
    zero, one axis to turn about, and the angle op it pairs with writes no gradient itself.
    """
    graph = model.graph
    angle_op = ensure_one_typed_subject_uri(
        graph, quantity, GEOM_OP.angle, GEOM_OP.PlanarAngleFromDirections
    )
    if angle_op is None:
        return None
    directions = set(graph.objects(angle_op, GEOM_OP["from-directions"]))
    paired = {
        op
        for direction in directions
        for op in graph.subjects(GEOM_OP.in1, direction)
        if (op, RDF.type, type_) in graph
        and {graph.value(op, GEOM_OP.in1), graph.value(op, GEOM_OP.in2)} == directions
    }
    if len(paired) > 1:
        raise ConstraintViolation(
            "control",
            f"{len(paired)} '{local_name(type_)}' ops read the directions of '{quantity}' -- one "
            "pairs with its angle",
        )
    return next(iter(paired), None)
