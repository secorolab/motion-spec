# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What is computed, and in what order.

Sections, in order: ``normalize`` · the operator protocol · the operator tables ·
``build_functions`` · ``Schedule`` · the per-motion and late-resolved function operands.

This module never asks what a value *is* -- that is ``quantities.py``'s question. It asks which
computations the model implies, what each call reads and writes, and in what order they run.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import is_dataclass
from itertools import chain
from typing import Any

from motion_spec_dsl.vocab import (
    ALGO_EXT,
    CSTR,
    CSTR_EXT,
    CSTR_HDL,
    GEOM_COORD,
    GEOM_OP,
    GEOM_OP_EXT,
    GEOM_PATH,
    GEOM_REL,
    KC_STAT,
    MAP,
    QUDT_SCHEMA,
    RBDYN_COORD,
    RBDYN_ENT,
    RBDYN_OP,
    RBDYN_OP_EXT,
    SLV,
)
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdf_utils.models.geom_coord import PoseCoordModel
from rdf_utils.models.geom_rel import PoseModel, find_relation_path
from rdf_utils.models.vocab import (
    URI_GEOM_PRED_OF,
    URI_GEOM_PRED_OF_ORIENT,
    URI_GEOM_PRED_OF_POSE,
    URI_GEOM_PRED_OF_POSITION,
    URI_GEOM_PRED_ORIGIN,
    URI_GEOM_PRED_SEEN_BY,
    URI_GEOM_PRED_WRT,
    URI_GEOM_TYPE_FRAME,
    URI_GEOM_TYPE_ORIENT,
    URI_GEOM_TYPE_ORIENT_COORD,
    URI_GEOM_TYPE_ORIENT_REF,
    URI_GEOM_TYPE_POINT,
    URI_GEOM_TYPE_POSE,
    URI_GEOM_TYPE_POSE_COORD,
    URI_GEOM_TYPE_POSE_REF,
    URI_GEOM_TYPE_POSITION,
    URI_GEOM_TYPE_POSITION_COORD,
    URI_GEOM_TYPE_POSITION_REF,
    URI_GEOM_TYPE_VECTOR_XYZ,
    URI_QUDT_QK_LENGTH,
    URI_QUDT_UNIT_M,
    URI_QUDT_UNIT_RAD,
)
from rdf_utils.namespace import NS_MM_QUDT_QTY, NS_MM_QUDT_UNIT
from rdflib import URIRef
from rdflib.namespace import PROV, RDF, SOSA
from scene_dsl.rdf_parser.common import ensure_one_typed_subject_uri
from scene_dsl.rdf_parser.kinematics import RevoluteJointModel

from motion_spec.rdf_parser.model import identifier, local_name, reader


def normalize(model) -> None:
    """Materialize the operations the model implies but does not spell out.

    A distance between two points, a pose reference expressed in another frame: the DSL states the
    endpoints and leaves the arithmetic between them implied. It writes into the model's derived
    graph before any reader runs, so afterwards the graph is complete and immutable -- which is
    what makes one shared read cache correct.

    Pose reference transforms run first: they rewrite the reference a distance may then be taken
    between.
    """
    materialize_pose_reference_transforms(model)
    materialize_linear_distance_operations(model)

    # FK gives poses only wrt the chain root: X_wrt_of = Inverse(X_C_wrt) * X_C_of
    graph = model.graph
    frames = {}
    for node in graph.subjects(RDF.type, URI_GEOM_TYPE_POSE_COORD):
        if (node, RDF.type, SOSA.ObservableProperty) not in graph:
            continue
        frames[node] = pose_frames(model, node)

    poses_of: dict = {}
    for pose, (pose_of, reference) in frames.items():
        poses_of.setdefault(pose_of, []).append((pose, reference))
    for node, (of_frame, wrt_frame) in frames.items():
        through_of = {
            reference: pose
            for pose, reference in poses_of.get(of_frame, ())
            if pose != node and reference not in (of_frame, wrt_frame)
        }
        link = next(
            (
                (shared_frame, through_of[shared_frame], pose)
                for pose, shared_frame in poses_of.get(wrt_frame, ())
                if pose != node and shared_frame in through_of
            ),
            None,
        )
        if link is None:
            continue
        shared_frame, of_in_shared, wrt_in_shared = link

        inverted = model.derived_node(node, "wrt-inverse")
        emit_derived_pose(model, inverted, shared_frame, wrt_frame)
        invert(model, node, "invert-wrt", wrt_in_shared, inverted)
        compose(model, node, "compose-link-pair", inverted, of_in_shared, node)


def pose_frames(model, pose) -> tuple[URIRef, URIRef]:
    """A pose quantity's authored `(of, with-respect-to)` frames."""
    relation = (
        PoseModel(pose, model.graph)
        if URI_GEOM_TYPE_POSE in get_node_types(model.graph, pose)
        else PoseCoordModel(pose, model.graph).relation
    )
    return relation.of_id, relation.wrt_id


# (role, type, of endpoint, wrt endpoint)
DERIVED_POSE_RELATIONS = (
    ("pose", URI_GEOM_TYPE_POSE, "of_frame", "wrt_frame"),
    ("position", URI_GEOM_TYPE_POSITION, "of_origin", "wrt_origin"),
    ("orientation", URI_GEOM_TYPE_ORIENT, "of_frame", "wrt_frame"),
)
DERIVED_POSE_COORDINATE_TYPES = (
    URI_GEOM_TYPE_POSE_COORD,
    URI_GEOM_TYPE_POSE_REF,
    URI_GEOM_TYPE_POSITION_COORD,
    URI_GEOM_TYPE_POSITION_REF,
    URI_GEOM_TYPE_ORIENT_COORD,
    URI_GEOM_TYPE_ORIENT_REF,
    URI_GEOM_TYPE_VECTOR_XYZ,
)


def emit_derived_pose(model, node: URIRef, of_frame: URIRef, wrt_frame: URIRef) -> None:
    """Materialize one runtime-derived pose in comp-rob2b relation/coordinate form."""
    graph = model.graph
    parts = {"of_frame": of_frame, "wrt_frame": wrt_frame}
    for role, frame in (("of_origin", of_frame), ("wrt_origin", wrt_frame)):
        origin = graph.value(frame, URI_GEOM_PRED_ORIGIN)
        model.derived.add((frame, RDF.type, URI_GEOM_TYPE_FRAME))
        model.derived.add((origin, RDF.type, URI_GEOM_TYPE_POINT))
        parts[role] = origin

    relations = {role: URIRef(f"{node}-{role}-rel") for role, *_ in DERIVED_POSE_RELATIONS}
    for role, relation_type, of_role, wrt_role in DERIVED_POSE_RELATIONS:
        relation = relations[role]
        model.derived.add((relation, RDF.type, relation_type))
        model.derived.add((relation, RDF.type, QUDT_SCHEMA.Quantity))
        model.derived.add((relation, URI_GEOM_PRED_OF, parts[of_role]))
        model.derived.add((relation, URI_GEOM_PRED_WRT, parts[wrt_role]))
    model.derived.add((relations["position"], QUDT_SCHEMA.hasQuantityKind, URI_QUDT_QK_LENGTH))
    model.derived.add((relations["pose"], RDF.type, URI_GEOM_TYPE_POSITION_REF))
    model.derived.add((relations["pose"], RDF.type, URI_GEOM_TYPE_ORIENT_REF))
    model.derived.add((relations["pose"], URI_GEOM_PRED_OF_POSITION, relations["position"]))
    model.derived.add((relations["pose"], URI_GEOM_PRED_OF_ORIENT, relations["orientation"]))

    model.derived.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    for coordinate_type in DERIVED_POSE_COORDINATE_TYPES:
        model.derived.add((node, RDF.type, coordinate_type))
    model.derived.add((node, URI_GEOM_PRED_OF_POSE, relations["pose"]))
    model.derived.add((node, URI_GEOM_PRED_OF_POSITION, relations["position"]))
    model.derived.add((node, URI_GEOM_PRED_OF_ORIENT, relations["orientation"]))
    model.derived.add((node, URI_GEOM_PRED_SEEN_BY, wrt_frame))
    model.derived.add((node, QUDT_SCHEMA.unit, URI_QUDT_UNIT_M))
    model.derived.add((node, QUDT_SCHEMA.unit, URI_QUDT_UNIT_RAD))


def emit_derived_wrench(model, node: URIRef, reference_point: URIRef, seen_by: URIRef) -> None:
    """Materialize one runtime-derived wrench in comp-rob2b relation/coordinate form."""
    relation = URIRef(f"{node}-wrench-rel")
    model.derived.add((relation, RDF.type, QUDT_SCHEMA.Quantity))
    model.derived.add((relation, RDF.type, RBDYN_ENT.Wrench))
    model.derived.add((relation, RBDYN_ENT["reference-point"], reference_point))
    for kind in ("Torque", "Force"):
        model.derived.add((relation, QUDT_SCHEMA.hasQuantityKind, NS_MM_QUDT_QTY[kind]))

    for coordinate_type in (
        QUDT_SCHEMA.Quantity,
        RBDYN_COORD.WrenchReference,
        RBDYN_COORD.WrenchCoordinate,
        URI_GEOM_TYPE_VECTOR_XYZ,
    ):
        model.derived.add((node, RDF.type, coordinate_type))
    model.derived.add((node, RBDYN_COORD["of-wrench"], relation))
    model.derived.add((node, RBDYN_COORD["as-seen-by"], seen_by))
    for unit in ("N-M", "N"):
        model.derived.add((node, QUDT_SCHEMA.unit, NS_MM_QUDT_UNIT[unit]))


def compose(model, owner: URIRef, suffix: str, in1: URIRef, in2: URIRef, out: URIRef) -> None:
    operation = model.derived_node(owner, suffix)
    model.derived.add((operation, RDF.type, GEOM_OP.ComposePose))
    model.derived.add((operation, GEOM_OP.in1, in1))
    model.derived.add((operation, GEOM_OP.in2, in2))
    model.derived.add((operation, GEOM_OP.composite, out))


def invert(model, owner: URIRef, suffix: str, pose: URIRef, out: URIRef) -> None:
    operation = model.derived_node(owner, suffix)
    model.derived.add((operation, RDF.type, GEOM_OP.InvertPose))
    model.derived.add((operation, GEOM_OP.pose, pose))
    model.derived.add((operation, GEOM_OP.out, out))


def convert(
    model, owner: URIRef, suffix: str, terms, type_, pose: URIRef, source: URIRef, out: URIRef
) -> None:
    """Emit the TYPE_ operation, its arguments in the TERMS namespace, that takes SOURCE through
    POSE into OUT."""
    operation = model.derived_node(owner, suffix)
    model.derived.add((operation, RDF.type, type_))
    model.derived.add((operation, terms["pose"], pose))
    model.derived.add((operation, terms["from"], source))
    model.derived.add((operation, terms["to"], out))


def compose_path(model, owner: URIRef, start: URIRef, path):
    """Emit the invert/compose operations that give the pose of PATH's last frame in START, PATH
    being the poses rdf-utils `find_relation_path` takes from START either way; return the
    composed pose, or None for an empty path."""
    # (pose composed so far, the first step's wrt frame)
    current = None
    frame = start
    for index, pose in enumerate(path):
        step = pose
        step_of, step_wrt = pose_frames(model, pose)
        # a pose not stated against the frame reached so far is taken inverted
        if step_wrt != frame:
            step = model.derived_node(owner, f"path-{index}-inverse")
            step_of, step_wrt = step_wrt, step_of
            emit_derived_pose(model, step, step_of, step_wrt)
            invert(model, owner, f"path-{index}-invert", pose, step)
        frame = step_of
        if current is None:
            current = (step, step_wrt)
            continue
        composed, current_wrt = current
        composite = model.derived_node(owner, f"path-{index}-pose")
        emit_derived_pose(model, composite, step_of, current_wrt)
        compose(model, owner, f"path-{index}-compose", composed, step, composite)
        current = (composite, current_wrt)

    return current[0] if current is not None else None


def distance_endpoints(graph, distance) -> tuple:
    """The two poses a distance coordinate measures between, unordered: the pose coordinates it
    was derived from. A distance is a magnitude, so neither is its start.

    The relation's own endpoints are origin points, which cannot tell a live pose from its
    snapshot, so they do not name the poses.

    Raises:
        ConstraintViolation: the coordinate states no distance, or is derived from other than
            two pose coordinates.
    """
    if graph.value(distance, GEOM_COORD["of"]) is None:
        raise ConstraintViolation(
            "geometry", f"Distance coordinate {distance} states no linear distance."
        )
    poses = list(graph.objects(distance, PROV.wasDerivedFrom))
    if len(poses) != 2:
        raise ConstraintViolation(
            "geometry",
            f"distance coordinate {distance} is derived from {len(poses)} coordinates -- it "
            "measures between two poses",
        )
    return tuple(poses)


def materialize_linear_distance_operations(model) -> None:
    """Expand authored linear-distance relations into codegen operations.

    The DSL graph states only the two pose endpoints; the inverse/composition path between their
    reference frames is derivable from the complete RDF graph.

    The operations hang off the constraint's distance *coordinate*, not the relation it samples:
    motions measuring the same two poses share one relation, and each still computes its own
    value from its own operands.
    """
    graph = model.graph
    # paths first: none may run through a pose this pass derives
    measured = []
    for distance in list(graph.subjects(RDF.type, GEOM_COORD.DistanceReference)):
        start, end = distance_endpoints(graph, distance)
        start_of, start_wrt = pose_frames(model, start)
        end_of, end_wrt = pose_frames(model, end)
        path = find_relation_path(start_wrt, end_wrt, URI_GEOM_TYPE_POSE, graph, reverse=True)
        if path is None:
            raise ConstraintViolation(
                "geometry",
                f"Linear distance {distance} has no pose path from {start_wrt} to {end_wrt}.",
            )
        measured.append((distance, start, end, start_of, start_wrt, end_of, path))

    for distance, start, end, start_of, start_wrt, end_of, path in measured:
        current = compose_path(model, distance, start_wrt, path)

        end_in_start_reference = end
        if current is not None:
            end_in_start_reference = model.derived_node(distance, "end-in-start-reference")
            emit_derived_pose(model, end_in_start_reference, end_of, start_wrt)
            compose(
                model, distance, "compose-reference-path", current, end, end_in_start_reference
            )

        inverse_start = model.derived_node(distance, "inverse-start")
        emit_derived_pose(model, inverse_start, start_wrt, start_of)
        invert(model, distance, "invert-start", start, inverse_start)

        relative_pose = model.derived_node(distance, "relative-pose")
        emit_derived_pose(model, relative_pose, end_of, start_of)
        compose(
            model,
            distance,
            "compose-relative-pose",
            inverse_start,
            end_in_start_reference,
            relative_pose,
        )

        magnitude = model.derived_node(distance, "magnitude")
        model.derived.add((magnitude, RDF.type, GEOM_OP.PoseToLinearDistance))
        model.derived.add((magnitude, GEOM_OP.pose, relative_pose))
        model.derived.add((magnitude, GEOM_OP.distance, distance))


def materialize_pose_reference_transforms(model) -> None:
    """Re-express a full-pose equality reference into the constrained pose's frame.

    A full-pose EqualityConstraint states its reference in whatever frame it was authored; when
    that differs from the constrained quantity's `with-respect-to` frame the comparison first
    needs the reference re-expressed.
    """
    graph = model.graph
    # paths first: none may run through a pose this pass derives
    re_expressed = []
    for constraint in list(graph.subjects(RDF.type, CSTR.EqualityConstraint)):
        quantity = graph.value(constraint, CSTR.quantity)
        reference = graph.value(constraint, CSTR["reference-value"])
        if (
            quantity is None
            or reference is None
            or GEOM_REL.Pose not in get_node_types(graph, quantity)
            or GEOM_REL.Pose not in get_node_types(graph, reference)
        ):
            continue
        target_of, target_wrt = pose_frames(model, quantity)
        source_of, source_wrt = pose_frames(model, reference)
        if source_wrt == target_wrt:
            continue
        if source_of != target_of:
            raise ConstraintViolation(
                "geometry",
                f"Equality constraint {constraint} compares a pose of {target_of} "
                f"to a reference of {source_of}.",
            )

        path = find_relation_path(target_wrt, source_wrt, URI_GEOM_TYPE_POSE, graph, reverse=True)
        if path is None:
            raise ConstraintViolation(
                "geometry",
                f"Equality constraint {constraint} has no pose path from "
                f"{target_wrt} to {source_wrt}.",
            )
        re_expressed.append((constraint, reference, source_of, target_wrt, path))

    for constraint, reference, source_of, target_wrt, path in re_expressed:
        current = compose_path(model, constraint, target_wrt, path)

        reference_in_target = model.derived_node(constraint, "reference-in-target")
        emit_derived_pose(model, reference_in_target, source_of, target_wrt)
        compose(model, constraint, "compose-reference", current, reference, reference_in_target)

        graph.remove((constraint, CSTR["reference-value"], reference))
        model.derived.add((constraint, CSTR["reference-value"], reference_in_target))


def fill_argument(graph, function, ids_by_field: dict, subject, argument, to_id) -> None:
    """Fill the field an argument (input/output/parameter) names with its id(s), a lone one
    collapsed to a scalar, and record the ids under that field in IDS_BY_FIELD.

    An authored bound is named, never copied: the function carries the quantity's id and the call
    site reads it off the algorithm data, so the model's number has one source of truth.
    """
    field = identifier(local_name(argument))
    unique = list({to_id(node) for node in graph[subject:argument]})
    function[field] = (unique[0] if len(unique) == 1 else unique) if unique else None
    ids_by_field[field] = unique


def fill_function_args(graph, function, to_id, op, function_id, input_subject) -> dict:
    """Fill a function's input/output/parameter slots; inputs may hang off another subject.
    Insertion order is the emitted JSON key order.

    Returns:
        what the function reads and writes, as `{"read": {field: ids}, "write": {field: ids}}`
    """
    access: dict[str, dict] = {"read": {}, "write": {}}
    for input_ in op.input:
        fill_argument(graph, function, access["read"], input_subject, input_, to_id)
    for argument in op.output:
        fill_argument(graph, function, access["write"], function_id, argument, to_id)
    for argument in op.parameters:
        fill_argument(graph, function, access["read"], function_id, argument, to_id)

    return access


def constraint_types(graph, node) -> set:
    """Types of the constraint a handler call points at; empty when it points at nothing."""
    constraint_id = graph.value(node, CSTR_HDL["constraint"])
    return get_node_types(graph, constraint_id) if constraint_id is not None else set()


def constraint_inputs(graph, operator_id, inputs) -> set:
    """Data-structure nodes reached through a handler call's constraint."""
    return {
        data_in
        for in_ in inputs
        for data_in in graph.objects(operator_id, CSTR_HDL["constraint"] / in_)
    }


class Operator:
    """A schedulable RDF computation: it maps a call's graph inputs, outputs and parameters to a
    function, and participates in the output-to-input scheduling walk.
    """

    schedulable = True

    def __init__(self, type_, input, output, parameters=()):
        self.type_ = type_
        # templates dispatch on the metamodel term, not a node id
        self.keyword = identifier(local_name(type_))
        self.input = list(input)
        self.output = list(output)
        self.parameters = list(parameters)

    def function_step(self, model, node) -> tuple[dict, dict] | None:
        """The function this operator's call at `node` renders to, and what it reads and writes."""
        function = {"id": model.id(node), "type": self.keyword}
        return function, fill_function_args(model.graph, function, model.id, self, node, node)

    def operand_inputs(self, model, node):
        """Data-structure nodes feeding this call's inputs."""
        graph = model.graph
        data_structures = set()
        for in_ in self.input:
            for data_in in graph.objects(node, in_):
                data_structures.add(data_in)
                # the output-to-input walk never reaches a path's parameters
                if GEOM_PATH.Path in get_node_types(graph, data_in):
                    data_structures.update(
                        obj for pred, obj in graph.predicate_objects(data_in) if pred != RDF["type"]
                    )

        return data_structures

    def scheduler_step(self, model, data_out):
        """Input data structures and schedulable calls producing `data_out`."""
        graph = model.graph
        data_structures = set()
        schedule = []
        for out in self.output:
            for call in graph[:out:data_out]:
                if self.type_ not in get_node_types(graph, call):
                    continue
                inputs = self.operand_inputs(model, call)
                if inputs:
                    data_structures |= inputs
                    schedule.append(call)

        return {"data_structures": data_structures, "schedule": schedule}


class VelocityProfileOperator(Operator):
    """A velocity profile starts from its constraint's measured quantity, so it reads that too."""

    def operand_inputs(self, model, node):
        """The declared inputs, and the measured quantity of the constraint the output drives."""
        graph = model.graph
        inputs = super().operand_inputs(model, node)
        reference = graph.value(node, ALGO_EXT.out)
        constraint = graph.value(predicate=CSTR["reference-value"], object=reference)
        measured = graph.value(constraint, CSTR.quantity) if constraint is not None else None
        return inputs | {measured} if measured is not None else inputs


class Specification(Operator):
    """Not a computation: no function and no schedule entry, but it propagates outputs to inputs so
    further computations are found.
    """

    schedulable = False

    def function_step(self, model, node):
        """None: a specification states a fact, so there is nothing to call."""
        return

    def scheduler_step(self, model, data_out):
        """Input data structures for this specification (never schedulable)."""
        graph = model.graph
        data_structures = set()
        for out in self.output:
            for call in graph.subjects(out, data_out):
                for in_ in self.input:
                    data_structures.update(graph.objects(call, in_))
        return {"data_structures": data_structures, "schedule": []}


def authored_error_normalization(model, constraint_id) -> dict | None:
    """The interval a controller states its error is read into, for the controller driving this
    constraint. Authored beats derived: a model that says which turn is not second-guessed.
    """
    from motion_spec.rdf_parser.quantities import normalization

    graph = model.graph
    stated = [
        normalization(model, controller)
        for controller in graph.subjects(CSTR_HDL["constraint"], constraint_id)
        if (controller, ALGO_EXT["normalization"], None) in graph
    ]
    if any(interval != stated[0] for interval in stated[1:]):
        raise ConstraintViolation(
            "control",
            f"the controllers of '{model.id(constraint_id)}' read its error into different "
            f"intervals ({stated}) -- one error is normalized one way",
        )
    return stated[0] if stated else None


@reader
def continuous_joints(model) -> set[URIRef]:
    """Revolute joints with no authored position limit: continuous joints, whose position error
    lives on the circle."""
    from motion_spec.rdf_parser.scene import scene_kinematics

    return {
        joint.id
        for tree in scene_kinematics(model).trees
        for joint in tree.joints.values()
        if isinstance(joint, RevoluteJointModel) and joint.continuous
    }


class ErrorEvaluator:
    """Constraint-handler operator emitting a constraint error signal, dispatching on the
    constraint type (equality/greater/less/bilateral/outside).
    """

    schedulable = False

    def __init__(self):
        self.type_ = CSTR_HDL["ErrorEvaluator"]
        self.keyword = "ErrorEvaluator"
        self.cstr_op = [
            Operator(
                CSTR["EqualityConstraint"],
                [CSTR["quantity"], CSTR["reference-value"]],
                [CSTR_HDL["error"]],
            ),
            Operator(
                CSTR["GreaterThanConstraint"],
                [CSTR["quantity"], CSTR["threshold"]],
                [CSTR_HDL["error"]],
            ),
            Operator(
                CSTR["LessThanConstraint"],
                [CSTR["quantity"], CSTR["threshold"]],
                [CSTR_HDL["error"]],
            ),
            Operator(
                CSTR["BilateralConstraint"],
                [CSTR["quantity"], CSTR["lower-threshold"], CSTR["upper-threshold"]],
                [CSTR_HDL["error"]],
            ),
            Operator(
                CSTR_EXT["OutsideConstraint"],
                [CSTR["quantity"], CSTR["lower-threshold"], CSTR["upper-threshold"]],
                [CSTR_HDL["error"]],
            ),
        ]

    def function_step(self, model, node):
        """The error-evaluator function, dispatching on the constraint type, and what it reads
        and writes."""
        from motion_spec.rdf_parser.quantities import goal_status_act

        graph = model.graph
        constraint_id = graph.value(node, CSTR_HDL["constraint"])
        # a goal status is runtime-written, never computed
        quantity = graph.value(constraint_id, CSTR["quantity"])
        if goal_status_act(model, quantity) is not None:
            return None
        types = get_node_types(graph, constraint_id)
        for operator in self.cstr_op:
            if operator.type_ not in types:
                continue
            function = {
                "id": model.id(node),
                "type": self.keyword,
                "constraint": operator.keyword,
                # a monitor on an aggregate reaches its members' errors through this
                "constraint_id": model.id(constraint_id),
                "constraint_uri": str(constraint_id),
            }
            # continuous joints wrap to the shortest arc unless an interval is authored
            if operator.type_ == CSTR["EqualityConstraint"]:
                authored = authored_error_normalization(model, constraint_id)
                if authored is not None:
                    function["error_normalization"] = authored
                elif quantity is not None and graph.value(
                    quantity, KC_STAT["of-joint"]
                ) in continuous_joints(model):
                    function["angular_wrap"] = True
            return function, fill_function_args(
                graph, function, model.id, operator, node, constraint_id
            )

        # an unevaluated bound would be silently ignored
        stated = [
            local_name(type_)
            for type_ in types
            if type_ != CSTR["Constraint"] and (type_ in CSTR or type_ in CSTR_EXT)
        ]
        raise ConstraintViolation(
            "constraint-handler",
            f"Constraint '{model.id(constraint_id)}' relates its quantity as "
            f"{', '.join(stated) or 'nothing an evaluator reads'}; no evaluator compiles that, "
            "so its bound would never be compared.",
        )

    def operand_inputs(self, model, node):
        """Data-structure nodes feeding the matching constraint's inputs."""
        types = constraint_types(model.graph, node)
        return {
            data_in
            for op in self.cstr_op
            if op.type_ in types
            for data_in in constraint_inputs(model.graph, node, op.input)
        }

    def scheduler_step(self, model, data_out):
        """Input data structures and schedulable calls producing the error `data_out`."""
        graph = model.graph
        data_structures = set()
        schedule = []
        # every constraint operator writes the error
        types_of = {
            call: constraint_types(graph, call)
            for call in graph.subjects(CSTR_HDL["error"], data_out)
        }
        for op in self.cstr_op:
            for call, types in types_of.items():
                if op.type_ not in types:
                    continue
                inputs = constraint_inputs(graph, call, op.input)
                if inputs:
                    data_structures |= inputs
                    schedule.append(call)

        return {"data_structures": data_structures, "schedule": schedule}


def output_predicates(op) -> set:
    """Output predicates an operator's scheduler queries; empty when it can never match, so its
    scheduler step can be skipped.
    """
    if isinstance(op, ErrorEvaluator):
        return {predicate for sub in op.cstr_op for predicate in sub.output}
    return set(op.output)


# a path has no output; its evaluator folds the geometry in
OPS_PATH = [
    Specification(GEOM_PATH["LinearPath"], [GEOM_PATH["start"], GEOM_PATH["goal"]], []),
    Specification(
        GEOM_PATH["Circle"],
        [GEOM_PATH["start"], GEOM_PATH["center"], GEOM_PATH["plane-normal"]],
        [],
    ),
    Specification(
        GEOM_PATH["Arc"],
        [GEOM_PATH["start"], GEOM_PATH["end"], GEOM_PATH["amplitude"], GEOM_PATH["plane-normal"]],
        [],
    ),
    Specification(
        GEOM_PATH["Helix"],
        [
            GEOM_PATH["start"],
            GEOM_PATH["center"],
            GEOM_PATH["axis"],
            GEOM_PATH["pitch"],
            GEOM_PATH["revolutions"],
        ],
        [],
    ),
    Specification(
        GEOM_PATH["Figure8"],
        [GEOM_PATH["anchor"], GEOM_PATH["radius"], GEOM_PATH["plane-normal"]],
        [],
        [GEOM_PATH["form"]],
    ),
]

OPS_GENERIC = [
    Operator(
        GEOM_OP["RotateDirectionDistalToProximalWithPose"],
        [GEOM_OP["pose"], GEOM_OP["from"]],
        [GEOM_OP["to"]],
    ),
    Operator(GEOM_OP["ComposePose"], [GEOM_OP["in1"], GEOM_OP["in2"]], [GEOM_OP["composite"]]),
    Operator(GEOM_OP["InvertPose"], [GEOM_OP["pose"]], [GEOM_OP["out"]]),
    Operator(
        GEOM_OP["RotateVelocityTwistToProximalWithPose"],
        [GEOM_OP["pose"], GEOM_OP["from"]],
        [GEOM_OP["to"]],
    ),
    Operator(
        GEOM_OP["PoseToAngleAroundAxis"], [GEOM_OP["pose"]], [GEOM_OP["angle"]], [GEOM_OP["axis"]]
    ),
    Operator(GEOM_OP["PoseToLinearDistance"], [GEOM_OP["pose"]], [GEOM_OP["distance"]]),
    Operator(GEOM_OP["PoseToDirection"], [GEOM_OP["pose"]], [GEOM_OP["direction"]]),
    Operator(
        GEOM_OP["PlanarAngleFromDirections"], [GEOM_OP["from-directions"]], [GEOM_OP["angle"]]
    ),
    Operator(
        GEOM_OP_EXT["RotationVectorFromDirections"],
        [GEOM_OP["in1"], GEOM_OP["in2"]],
        [GEOM_OP["out"]],
    ),
    Operator(
        GEOM_OP_EXT["PointPlaneToLinearDistance"],
        [GEOM_OP["in1"], GEOM_OP["in2"], GEOM_OP["direction"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(
        GEOM_OP_EXT["PointLineToLinearDistance"],
        [GEOM_OP["in1"], GEOM_OP["in2"], GEOM_OP["direction"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(
        GEOM_OP_EXT["PointBodyLineToLinearDistance"],
        [GEOM_OP["in1"], GEOM_OP["direction"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"], GEOM_OP_EXT["gradient-moment"]],
    ),
    Operator(
        GEOM_OP_EXT["PointOnLineProjection"],
        [GEOM_OP["in1"], GEOM_OP["in2"], GEOM_OP["direction"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(GEOM_OP_EXT["PoseDiffEvaluator"], [GEOM_OP["in1"], GEOM_OP["in2"]], [GEOM_OP["out"]]),
    Operator(
        GEOM_OP_EXT["LineLineToLinearDistance"],
        [GEOM_OP["in1"], GEOM_OP["in2"], GEOM_OP["pose"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(
        GEOM_OP_EXT["LineOnLineProjection"],
        [GEOM_OP["in1"], GEOM_OP["in2"], GEOM_OP["pose"]],
        [GEOM_OP["distance"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(
        GEOM_OP_EXT["DirectionPlaneToAngularDistance"],
        [GEOM_OP["in1"], GEOM_OP["in2"]],
        [GEOM_OP["angle"], GEOM_OP_EXT["gradient"]],
    ),
    Operator(
        GEOM_OP_EXT["AngleGradientFromDirections"],
        [GEOM_OP["in1"], GEOM_OP["in2"]],
        [GEOM_OP_EXT["gradient"]],
    ),
    Operator(RBDYN_OP["AddWrench"], [RBDYN_OP["in1"], RBDYN_OP["in2"]], [RBDYN_OP["out"]]),
    Operator(ALGO_EXT.Addition, [ALGO_EXT["in"]], [ALGO_EXT.out]),
    Operator(ALGO_EXT.Subtraction, [ALGO_EXT["minuend"], ALGO_EXT["subtrahend"]], [ALGO_EXT.out]),
    Operator(ALGO_EXT.Multiplication, [ALGO_EXT["in"]], [ALGO_EXT.out]),
    Operator(ALGO_EXT.Division, [ALGO_EXT["dividend"], ALGO_EXT["divisor"]], [ALGO_EXT.out]),
    Operator(
        RBDYN_OP["RotateWrenchToDistalWithPose"],
        [RBDYN_OP["pose"], RBDYN_OP["from"]],
        [RBDYN_OP["to"]],
    ),
    Operator(
        RBDYN_OP["RotateWrenchToProximalWithPose"],
        [RBDYN_OP["pose"], RBDYN_OP["from"]],
        [RBDYN_OP["to"]],
    ),
    Operator(
        RBDYN_OP["TransformWrenchToProximal"],
        [RBDYN_OP["pose"], RBDYN_OP["from"]],
        [RBDYN_OP["to"]],
    ),
    Operator(
        RBDYN_OP["WrenchFromPositionDirectionAndMagnitude"],
        [RBDYN_OP["magnitude"], RBDYN_OP["direction"], RBDYN_OP["position"]],
        [RBDYN_OP["wrench"]],
    ),
    Operator(
        RBDYN_OP_EXT["WrenchFromDirectionAndMoment"],
        [RBDYN_OP_EXT["moment"], RBDYN_OP["direction"]],
        [RBDYN_OP["wrench"]],
    ),
    Specification(MAP["View"], [MAP["superobject"]], [MAP["subobject"]]),
    *OPS_PATH,
    Operator(
        GEOM_OP_EXT.PathProjection,
        [GEOM_OP_EXT.path, GEOM_OP["pose"]],
        [GEOM_OP_EXT["path-parameter"]],
    ),
    Operator(
        GEOM_OP_EXT.PathTangentFrame,
        [GEOM_OP_EXT.path, GEOM_OP_EXT["path-parameter"]],
        [GEOM_OP_EXT.tangent, GEOM_OP_EXT["normal-a"], GEOM_OP_EXT["normal-b"]],
    ),
    Operator(
        GEOM_OP_EXT.TwistToLinearVelocityAlong,
        [GEOM_OP["in"], GEOM_OP["direction"]],
        [GEOM_OP_EXT["along-speed"]],
    ),
    Operator(GEOM_OP_EXT.EuclideanNorm, [GEOM_OP["in"]], [GEOM_OP_EXT["norm"]]),
    Operator(
        GEOM_OP_EXT.PathEvaluator,
        [GEOM_OP_EXT.path, GEOM_OP_EXT["path-parameter"]],
        [GEOM_OP["out"]],
    ),
    VelocityProfileOperator(
        ALGO_EXT["VelocityProfile"],
        [
            ALGO_EXT["target"],
            ALGO_EXT["in"],
            ALGO_EXT["maximum-velocity"],
            ALGO_EXT["maximum-acceleration"],
            ALGO_EXT["maximum-jerk"],
            GEOM_OP_EXT.path,
            GEOM_OP_EXT["path-parameter"],
        ],
        [ALGO_EXT["out"]],
        [ALGO_EXT["shape"]],
    ),
    Operator(
        ALGO_EXT["Admittance"],
        [ALGO_EXT["in"]],
        [ALGO_EXT["out"]],
        [
            ALGO_EXT["mass"],
            ALGO_EXT["damping"],
            ALGO_EXT["stiffness"],
            ALGO_EXT["maximum-velocity"],
            ALGO_EXT["maximum-absolute-value"],
            CSTR["lower-threshold"],
            CSTR["upper-threshold"],
            ALGO_EXT["release-threshold"],
        ],
    ),
]

OPS_HANDLER = [ErrorEvaluator()]

OPS_SOLVER = [
    Specification(SLV["CartesianForceSpecification"], [SLV["force"]], []),
]


def fold_path(model, node, function, access) -> None:
    """The geometry decides the maths; each caller samples the same curve."""
    path_node = model.graph.value(node, GEOM_OP_EXT.path)
    path_types = get_node_types(model.graph, path_node)
    spec = next(s for s in OPS_PATH if s.type_ in path_types)
    function["shape"] = spec.keyword
    for argument in [*spec.input, *spec.parameters]:
        fill_argument(model.graph, function, access["read"], path_node, argument, model.id)


def fold_path_evaluator(model, node, function, access) -> None:
    """A path evaluator writes a setpoint as well as sampling the curve."""
    reference = model.graph.value(node, GEOM_OP.out)
    if reference is not None:
        function["setpoint"] = model.id(reference)
        access["write"]["setpoint"] = [function["setpoint"]]
    fold_path(model, node, function, access)


def filter_controller(model, node, function) -> tuple:
    """The constraint a filter's output drives, and the controller that drives it."""
    graph = model.graph
    reference = graph.value(node, ALGO_EXT.out)
    constraint = graph.value(predicate=CSTR["reference-value"], object=reference)
    if constraint is None:
        raise ConstraintViolation(
            "computation",
            f"{function['type']} '{function['id']}' output is not bound to a constraint.",
        )
    # evaluators and monitors carry cstr-hdl:constraint too
    controller = ensure_one_typed_subject_uri(
        graph, constraint, CSTR_HDL.constraint, CSTR_HDL.Controller
    )
    if controller is None:
        raise ConstraintViolation(
            "computation", f"{function['type']} '{function['id']}' constraint has no controller."
        )

    return constraint, controller


def fold_admittance(model, node, function, access) -> None:
    """An admittance filter keeps state, so it names the controller that owns it."""
    _, controller = filter_controller(model, node, function)
    function["controller"] = model.id(controller)


def fold_velocity_profile(model, node, function, access) -> None:
    """A physical profile keeps state and starts from the constraint's measured quantity."""
    reads = access["read"]
    constraint, controller = filter_controller(model, node, function)
    function["controller"] = model.id(controller)
    function["measured"] = model.id(model.graph.value(constraint, CSTR.quantity))
    reads["measured"] = [function["measured"]]
    function["profile_target"] = function.pop("target")
    reads["profile_target"] = reads.pop("target")
    if function.get("path") is not None:
        function["profile_shape"] = function["shape"]
        reads["profile_shape"] = reads.pop("shape")
        fold_path(model, node, function, access)


FOLD_BY_OPERATOR = {
    GEOM_OP_EXT.PathProjection: fold_path,
    GEOM_OP_EXT.PathTangentFrame: fold_path,
    GEOM_OP_EXT.PathEvaluator: fold_path_evaluator,
    ALGO_EXT.VelocityProfile: fold_velocity_profile,
    ALGO_EXT.Admittance: fold_admittance,
}


def build_functions(model, operators) -> tuple[dict, dict]:
    """The function each call of these operators renders to, and what each reads and writes.

    Parameters:
        operators: one of the operator tables, or a concatenation of them

    Returns:
        `(functions, accesses)`: one function dict per call, keyed by the call's generated id,
        and under the same id the ids it reads and writes by field (`fill_function_args`); an
        operator that yields no function for a call (a specification, a goal-status evaluator
        the monitor reads directly) contributes nothing
    """
    functions, accesses = {}, {}
    for operator in operators:
        for node in model.graph.subjects(RDF["type"], operator.type_):
            step = operator.function_step(model, node)
            if step is None:
                continue
            function, access = step
            hook = FOLD_BY_OPERATOR.get(operator.type_)
            if hook is not None:
                hook(model, node, function, access)
            functions[model.id(node)] = function
            accesses[model.id(node)] = access

    return functions, accesses


class Schedule:
    """Dependency-ordered call ids, emitted at most once per instance.

    A new instance is a new scope: the `when` block and the active block each need one, because a
    step evaluated in both phases must be emitted in both.
    """

    def __init__(self, model):
        self._model = model
        self._emitted: set[str] = set()

    def claim(self, call_id: str) -> bool:
        """True the first time this scope is asked to emit a call id, and never again."""
        if call_id in self._emitted:
            return False
        self._emitted.add(call_id)
        return True

    def of(self, start_nodes, operators) -> list[str]:
        """The calls reachable backward from `start_nodes`, producers before consumers.

        Walks output-to-input from each start node, collecting every schedulable call that feeds
        it, then orders the result topologically. A call this scope has already emitted is not
        emitted again.

        Parameters:
            start_nodes: the graph nodes whose computation the block needs
            operators: the operator tables the walk may match against
        """
        # claimed calls in claim order, each with its node
        nodes_by_call: dict[str, Any] = {}
        pending = list(self.start_inputs(start_nodes, operators, nodes_by_call))
        seen = set(pending)
        # data_in --(in)--> call --(out)--> data_out, traversed backward.
        by_predicates = [(output_predicates(op), op) for op in operators]
        while pending:
            for data_in in self.feeders(pending.pop(), by_predicates, nodes_by_call):
                if data_in not in seen:
                    pending.append(data_in)
                    seen.add(data_in)
        calls = list(reversed(nodes_by_call))
        if len(calls) < 2:
            return calls
        return self.dependency_order(calls, nodes_by_call, operators)

    def start_inputs(self, start_nodes, operators, nodes_by_call: dict) -> Iterator:
        """The inputs of the calls at START_NODES, claiming the schedulable ones into
        NODES_BY_CALL."""
        model = self._model
        for node in start_nodes:
            node_types = get_node_types(model.graph, node)
            for op in operators:
                if op.type_ not in node_types:
                    continue
                call = model.id(node)
                if op.schedulable and self.claim(call):
                    nodes_by_call[call] = node
                yield from op.operand_inputs(model, node)

    def feeders(self, data_out, by_predicates: list, nodes_by_call: dict) -> Iterator:
        """The data DATA_OUT is computed from, claiming the calls that compute it into
        NODES_BY_CALL as they are reached."""
        model = self._model
        graph = model.graph
        predicates_into = set(graph.predicates(None, data_out))
        for out_set, op in by_predicates:
            if out_set.isdisjoint(predicates_into):
                continue
            step = op.scheduler_step(model, data_out)
            for call_node in step["schedule"]:
                call = model.id(call_node)
                if call and self.claim(call):
                    nodes_by_call[call] = call_node
            yield from step["data_structures"]
        # a declared pose is no operator's output; follow its per-axis views
        for view in graph.subjects(MAP["superobject"], data_out):
            successor = graph.value(view, MAP["subobject"])
            if (view, MAP["axis"], None) in graph and successor is not None:
                yield successor
        yield from graph.objects(data_out, CSTR["reference-value"])

    def dependency_order(self, calls: list[str], nodes_by_call: dict, operators) -> list[str]:
        """CALLS, each after the calls that produce its inputs."""
        model = self._model
        graph = model.graph
        inputs_of: dict[str, set] = {}
        producers_of: dict = {}
        for call in calls:
            node = nodes_by_call[call]
            node_types = get_node_types(graph, node)
            inputs_of[call] = set()
            for op in operators:
                if op.type_ not in node_types:
                    continue
                inputs_of[call].update(op.operand_inputs(model, node))
                outputs = op.output if isinstance(op, Operator) else ()
                for output in chain.from_iterable(graph.objects(node, out) for out in outputs):
                    producers_of.setdefault(output, set()).add(call)
        depends_on = {
            call: {
                producer
                for data in inputs
                for producer in producers_of.get(data, ())
                if producer != call
            }
            for call, inputs in inputs_of.items()
        }
        result, visiting, done = [], set(), set()

        def visit(call):
            """Emit a call after every call it depends on."""
            if call in done or call in visiting:
                return
            visiting.add(call)
            for dep in depends_on.get(call, ()):
                visit(dep)
            visiting.remove(call)
            done.add(call)
            result.append(call)

        for call in calls:
            visit(call)

        return result


def path_projections_for_motion(schedule: list, functions: dict) -> list[dict]:
    """The path projections a motion runs, with the measurements that re-arm on entry.

    Returns:
        one entry per projection call, in schedule order, carrying its path parameter and the
        along-path speed measured beside it
    """
    scheduled = [functions[call] for call in schedule if call in functions]
    # a speed is measured along a tangent, and the tangent's frame names the path parameter
    parameter_by_tangent = {
        frame["tangent"]: frame["path_parameter"]
        for frame in scheduled
        if frame.get("type") == "PathTangentFrame"
    }
    speed_by_parameter = {
        parameter_by_tangent[speed["direction"]]: speed["along_speed"]
        for speed in scheduled
        if speed.get("type") == "TwistToLinearVelocityAlong"
        and speed["direction"] in parameter_by_tangent
    }
    return [
        {
            "id": projection["id"],
            "parameter": projection["path_parameter"],
            "along_speed": speed_by_parameter[projection["path_parameter"]],
        }
        for projection in scheduled
        if projection.get("type") == "PathProjection"
    ]


def resolve_function_operands(functions: dict, accesses: dict, pose_components: dict) -> None:
    """Fold in the operands a path function can only resolve once poses exist.

    In place, on the functions and what they read and write. A linear goal becomes per-axis
    components when the pose is declared, and stays a data-signal reference otherwise.
    """
    for function_id, function in functions.items():
        shape = function.get("shape")
        goal = function.get("goal")
        if shape == "LinearPath" and isinstance(goal, str):
            # only the projection assigns the shared goal
            assign_goal = goal in pose_components and function.get("type") == "PathProjection"
            if assign_goal:
                function["goal_components"] = pose_components[goal]
                access = accesses[function_id]
                access["write"]["goal"] = access["read"].pop("goal")
                for value, port in bound_ids(function["goal_components"], "goal_components"):
                    access["read"].setdefault(port, []).append(value)
            function["assign_goal"] = assign_goal


def bound_ids(value, path: str):
    """Every string a reader record binds, with the dotted field path that named it.

    Nested, because a record does not keep all its bindings at the top: a controller function
    holds its integral bounds as whole quantity records under `integral_saturation`, and a
    declared goal its components under `goal_components`. A nested record's own `id` is the value
    the field binds; the record's own `id` and `type` are not.

    A function holds some of those sub-records as the dataclass the parser built (a controller's
    saturation bounds), so a record reads the same here whether or not it has been serialized.
    """
    if is_dataclass(value) and not isinstance(value, type):
        value = vars(value)
    if isinstance(value, str):
        yield value, path
        return
    if isinstance(value, (list, tuple)):
        for item in value:
            yield from bound_ids(item, path)
        return
    if not isinstance(value, dict):
        return
    if path and isinstance(value.get("id"), str):
        yield value["id"], path
    prefix = f"{path}." if path else ""
    for key, item in value.items():
        if key not in {"id", "type"}:
            yield from bound_ids(item, f"{prefix}{key}")
