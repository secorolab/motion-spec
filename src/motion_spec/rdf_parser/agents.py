# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The agents a program commands: their devices, sensors and cameras, the chain each is set up on,
and the solver records built on those chains.

Each reader validates what it reads, at the moment it reads it: an agent in no declared set, a
camera with two providers, a solver no handler runs, a robot model the backend cannot drive.
"""

from __future__ import annotations

import itertools
import math
import sys
from copy import deepcopy
from dataclasses import dataclass, replace
from functools import cached_property

from motion_spec_dsl.vocab import (
    AGN,
    ALGO_EXT,
    EST,
    GEOM_COORD,
    GEOM_OP,
    KC_STAT,
    QUDT_SCHEMA,
    RBDYN_COORD,
    SENSORS,
    SLV,
    SLV_EXT,
    SOSA,
)
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdf_utils.models.vocab import URI_GEOM_TYPE_KTREE
from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdflib import URIRef
from rdflib.namespace import PROV, RDF
from rdflib.paths import SequencePath
from scene_dsl.rdf_parser.kinematics import body_of_frame, root_frame_of
from scipy.spatial.transform import RigidTransform
from scene_dsl.rdf_parser.mapped_inertia import model_path
from scene_dsl.rdf_parser.sensors import CameraModel
from scene_dsl.rdf_parser.vocab import NS_MM_ROS, NS_MM_SENS, URI_BDD_PRED_ELEMS

from motion_spec.backends import BACKENDS
from motion_spec.backends.device import known_devices
from motion_spec.classes.base import unique_by_id
from motion_spec.classes.bindings import (
    CameraBinding,
    ChainBinding,
    DeviceBinding,
    HardwareBinding,
    RuntimeBinding,
    SensorBinding,
)
from motion_spec.classes.geometry import Pose, SpatialCoordinate
from motion_spec.classes.solvers import (
    ForceDistributionSolver,
    SolverWithInputAndOutput,
    VelocityCompositionSolver,
)
from motion_spec.rdf_parser import constraint_handler, operations, quantities, ros_messages
from motion_spec.rdf_parser.deployment import device_kinds, platform_facts
from motion_spec.rdf_parser.model import local_name, reader
from motion_spec.rdf_parser.scene import gravity_field, scene_kinematics, world_trees

SENSOR_KINDS = {SENSORS.ForceTorqueSensor: "ForceTorque"}


def config_key(model, element, agent, drives: str) -> str:
    """What `robot.toml` calls the device on an element.

    A hosted sensor is named by its owning agent's leaf plus its own, since `runtime_prefix`
    inside `drives` is empty on a single-robot model. An agent is named by the set the scene
    declares it in -- taken from the graph, not from an IRI segment, because the IRI path is
    namespace layout and the two disagree when the namespace is not named after the set.

    Raises:
        ConstraintViolation: an agent belongs to no declared agent set.
    """
    if drives:
        return f"{local_name(agent)}.{local_name(element)}"
    owners = set(model.graph.subjects(URI_BDD_PRED_ELEMS, element))
    if len(owners) != 1:
        raise ConstraintViolation(
            "scene",
            f"Agent '{element}' belongs to {len(owners) or 'no'} declared agent sets -- its "
            "config key names one",
        )
    return f"{local_name(next(iter(owners)))}.{local_name(element)}"


@dataclass(frozen=True)
class AgentAssembly:
    """One agent's runtime assets: the chain it drives and what is mounted on it.

    Builder-local machinery, not published: it carries the chain, hardware and runtime bindings
    an agent's solvers are built on, and the bodies and joints of the trees it owns. A mobile
    platform drives no chain: `chain` is None.
    """

    agent: URIRef
    sensors: list
    cameras: list
    devices: list
    hardware: HardwareBinding
    runtime: RuntimeBinding
    tree: object
    serial_chain: object
    root_body: object
    root_frame: object
    chain_root: str
    tip: str
    tip_body: object
    chain: ChainBinding | None
    owned_elements: frozenset


def cameras(model, hosted, runtime_prefix) -> list:
    """The cameras among an agent's hosted sensors, as the runtime renders them.

    Only rgb lowers: nothing downstream renders a depth image, so a depth camera is reported and
    dropped rather than generating code that cannot run.
    """
    graph = model.graph
    cameras = []
    for sensor in hosted:
        if not isinstance(sensor, CameraModel):
            continue
        if sensor.kind != NS_MM_SENS["rgb"]:
            print(
                f"camera '{local_name(sensor.id)}' is not an rgb camera; not lowered",
                file=sys.stderr,
            )
            continue
        channels = [
            node
            for node in graph.subjects(SOSA.hasFeatureOfInterest, sensor.id)
            if NS_MM_ROS["Topic"] in get_node_types(graph, node)
        ]
        if len(channels) > 1:
            raise ConstraintViolation(
                "communication",
                f"camera '{local_name(sensor.id)}' is carried by {len(channels)} channels; a "
                "camera has one provider",
            )
        topic, message = None, None
        if channels:
            topic, message = ros_messages.ros_channels(model).get(channels[0], (None, ""))
            topic, message = topic or None, message or None
        cameras.append(
            CameraBinding(
                id=f"{runtime_prefix}{local_name(sensor.id)}",
                width=sensor.width,
                height=sensor.height,
                rate_hz=sensor.update_rate,
                uri=str(sensor.id),
                topic=topic,
                message=message,
                frame_uri=str(sensor.frame),
                fovy_deg=math.degrees(sensor.fov),
            )
        )
    return cameras


def root_model_tip(root_body, path: list, tree, scene_tree):
    """The body along a chain where the root's own model ends: the last one TREE still holds."""
    tip_body = root_body
    for parent_body, child_body, *_ in path:
        if scene_tree.holds(tree, child_body):
            tip_body = child_body
        elif scene_tree.holds(tree, parent_body):
            return parent_body
    return tip_body


def model_name(model, body) -> str | None:
    """The name a model mapping knows BODY by: a mapping of the body names it; the tree composing
    it names it only where the backend names a tree mapping's entity after the tree's root body,
    and BODY is that root. None when no mapping names BODY."""
    graph = model.graph
    body = URIRef(body)
    kgraph = scene_kinematics(model)
    instance = quantities.scene_instance(model)
    mapped = instance.mapped_model(body, kgraph.tree_of.get(body))
    if mapped is not None and mapped.mapping.target_id == body:
        return mapped.mapping.entity
    composing = instance.composing_model(body, kgraph.tree_of.get(body))
    if (
        composing is not None
        and BACKENDS[platform_facts(model)["backend"]].tree_entity_is_root
        and body_of_frame(root_frame_of(composing.mapping.target_id, graph).id, graph) == body
    ):
        return composing.mapping.entity
    return None


def agent_trees(model) -> list:
    """The tree mappings of the agents' models that state a file: the models the scene spawns."""
    instance = quantities.scene_instance(model)
    return [
        mapped
        for mapped in instance.mappings
        if mapped.element in instance.agent_models
        and mapped.mapping.target_type == URI_GEOM_TYPE_KTREE
        and mapped.mapping.model_id in instance.located
    ]


@reader
def agent_assemblies(model) -> list[AgentAssembly]:
    from motion_spec.generation.scene_kdl import chain_for_iri

    graph = model.graph
    kgraph = scene_kinematics(model)
    instance = quantities.scene_instance(model)
    spawned = agent_trees(model)
    file_of = {mapped.mapping.model_id: model_path(mapped.mapping.model_id, graph) for mapped in spawned}
    built_chains = {
        built["iri"]: (tree, built) for tree in world_trees(model) for built in tree["chains"]
    }

    result = []
    for agent in instance.agent_models:
        own = [mapped for mapped in spawned if mapped.element == agent]
        if not own:
            continue
        hosted = list(instance.agent_sensors.get(agent, {}).values())

        # the agent owning the chain's root drives it
        serials = [
            (scene_tree, chain)
            for scene_tree in kgraph.trees
            for chain in scene_tree.chains
            if any(scene_tree.holds(mapped.mapping.target_id, chain.root_body) for mapped in own)
        ]
        if len(serials) > 1:
            raise ConstraintViolation(
                "platform",
                f"agent '{local_name(agent)}' owns the roots of chains "
                f"{', '.join(repr(chain.name) for _tree, chain in serials)} -- an agent drives "
                "one serial chain",
            )
        if not serials:
            # a mobile platform: no serial chain, but the scene still spawns its asset
            root_tree = own[0].mapping.target_id
            root_frame = root_frame_of(root_tree, graph).id
            agent_key = config_key(model, agent, agent, "")
            result.append(
                AgentAssembly(
                    agent=agent,
                    sensors=[],
                    cameras=cameras(model, hosted, ""),
                    devices=[
                        DeviceBinding(
                            kind=kind,
                            config_key=agent_key,
                            realizes="base",
                            cpp_class=known_devices()[kind].cpp_class,
                        )
                        for kind in device_kinds(model).get(agent, [])
                    ],
                    hardware=HardwareBinding(
                        urdf=str(file_of[own[0].mapping.model_id]), model="", tool_body="", tcp_frame=""
                    ),
                    runtime=RuntimeBinding(
                        id="",
                        owner=False,
                        prefix="",
                        owned_trees=[mapped.mapping.target_id for mapped in own],
                        config_key=agent_key,
                    ),
                    tree=root_tree,
                    serial_chain=None,
                    root_body=body_of_frame(root_frame, graph),
                    root_frame=root_frame,
                    chain_root="",
                    tip="",
                    tip_body=None,
                    chain=None,
                    owned_elements=frozenset(),
                )
            )
            continue
        scene_tree, chain = serials[0]
        root_models = [
            mapped for mapped in own if scene_tree.holds(mapped.mapping.target_id, chain.root_body)
        ]
        if len(root_models) > 1:
            raise ConstraintViolation(
                "platform",
                f"agent '{local_name(agent)}' maps the root of chain '{chain.name}' in trees "
                f"{', '.join(repr(local_name(mapped.mapping.target_id)) for mapped in root_models)}"
                " -- one model of the agent holds the chain's root",
            )
        root_model = root_models[0]
        root_tree = root_model.mapping.target_id
        root_frame, root_body = chain.root_frame, chain.root_body
        tip_frame, tip_body = chain.tip_frame, chain.tip_body
        tip_model = instance.composing_model(tip_body, kgraph.tree_of.get(tip_body)) or root_model
        root_name = model_name(model, root_body) or local_name(root_body)
        urdf = file_of[root_model.mapping.model_id]
        # the same file composed twice needs a prefix per use, or the simulator repeats its names
        shared_file = any(
            other.mapping.model_id != root_model.mapping.model_id and file_of[other.mapping.model_id] == urdf
            for other in spawned
        )
        runtime_prefix = f"{local_name(root_tree)}_" if shared_file else ""
        path = []
        for joint in scene_tree.path(chain):
            child = scene_tree.joint_child[joint]
            parent = scene_tree.parent[child]
            between = scene_tree.joints[joint]
            path.append((parent, child, between.frame_on(parent), between.frame_on(child), joint))
        # two arms must not claim each other's models
        chain_bodies = [root_body, tip_body, *(body for edge in path for body in edge[:2])]
        chain_models = [
            mapped
            for mapped in spawned
            if any(scene_tree.holds(mapped.mapping.target_id, body) for body in chain_bodies)
        ]
        chain_tip_body = root_model_tip(root_body, path, root_tree, scene_tree)
        agent_key = config_key(model, agent, agent, "")
        hosted_cameras = cameras(model, hosted, runtime_prefix)
        runtime_ids = {sensor.id: f"{runtime_prefix}{local_name(sensor.id)}" for sensor in hosted}
        mounted_tool = tip_model.mapping.target_id != root_tree
        owners = dict.fromkeys([agent, *(mapped.element for mapped in chain_models)])
        bound = [(owner, "") for owner in owners]
        bound += list(runtime_ids.items())
        kinds_by_element = device_kinds(model)
        realized_by = {
            bound_node: kinds_by_element.get(bound_node, []) for bound_node, _drives in bound
        }
        doubly_realized = [local_name(node) for node, realizing in realized_by.items() if len(realizing) > 1]
        if doubly_realized:
            raise ConstraintViolation(
                "platform",
                f"{', '.join(doubly_realized)} realized by several devices -- one device drives "
                "each bound element",
            )
        device_kind = next(iter(realized_by[agent]), "")
        devices = [
            DeviceBinding(
                kind=kind,
                config_key=config_key(model, bound_node, agent, drives),
                realizes=(
                    str(next((kind for kind in SENSOR_KINDS if kind in get_node_types(graph, bound_node)), ""))
                    if drives
                    else "arm"
                    if bound_node == agent
                    else "tool"
                ),
                cpp_class=known_devices()[kind].cpp_class,
                gripper=known_devices()[kind].gripper,
                wrench=known_devices()[kind].wrench,
                drives=drives,
            )
            for bound_node, drives in bound
            for kind in realized_by[bound_node]
        ]
        owned_trees = [mapped.mapping.target_id for mapped in chain_models]
        chain_root = f"{runtime_prefix}{root_name}"
        tip = f"{runtime_prefix}{model_name(model, chain_tip_body) or local_name(chain_tip_body)}"
        result.append(
            AgentAssembly(
                agent=agent,
                sensors=[
                    SensorBinding(
                        id=runtime_ids[sensor.id],
                        type=kind,
                        uri=str(sensor.id),
                        frame=f"{runtime_prefix}{local_name(sensor.frame)}",
                        local_frame=local_name(sensor.frame),
                        config_key=config_key(model, sensor.id, agent, runtime_ids[sensor.id]),
                        observes={
                            local_name(observed): entity
                            for observed, entity in sensor.observes.items()
                        },
                    )
                    for sensor in hosted
                    if (
                        kind := next(
                            (name for uri, name in SENSOR_KINDS.items() if uri in sensor.types),
                            "",
                        )
                    )
                ],
                cameras=hosted_cameras,
                devices=devices,
                hardware=HardwareBinding(
                    urdf=str(urdf),
                    # empty when only a simulator drives it
                    model=device_kind,
                    tool_body=(
                        f"{runtime_prefix}{model_name(model, tip_body) or local_name(tip_body)}"
                        if mounted_tool
                        else ""
                    ),
                    tcp_frame=f"{runtime_prefix}{local_name(tip_frame)}" if mounted_tool else "",
                ),
                runtime=RuntimeBinding(
                    id="",
                    owner=False,
                    prefix=runtime_prefix,
                    owned_trees=owned_trees,
                    config_key=agent_key,
                ),
                tree=root_tree,
                serial_chain=chain.id,
                root_body=root_body,
                root_frame=root_frame,
                chain_root=chain_root,
                tip=tip,
                tip_body=chain_tip_body,
                chain=ChainBinding(
                    root=chain_root,
                    root_uri=str(root_body),
                    end=tip,
                    tip=tip,
                    **chain_for_iri(built_chains, str(chain.id)),
                ),
                owned_elements=frozenset(
                    element
                    for kinematic_tree in kgraph.trees
                    for element in itertools.chain(
                        kinematic_tree.defining_tree_by_body, kinematic_tree.declaring_tree
                    )
                    if any(kinematic_tree.holds(tree, element) for tree in owned_trees)
                ),
            )
        )

    carried = {
        tree
        for assembly in result
        if assembly.serial_chain is not None
        for tree in assembly.runtime.owned_trees
    }
    kept = [
        assembly
        for assembly in result
        if assembly.serial_chain is not None
        or not carried.intersection(assembly.runtime.owned_trees)
    ]

    composer_by_use = {}
    agent_by_name = {}
    assemblies_by_tree = {}
    for assembly in kept:
        for tree in assembly.runtime.owned_trees:
            assemblies_by_tree.setdefault(tree, []).append(assembly)
        composer = composer_by_use.setdefault(
            (assembly.hardware.urdf, assembly.runtime.prefix), assembly.agent
        )
        if composer != assembly.agent:
            raise ConstraintViolation(
                "platform",
                f"agents '{local_name(composer)}' and '{local_name(assembly.agent)}' compose "
                f"'{assembly.hardware.urdf}' under one prefix '{assembly.runtime.prefix}' -- each "
                "use of one file is prefixed by the local name of the tree it maps, a mobile "
                "platform by none",
            )
        runtime_names = [
            assembly.chain_root,
            assembly.tip,
            assembly.hardware.tool_body,
            assembly.hardware.tcp_frame,
            *(sensor.id for sensor in assembly.sensors),
            *(camera.id for camera in assembly.cameras),
        ]
        for name in filter(None, runtime_names):
            claimant = agent_by_name.setdefault(name, assembly.agent)
            if claimant != assembly.agent:
                raise ConstraintViolation(
                    "platform",
                    f"'{name}' names an element of both '{local_name(claimant)}' and "
                    f"'{local_name(assembly.agent)}' in the composed scene -- only a file "
                    "composed twice is prefixed, so two different files must not share a body, "
                    "site or sensor name",
                )

    def hosts(assembly) -> int:
        """How many assemblies this one is mounted on, through the sites the runtime resolves."""
        on = quantities.mounted_on(model, assembly.root_body, kgraph)
        candidates = assemblies_by_tree.get(on[0], ()) if on is not None else ()
        host = next((candidate for candidate in candidates if candidate is not assembly), None)
        return 1 + hosts(host) if host is not None else 0

    # hosts first: the runtime resolves a parent site as it spawns
    return sorted(kept, key=hosts)


def agent_cameras(model) -> list:
    """Every camera the model's agents carry, as the runtime renders them: the scene's cameras
    the IR states, for a reader that chooses what to record before a run."""
    return [
        camera
        for assembly in agent_assemblies(model)
        for camera in assembly.cameras
    ]


def runtime_frame(model, frame_node, runtime_prefix, owned_elements):
    """A scene frame as the runtime names it, prefixed when this solver owns the tree it is in."""
    frame = quantities.frame(model, frame_node)
    if body_of_frame(frame_node, model.graph) in owned_elements:
        return replace(frame, id=f"{runtime_prefix}{frame.id}")
    return frame


WORLD_OUTPUT_READERS = (
    (GEOM_COORD.PoseCoordinate, quantities.pose),
    (GEOM_COORD.VelocityTwistCoordinate, quantities.velocity_twist),
    *((rdf_type, quantities.joint_quantity) for rdf_type in quantities.JOINT_QUANTITY_TYPES),
    (RBDYN_COORD.WrenchCoordinate, quantities.wrench),
)


def observes_in_frame(model, node, type_, setup: AgentAssembly):
    """Whether an observation is stated in this solver's reference frame, and in which frame node."""
    graph = model.graph
    chain, owned_elements = setup.chain, setup.owned_elements
    if type_ in quantities.JOINT_QUANTITY_TYPES:
        return graph.value(node, KC_STAT["of-joint"]) in owned_elements, None

    seen_by = (
        RBDYN_COORD["as-seen-by"]
        if type_ == RBDYN_COORD.WrenchCoordinate
        else GEOM_COORD["as-seen-by"]
    )
    frame_node = graph.value(node, seen_by)
    if frame_node is None:
        frame_node = quantities.derived_reference_frames(model, node).as_seen_by
    if type_ == RBDYN_COORD.WrenchCoordinate:
        observer = graph.value(node, EST["estimated-by"])
        if observer is not None:
            return graph.value(observer, AGN["of-agent"]) == setup.agent, frame_node
        sensor_frame = quantities.wrench(model, node).sensor_frame
        on_this_chain = (
            sensor_frame is not None
            and body_of_frame(URIRef(sensor_frame.uri), graph) in owned_elements
        )
        return on_this_chain, frame_node
    if frame_node is None:
        return True, frame_node
    frame_body = body_of_frame(frame_node, graph)
    if frame_body in owned_elements:
        return True, frame_node
    endpoint = (
        quantities.pose(model, node).of
        if type_ == GEOM_COORD.PoseCoordinate
        else quantities.velocity_twist(model, node).of
    )
    return chain.placement(endpoint.uri) is not None, frame_node


def materialize_twist_conversions(model, setups) -> list[URIRef]:
    """Have a chain observe each twist in its root's axes, and turn it into the axes of the frame
    the model has it seen by.

    Returns:
        the poses the conversions read, each relative and answered by the world model
    """
    graph = model.graph
    type_ = GEOM_COORD.VelocityTwistCoordinate
    poses = []
    for node in list(graph.subjects(RDF.type, type_)):
        if (node, RDF.type, SOSA.ObservableProperty) not in graph:
            continue
        observing = [
            setup
            for setup in setups.values()
            if observes_in_frame(model, node, type_, setup)[0]
        ]
        if not observing:
            continue
        moved = quantities.velocity_twist(model, node).of
        setup = next(
            (setup for setup in observing if setup.chain.placement(moved.uri) is not None),
            observing[0],
        )
        seen_by = graph.value(node, GEOM_COORD["as-seen-by"])
        if seen_by is None or seen_by == setup.root_frame:
            continue

        observed = model.derived_node(node, "in-root")
        for predicate, value in list(graph.predicate_objects(node)):
            if predicate != GEOM_COORD["as-seen-by"]:
                model.derived.add((observed, predicate, value))
        model.derived.add((observed, GEOM_COORD["as-seen-by"], setup.root_frame))
        graph.remove((node, RDF.type, SOSA.ObservableProperty))
        for solver in list(graph.subjects(SLV["output"], node)):
            graph.remove((solver, SLV["output"], node))
            model.derived.add((solver, SLV["output"], observed))

        pose = model.derived_node(node, "root-in-seen-by")
        operations.emit_derived_pose(model, pose, setup.root_frame, seen_by)
        poses.append(pose)
        operations.convert(
            model,
            node,
            "root-to-seen-by",
            GEOM_OP,
            GEOM_OP.RotateVelocityTwistToProximalWithPose,
            pose,
            observed,
            node,
        )
    return poses


def runtime_output(model, output, type_, frame_node, setup: AgentAssembly):
    """One observation with its frames and names rewritten the way the runtime knows them."""
    runtime = (setup.runtime.prefix, setup.owned_elements)
    if type_ in quantities.JOINT_QUANTITY_TYPES:
        return replace(output, joint_name=f"{setup.runtime.prefix}{output.joint_name}")
    root_frame = setup.root_frame
    if type_ == GEOM_COORD.VelocityTwistCoordinate:
        return replace(output, as_seen_by=runtime_frame(model, frame_node, *runtime))
    if type_ == GEOM_COORD.PoseCoordinate and frame_node is not None:
        seen_by = runtime_frame(model, frame_node, *runtime)
        if frame_node == root_frame:
            wrt_node = URIRef(output.with_respect_to.uri)
            wrt = runtime_frame(model, wrt_node, *runtime)
            if wrt_node == root_frame:
                return output
            return replace(output, relative_to_frame=wrt, seen_by_root=True)
        # only wrt == as-seen-by composes as one relative pose
        wrt_id = output.with_respect_to.id if output.with_respect_to is not None else None
        if wrt_id != (output.as_seen_by.id if output.as_seen_by is not None else None):
            return output
        return replace(output, as_seen_by=seen_by, relative_to_frame=seen_by)
    if type_ != RBDYN_COORD.WrenchCoordinate:
        return output

    if output.estimator is not None:
        renamed = {
            "estimator": replace(
                output.estimator, agent=f"{setup.runtime.prefix}{output.estimator.agent}"
            )
        }
    else:
        renamed = {
            "sensor_name": f"{setup.runtime.prefix}{output.sensor_name}",
            "sensor_frame": runtime_frame(model, URIRef(output.sensor_frame.uri), *runtime),
        }

    reference_node = URIRef(output.reference_point.uri)
    return replace(
        output,
        **renamed,
        reference_point=replace(
            output.reference_point, id=runtime_frame(model, reference_node, *runtime).id
        ),
        as_seen_by=runtime_frame(model, frame_node, *runtime),
    )


@dataclass(frozen=True)
class Robots:
    """Every actuated resource the program commands."""

    serial_chains: list
    platform_velocity: list
    platform_force: list

    @cached_property
    def by_id(self) -> dict:
        """Every solver by its id: how a per-motion slice's `solver_id` is resolved."""
        return {
            solver.id: solver
            for solver in (*self.serial_chains, *self.platform_velocity, *self.platform_force)
        }


# authorable but without template wiring: rejected, not silently dropped
UNIMPLEMENTED_PLATFORM_ALGORITHMS = (
    (SLV_EXT.VelocityDistributionSolver, "velocity-distribution"),
    (SLV_EXT.ForceCompositionSolver, "force-composition"),
)


def chain_observations(model, setup: AgentAssembly) -> list:
    """The world observations a chain answers, as the runtime names them.

    An observation stated in no frame is kept only when its own frame is the chain root.
    """
    graph = model.graph
    root_frame = setup.root_frame
    observations = []
    for type_, read in WORLD_OUTPUT_READERS:
        for observed_node in graph.subjects(RDF.type, type_):
            if (observed_node, RDF.type, SOSA.ObservableProperty) not in graph:
                continue
            in_frame, frame_node = observes_in_frame(model, observed_node, type_, setup)
            if not in_frame:
                continue
            output = runtime_output(model, read(model, observed_node), type_, frame_node, setup)
            frame = output.as_seen_by if isinstance(output, (Pose, SpatialCoordinate)) else None
            if frame_node is None and frame is not None and URIRef(frame.uri) != root_frame:
                continue
            observations.append(output)
    return observations


def serial_chain_solver(
    model, node, setup: AgentAssembly, derivation, detect_pose_ids, observed: list
) -> SolverWithInputAndOutput:
    """One serial-chain solver on its agent's chain setup: its drivers, outputs and constraint rows.

    Parameters:
        detect_pose_ids: the world poses a detect result writes, dropped from the outputs
        observed: the world observations the setup's chain answers, from `chain_observations`; the
            solver commanding the agent reports them, so a log-only one lists none
    """
    graph = model.graph
    log_only = constraint_handler.is_log_only(graph, node)
    if log_only:
        observed = []
    outputs = []
    for output_node in graph[node : SLV["output"]]:
        types = get_node_types(graph, output_node)
        read = next((func for type_, func in WORLD_OUTPUT_READERS if type_ in types), None)
        if read is not None:
            outputs.append(read(model, output_node))
    family = derivation.algorithm_by_solver[node]
    torque_limit = next(
        (
            limit
            for limit in graph.objects(node, ALGO_EXT.limits)
            if NS_MM_QUDT_QTY.Torque
            in graph[graph.value(limit, ALGO_EXT["in"]) : QUDT_SCHEMA.hasQuantityKind]
        ),
        None,
    )
    # in the chain root's axes; Vereshchagin takes the root's acceleration, its opposite
    kgraph = scene_kinematics(model)
    root_in_anchor = kgraph.pose_between(setup.root_frame, kgraph.anchor.id)
    if not isinstance(root_in_anchor, RigidTransform):
        raise ConstraintViolation(
            "solver",
            f"solver '{model.id(node)}': nothing fixes its chain root in the anchor, so the "
            "field cannot be turned into the root's axes",
        )
    field, field_in_anchor = gravity_field(model)
    gravity = root_in_anchor.rotation.inv().apply(field_in_anchor).tolist()
    # copies: several solver nodes may share one agent's setup
    chain = replace(setup.chain)
    solver = SolverWithInputAndOutput(
        id=model.id(node),
        motion_drivers=constraint_handler.motion_drivers(model, derivation, node, chain),
        output=outputs,
        chain=chain,
        hardware=replace(setup.hardware),
        runtime=replace(setup.runtime),
        sensors=setup.sensors,
        devices=setup.devices,
        algorithm=family,
        algorithm_name=family.name,
        velocity_ik=constraint_handler.velocity_ik(model, node, chain),
        log_only=log_only,
        gravity=gravity,
        derived_root_acceleration=[-component or 0.0 for component in gravity],
        gravity_source=model.id(field),
        root_body_iri=str(setup.root_body),
        agent_iri=str(setup.agent),
        torque_saturation=(
            constraint_handler.saturation(model, torque_limit) if torque_limit is not None else None
        ),
    )
    observed_ids = {out.id for out in observed}
    kept = [out for out in solver.output if out.id not in observed_ids]
    # placing writes indexes, and the readers hand one record to every solver
    solver.output = deepcopy(
        [out for out in kept + observed if out.id not in detect_pose_ids]
    )
    solver.motion_drivers = deepcopy(solver.motion_drivers)
    solver.devices = deepcopy(solver.devices)
    # a direction in a moving frame must be turned into the root's axes
    for driver in solver.motion_drivers:
        for constraint in (
            *driver.acceleration_constraint,
            *driver.cartesian_acceleration,
            *driver.cartesian_velocity,
        ):
            constraint.base_aligned = (
                constraint.as_seen_by is None
                or URIRef(constraint.as_seen_by.uri) == setup.root_frame
            )
    solver.constraint_rows = max(
        (
            len(driver.acceleration_constraint)
            + len(driver.cartesian_acceleration)
            + len(driver.cartesian_velocity)
            for driver in solver.motion_drivers
        ),
        default=0,
    )
    return solver


def solvers_in_handler_order(graph, derivation) -> list:
    """The serial-chain solvers in the order their handlers run them, each once.

    A handler runs the solvers its controllers drive first, then the ones it only runs.

    Raises:
        ConstraintViolation: a solver is run by no constraint handler.
    """
    solver_nodes = []
    for handler, plans in derivation.controllers_by_handler.items():
        driven = [plan.solver for plan in plans]
        run = set(derivation.solvers_by_handler.get(handler, ())) - set(driven)
        for solver in [*driven, *run]:
            if solver not in solver_nodes and SLV.SolverWithInputAndOutput in get_node_types(
                graph, solver
            ):
                solver_nodes.append(solver)
    unhandled = set(graph.subjects(RDF.type, SLV.SolverWithInputAndOutput)) - set(solver_nodes)
    if unhandled:
        raise ConstraintViolation(
            "solver",
            f"solvers {', '.join(map(str, unhandled))} are run by no constraint handler, so "
            "nothing says when they run",
        )
    return solver_nodes


def build_robots(model, setups, derivation, backend: str, detect_pose_ids=()) -> Robots:
    """Build every robot the program commands.

    Parameters:
        setups: the assembly of each agent that drives a chain, by agent node
        detect_pose_ids: the world poses a detect result writes; the kinematics do not compute
            them, so no chain lists them among its outputs

    Raises:
        ConstraintViolation: a mobile-platform solver names an algorithm with no codegen wiring,
            a chain runs an unsupported robot model, or no mobile-base device is bound on a
            mobile base that runs on hardware.
    """
    graph = model.graph

    platform_velocity = []
    for node in graph.subjects(RDF.type, SLV["VelocityCompositionSolver"]):
        platform_velocity.append(
            VelocityCompositionSolver(
                model.id(node),
                quantities.velocity_twist(model, graph.value(node, SLV["velocity"])),
                str(graph.value(node, AGN["of-agent"])),
            )
        )

    serial_chains = []
    # solvers on one agent share its setup, and so the observations its chain answers
    observed_by_agent = {}
    for node in solvers_in_handler_order(graph, derivation):
        agent = graph.value(node, AGN["of-agent"])
        setup = setups.get(agent)
        if setup is None:
            raise ConstraintViolation(
                "solver",
                f"solver '{model.id(node)}' runs on agent '{agent}', which the scene binds to no "
                "chain -- a solver drives the chain of the agent it states",
            )
        if agent not in observed_by_agent:
            observed_by_agent[agent] = unique_by_id(chain_observations(model, setup))
        serial_chains.append(
            serial_chain_solver(
                model, node, setup, derivation, detect_pose_ids, observed_by_agent[agent]
            )
        )

    platform_force = []
    for node in graph.subjects(RDF.type, SLV["ForceDistributionSolver"]):
        # without its drivers' forces the platform is commanded nothing
        forces = tuple(
            constraint_handler.cartesian_force_specification(model, force)
            for force in graph[node : SequencePath(SLV["motion-drivers"], SLV["cartesian-force"])]
        )
        platform_force.append(
            ForceDistributionSolver(
                model.id(node),
                model.id(graph.value(node, SLV["configuration"])),
                quantities.wrench(model, graph.value(node, SLV["force"])),
                str(graph.value(node, AGN["of-agent"])),
                forces=forces,
                handlers=tuple(
                    dict.fromkeys(
                        model.id(handler)
                        for driver in graph.objects(node, SLV["motion-drivers"])
                        for handler in graph.objects(driver, PROV.wasDerivedFrom)
                    )
                ),
            )
        )

    for type_, label in UNIMPLEMENTED_PLATFORM_ALGORITHMS:
        unsupported = next(graph.subjects(RDF.type, type_), None)
        if unsupported is not None:
            raise ConstraintViolation(
                "solver",
                f"Mobile-platform solver '{unsupported}' uses algorithm '{label}', which the "
                "motion-spec code generator does not implement yet. Use velocity-composition or "
                "force-distribution instead.",
            )
    if not BACKENDS[backend].world.simulated:
        driven_devices = known_devices()
        unsupported = {
            solver.hardware.model or "(unrecognised)"
            for solver in serial_chains
            if solver.hardware.model not in driven_devices
        }
        if unsupported:
            raise ConstraintViolation(
                "solver",
                f"Unsupported robot model(s) for {backend}: {', '.join(unsupported)}. "
                f"Supported: {', '.join(driven_devices)}",
            )
        base_agents = {solver.agent_iri for solver in (*platform_velocity, *platform_force)}
        for assembly in agent_assemblies(model):
            kinds = [device.kind for device in assembly.devices]
            if str(assembly.agent) in base_agents and [
                driven_devices[kind].mobile_base for kind in kinds
            ] != [True]:
                raise ConstraintViolation(
                    "platform",
                    f"mobile base '{local_name(assembly.agent)}' is realized by "
                    f"{', '.join(kinds) or 'no device'} -- on hardware one mobile-base device "
                    "drives it. Bind one in the platform block: "
                    f"{', '.join(kind for kind, device in driven_devices.items() if device.mobile_base)}",
                )

    return Robots(serial_chains, platform_velocity, platform_force)
