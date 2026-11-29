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
from typing import NamedTuple

from motion_spec_dsl.vocab import (
    AGN,
    ALGO_EXT,
    APP,
    CSTR_HDL,
    EST,
    EXEC,
    GEOM_COORD,
    GEOM_ENT,
    KC,
    KC_STAT,
    QUDT_SCHEMA,
    RBDYN_COORD,
    SENSORS,
    SLV,
    SLV_EXT,
    SOSA,
)
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import ModelBase, get_node_types
from rdf_utils.models.vocab import (
    URI_EXEC_PRED_MAPS,
    URI_EXEC_PRED_MODEL_ENTITY,
    URI_GEOM_TYPE_KTREE,
    URI_QUDT_PRED_UNIT,
    URI_QUDT_PRED_VALUE,
)
from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdf_utils.naming import get_valid_var_name
from rdflib import Graph, URIRef
from rdflib.namespace import DCTERMS, PROV, RDF, SDO
from rdflib.paths import AlternativePath, SequencePath
from scene_dsl.kdl_tree import build_kdl_trees
from scene_dsl.rdf.sensors import (
    CAMERA_TYPES,
    URI_SENS_PRED_CAMERA_KIND,
    URI_SENS_PRED_FIELD_OF_VIEW,
    URI_SENS_PRED_FRAME,
    URI_SENS_PRED_RESOLUTION_HEIGHT,
    URI_SENS_PRED_RESOLUTION_WIDTH,
    URI_SENS_TYPE_CAMERA,
)
from scene_dsl.rdf_parser.kinematics import (
    body_of_frame,
    get_kinematic_mappings,
    kinematic_trees,
    root_frame_of,
    typed,
)
from scene_dsl.rdf_parser.mapped_inertia import model_path
from scene_dsl.rdf_parser.sensors import get_update_rate
from scene_dsl.rdf_parser.vocab import NS_MM_ROS, URI_BDD_PRED_ELEMS
from scipy.spatial.transform import Rotation

from motion_spec.backends import BACKENDS
from motion_spec.classes.base import unique_by_id
from motion_spec.classes.bindings import (
    CameraBinding,
    ChainBinding,
    DeviceBinding,
    HardwareBinding,
    RuntimeBinding,
    SensorBinding,
)
from motion_spec.classes.geometry import (
    Frame,
    Orientation,
    Point,
    Pose,
    Position,
    SimplicialComplex,
    SpatialCoordinate,
    VelocityTwist,
    Wrench,
)
from motion_spec.classes.solvers import (
    AccelerationConstraint,
    CartesianForceSpecification,
    ForceDistributionSolver,
    SolverWithInputAndOutput,
    VelocityCompositionSolver,
)
from motion_spec.rdf_parser import constraint_handler, quantities
from motion_spec.rdf_parser.devices import DEVICES
from motion_spec.rdf_parser.model import local_name, reader, si
from motion_spec.rdf_parser.operations import OPS_GENERIC, OPS_SOLVER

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
    return f"{local_name(owners.pop())}.{local_name(element)}"


@dataclass(frozen=True)
class AgentAssembly:
    """One agent's runtime assets: the chain it drives, what is mounted on it, and where it sits.

    Builder-local machinery, not published -- but its fields are named after the bindings' own,
    so no third naming scheme survives: `urdf`, `owned_trees`, `tip`.
    """

    agent: URIRef
    device: str
    config_key: str
    sensors: list
    cameras: list
    devices: list
    urdf: str
    tree: object
    prefix: str
    owned_trees: list
    serial_chain: object
    root_body: object
    root_frame: object
    chain_root: str
    tip: str
    tip_body: object
    tool_body: str
    tcp_frame: str
    attach_kind: str
    attach_name: str
    pos: list | None
    quat: list | None


@reader
def fixed_attachments(model):
    """Where the scene bolts one model to another, oriented as scene-dsl's tree walk directs it.

    Returns:
        `(attachments, root)`: per attached body, the `(kind, name, frame, parent body, host
        frame)` the scene mounts it by, and the body the world is rooted at
    """
    graph = model.graph
    trees, holders = scene_kinematics(model)
    fixed = [
        (
            tree.parent[child],
            child,
            tree.joints[joint].frame_on(tree.parent[child]),
            tree.joints[joint].frame_on(child),
        )
        for tree in trees
        for child, joint in tree.parent_joint.items()
        if get_node_types(graph, joint) == {KC.Joint}
    ]
    if not fixed:
        return {}, None
    root = body_of_frame(quantities.anchor_frame(model), graph)

    held_by = {child: (parent, parent_frame) for parent, child, parent_frame, _frame in fixed}
    # the tree a model maps that holds the body, innermost first
    owner = {
        body: next(
            (tree for tree in holders[body] if (None, URI_EXEC_PRED_MAPS, tree) in graph), None
        )
        for body in {*held_by, *(parent for parent, _frame in held_by.values())}
    }

    attachments = {}
    for parent_body, child_body, parent_frame, child_frame in fixed:
        # an unbacked body (e.g. a massless bracket) has no site: climb to one that does
        host, host_frame = parent_body, parent_frame
        while (
            host is not None
            and (None, URI_EXEC_PRED_MAPS, host) not in graph
            and owner[host] is None
        ):
            host, host_frame = held_by.get(host, (None, host_frame))
        if host is None:
            attachments[child_body] = ("World", "", child_frame, parent_body, None)
        elif (None, URI_EXEC_PRED_MAPS, child_body) in graph or owner[host] != owner[child_body]:
            if (None, URI_EXEC_PRED_MAPS, host) in graph:
                # the runtime names a scene object's site after the object and its root frame
                name = local_name(quantities.placement_frame(model, host))
                attachments[child_body] = (
                    "Site",
                    f"{local_name(host)}_{name}",
                    host_frame,
                    host,
                    host_frame,
                )
            else:
                attachments[child_body] = (
                    "Site",
                    local_name(host_frame),
                    child_frame,
                    host,
                    host_frame,
                )

    return attachments, root


def cameras(model, hosted, runtime_prefix) -> list:
    """The cameras among an agent's hosted sensors, as the runtime renders them.

    Only rgb lowers: nothing downstream renders a depth image, so a depth camera is reported and
    dropped rather than generating code that cannot run.
    """
    graph = model.graph
    cameras = []
    for sensor in hosted:
        if URI_SENS_TYPE_CAMERA not in get_node_types(graph, sensor):
            continue
        if graph.value(sensor, URI_SENS_PRED_CAMERA_KIND) != CAMERA_TYPES["rgb"]:
            print(
                f"camera '{local_name(sensor)}' is not an rgb camera; not lowered", file=sys.stderr
            )
            continue
        channels = [
            node
            for node in graph.subjects(SOSA.hasFeatureOfInterest, sensor)
            if NS_MM_ROS["Topic"] in get_node_types(graph, node)
        ]
        if len(channels) > 1:
            raise ConstraintViolation(
                "communication",
                f"camera '{local_name(sensor)}' is carried by {len(channels)} channels; a camera "
                "has one provider",
            )
        topic, message = None, None
        if channels:
            topic = str(graph.value(channels[0], NS_MM_ROS["channel-name"]) or "") or None
            message = str(graph.value(channels[0], NS_MM_ROS["type-name"]) or "") or None
        fov = graph.value(sensor, URI_SENS_PRED_FIELD_OF_VIEW)
        fovy_deg = math.degrees(
            si(
                float(graph.value(fov, URI_QUDT_PRED_VALUE).toPython()),
                graph.value(fov, URI_QUDT_PRED_UNIT),
            )
        )
        cameras.append(
            CameraBinding(
                id=f"{runtime_prefix}{local_name(sensor)}",
                width=int(graph.value(sensor, URI_SENS_PRED_RESOLUTION_WIDTH).toPython()),
                height=int(graph.value(sensor, URI_SENS_PRED_RESOLUTION_HEIGHT).toPython()),
                rate_hz=get_update_rate(graph, ModelBase(node_id=sensor, graph=graph)),
                uri=str(sensor),
                # two arms' wrist cameras must not share a frame name
                frame_id=f"{runtime_prefix}{local_name(sensor)}",
                topic=topic,
                message=message,
                frame_uri=str(graph.value(sensor, URI_SENS_PRED_FRAME) or ""),
                fovy_deg=fovy_deg,
            )
        )
    return cameras


def mounting(model, attach_by_body, root_body, root_frame) -> tuple:
    """How an agent's root is mounted: the attach kind and name, then its position and orientation."""
    attachment = attach_by_body.get(root_body, ("World", "", root_frame, None, None))
    attach_kind, attach_name, _frame, _parent_body, _parent_frame = attachment
    position, orientation = quantities.placement_of(
        model, attachment, quantities.anchor_frame(model)
    )
    return attach_kind, attach_name, position, orientation


def platform_assembly(model, agent, own: list, hosted: list, attach_by_body) -> AgentAssembly:
    """A mobile platform: no serial chain, but the scene still spawns its asset."""
    graph = model.graph
    root_binding = own[0]
    root_frame = root_frame_of(root_binding["tree"], graph).id
    root_body = body_of_frame(root_frame, graph)
    attach_kind, attach_name, position, orientation = mounting(
        model, attach_by_body, root_body, root_frame
    )
    return AgentAssembly(
        agent=agent,
        device="",
        config_key=config_key(model, agent, agent, ""),
        sensors=[],
        cameras=cameras(model, hosted, ""),
        devices=[],
        urdf=root_binding["path"],
        tree=root_binding["tree"],
        prefix="",
        owned_trees=[binding["tree"] for binding in own],
        serial_chain=None,
        root_body=root_body,
        root_frame=root_frame,
        chain_root="",
        tip="",
        tip_body=None,
        tool_body="",
        tcp_frame="",
        attach_kind=attach_kind,
        attach_name=attach_name,
        pos=position,
        quat=orientation,
    )


def root_model_tip(root_body, path: list, tree, holders):
    """The body along a chain where the root's own model ends: the last one TREE still holds."""
    tip_body = root_body
    for parent_body, child_body, *_ in path:
        if tree in holders[child_body]:
            tip_body = child_body
        elif tree in holders[parent_body]:
            return parent_body
    return tip_body


def model_name(graph, body) -> str:
    """The name the model mapping BODY knows it by, as scene-dsl's `mapped_model` states: a
    mapping of the body names it; a body under a tree's mapping keeps its own name."""
    mapping = graph.value(None, URI_EXEC_PRED_MAPS, body)
    entity = graph.value(mapping, URI_EXEC_PRED_MODEL_ENTITY) if mapping is not None else None
    return str(entity) if entity else local_name(body)


@reader
def agent_bindings(model) -> dict:
    """Per agent, one row per tree its located models map: the tree, the model node, its file
    and the entity the tree maps to. An unlocated model is metadata and has no row."""
    graph = model.graph
    bindings_by_agent = {}
    for agent, models in quantities.scene_instance(model).agent_models.items():
        rows = bindings_by_agent.setdefault(agent, [])
        for asset_id, asset in models.items():
            source = graph.value(asset_id, DCTERMS.source)
            if source is None:
                continue
            path = str(model_path(asset_id, graph))
            rows.extend(
                {
                    "tree": mapping.target_id,
                    "asset": asset_id,
                    "source": source,
                    "path": path,
                    "entity": mapping.entity or "",
                }
                for mapping in get_kinematic_mappings(asset, URI_GEOM_TYPE_KTREE)
            )
    return bindings_by_agent


@reader
def agent_assemblies(model) -> list[AgentAssembly]:
    graph = model.graph
    trees, holders = scene_kinematics(model)
    attach_by_body, _root = fixed_attachments(model)
    bindings_by_agent = agent_bindings(model)
    agent_by_tree = {row["tree"]: agent for agent, rows in bindings_by_agent.items() for row in rows}
    bindings = [row for rows in bindings_by_agent.values() for row in rows]
    binding_by_tree = {}
    # the same file composed twice needs a prefix per use, or the simulator repeats its names
    assets_by_source = {}
    for row in bindings:
        binding_by_tree.setdefault(row["tree"], row)
        assets_by_source.setdefault(row["source"], set()).add(row["asset"])
    rooted_chains = [
        (scene_tree, chain, holders[chain.root_body])
        for scene_tree in trees
        for chain in scene_tree.chains
    ]

    result = []
    source_by_agent = {}
    for agent, own in bindings_by_agent.items():
        if not own:
            continue
        hosted = [
            sensor
            for modelled in typed(graph.subjects(AGN["of-agent"], agent), AGN.ModelledAgent, graph)
            for sensor in graph.objects(modelled, SOSA.hosts)
        ]

        # the agent owning the chain's root drives it
        own_trees = {binding["tree"] for binding in own}
        serials = [
            (scene_tree, chain)
            for scene_tree, chain, root_holders in rooted_chains
            if own_trees.intersection(root_holders)
        ]
        if len(serials) > 1:
            raise ConstraintViolation(
                "platform",
                f"agent '{local_name(agent)}' owns the roots of chains "
                f"{', '.join(repr(chain.name) for _tree, chain in serials)} -- an agent drives "
                "one serial chain",
            )
        if not serials:
            result.append(platform_assembly(model, agent, own, hosted, attach_by_body))
            source_by_agent[agent] = own[0]["source"]
            continue
        scene_tree, chain = serials[0]
        root_bindings = [binding for binding in own if binding["tree"] in holders[chain.root_body]]
        if len(root_bindings) > 1:
            raise ConstraintViolation(
                "platform",
                f"agent '{local_name(agent)}' maps the root of chain '{chain.name}' in trees "
                f"{', '.join(repr(local_name(binding['tree'])) for binding in root_bindings)} -- "
                "one model of the agent holds the chain's root",
            )
        root_binding = root_bindings[0]
        root_frame, root_body = chain.root_frame, chain.root_body
        attach_kind, attach_name, position, orientation = mounting(
            model, attach_by_body, root_body, root_frame
        )
        tip_binding = next(
            (binding_by_tree[tree] for tree in holders[chain.tip_body] if tree in binding_by_tree),
            root_binding,
        )
        tip_frame, tip_body = chain.tip_frame, chain.tip_body
        root_name = model_name(graph, root_body)
        source_by_agent[agent] = root_binding["source"]
        shared_source = len(assets_by_source[root_binding["source"]]) > 1
        runtime_prefix = f"{local_name(root_binding['tree'])}_" if shared_source else ""
        child_by_joint = {joint: body for body, joint in scene_tree.parent_joint.items()}
        path = []
        for joint in scene_tree.path(chain):
            child = child_by_joint[joint]
            parent = scene_tree.parent[child]
            between = scene_tree.joints[joint]
            path.append((parent, child, between.frame_on(parent), between.frame_on(child), joint))
        # two arms must not claim each other's models
        chain_bodies = [root_body, tip_body, *(body for edge in path for body in edge[:2])]
        chain_trees = {tree for body in chain_bodies for tree in holders[body]}
        chain_bindings = [binding for binding in bindings if binding["tree"] in chain_trees]
        chain_tip_body = root_model_tip(root_body, path, root_binding["tree"], holders)
        agent_key = config_key(model, agent, agent, "")
        hosted_cameras = cameras(model, hosted, runtime_prefix)
        runtime_ids = {sensor: f"{runtime_prefix}{local_name(sensor)}" for sensor in hosted}
        mounted_tool = tip_binding is not root_binding
        owners = dict.fromkeys(
            [agent, *(agent_by_tree[binding["tree"]] for binding in chain_bindings)]
        )
        bound = [(owner, "") for owner in owners]
        bound += list(runtime_ids.items())
        realized_by = {
            bound_node: list(graph.subjects(EXEC["realizes"], bound_node)) for bound_node, _drives in bound
        }
        doubly_realized = [local_name(node) for node, realizing in realized_by.items() if len(realizing) > 1]
        if doubly_realized:
            raise ConstraintViolation(
                "platform",
                f"{', '.join(doubly_realized)} realized by several devices -- one device drives "
                "each bound element",
            )
        agent_device = next(iter(realized_by[agent]), None)
        devices = [
            DeviceBinding(
                kind=str(graph.value(device, SDO.model) or ""),
                config_key=config_key(model, bound_node, agent, drives),
                realizes=(
                    str(next((kind for kind in SENSOR_KINDS if kind in get_node_types(graph, bound_node)), ""))
                    if drives
                    else "arm"
                    if bound_node == agent
                    else "tool"
                ),
                drives=drives,
            )
            for bound_node, drives in bound
            for device in realized_by[bound_node]
        ]
        result.append(
            AgentAssembly(
                agent=agent,
                device=str(graph.value(agent_device, SDO.model) or "") if agent_device else "",
                config_key=agent_key,
                sensors=[
                    SensorBinding(
                        id=runtime_ids[sensor],
                        type=kind,
                        uri=str(sensor),
                        frame=f"{runtime_prefix}{local_name(frame)}",
                        local_frame=local_name(frame),
                        config_key=config_key(model, sensor, agent, runtime_ids[sensor]),
                        observes=[
                            local_name(observed)
                            for observed in graph.objects(sensor, SOSA.observes)
                        ],
                        model_entities={
                            local_name(graph.value(mapping, SOSA.observes)): str(
                                graph.value(mapping, URI_EXEC_PRED_MODEL_ENTITY)
                            )
                            for mapping in graph.subjects(URI_EXEC_PRED_MAPS, sensor)
                            if (mapping, SOSA.observes, None) in graph
                        },
                    )
                    for sensor in hosted
                    if (
                        kind := next(
                            (
                                name
                                for uri, name in SENSOR_KINDS.items()
                                if uri in get_node_types(graph, sensor)
                            ),
                            "",
                        )
                    )
                    and (frame := graph.value(sensor, SENSORS.frame)) is not None
                ],
                cameras=hosted_cameras,
                devices=devices,
                urdf=root_binding["path"],
                tree=root_binding["tree"],
                prefix=runtime_prefix,
                owned_trees=[binding["tree"] for binding in chain_bindings],
                serial_chain=chain.id,
                root_body=root_body,
                root_frame=root_frame,
                chain_root=f"{runtime_prefix}{root_name}",
                tip=f"{runtime_prefix}{model_name(graph, chain_tip_body)}",
                tip_body=chain_tip_body,
                tool_body=(
                    f"{runtime_prefix}{model_name(graph, tip_body)}"
                    if mounted_tool
                    else ""
                ),
                tcp_frame=f"{runtime_prefix}{local_name(tip_frame)}" if mounted_tool else "",
                attach_kind=attach_kind,
                attach_name=attach_name,
                pos=position,
                quat=orientation,
            )
        )
        for sensor in result[-1].sensors:
            if sensor.type == "ForceTorque" and set(sensor.model_entities) != {"Force", "Torque"}:
                raise ConstraintViolation(
                    "platform",
                    f"force-torque sensor '{sensor.id}' maps model entities for "
                    f"{', '.join(sensor.model_entities) or 'nothing'} -- the scene's 'map sensor' names the force and the torque "
                    "sensor that measure it",
                )

    carried = {
        tree
        for assembly in result
        if assembly.serial_chain is not None
        for tree in assembly.owned_trees
    }
    kept = [
        assembly
        for assembly in result
        if assembly.serial_chain is not None or not carried.intersection(assembly.owned_trees)
    ]

    composer_by_use = {}
    agent_by_name = {}
    for assembly in kept:
        composer = composer_by_use.setdefault(
            (source_by_agent[assembly.agent], assembly.prefix), assembly.agent
        )
        if composer != assembly.agent:
            raise ConstraintViolation(
                "platform",
                f"agents '{local_name(composer)}' and '{local_name(assembly.agent)}' compose "
                f"'{assembly.urdf}' under one prefix '{assembly.prefix}' -- each use of one file "
                "is prefixed by the local name of the tree it maps, a mobile platform by none",
            )
        runtime_names = itertools.chain(
            (assembly.chain_root, assembly.tip, assembly.tool_body, assembly.tcp_frame),
            (sensor.id for sensor in assembly.sensors),
            (camera.id for camera in assembly.cameras),
        )
        for name in runtime_names:
            if not name:
                continue
            claimant = agent_by_name.setdefault(name, assembly.agent)
            if claimant != assembly.agent:
                raise ConstraintViolation(
                    "platform",
                    f"'{name}' names an element of both '{local_name(claimant)}' and "
                    f"'{local_name(assembly.agent)}' in the composed scene -- only a file "
                    "composed twice is prefixed, so two different files must not share a body, "
                    "site or sensor name",
                )

    assemblies_by_tree = {}
    for assembly in kept:
        for tree in assembly.owned_trees:
            assemblies_by_tree.setdefault(tree, []).append(assembly)

    def hosts(assembly) -> int:
        """How many assemblies this one is mounted on, through the sites the runtime resolves."""
        attachment = attach_by_body.get(assembly.root_body)
        if attachment is None:
            return 0
        _kind, _name, _frame, parent_body, _parent_frame = attachment
        if parent_body is None:
            return 0
        host = next(
            (
                candidate
                for parent_tree in holders[parent_body]
                for candidate in assemblies_by_tree.get(parent_tree, ())
                if candidate is not assembly
            ),
            None,
        )
        return 1 + hosts(host) if host is not None else 0

    # hosts first: the runtime resolves a parent site as it spawns
    return sorted(kept, key=hosts)


class ChainSetup(NamedTuple):
    """One robot's chain setup, sourced from the scene-dsl graph: the bindings a solver's
    `chain`/`hardware`/`runtime`/`sensors`/`devices` are built from.
    """

    chain: ChainBinding
    hardware: HardwareBinding
    runtime: RuntimeBinding
    sensors: list
    devices: list
    agent: object
    root_body: URIRef | None
    root_frame: URIRef | None
    # the bodies and joints the trees it owns hold
    owned_elements: frozenset




@reader
def scene_graph(model):
    """The imported scene documents on their own, which is what a KDL tree is built from.

    The builder walks every pose relation the graph holds and reads coordinates off each one. A
    motion-spec world quantity is a measurement: it states the frames it relates and carries no
    coordinates at all, so handing the builder the merged graph makes it demand numbers of a
    reading the run has yet to take.
    """
    graph = Graph()
    for document in model.graph.graphs():
        if (None, RDF["type"], GEOM_ENT.KinematicTree) in document:
            graph += document
    return graph


@reader
def scene_kinematics(model):
    """The scene's trees as scene-dsl reads them, and the trees holding each of their bodies,
    joints and chains, innermost first.

    A tree holds what it defines or declares and what the trees it composes hold, as the trees'
    own nesting states it -- not as their IRIs happen to nest.

    Returns:
        `(trees, holders)`: the scene-dsl trees, and per element the trees holding it
    """
    trees = kinematic_trees(scene_graph(model))
    holders = {}
    for tree in trees:
        holder_of = {
            inner: outer for outer, inners in tree.nested_trees.items() for inner in inners
        }
        for element, innermost in (
            *tree.defining_tree_by_body.items(),
            *tree.declaring_tree.items(),
        ):
            held_by = [innermost]
            while held_by[-1] in holder_of:
                held_by.append(holder_of[held_by[-1]])
            holders[element] = held_by
    return trees, holders


def agent_cameras(model) -> list:
    """Every camera the model's agents carry, as the runtime renders them: the scene's cameras
    the IR states, for a reader that chooses what to record before a run."""
    return [
        camera
        for assembly in agent_assemblies(model)
        for camera in assembly.cameras
    ]


def robot_setups(model):
    """Per-robot chain setups, sourced from the scene-dsl graph.

    Returns:
        `(setups_by_node, trees)`: the setup for each robot's abstract agent node -- the target
        of a solver's `agn:of-agent` -- and every distinct scene tree, which the one world model
        is built from
    """
    from motion_spec.generation.scene_kdl import chain_for_iri

    # an incomplete scene fixture may carry no tree to slice
    trees = []
    for document in model.graph.graphs():
        if (None, RDF["type"], GEOM_ENT.KinematicTree) not in document:
            continue
        header, namespace = model.scene_headers.get(document.identifier, (None, None))
        trees.extend(
            {**tree, "namespace": namespace, "header": header} for tree in build_kdl_trees(document)
        )
    _scene_trees, holders = scene_kinematics(model)
    chains = {chain["iri"]: (tree, chain) for tree in trees for chain in tree["chains"]}

    setups_by_node = {}
    for assembly in agent_assemblies(model):
        if assembly.serial_chain is None:
            continue
        chain = chain_for_iri(chains, str(assembly.serial_chain))
        owned_trees = set(assembly.owned_trees)
        # the bound device states the model; with none, only a simulator drives the chain
        robot_model = DEVICES[assembly.device].robot_model if assembly.device else ""
        setup = ChainSetup(
            chain=ChainBinding(
                root=assembly.chain_root,
                root_uri=str(assembly.root_body),
                end=assembly.tip,
                tip=assembly.tip,
                tree=chain["tree"],
                namespace=chain["namespace"],
                name=chain["name"],
                joints=chain["joints"],
                frames=chain["frames"],
                bodies=chain["bodies"],
                tip_segment=chain["tip_segment"],
                joint_segments=chain["joint_segments"],
                world_root=chain["world_root"],
                world_tip=chain["world_tip"],
                tree_root=chain["tree_root"],
                world_segments=chain["world_segments"],
            ),
            hardware=HardwareBinding(
                urdf=assembly.urdf,
                model=robot_model,
                tool_body=assembly.tool_body,
                tcp_frame=assembly.tcp_frame,
            ),
            runtime=RuntimeBinding(
                id="",
                owner=False,
                prefix=assembly.prefix,
                owned_trees=assembly.owned_trees,
                config_key=assembly.config_key,
            ),
            sensors=assembly.sensors,
            devices=assembly.devices,
            agent=assembly.agent,
            root_body=assembly.root_body,
            root_frame=assembly.root_frame,
            owned_elements=frozenset(
                element for element, trees in holders.items() if owned_trees.intersection(trees)
            ),
        )
        setups_by_node[assembly.agent] = setup

    return setups_by_node, trees


def tree_segments(model, setups, trees=()) -> dict:
    """Every scene element the built trees carry, by IRI, named as the world model names it.

    A chain resolves the whole tree it is sliced from, not only the part it articulates, so a
    frame no chain reaches -- a fixed camera watching the scene -- resolves here just the same.
    A tree no chain is sliced from at all -- a free body, placed by what measures it -- is still
    added to the world model, so its segments resolve alongside them. A body's root frame is
    where the body's segment is, so it resolves to that segment as it does on a chain.
    """
    graph = model.graph
    exact = {tree["root_iri"]: tree["root"] for tree in trees}
    exact |= {segment["iri"]: segment["name"] for tree in trees for segment in tree["segments"]}
    exact |= {
        str(root_frame_of(URIRef(iri), graph).id): name
        for iri, name in exact.items()
        if GEOM_ENT.RigidBody in get_node_types(graph, URIRef(iri))
    }
    placed = {
        iri: segment
        for setup in setups.values()
        for iri, segment in setup.chain.world_segments.items()
    }
    return placed | exact


def placed_on_chain(carrier) -> tuple[tuple[object, bool], ...]:
    """What of one carrier the generated code asks forward kinematics for, and which authority
    answers: the one world model, or this chain's own numbering.

    Only these reach kinematics, so only these need placing. A record may name frames it never
    resolves through the chain -- a twist states the point it is taken about -- and placing
    those would reject a model over a frame nothing looks up.
    """
    if isinstance(carrier, Wrench) and carrier.estimator is not None:
        return ((carrier.reference_point, True), (carrier.as_seen_by, True))
    if isinstance(carrier, Wrench):
        return (
            (carrier.sensor_frame, True),
            (carrier.reference_point, True),
            (carrier.as_seen_by, True),
        )
    if isinstance(carrier, CartesianForceSpecification):
        # `f_ext` is indexed chain-relative
        return ((carrier.attached_to, False), (carrier.attached_to, True))
    if isinstance(carrier, AccelerationConstraint):
        return ((carrier.as_seen_by, True),)
    if isinstance(carrier, VelocityTwist):
        return ((carrier.of, True), (carrier.as_seen_by, True))
    if isinstance(carrier, Pose) and carrier.relative_to_frame is not None:
        return ((carrier.of, True), (carrier.relative_to_frame, True))
    if isinstance(carrier, (Position, Orientation, Pose)):
        return ((carrier.of, isinstance(carrier, Pose)),)
    return ()


def place_on_chain(
    chain, item: Point | Frame | SimplicialComplex, owner: str, world_fk: bool, world_index: dict
) -> str | None:
    """Resolve where one frame, point or body sits, once, while generating.

    The generated code is handed a resolved index, never a name: a name would have to be matched
    at run time, and a frame that matched nothing would surface as a dead controller on the first
    tick instead of an error here. A world-model read resolves to the exact tree segment of any
    tree the world model holds -- a body on a tree of its own included -- so its constant offset
    needs no run-time math; a chain-local read still resolves to the chain's own segment index,
    which has no offset to compose onto.

    Returns:
        the full tree segment name for a world-model read, else None
    """
    if world_fk:
        segment = chain.world_segments.get(item.uri) or world_index.get(item.uri)
        if segment is None:
            raise ConstraintViolation(
                "geometry",
                f"'{item.id}' is absent from every tree the world model holds, so it cannot be "
                f"asked where solver '{owner}' should read it from.",
            )
        return segment
    placement = chain.frames.get(item.uri)
    if placement is None and item.uri in chain.bodies:
        placement = {"index": chain.bodies[item.uri], "offset": None}
    if placement is None:
        raise ConstraintViolation(
            "geometry",
            f"'{item.id}' is not on the chain '{chain.name}' that {owner} runs on, so no "
            f"forward kinematics reaches it. It has to be a frame or body the chain from "
            f"'{chain.root}' to '{chain.tip}' passes through.",
        )
    if placement["offset"] is not None:
        raise ConstraintViolation(
            "geometry",
            f"'{item.id}' sits at a pose on its body that no segment of '{chain.name}' stands "
            f"for. Composing that offset onto the forward kinematics is not implemented; give "
            f"the frame a segment of its own, by making it a chain endpoint or its body's root.",
        )
    if item.segment is None:
        item.segment = placement["index"]
    return None


def place_solver_on_chain(solver, world_index: dict, root_by_segment: dict) -> list[dict]:
    """Place every frame, point and body the solver's generated code asks kinematics for.

    Returns:
        one `{solver_id, frame_id, segment_name, tree_root}` record per world-model read this
        solver makes; `tree_root` names the root of the tree carrying the segment when the chain
        root is not above it, which is where the joints placing it must be required from, and is
        None otherwise
    """
    carriers = [
        *solver.output,
        *(
            constraint
            for driver in solver.motion_drivers
            for constraint in (
                *driver.acceleration_constraint,
                *driver.cartesian_acceleration,
                *driver.cartesian_velocity,
            )
        ),
        *(force for driver in solver.motion_drivers for force in driver.cartesian_force),
    ]
    reads = [read for carrier in carriers for read in placed_on_chain(carrier)]
    reads += [
        read
        for driver in solver.motion_drivers
        for force in driver.cartesian_force
        for read in ((force.force.reference_point, True), (force.force.as_seen_by, True))
    ]
    segment_by_frame: dict[str, str] = {}
    off_branch: set[str] = set()
    for item, world_fk in reads:
        if not isinstance(item, (Point, Frame, SimplicialComplex)):
            continue
        segment = place_on_chain(solver.chain, item, solver.id, world_fk, world_index)
        if segment is None:
            continue
        if segment_by_frame.setdefault(item.uri, segment) != segment:
            raise ConstraintViolation(
                "geometry",
                f"'{item.uri}' resolves to two segments of the tree solver '{solver.id}' "
                f"runs on: '{segment_by_frame[item.uri]}' and '{segment}'.",
            )
        solver.world_index_names[item.uri] = get_valid_var_name(segment)
        if item.uri not in solver.chain.frames and item.uri not in solver.chain.bodies:
            off_branch.add(item.uri)

    return [
        {
            "solver_id": solver.runtime.owner_id,
            "frame_id": solver.world_index_names[uri],
            "segment_name": segment,
            "tree_root": (
                root_by_segment.get(segment, solver.chain.tree_root) if uri in off_branch else None
            ),
        }
        for uri, segment in segment_by_frame.items()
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


def observes_in_frame(model, node, type_, setup: ChainSetup):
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
    if frame_body == setup.root_body:
        return True, frame_node
    on_this_chain = frame_body in owned_elements
    if on_this_chain:
        return True, frame_node
    endpoint = (
        quantities.pose(model, node).of
        if type_ == GEOM_COORD.PoseCoordinate
        else quantities.velocity_twist(model, node).of
    )
    return endpoint.uri in chain.frames or endpoint.uri in chain.bodies, frame_node


def runtime_output(model, output, type_, node, frame_node, setup: ChainSetup):
    """One observation with its frames and names rewritten the way the runtime knows them."""
    runtime = (setup.runtime.prefix, setup.owned_elements)
    if type_ in quantities.JOINT_QUANTITY_TYPES:
        return replace(output, joint_name=f"{setup.runtime.prefix}{output.joint_name}")
    root_frame = setup.root_frame
    if type_ == GEOM_COORD.VelocityTwistCoordinate:
        seen_by = runtime_frame(model, frame_node, *runtime)
        return replace(output, as_seen_by=seen_by, seen_by_root=frame_node == root_frame)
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
        sensor_frame = URIRef(output.sensor_frame.uri) if output.sensor_frame else None
        renamed = {
            "sensor_name": f"{setup.runtime.prefix}{output.sensor_name}",
            "sensor_frame": runtime_frame(model, sensor_frame, *runtime),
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
    """Every actuated resource the program commands, and the calls that drive them."""

    serial_chains: list
    platform_velocity: list
    platform_force: list
    schedule_steps: list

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


def chain_observations(model, setup: ChainSetup) -> list:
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
            output = runtime_output(
                model, read(model, observed_node), type_, observed_node, frame_node, setup
            )
            frame = output.as_seen_by if isinstance(output, (Pose, SpatialCoordinate)) else None
            if frame_node is None and frame is not None and URIRef(frame.uri) != root_frame:
                continue
            observations.append(output)
    return observations


def serial_chain_solver(
    model, node, setup: ChainSetup, derivation, detect_pose_ids, observed: list
) -> SolverWithInputAndOutput:
    """One serial-chain solver on its agent's chain setup: its drivers, outputs and constraint rows.

    Parameters:
        detect_pose_ids: the world poses a detect result writes, dropped from the outputs
        observed: the world observations the setup's chain answers, from `chain_observations`
    """
    graph = model.graph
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
    field = next(graph.subjects(RDF.type, RBDYN_COORD.UniformGravitationalFieldCoordinate), None)
    if field is None:
        raise ConstraintViolation(
            "solver",
            f"solver '{model.id(node)}' runs a serial chain but the model states no gravity, so its "
            "dynamics and wrench compensation have no field; state "
            "'gravity <name> { as-seen-by: <frame> } = (x, y, z) m/s^2' in a shared world block",
        )
    placement = quantities.frame_placement(
        model, setup.root_frame, graph.value(field, RBDYN_COORD["as-seen-by"])
    )
    if placement is None:
        raise ConstraintViolation(
            "solver",
            f"solver '{model.id(node)}': nothing places its chain root in the frame gravity is "
            "stated in, so the field cannot be turned into the root's axes",
        )
    _position, root_orientation = placement
    gravity = Rotation.from_quat(root_orientation).inv().apply(
        quantities.parse_xyz(model, field)
    ).tolist()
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
        gravity=gravity,
        derived_root_acceleration=[-component or 0.0 for component in gravity],
        gravity_source=model.id(field),
        root_body_iri=str(setup.root_body) if setup.root_body is not None else "",
        agent_iri=str(setup.agent) if setup.agent is not None else "",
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
    root_axes = {setup.root_frame} if setup.root_frame else set()
    # a direction in a moving frame must be turned into the root's axes
    for driver in solver.motion_drivers:
        for constraint in (
            *driver.acceleration_constraint,
            *driver.cartesian_acceleration,
            *driver.cartesian_velocity,
        ):
            constraint.base_aligned = (
                constraint.as_seen_by is None or URIRef(constraint.as_seen_by.uri) in root_axes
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
    for handler in sorted(
        graph.subjects(RDF.type, CSTR_HDL["ConstraintHandler"]),
        key=lambda node: int(graph.value(node, APP.order).value),
    ):
        driven = [plan.solver for plan in derivation.controllers_by_handler.get(handler, ())]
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


def build_robots(model, schedule, setups, derivation, backend: str, detect_pose_ids=()) -> Robots:
    """Build every robot the program commands, and schedule the calls that drive them.

    Parameters:
        schedule: the active scope; the steps join `Robots.schedule_steps`
        setups: the chain setup per agent node, from `robot_setups`
        detect_pose_ids: the world poses a detect result writes; the kinematics do not compute
            them, so no chain lists them among its outputs

    Raises:
        ConstraintViolation: a mobile-platform solver names an algorithm with no codegen wiring,
            or a chain runs an unsupported robot model.
    """
    graph = model.graph
    steps = []

    platform_velocity = []
    for node in graph.subjects(RDF.type, SLV["VelocityCompositionSolver"]):
        platform_velocity.append(
            VelocityCompositionSolver(
                model.id(node),
                model.id(graph.value(node, SLV["configuration"])),
                quantities.velocity_twist(model, graph.value(node, SLV["velocity"])),
                str(graph.value(node, AGN["of-agent"])),
            )
        )
        steps.extend(schedule.of([node], OPS_GENERIC + OPS_SOLVER))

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
        driven = graph[
            node : SequencePath(
                SLV["motion-drivers"], AlternativePath(SLV["cartesian-force"], SLV["joint-force"])
            )
        ]
        steps.extend(schedule.of(driven, OPS_GENERIC + OPS_SOLVER))

    platform_force = []
    for node in graph.subjects(RDF.type, SLV["ForceDistributionSolver"]):
        # without its drivers' forces the platform is commanded nothing
        driven = list(graph[node : SequencePath(SLV["motion-drivers"], SLV["cartesian-force"])])
        forces = tuple(
            constraint_handler.cartesian_force_specification(model, force) for force in driven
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
        steps.extend(schedule.of([node, *driven], OPS_GENERIC + OPS_SOLVER))

    for type_, label in UNIMPLEMENTED_PLATFORM_ALGORITHMS:
        unsupported = next(graph.subjects(RDF.type, type_), None)
        if unsupported is not None:
            raise ConstraintViolation(
                "solver",
                f"Mobile-platform solver '{unsupported}' uses algorithm '{label}', which the "
                "motion-spec code generator does not implement yet. Use velocity-composition or "
                "force-distribution instead.",
            )
    driven_devices = BACKENDS[backend].devices
    if driven_devices is not None:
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

    return Robots(serial_chains, platform_velocity, platform_force, steps)
