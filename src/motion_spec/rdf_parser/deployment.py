# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The execution platform: the backend it implies, the deployment config beside it, the agents'
home positions and config poses, and the ROS publishers the deployment turns on.

Nothing derives the platform: it is read as authored, and validated as it is read -- a scene
object on real hardware, an undriven device, an unbound sensor.
"""

from __future__ import annotations

import itertools
import tomllib
from pathlib import Path

from motion_spec_dsl.vocab import CSTR, ENV, EXEC, GEOM_ENT, MAP, SOSA
from rdf_utils import MediaType
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.common import get_node_types
from rdf_utils.models.geom_rel import relation_neighbors
from rdf_utils.models.prov import get_file_path
from rdf_utils.models.vocab import URI_GEOM_TYPE_POSE, URI_GEOM_TYPE_RIGID_BODY
from rdflib import URIRef
from rdflib.namespace import DCTERMS, PROV, RDF, SDO, SSN
from scene_dsl.rdf_parser.mappings import get_model_mappings

from motion_spec.backends import BACKENDS
from motion_spec.backends.device import known_devices
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.model import local_name, reader

GEOMETRIC_ENTITY_TYPES = {
    GEOM_ENT.Point,
    GEOM_ENT.Frame,
    GEOM_ENT.SimplicialComplex,
    GEOM_ENT.RigidBody,
    ENV.RigidObject,
}


@reader
def config_entity(model) -> URIRef | None:
    """The deployment config's file entity: the one the DSL's provenance marks as TOML.

    Raises:
        ConstraintViolation: the model marks more than one.
    """
    configs = set(model.graph.subjects(DCTERMS.format, MediaType.TOML.iri))
    if len(configs) > 1:
        raise ConstraintViolation(
            "platform",
            f"the model is deployed with {len(configs)} TOML configs -- a deployment has at "
            "most one config",
        )
    return next(iter(configs), None)


@reader
def platform_facts(model) -> dict:
    """The execution platform MODEL declares, as one record every consumer reads.

    The authored node's IRI, its name, whether it is simulated, the backend serving it (None for
    a simulation platform no backend serves) and the deployment config beside it, the file of
    `config_entity`. Platform identity comes from here and is never re-derived from the backend
    token or from substrings of an id. A reader of a generation reads it from the generation's
    model document; generation checks it with `read_platform`.
    """
    graph = model.graph
    contexts = set(graph.subjects(RDF.type, EXEC.ExecutionContext))
    if len(contexts) > 1:
        raise ConstraintViolation(
            "platform",
            f"the model is deployed by {len(contexts)} exec-contexts -- a deployment is one "
            "exec-context",
        )
    simulation = next(graph.subjects(RDF.type, EXEC.Simulation), None)
    context = simulation or next(graph.subjects(RDF.type, EXEC.RealWorld), None)
    config = config_entity(model)
    path = get_file_path(graph, config) if config is not None else None
    name = (
        str(graph.value(graph.value(simulation, SSN.deployedOnPlatform), SDO.name) or "")
        if simulation is not None
        else None
    )
    served = [
        backend.name
        for backend in BACKENDS.values()
        if backend.world.simulated == (simulation is not None)
        and (name is None or backend.world.name == name.casefold())
    ]
    return {
        "uri": str(context) if context is not None else None,
        "name": name,
        "simulated": simulation is not None,
        "backend": served[0] if served else None,
        "config": str(path) if path is not None else None,
    }


@reader
def device_kinds(model) -> dict[URIRef, list[str]]:
    """The kind (`sdo:model`) of each device the platform binds, by the element it realizes."""
    kinds: dict[URIRef, list[str]] = {}
    for device, element in model.graph.subject_objects(EXEC["realizes"]):
        kinds.setdefault(element, []).append(str(model.graph.value(device, SDO.model) or ""))
    return kinds


@reader
def read_platform(model) -> dict:
    """The execution platform the model declares, `platform_facts`, checked for generation.

    Raises:
        ConstraintViolation: the model declares no exec-context, names a simulation platform
            with no backend; real-world execution constrains a scene object, binds a device no
            backend drives, or reads a sensor with no device bound.
    """
    platform = platform_facts(model)
    if platform["simulated"]:
        if platform["backend"] is None:
            known = [backend.world.name for backend in BACKENDS.values() if backend.world.simulated]
            raise ConstraintViolation(
                "platform",
                f"'{platform['name']}' is no known simulator. Known: {', '.join(known)}",
            )
        return platform
    if platform["uri"] is None:
        raise ConstraintViolation(
            "platform",
            "the model declares no exec-context, so nothing says what it runs on -- declare one "
            "with its scene, platform and timestep",
        )
    reject_scene_objects_on_hardware(model)
    kinds_by_element = device_kinds(model)
    driven = known_devices()
    for element, kinds in kinds_by_element.items():
        for kind in kinds:
            if kind not in driven:
                raise ConstraintViolation(
                    "platform",
                    f"'{local_name(element)}' is realized by '{kind}', which is no known device. "
                    f"Known: {', '.join(sorted(driven))}",
                )
    # on hardware an unbound sensor reads uninitialised memory
    unbound = [
        local_name(sensor)
        for sensor in set(model.graph.objects(None, SOSA.madeBySensor))
        if sensor not in kinds_by_element
    ]
    if unbound:
        raise ConstraintViolation(
            "platform",
            "real-world execution reads sensor(s) with no device bound: "
            f"{', '.join(unbound)}. Bind one in the platform block, or stop reading the "
            "sensor.",
        )
    return platform


def reject_scene_objects_on_hardware(model) -> None:
    """Reject a scene object a constraint is stated on and nothing observes: on hardware its pose
    would come from a simulator that is not running.

    An object the scene only places -- the table the arm stands on, the furniture around it --
    is left alone: no run-time value is read off it. So is one a perception source observes,
    which is the case the simulator was standing in for.
    """
    graph = model.graph
    constrained = entities_from(
        graph,
        {
            quantity
            for constraint in graph.subjects(RDF.type, CSTR.Constraint)
            for quantity in graph.objects(constraint, CSTR.quantity)
        },
    )
    observed = entities_from(graph, set(graph.objects(None, SOSA.hasFeatureOfInterest)))
    objects = []
    for obj, models in quantities.scene_instance(model).object_models.items():
        bodies = [
            mapping.target_id
            for asset in models.values()
            for mapping in get_model_mappings(asset, URI_GEOM_TYPE_RIGID_BODY)
        ]
        entities = {
            obj,
            *bodies,
            *(frame for body in bodies for frame in graph.objects(body, GEOM_ENT.simplices)),
        }
        if entities & constrained and not entities & observed:
            objects.append(local_name(obj))
    if objects:
        raise ConstraintViolation(
            "platform",
            f"real-world execution constrains scene object(s) ({', '.join(objects)}) that nothing "
            "observes: their poses come from a simulator, and nothing measures them on hardware. "
            "Detect them with a perception action, drop the constraint, or model "
            "the location as an authored frame.",
        )


def entities_from(graph, starts: set) -> set:
    """The geometric entities reachable from the given nodes, first entity per branch."""
    queue = list(starts)
    seen, entities = set(), set()
    while queue:
        node = queue.pop()
        if node in seen or not isinstance(node, URIRef):
            continue
        seen.add(node)
        if GEOMETRIC_ENTITY_TYPES & get_node_types(graph, node):
            entities.add(node)
            continue
        queue.extend(graph.objects(node, None))
        for view in graph.subjects(MAP.subobject, node):
            queue.extend(graph.objects(view, MAP.superobject))

    return entities


def platform_config(model) -> dict:
    """The deployment config the exec-context declares, parsed: the one reader of the file.

    Not memoized: the file is retuned without regenerating, and a generation's model outlives
    the run that reads it.

    Raises:
        RuntimeError: the declared config file does not exist.
        tomllib.TOMLDecodeError: the file is no TOML.
    """
    config = platform_facts(model)["config"]
    if not config:
        return {}
    resolved = Path(config)
    if not resolved.is_file():
        raise RuntimeError(f"{resolved} does not exist, but the exec-context declares it.")

    return tomllib.loads(resolved.read_text())


# only a simulated run resets to it
AGENT_HOME_KEY = "home"

CONFIG_POSE_FIELDS = ("position", "orientation")


def agent_home_positions(platform: dict, serial_chains, config: dict) -> dict:
    """Each agent's reset joint configuration, keyed the way its config key names it.

    Authored beside the model rather than baked into a template, and with no default: a simulated
    deployment that states none is rejected, because a wrong home is silent and a missing one
    should not be.

    Raises:
        ConstraintViolation: a simulated platform declares no config, or the config states no home
            for an agent the model drives.
    """
    if not platform["simulated"]:
        return {}
    owners = [solver for solver in serial_chains if solver.runtime.owner]
    if not owners:
        return {}
    if not platform["config"]:
        raise ConstraintViolation(
            "platform",
            'A simulated platform must declare `config: "<file>.toml"` in its exec-context, '
            "stating a [<agent>] home for every agent it drives.",
        )
    homes = {
        f"{alias}.{leaf}": [float(value) for value in entry[AGENT_HOME_KEY]]
        for alias, entries in config.items()
        if isinstance(entries, dict)
        for leaf, entry in entries.items()
        if isinstance(entry, dict) and entry.get(AGENT_HOME_KEY)
    }
    missing = [
        solver.runtime.config_key for solver in owners if solver.runtime.config_key not in homes
    ]
    if missing:
        raise ConstraintViolation(
            "platform",
            f"{platform['config']} states no home for {missing}. Every agent the model drives "
            "needs one; add a [<agent>] section with `home = [...]`.",
        )

    return homes


def config_poses(model, config: dict) -> dict:
    """Poses the deployment states rather than the model: what to fill and where to read it.

    A device's key is derived, because the element it realizes already names it. A pose's is
    authored -- the model writes `[config.<key>]`, and that key is the only statement of which
    section it means. Presence and shape are checked here and the numbers are not, so retuning
    a pose needs no regeneration.

    Returns:
        per model node reading a pose, its config key and the section CONFIG states there

    Raises:
        ConstraintViolation: the config states no section for a pose, or one that is not a
            position and an orientation of three numbers each.
    """
    entity = config_entity(model)
    if entity is None:
        return {}
    poses = {}
    for node in set(model.graph.subjects(PROV.wasDerivedFrom, entity)):
        key = str(model.graph.value(node, SDO.identifier))
        section = config
        for segment in key.split("."):
            section = section.get(segment, {}) if isinstance(section, dict) else {}
        if not section:
            raise ConstraintViolation(
                "platform",
                f"Pose '{local_name(node)}' reads [config.{key}], which the deployment config "
                f"does not state. Add a [{key}] section with `position = [x, y, z]` and "
                "`orientation = [rx, ry, rz]`.",
            )
        for field_name in CONFIG_POSE_FIELDS:
            values = section.get(field_name)
            if not isinstance(values, list) or len(values) != 3:
                raise ConstraintViolation(
                    "platform", f"[{key}] states no three-number `{field_name}`."
                )
        poses[node] = (key, section)

    return poses


ROS_JOINT_STATES_KEY = "ros.joint_states"


def ros_joint_states(config: dict, serial_chains) -> dict | None:
    """The joint-state publisher the deployment asked for: the config key its topic and rate are
    read from at runtime, and per joint the data values one message reports.

    Raises:
        ConstraintViolation: the model drives no serial chain to report.
    """
    # presence is the switch; an empty section means all defaults
    if "joint_states" not in (config.get("ros") or {}):
        return None
    joints = []
    for solver in serial_chains:
        if not solver.runtime.owner:
            continue
        by_channel: dict[str, dict[int, str]] = {}
        for sample in solver.joint_space_samples:
            by_channel.setdefault(sample["channel"], {})[sample["index"]] = sample["id"]
        # runtime channels are scoped, so published names are too
        for index, joint in enumerate(solver.chain.joints):
            joints.append(
                {
                    "name": f"{solver.runtime.prefix}{joint.name}",
                    "position": by_channel["q"][index],
                    # None where the arm does not measure it
                    "velocity": by_channel.get("qd", {}).get(index),
                    "effort": by_channel["tau_ctrl"][index],
                }
            )
        # grippers report no joint velocity or effort, so only position is published
        device_outputs = (output for device in solver.devices for output in device.joint_outputs)
        joints.extend(
            {"name": output.joint_name, "position": output.id}
            for output in itertools.chain(solver.output, device_outputs)
            if output.type == "JointPosition" and output.joint_index is None
        )
    if not joints:
        raise ConstraintViolation(
            "platform",
            f"[{ROS_JOINT_STATES_KEY}] is declared, but the model drives no serial chain whose "
            "joints it could report.",
        )

    return {"config_key": ROS_JOINT_STATES_KEY, "joints": joints}


ROS_CLOCK_KEY = "ros.clock"


def ros_clock(platform: dict, config: dict) -> dict | None:
    """The simulation-clock publisher the deployment asked for: the config key its topic and rate
    are read from at runtime.

    Raises:
        ConstraintViolation: the platform is not a simulation.
    """
    if "clock" not in (config.get("ros") or {}):
        return None
    if not platform["simulated"]:
        raise ConstraintViolation(
            "platform",
            f"[{ROS_CLOCK_KEY}] publishes the simulation clock, and this platform is not a "
            "simulation; its loop already runs on the wall clock other nodes read.",
        )
    return {"config_key": ROS_CLOCK_KEY}


ROS_TF_KEY = "ros.tf"


def frames_placed_by_camera(model, camera_frame: URIRef) -> list[URIRef]:
    """What perception places with a camera: its frame and every frame posed against that,
    directly or through another frame posed against it.
    """
    frames = [camera_frame]
    for wrt in frames:
        for posed, _pose in relation_neighbors(wrt, URI_GEOM_TYPE_POSE, model.graph, reverse=True):
            if posed not in frames:
                frames.append(posed)
    return frames


def ros_tf(
    model, config: dict, serial_chains, cameras, world_index: dict, ports: dict
) -> dict | None:
    """The tf publisher the deployment asked for: the config key its topic and rate are read
    from at run time, the anchor segment the forest hangs from, the segments the run observes
    and so never publishes, and the free roots the program measures itself and so does.

    Raises:
        ConstraintViolation: the model drives no serial chain whose tree it could report; a
            driven chain stands in a tree that is not the anchor's.
    """
    if "tf" not in (config.get("ros") or {}):
        return None
    owners = [solver for solver in serial_chains if solver.runtime.owner]
    if not owners:
        raise ConstraintViolation(
            "platform",
            f"[{ROS_TF_KEY}] is declared, but the model drives no serial chain whose tree it "
            "could report.",
        )
    # agents reads the platform through this module
    from motion_spec.rdf_parser.scene import scene_kinematics

    anchor = world_index[str(scene_kinematics(model).anchor.id)]
    stray = next((solver for solver in owners if solver.chain.tree_root != anchor), None)
    if stray is not None:
        raise ConstraintViolation(
            "platform",
            f"[{ROS_TF_KEY}]: solver '{stray.id}' stands in the tree rooted at "
            f"'{stray.chain.tree_root}', not at the scene's anchor '{anchor}'; the "
            "published forest would hang from two roots",
        )
    observed: dict[str, None] = {}
    for camera in cameras:
        if not camera.topic:
            continue
        for frame in frames_placed_by_camera(model, URIRef(camera.frame_uri)):
            segment = quantities.world_segment(
                world_index,
                frame,
                f"[{ROS_TF_KEY}] observing camera '{camera.id}' on '{camera.topic}'",
            )
            observed.setdefault(segment, None)
    return {
        "config_key": ROS_TF_KEY,
        "anchor": anchor,
        "observed": list(observed),
        "free_roots": [port.segment for port in ports["free_roots"]],
    }
