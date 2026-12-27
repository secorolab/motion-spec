# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The lowering pipeline.

One forward pass from a loaded model to the published IR. Reading this file top to bottom is
reading the data flow; it holds no derivation of its own, and nothing else in the package is
reachable except through it.
"""

from __future__ import annotations

import itertools

from rdf_utils.models.prov import add_entity
from rdf_utils.namespace import NS_MM_QUDT
from rdflib import URIRef
from rdflib.namespace import PROV, RDF

from motion_spec.backends import BACKENDS
from motion_spec.backends.device import DEVICES
from motion_spec.classes.base import published
from motion_spec.classes.dynamics import JointQuantity
from motion_spec.classes.geometry import Orientation, Position
from motion_spec.classes.handlers import EdgeMonitor
from motion_spec.classes.motion import DataValue
from motion_spec.classes.qudt import Quantity, Vector
from motion_spec.classes.solvers import SolverWithInputAndOutput
from motion_spec.rdf_parser import (
    agents,
    communication,
    constraint_handler,
    coordination,
    deployment,
    mobile_base,
    operations,
    quantities,
    runtime,
)
from motion_spec.rdf_parser.data_access import (
    analyse_data_access,
    build_data_access,
    build_indexes,
    filter_algorithm_data,
    owners_by_value,
)
from motion_spec.rdf_parser.model import Model
from motion_spec.rdf_parser.sampling import sampled_quantities
from motion_spec.rdf_parser.scene import read_scene, tree_segments
from motion_spec.rdf_parser.scene import world_trees as scene_world_trees
from motion_spec.rdf_parser.views import read_data_structures, read_views, views_for_access

ALL_OPERATORS = operations.OPS_GENERIC + operations.OPS_SOLVER + operations.OPS_HANDLER


def generate_ir(
    model: Model, fsm: dict | None = None
) -> tuple[dict, bytes | None, dict[str, dict]]:
    """Lower a loaded model to the IR codegen renders from, stating in the model's derived graph
    every entity the IR names that the model does not author.

    Parameters:
        fsm: coord-dsl's framed FSM (`gen_json`), whose tokens name its states and events;
            None when the model imports no `.fsm`

    Returns:
        `(ir, header_record, motion_headers)`: the IR, sectioned by the 5Cs plus the resources
        the program commands, complete by construction so codegen renders with no derivation
        pass of its own; the serialized frame-log header record, None without an FSM; and the
        payload of each motion unit's header by the unit's id. Codegen chooses what it renders
        from these, never by reading the IR.
    """
    operations.normalize(model)

    platform = deployment.read_platform(model)
    platform_config = deployment.platform_config(model)
    backend = platform["backend"]
    setups = {
        assembly.agent: assembly
        for assembly in agents.agent_assemblies(model)
        if assembly.chain is not None
    }
    world_trees = scene_world_trees(model)
    root_by_segment = {}
    for tree in world_trees:
        root_by_segment[tree["root"]] = tree["root"]
        for segment in tree["segments"]:
            root_by_segment[segment["name"]] = tree["root"]
    scene = read_scene(model)
    derivation = constraint_handler.solver_derivation_context(model)
    sampling = sampled_quantities(
        model, world_trees, {obj.draw_uri for obj in scene.objects if obj.draw_uri}
    )

    # a perceived pose has one writer; the chains must not write it
    perceived_pose_ids = {
        row["pose_id"]
        for rows in quantities.perceived_written_poses(model).values()
        for row in rows
    }
    robots = agents.build_robots(model, setups, derivation, backend, perceived_pose_ids)
    world_index = tree_segments(model)
    server = communication.action_server(model, fsm)
    served_status_id = server["status_id"] if server is not None else None

    functions, accesses = operations.build_functions(model, ALL_OPERATORS)
    constraint_handler.augment_functions(model, derivation, functions, accesses)
    views = read_views(model)
    data_structures = read_data_structures(model)
    constraint_handler.add_pose_errors_and_control_signals(
        model, derivation, data_structures, views
    )
    computation = build_indexes(model, functions, accesses, data_structures, views)

    motions, fsm_meta = coordination.build_motions(
        model, robots, computation, derivation, fsm, served_status_id
    )
    world_frames = runtime.annotate_runtime(
        robots.serial_chains, motions, world_index, root_by_segment, robots.platform_force
    )
    coordination.annotate_sensor_dependencies(motions, computation)
    runtime.annotate_device_dependencies(robots.serial_chains, motions)

    if scene.timestep_s <= 0:
        raise ValueError("ENVIRONMENT timestep must be positive.")
    control_period_ns = round(scene.timestep_s * 1e9)

    communication.annotate_publish_rates(motions, control_period_ns)

    action_clients = communication.ros_action_clients(model, server)
    subscriptions = communication.ros_subscriptions(model, motions)
    standing_publishes = communication.ros_standing(
        model, data_structures, control_period_ns, world_index
    )
    clients_by_motion: dict[str, list] = {}
    for client in action_clients:
        clients_by_motion.setdefault(client["motion"], []).append(client)
    for motion in motions:
        motion.action_clients = clients_by_motion.get(motion.motion_id, [])
    data_users = (
        functions,
        views,
        computation.indexes.pose_components,
        motions,
        robots.serial_chains,
        robots.platform_velocity,
        robots.platform_force,
        perceived_pose_ids,
        standing_publishes,
    )
    algorithm_data = filter_algorithm_data(data_structures, data_users)
    runtime_members, tare_companions = runtime.runtime_data(
        model, robots.serial_chains, control_period_ns, platform.get("uri")
    )
    algorithm_data += runtime_members
    world_poses, world_pose_reads = runtime.world_model_poses(
        robots.serial_chains,
        standing_publishes,
        algorithm_data,
        perceived_pose_ids,
        world_index,
        root_by_segment,
    )
    world_frames += world_pose_reads

    observed_at_ids = {
        row["observed_at_id"]
        for channel in action_clients
        for row in channel["written_poses"]
        if row.get("observed_at_id")
    }
    for observed_at_id in observed_at_ids:
        algorithm_data.append(DataValue(id=observed_at_id, type="Quantity", unset=True))

    run_perturbations = [p for motion in motions for p in motion.perturbations]
    for perturbation in run_perturbations:
        node = model.node_by_id[perturbation.id]
        model.register_derived(perturbation.applied_id, node, "applied", PROV.wasDerivedFrom)
        model.register_derived(perturbation.active_id, node, "active", PROV.wasDerivedFrom)
        algorithm_data.append(DataValue(id=perturbation.applied_id, type="Wrench"))
        algorithm_data.append(DataValue(id=perturbation.active_id, type="Bool", value=False))
    constraint_handler.add_controller_state(model, computation, algorithm_data, motions)
    constraint_handler.add_control_parameters(model, computation, algorithm_data, motions)
    runtime.add_joint_space_mirrors(model, robots, motions, algorithm_data)
    communication.add_goal_status_values(model, algorithm_data, action_clients, server)
    # starts false and stays true after the first match, even if the monitor's state is not active yet
    algorithm_data.extend(
        DataValue(id=match["slot_id"], type="Bool", value=False)
        for subscription in subscriptions
        for match in subscription["matches"]
    )
    # summed per body: a closed window writes zero and would erase a live one
    perturbation_groups: dict[str, dict] = {}
    for perturbation in run_perturbations:
        group = perturbation_groups.setdefault(
            perturbation.body,
            {
                "body": perturbation.body,
                "body_uri": perturbation.body_uri,
                "robot_id": perturbation.robot_id,
                "members": [],
            },
        )
        group["members"].append(perturbation)
    perturbation_bodies = list(perturbation_groups.values())
    platform_solvers = [*robots.platform_velocity, *robots.platform_force]
    base = (
        mobile_base.read_platform(model, world_trees, platform_solvers)
        if platform_solvers
        else None
    )
    ports = runtime.world_ports(
        model,
        world_trees,
        scene,
        robots.serial_chains,
        motions,
        perturbation_bodies,
        backend,
        base.root_iri if base is not None and base.in_root is not None else None,
    )

    config_poses = [
        {"id": model.id(node), "config_key": key}
        for node, (key, _section) in deployment.config_poses(model, platform_config).items()
    ]
    # F/D-block access (Bruyninckx 2026, §2.3.4); analysis precedes codegen (Aho et al., §9.2)
    owners, block_ids = owners_by_value(motions, computation.accesses, robots.serial_chains)
    data_access = build_data_access(
        algorithm_data,
        computation,
        motions,
        robots.serial_chains,
        tare_companions,
        block_ids,
        subscriptions,
        config_poses,
        robots.platform_velocity,
        robots.platform_force,
        world_poses,
        server,
    )
    analysis = analyse_data_access(data_access, algorithm_data, motions, computation, owners)
    telemetry = communication.build_telemetry(
        model, computation, algorithm_data, data_access, analysis
    )

    ir = {
        "configuration": {
            "control_period_ns": control_period_ns,
            "backend": backend,
            "platform": platform,
            "agent_homes": deployment.agent_home_positions(
                platform, robots.serial_chains, platform_config
            ),
            "config_poses": config_poses,
        },
    }

    ir["resources"] = resources(
        model,
        robots,
        motions,
        computation.indexes.views_by_subobject,
        world_trees,
        world_frames,
        world_poses,
        sampling,
        ports,
        base,
    )
    drives = base.drives if base is not None else []
    looked_up_bodies = {
        *(solver.chain.root_uri for solver in robots.serial_chains),
        *(port.iri for port in (*ports["free_roots"], *ports["wrench_cmds"])),
    }
    looked_up_joints = {
        *(joint.iri for solver in robots.serial_chains for joint in solver.chain.joints),
        *(port.iri for port in (*ports["joints"], *ports["aux_cmds"])),
        *(uri for drive in drives for uri in (drive.pivot_uri, *drive.wheel_uris)),
    }
    composed = BACKENDS[backend].world.compose(
        model,
        scene,
        world_trees,
        [URIRef(iri) for iri in looked_up_bodies],
        [URIRef(iri) for iri in looked_up_joints],
    )
    ir["composition"] = {"scene": composed, "sampling": sampling}

    accessed_views = views_for_access(
        views,
        algorithm_data,
        motions,
        computation.indexes.function_output,
        computation.indexes.pose_components,
    )
    ir["computation"] = {"data": algorithm_data, "functions": functions, "views": accessed_views}
    if any(motion.has_elapsed for motion in motions):
        ir["computation"]["clock"] = {"id": "clock", "time_id": "clock_time_s"}
    # by the names runtime.hpp tests; it carries only these
    uses = set()
    for function in functions.values():
        kind = function["type"]
        uses.add(kind)
        if kind == "ErrorEvaluator":
            uses.add(f"ErrorEvaluator-{function['constraint']}")
        if kind == "VelocityProfile":
            uses.add(
                "PathVelocityProfile" if function.get("path_parameter") else "TargetVelocityProfile"
            )
        if function.get("error_normalization"):
            uses.add("JointNormalization")
        if function.get("controller_type"):
            uses.add(function["controller_type"])
    for solver in robots.by_id.values():
        if not isinstance(solver, SolverWithInputAndOutput):
            continue
        if solver.algorithm_name:
            uses.add(f"Solver{solver.algorithm_name}")
        if any(isinstance(out, JointQuantity) and out.normalization for out in solver.output):
            uses.add("JointNormalization")
    composite = {item.id for item in algorithm_data if item.type in {"Pose", "VelocityTwist"}}
    for motion in motions:
        for monitor in itertools.chain(
            motion.when_monitors, motion.while_monitors, motion.until_monitors
        ):
            if (monitor.error is not None and monitor.error.id in composite) or any(
                term.get("error_id") in composite for term in monitor.active_terms
            ):
                uses.add("CompositeError")
            if isinstance(monitor, EdgeMonitor):
                uses.add("SustainedEdge" if monitor.debounce_id else "RisingEdge")
                if not monitor.fsm_namespace:
                    uses.add("ProduceEvent")
            elif monitor.flag:
                uses.add("Flag")
    ir["computation"]["uses"] = dict.fromkeys(uses, True)

    ir["coordination"] = {"motions": motions}
    # all of them: clearing must reach states that just exited
    if run_perturbations:
        ir["coordination"]["perturbations"] = run_perturbations
        ir["coordination"]["perturbation_bodies"] = perturbation_bodies
    if fsm:
        ir["coordination"]["fsm"] = fsm_meta

    joint_states = deployment.ros_joint_states(platform, platform_config, robots.serial_chains)
    clock = deployment.ros_clock(platform, platform_config)
    tf = deployment.ros_tf(
        model, platform, platform_config, robots.serial_chains, scene.cameras, world_index, ports
    )
    ir["communication"] = {}
    publishers = communication.ros_publishers(motions, standing_publishes)
    ros = communication.ros_interface(
        publishers,
        server,
        joint_states,
        clock,
        tf,
        action_clients,
        subscriptions,
        standing_publishes,
    )
    if ros is not None:
        ir["communication"]["ros"] = ros

    header, header_record = None, None
    if fsm:
        from motion_spec.generation.artifacts import telemetry_artifacts

        ir["communication"]["telemetry_artifacts"], header, header_record = telemetry_artifacts(
            telemetry=telemetry,
            functions=functions,
            motions=motions,
            data_access=data_access,
            algorithm_data=algorithm_data,
            serial_chains=robots.serial_chains,
            platform=platform,
            control_period_ns=control_period_ns,
            iri_of=model.iri_of,
            fsm_ir=fsm,
        )
    provenance(model, computation.indexes.function_input, algorithm_data, data_access, header)

    shared = published({"functions": functions, "views": accessed_views, "solvers": robots.by_id})
    motion_headers = {motion.id: {"motion": published(motion), **shared} for motion in motions}
    return ir, header_record, motion_headers


def resources(
    model,
    robots,
    motions,
    views_by_subobject,
    world_trees,
    world_frames,
    world_poses,
    sampling,
    ports,
    base,
) -> dict:
    """The resources section: the robots the program commands, split by kind, the devices and
    sensors they carry, and the world trees, frames, ports and poses the runtime builds.
    """
    # split by kind here, ST4 cannot filter; absent rather than empty
    robots_by_kind = {}
    base_devices = []
    if robots.serial_chains:
        robots_by_kind["serial_chain"] = robots.serial_chains
    if base is not None:
        base_agents = {
            solver.agent_iri for solver in (*robots.platform_velocity, *robots.platform_force)
        }
        base_devices = [
            device
            for assembly in agents.agent_assemblies(model)
            if str(assembly.agent) in base_agents
            for device in assembly.devices
        ]
        robots_by_kind["mobile_base"] = {
            # None in simulation, which binds no device
            "device": next(iter(base_devices), None),
            "velocity_solvers": robots.platform_velocity,
            "force_solvers": robots.platform_force,
            "drives": base.drives,
            "num_drives": len(base.drives),
            "platform_in_root": {
                "position": base.in_root.translation.tolist(),
                "orientation": base.in_root.rotation.as_quat().tolist(),
            }
            if base.in_root is not None
            else None,
            "wrench_by_motion": mobile_base.wrench_terms_by_motion(
                motions, views_by_subobject, robots.platform_velocity, robots.platform_force
            ),
            "force_by_motion": mobile_base.force_solvers_by_motion(motions, robots.platform_force),
        }

    chain_devices = (device for robot in robots.serial_chains for device in robot.devices)
    device_kinds = {device.kind for device in (*chain_devices, *base_devices)}
    sensor_kinds = {sensor.type for robot in robots.serial_chains for sensor in robot.sensors}

    section = {
        "robots": [*robots.serial_chains, *robots.platform_velocity, *robots.platform_force],
        "by_kind": robots_by_kind,
        "driven": bool(robots_by_kind) or None,
        "by_id": robots.by_id,
        "device_kinds": {kind: DEVICES[kind].template_facts() for kind in device_kinds} or None,
        # one per driver: two kinds may share one
        "devices": [
            device.template_facts()
            for device in dict.fromkeys(DEVICES[kind] for kind in sorted(device_kinds))
        ]
        or None,
        "sensor_kinds": dict.fromkeys(sensor_kinds, True) or None,
        "world_observations": runtime.world_observations(robots.serial_chains),
    }
    if world_trees:
        section["world_trees"] = [
            {
                "name": tree["name"],
                "cpp_name": tree["cpp_name"],
                "namespace": tree["namespace"],
                "header": tree["header"],
                "sampled_frames": [
                    {"name": s.segment, "parent": s.parent, "rotation": s.rotation, "draw": s.id}
                    for s in sampling
                    if s.tree == tree["cpp_name"]
                ],
            }
            for tree in world_trees
        ]
    if world_frames:
        section["world_frames"] = world_frames
    if world_poses:
        section["world_poses"] = world_poses
    # built when a solver or a pose reads it; ST4 cannot or
    if robots.serial_chains or world_poses:
        section["world_model"] = True
    # ST4 cannot filter
    section["world_ports"] = {kind: rows for kind, rows in ports.items() if rows}

    return section


def provenance(
    model: Model, function_input: dict, algorithm_data, data_access: dict, header
) -> None:
    """State in the model's derived graph each derived entity's kind, unit and the entities it is
    computed from. Run last, since every section may mint a derived id.

    Parameters:
        function_input: `ComputationIndexes.function_input`, what each function output is
            computed from
        header: the frame-log header, None without an FSM

    Raises:
        RuntimeError: a published id has no IRI, so a derived entity was minted without
            registering the node it came from.
    """
    published = {
        "data_access": data_access,
        "data_access.write": [entry["write"].get("id") for entry in data_access.values()],
    }
    unresolved: dict[str, set] = {}
    for origin, value_ids in published.items():
        for value_id in value_ids:
            if isinstance(value_id, str) and value_id and not model.iri_of(value_id):
                unresolved.setdefault(value_id, set()).add(origin)
    if header is not None:
        header_slots = itertools.chain(
            (
                (category, slot)
                for category in ("quantities", "poses", "twists", "wrenches")
                for slot in getattr(header, category)
            ),
            (("motions", gate) for gate in header.motions),
            (("controllers", slot) for gate in header.motions for slot in gate.controllers),
            (("monitors", slot) for gate in header.motions for slot in gate.monitors),
        )
        for origin, slot in header_slots:
            if not slot.iri:
                unresolved.setdefault(slot.id, set()).add(f"header.{origin}")
    if unresolved:
        details = "\n".join(
            f"  '{value_id}' (from {', '.join(origins)})"
            for value_id, origins in unresolved.items()
        )
        raise RuntimeError(
            "provenance: ids with no IRI -- a derived entity was minted without registering "
            f"the node it came from:\n{details}"
        )

    members = {item.id: item for item in algorithm_data}
    derived = model.derived
    for id_, uri in model.derived_iris.items():
        node = URIRef(uri)
        member = members.get(id_)
        scalar = isinstance(
            member, (Quantity, Vector, DataValue, Position, Orientation)
        )
        if scalar and member.quantity_kind is not None and member.quantity_kind.iri:
            derived.add((node, RDF.type, NS_MM_QUDT["Quantity"]))
            derived.add((node, NS_MM_QUDT["hasQuantityKind"], URIRef(member.quantity_kind.iri)))
        if scalar and member.unit is not None and member.unit.iri:
            derived.add((node, NS_MM_QUDT["unit"], URIRef(member.unit.iri)))
        writer = (data_access.get(id_) or {}).get("write") or {}
        written_from = (
            [writer["id"]] if writer.get("kind") == "view" else function_input.get(id_, ())
        )
        sources = [URIRef(iri) for read in written_from if (iri := model.iri_of(read))]
        # what it is computed from replaces the node it is named under
        if sources:
            derived.remove((node, PROV.wasDerivedFrom, None))
        for source in sources:
            add_entity(derived, source)
            derived.add((node, PROV.wasDerivedFrom, source))
