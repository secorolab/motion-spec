# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What running the solvers implies, folded on once every solver is known: the runtimes they
share, the world model's port table, the observations the loop answers, the runtime-written
D-blocks, and the joint-space channels each runtime reports.
"""

from __future__ import annotations

import collections

from motion_spec_dsl.vocab import KC_OP, SENSORS
from rdf_utils.constraints import ConstraintViolation
from rdf_utils.namespace import NS_MM_QUDT_QTY, NS_MM_QUDT_UNIT
from rdf_utils.naming import get_valid_var_name
from rdflib import URIRef
from rdflib.namespace import PROV
from scene_dsl.rdf_parser.kinematics import body_of_frame

from motion_spec.backends import BACKENDS
from motion_spec.classes.bindings import JointSpaceChannel, WorldPort
from motion_spec.classes.dynamics import JointQuantity
from motion_spec.classes.geometry import (
    Frame,
    Orientation,
    Point,
    Pose,
    Position,
    SimplicialComplex,
    VelocityTwist,
    Wrench,
)
from motion_spec.classes.motion import DataValue
from motion_spec.classes.qudt import QuantityKind, Unit
from motion_spec.classes.solvers import AccelerationConstraint, CartesianForceSpecification
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.agents import model_name
from motion_spec.rdf_parser.constraint_handler import SOLVER_FAMILIES
from motion_spec.rdf_parser.devices import DEVICES
from motion_spec.rdf_parser.model import identifier, local_name
from motion_spec.rdf_parser.scene import scene_kinematics, segment_index

# the owner of the world-model reads no solver makes
WORLD_MODEL_OWNER = "world"


def runtime_data(model, serial_chains, control_period_ns: int, platform_uri) -> tuple[list, dict]:
    """The D-blocks the runtime writes that no model entity declares.

    The measured control period and the clock beside it, plus, for every force/torque reading: the
    raw sample, the tare state computed from it, and the counters that report how taring went.
    Each is a contracted D-block: written from a port or computed from a reading, and read
    like any other.

    Returns:
        the members, and the ids of the tare companions minted per wrench reading id

    Raises:
        RuntimeError: the platform or a sensor output has no IRI to derive the value from.
    """
    if not platform_uri:
        raise RuntimeError("measured dt: the execution platform has no IRI to derive a clock from")
    clock_iri = model.register_derived("clock", platform_uri, "clock", PROV.wasDerivedFrom)
    for name in ("clock_time_s", "dt_measured_s"):
        model.register_derived(name, clock_iri, name, PROV.wasDerivedFrom)
    members = [
        DataValue(id="clock_time_s", type="Quantity"),
        DataValue(id="dt_measured_s", type="Quantity", value=control_period_ns * 1e-9),
    ]

    companions_by_reading: dict[str, list[str]] = {}
    wrenches = [out for solver in serial_chains for out in solver.output if isinstance(out, Wrench)]
    for out in wrenches:
        if out.id in companions_by_reading:
            continue
        if out.sensor_name:
            companions = FT_TARE_MEMBERS
        elif out.estimator is not None:
            companions = ESTIMATE_TARE_MEMBERS
        else:
            continue
        companion_ids = companions_by_reading.setdefault(out.id, [])
        reading_iri = model.iri_of(out.id)
        if reading_iri is None:
            raise RuntimeError(f"tare state: wrench output '{out.id}' has no IRI to derive from")
        for suffix, member_type in companions:
            member_id = f"{out.id}_{suffix}"
            members.append(DataValue(id=member_id, type=member_type))
            companion_ids.append(member_id)
            model.register_derived(member_id, reading_iri, suffix, PROV.wasDerivedFrom)

    return members, companions_by_reading


FT_TARE_MEMBERS = (
    ("ft_raw", "Wrench"),
    ("ft_bias", "Wrench"),
    ("ft_bias_new", "Wrench"),
    ("ft_bias_prev", "Wrench"),
    ("ft_load", "Wrench"),
    ("ft_payload", "Wrench"),
    ("ft_settle", "IntCounter"),
    ("ft_tares", "IntCounter"),
    ("ft_rejects", "IntCounter"),
    ("ft_confirming", "Bool"),
)

ESTIMATE_TARE_MEMBERS = (
    ("est_payload", "Wrench"),
    ("est_payload_new", "Wrench"),
    ("est_settle", "IntCounter"),
    ("est_tares", "IntCounter"),
)




def world_observations(serial_chains) -> list[dict]:
    """Every observation the loop answers, once, with the runtime owner whose frame it is stated in.

    Two solvers driving one chain report the same value from the same root, so the runtime that
    chain is answers it; a claim on it from another runtime, or of a different value, is refused.

    Raises:
        ConstraintViolation: two runtimes, or two different readings, claim one observation.
    """
    claimed: dict[str, dict] = {}
    for solver in serial_chains:
        owner = solver.runtime.owner_id
        for out in solver.world_output:
            claim = {
                "solver_id": owner,
                "owner_id": owner,
                "out": out,
                "world_index_names": solver.world_index_names,
            }
            if claimed.setdefault(out.id, claim) != claim:
                raise ConstraintViolation(
                    "solver",
                    f"observation '{out.id}' is claimed by runtime '{claimed[out.id]['owner_id']}' "
                    f"and by runtime '{owner}' -- one runtime answers it",
                )
    return list(claimed.values())


def world_ports(
    model,
    world_trees,
    scene,
    serial_chains,
    motions,
    perturbation_bodies,
    backend: str,
    base_root_iri: str | None = None,
) -> dict:
    """The world model's port table, split by kind: one row per physical variable a provider
    answers.

    `free_roots` and `joints` are measured -- what the kinematics and the world observations
    read; `aux_cmds` and `wrench_cmds` are commanded -- what a backend applies at the end of the
    tick. A chain joint's own measurements and its effort command ride the runtime's
    `ports_<runtime>` array instead, which the backend binds whole.

    Parameters:
        base_root_iri: the root body of the mobile base the program drives, whose wheels place it

    Raises:
        ConstraintViolation: a free root nothing places, or a body wrench on a backend that has
            no way to apply one.
    """
    graph = model.graph
    kgraph = scene_kinematics(model)
    # the scene's own tree at the anchor is the simulator's world; a mapped model there is added free
    anchor_body = body_of_frame(kgraph.anchor.id, graph)
    anchored_root = next(
        (
            tree["root"]
            for tree in world_trees
            if URIRef(tree["root_iri"]) == anchor_body
            and quantities.scene_instance(model).composing_model(
                anchor_body, kgraph.tree_of.get(anchor_body)
            )
            is None
        ),
        None,
    )
    # nothing measures a free body unless something places it
    free_roots = free_root_ports(
        model, world_trees, {anchored_root}, scene, backend, base_root_iri
    )
    _segment_by_iri, segment_by_joint = segment_index(model)
    joints = joint_ports(serial_chains, segment_by_joint)
    aux_cmds = []
    aux_slots: dict[str, int] = {}
    for motion in motions:
        for cmd in motion.forwarded_commands:
            if cmd.target not in aux_slots:
                aux_slots[cmd.target] = len(aux_slots)
                aux_cmds.append(
                    WorldPort(
                        kind="aux_cmd",
                        segment="",
                        mapping=cmd.target,
                        slot=aux_slots[cmd.target],
                        owner_id=cmd.robot_id,
                        iri=cmd.target_uri,
                    )
                )
            cmd.world_slot = aux_slots[cmd.target]

    wrench_cmds = []
    for slot, group in enumerate(perturbation_bodies):
        if not BACKENDS[backend].world.simulated:
            raise ConstraintViolation(
                "perturbation",
                f"perturbation on body '{group['body']}': only a simulator applies a "
                f"perturbation, and "
                f"{backend} drives hardware",
            )
        group["slot"] = slot
        wrench_cmds.append(
            WorldPort(
                kind="wrench_cmd",
                segment="",
                mapping=group["body"],
                slot=slot,
                iri=group["body_uri"],
            )
        )

    return {
        "free_roots": free_roots,
        "joints": joints,
        "aux_cmds": aux_cmds,
        "wrench_cmds": wrench_cmds,
    }


def free_root_ports(
    model, world_trees, unmeasured_roots: set, scene, backend: str, base_root_iri: str | None
) -> list[WorldPort]:
    """One measured port per free world-tree root outside UNMEASURED_ROOTS, mapped to the scene
    object's body or else to the body of the model composing it.

    Raises:
        ConstraintViolation: a free root nothing places, or one other than the mobile base's on a
            backend that places no free body.
    """
    kgraph = scene_kinematics(model)
    free_roots = []
    for tree in world_trees:
        if tree["root"] in unmeasured_roots:
            continue
        root = URIRef(tree["root_iri"])
        obj = next((obj for obj in scene.objects if obj.body_iri == tree["root_iri"]), None)
        if obj is not None:
            mapping = local_name(root)
        elif quantities.scene_instance(model).composing_model(root, kgraph.tree_of.get(root)) is not None:
            mapping = model_name(model, root) or local_name(root)
        else:
            mapping = None
        if mapping is None:
            raise ConstraintViolation(
                "kinematics",
                f"'{tree['name']}' is a free body the scene does not place, so nothing can "
                "measure it",
            )
        if tree["root_iri"] != base_root_iri and not BACKENDS[backend].world.simulated:
            raise ConstraintViolation(
                "kinematics",
                f"'{tree['name']}' is a free body nothing places on {backend}: only the "
                "simulator places a free body, and a mobile base's own wheels the base",
            )
        free_roots.append(
            WorldPort(
                kind="free_root",
                segment=tree["root"],
                mapping=mapping,
                slot=len(free_roots),
                iri=tree["root_iri"],
                name=get_valid_var_name(tree["root"]),
            )
        )
    return free_roots


def joint_ports(serial_chains, segment_by_joint: dict) -> list[WorldPort]:
    """One measured port per joint a solver reports off its chain, numbering each output's slot.

    Parameters:
        segment_by_joint: the segment each joint moves, by joint IRI, from `segment_index`
    """
    joints = []
    joint_slots: dict[str, int] = {}
    for solver in serial_chains:
        outputs = [
            *solver.output,
            *(out for device in solver.devices for out in device.joint_outputs),
        ]
        for out in outputs:
            if out.type not in JOINT_OUTPUT_KINDS or out.on_chain:
                continue
            slot = joint_slots.get(out.joint_uri)
            if slot is None:
                slot = len(joint_slots)
                joint_slots[out.joint_uri] = slot
                joints.append(
                    WorldPort(
                        kind="joint",
                        segment=segment_by_joint.get(out.joint_uri, ""),
                        mapping=out.joint_name,
                        slot=slot,
                        owner_id=solver.runtime.id,
                        iri=out.joint_uri,
                    )
                )
            out.world_slot = slot
    return joints


def annotate_runtime(
    serial_chains, motions, world_index=None, root_by_segment=None, force_solvers=()
) -> list[dict]:
    """Fold onto each solver what running it implies, once every solver is known.

    Which runtime it shares, whether it owns that runtime, which of its joint outputs a gripper
    device reports rather than the chain, where on its chain every frame it asks kinematics for
    sits, and -- last, so it sees the runtime flags -- the gravity an RNE solver is built with.
    ROOT_BY_SEGMENT is the root of the world tree each segment is in, by segment name.

    Returns:
        every world-model read the program makes, as `{solver_id, frame_id, segment_name}`, once
        per runtime: the records sharing a chain read the same segment from the same root

    Raises:
        ConstraintViolation: a joint output falls outside the chain with no gripper bound to report
            it, a frame is named that the solver's chain never reaches, a motion declares a
            read-only solver on a runtime commanded elsewhere, or two solvers in one motion
            command one runtime in different modes.
    """
    runtime_by_agent: dict[str, str] = {}
    keys_by_runtime: dict[str, dict] = {}
    for solver in serial_chains:
        runtime_id = runtime_by_agent.setdefault(solver.agent_iri, solver.id)
        # a runtime's solvers read one world model, so they name its reads alike
        solver.world_index_names = keys_by_runtime.setdefault(runtime_id, solver.world_index_names)
        solver.runtime.id = runtime_id
        solver.runtime.owner = solver.id == runtime_id
        solver.runtime.owner_id = runtime_id
        # ST4 treats "" as truthy
        solver.hardware.tool_body = solver.hardware.tool_body or None
        solver.hardware.tcp_frame = solver.hardware.tcp_frame or None

    world_frames = solver_world_frames(serial_chains, world_index, root_by_segment, force_solvers)

    modes = collections.defaultdict(set)
    mode_by_driver = {}
    for solver in serial_chains:
        if solver.algorithm.read_only:
            continue
        for driver in solver.motion_drivers:
            joint_impedance = any(force.controller is not None for force in driver.joint_force)
            mode = "torque" if joint_impedance else solver.algorithm.command_mode
            mode_by_driver[driver.id] = mode
            modes[solver.runtime.id].add(mode)
    commanding = set(modes)
    for solver in serial_chains:
        fold_solver_outputs(solver, modes[solver.runtime.id])
    by_id = {solver.id: solver for solver in serial_chains}
    for motion in motions:
        bind_motion_runtimes(motion, by_id, mode_by_driver, commanding)
    ft_devices = [
        device
        for solver in serial_chains
        if solver.runtime.owner
        for device in solver.devices
        if device.realizes == str(SENSORS.ForceTorqueSensor)
    ]
    for health_index, device in enumerate(ft_devices):
        device.health_index = health_index
    fold_gravity(serial_chains)

    return world_frames


def solver_world_frames(serial_chains, world_index, root_by_segment, force_solvers) -> list[dict]:
    """Every world-model read the solvers make, once per `(solver_id, frame_id)`.

    Raises:
        ConstraintViolation: a force solver's frame is in no world tree, or one key is read as two
            different frames.
    """
    world_index = world_index or {}
    root_by_segment = root_by_segment or {}
    reads = [
        frame
        for solver in serial_chains
        for frame in resolve_solver_kinematic_reads(solver, world_index, root_by_segment)
    ]
    reads += force_solver_world_frames(force_solvers, world_index, root_by_segment)

    claimed: dict[tuple[str, str], dict] = {}
    for frame in reads:
        key = (frame["solver_id"], frame["frame_id"])
        if claimed.setdefault(key, frame) != frame:
            raise ConstraintViolation(
                "geometry",
                f"frame '{key[1]}' of '{key[0]}' is read as both {claimed[key]} and {frame}",
            )
    return list(claimed.values())


def world_model_poses(
    serial_chains,
    standing_publishes,
    algorithm_data,
    perceived_pose_ids,
    world_index,
    root_by_segment,
) -> tuple[list, list]:
    """The poses a standing publish reports that no chain answers and nothing perceives, each
    read off the world model every tick, and the world-model reads they make.

    Parameters:
        root_by_segment: the root of the world tree each segment is in, by segment name

    Raises:
        ConstraintViolation: such a pose is seen by a frame other than the one it is taken
            against, or one of its frames is in no tree the world model holds.
    """
    chain_written = {out.id for solver in serial_chains for out in solver.output}
    by_id = {item.id: item for item in algorithm_data}
    poses: dict[str, dict] = {}
    reads: dict[str, dict] = {}
    for publish in standing_publishes:
        for entry in publish["entries"]:
            pose = by_id.get(entry["value_id"])
            if (
                not isinstance(pose, Pose)
                or pose.id in chain_written
                or pose.id in perceived_pose_ids
                or pose.id in poses
            ):
                continue
            if pose.as_seen_by is not None and pose.as_seen_by.uri != pose.with_respect_to.uri:
                raise ConstraintViolation(
                    "geometry",
                    f"pose '{pose.id}' is read off the world model, which states it in the frame "
                    f"it is taken against; it is seen by '{pose.as_seen_by.id}' instead",
                )
            names = []
            for frame in (pose.of, pose.with_respect_to):
                segment = quantities.world_segment(world_index, frame.uri, f"pose '{pose.id}'")
                name = get_valid_var_name(segment)
                reads[name] = {
                    "solver_id": WORLD_MODEL_OWNER,
                    "frame_id": name,
                    "segment_name": segment,
                    "tree_root": root_by_segment.get(segment),
                }
                names.append(name)
            poses[pose.id] = {
                "id": pose.id,
                "owner": WORLD_MODEL_OWNER,
                "of": names[0],
                "wrt": names[1],
            }
    return list(poses.values()), list(reads.values())


def force_solver_world_frames(
    force_solvers, world_index: dict, root_by_segment: dict
) -> list[dict]:
    """The world-model read of each frame a force solver states a force in, keying the solver's
    `world_index_names` by it.

    Raises:
        ConstraintViolation: the frame is in no tree the world model holds.
    """
    reads = []
    # keyed by segment: two arms carry the same frame name
    for solver in force_solvers:
        for frame in [solver.force.as_seen_by, *(spec.force.as_seen_by for spec in solver.forces)]:
            segment = quantities.world_segment(
                world_index, frame.uri, f"force solver '{solver.id}'"
            )
            solver.world_index_names[frame.uri] = f"{solver.id}_{get_valid_var_name(segment)}"
            reads.append(
                {
                    "solver_id": solver.id,
                    "frame_id": get_valid_var_name(segment),
                    "segment_name": segment,
                    "tree_root": root_by_segment.get(segment),
                }
            )
    return reads


def fold_solver_outputs(solver, found_modes: set) -> None:
    """Fold onto SOLVER its runtime's command mode, from the FOUND_MODES its drivers command, and
    its outputs: which the chain or a bound gripper reports, which the state answers rather than
    the world model, and where each joint sits on the chain.

    Raises:
        ConstraintViolation: a twist is read through forward position kinematics, or a joint
            output has no chain joint or gripper to report it.
    """
    solver.runtime.command_mode = (
        next(iter(found_modes)) if len(found_modes) == 1 else "position" if found_modes else None
    )
    twist = next((out for out in solver.output if isinstance(out, VelocityTwist)), None)
    if solver.algorithm is SOLVER_FAMILIES[KC_OP.ForwardPositionKinematics] and twist is not None:
        raise ConstraintViolation(
            "solver",
            f"solver '{solver.id}' is forward position kinematics, but twist "
            f"'{twist.id}' is read through it; name 'fvk' to read twists.",
        )
    if solver.devices:
        split_gripper_outputs(solver)
    reported = DEVICES[solver.hardware.model].joint_state if solver.hardware.model else frozenset()
    from_state = {"VelocityTwist", *reported}
    solver.state_output = [out for out in solver.output if out.type in from_state]
    solver.world_output = [out for out in solver.output if out.type not in from_state]
    index_chain_joints(solver)


def split_gripper_outputs(solver) -> None:
    """Move SOLVER's joint outputs off its chain onto the gripper devices bound to report them.

    Raises:
        ConstraintViolation: a gripper-only output reads a chain joint, or an output off the chain
            has no gripper device to report it.
    """
    chain_joints = {joint.iri for joint in solver.chain.joints}
    grippers = [device for device in solver.devices if DEVICES[device.kind].gripper]
    outputs, gripper_outputs = [], []
    for out in solver.output:
        joint = str(out.joint_name) if isinstance(out, JointQuantity) else ""
        on_chain = isinstance(out, JointQuantity) and out.joint_uri in chain_joints
        out_type = out.type
        if out_type in GRIPPER_ONLY_OUTPUTS and on_chain:
            raise ConstraintViolation(
                "solver",
                f"{KEYWORD_BY_JOINT_OUTPUT[out_type]} '{out.id}' reads chain joint '{joint}'; "
                "only a bound gripper reports it",
            )
        if out_type not in KEYWORD_BY_JOINT_OUTPUT or on_chain:
            outputs.append(out)
            continue
        gripper_outputs.append(out)
        if not grippers:
            raise ConstraintViolation(
                "solver",
                f"{KEYWORD_BY_JOINT_OUTPUT[out_type]} '{out.id}' reads joint '{joint}', which is "
                f"outside solver '{solver.id}'s chain and no gripper device is bound to "
                "report it",
            )
    solver.output = outputs
    for device in grippers:
        device.joint_outputs = gripper_outputs


def bind_motion_runtimes(motion, by_id: dict, mode_by_driver: dict, commanding: set) -> None:
    """Bind MOTION's solver copies and forwarded commands to their canonical solver's runtime.

    Raises:
        ConstraintViolation: the motion commands one runtime in two modes, or only reads a
            runtime another motion commands.
    """
    mode_by_runtime = {}
    for solver in motion.serial_chain_solvers:
        canonical = by_id[solver.id]
        solver.command_mode = mode_by_driver.get(solver.motion_driver.id)
        held = mode_by_runtime.get(canonical.runtime.id)
        if held and solver.command_mode and held != solver.command_mode:
            raise ConstraintViolation(
                "solver",
                f"motion '{motion.id}' commands arm '{canonical.runtime.id}' with both "
                f"{held} and {solver.command_mode}; an arm takes one mode at a time",
            )
        if solver.command_mode:
            mode_by_runtime[canonical.runtime.id] = solver.command_mode
        solver.output = canonical.output
        solver.gripper_joint_outputs = [
            out for device in canonical.devices for out in device.joint_outputs
        ]
        # commanded or held, never both: a torque-streamed arm drops
        if solver.read_only and canonical.runtime.id in commanding:
            raise ConstraintViolation(
                "solver",
                f"motion '{motion.id}' only reads arm '{canonical.runtime.id}' through "
                f"'{solver.id}' ({canonical.algorithm_name}), but another motion drives it "
                f"with {canonical.runtime.command_mode}; name a driving algorithm in both or "
                "forward kinematics in both",
            )
    for command in motion.forwarded_commands:
        command.robot_id = by_id[command.robot_id].runtime.id


def fold_gravity(serial_chains) -> None:
    """Check every wrench a chain reads has the gravity it is compensated with.

    Raises:
        ConstraintViolation: a wrench is estimated or sensed on a chain while the model states no
            gravity.
    """
    for solver in serial_chains:
        # without gravity the observer, and the F/T tare, report the load's weight as a push
        if solver.gravity:
            continue
        for out in solver.world_output:
            if isinstance(out, Wrench) and (out.estimator is not None or out.sensor_name):
                raise ConstraintViolation(
                    "solver",
                    f"wrench '{out.id}' is read on '{solver.id}' while the model states no "
                    "gravity; its compensation needs the field in the chain's axes",
                )


def annotate_device_dependencies(serial_chains, motions) -> None:
    """Fold each FT device's consuming motion indexes onto its runtime binding."""
    by_id = {solver.id: solver for solver in serial_chains}
    for solver in serial_chains:
        if not solver.runtime.owner:
            continue
        for device in solver.devices:
            if device.realizes != str(SENSORS.ForceTorqueSensor):
                continue
            device.required_by_motion = [
                motion.index
                for motion in motions
                if any(
                    by_id[part.solver_id].runtime.id == solver.runtime.id
                    and device.drives in part.required_sensors
                    for part in motion.serial_chain_solvers
                )
            ]


KEYWORD_BY_JOINT_OUTPUT = {
    "JointPosition": "joint-position",
    "JointVelocity": "joint-velocity",
    "JointForce": "joint-force",
}

JOINT_OUTPUT_KINDS = set(KEYWORD_BY_JOINT_OUTPUT)

GRIPPER_ONLY_OUTPUTS = {"JointVelocity"}


def chain_joint_index(solver, joint_iri: str) -> int | None:
    """Where a joint sits in the chain's joint array, by identity, or None when it is not on the
    chain."""
    return next(
        (index for index, joint in enumerate(solver.chain.joints) if joint.iri == joint_iri), None
    )


def index_chain_joints(solver) -> None:
    """Resolve every joint the generated code addresses to its index on this chain.

    The alternative is handing the name to the generated program and searching the built chain on
    the first tick, which can only fail where nothing can act on it -- and searching by name has
    to match loosely enough that it can answer with the wrong joint, which on the feed-forward
    path means torque on a joint the model never named.

    Raises:
        ConstraintViolation: a joint force names a joint the chain does not articulate, so there
            is no joint-array slot to add it to.
    """
    joint_outputs = [
        *solver.output,
        *(out for device in solver.devices for out in device.joint_outputs),
    ]
    for out in joint_outputs:
        if out.type in JOINT_OUTPUT_KINDS:
            out.joint_index = chain_joint_index(solver, out.joint_uri)
            out.on_chain = out.joint_index is not None
        if out.type == "JointForce" and not out.on_chain:
            raise ConstraintViolation(
                "solver",
                f"joint-force '{out.id}' reads joint '{out.joint_name}', which is not on solver "
                f"'{solver.id}'s chain -- only a chain joint reports its torque",
            )
    for driver in solver.motion_drivers:
        for force in driver.joint_force:
            force.joint_index = chain_joint_index(solver, force.joint_iri)
            if force.joint_index is None:
                raise ConstraintViolation(
                    "solver",
                    f"joint force '{force.id}' acts on joint '{force.joint_name}', which is not "
                    f"on solver '{solver.id}'s chain from '{solver.chain.root}' to "
                    f"'{solver.chain.tip}'. A joint force is added to that chain's joint torques, "
                    "so it has to name a joint the chain articulates.",
                )



JOINT_SPACE_CHANNELS = (
    JointSpaceChannel("q", "port", NS_MM_QUDT_QTY["Angle"], NS_MM_QUDT_UNIT["RAD"]),
    JointSpaceChannel(
        "qd", "port", NS_MM_QUDT_QTY["AngularVelocity"], NS_MM_QUDT_UNIT["RAD-PER-SEC"]
    ),
    JointSpaceChannel(
        "qdd", "solver", NS_MM_QUDT_QTY["AngularAcceleration"], NS_MM_QUDT_UNIT["RAD-PER-SEC2"]
    ),
    JointSpaceChannel("tau_ctrl", "solver", NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"]),
    JointSpaceChannel(
        "tau_msr", "sensor", NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"], measured_torque=True
    ),
)
JOINT_SPACE_COMMAND_CHANNEL = JointSpaceChannel(
    "tau_cmd", "saturation", NS_MM_QUDT_QTY["Torque"], NS_MM_QUDT_UNIT["N-M"]
)


def add_joint_space_mirrors(model, robots, motions, algorithm_data: list) -> None:
    """Mirror each runtime's joint-space signals into the algorithm data, as values its chains
    write every tick.

    Keyed by runtime, not by solver: these are the arm's ports, and the command port is
    last-writer-wins, so a runtime-keyed value holds what the port received even when several
    solvers on one runtime run in the same tick. Keying by solver would multiply the values by the
    number of motions to hold the same ports.
    """
    copies_by_id: dict[str, list] = {}
    for motion in motions:
        for solver in motion.serial_chain_solvers:
            copies_by_id.setdefault(solver.id, []).append(solver)

    by_runtime: dict[str, list] = {}
    for solver in robots.serial_chains:
        by_runtime.setdefault(solver.runtime.id or solver.id, []).append(solver)

    present = {item.id for item in algorithm_data}
    for runtime_id, solvers in by_runtime.items():
        samples, command_ids = mirror_runtime(
            model, runtime_id, solvers, algorithm_data, present
        )
        for solver in solvers:
            for target in (solver, *copies_by_id.get(solver.id, ())):
                target.joint_space_samples = samples
                target.joint_space_cmd_samples = command_ids if solver.torque_saturation else []


def mirror_runtime(
    model, runtime_id: str, solvers: list, algorithm_data: list, present: set
) -> tuple[list, list]:
    """Mirror one runtime's channels per chain joint into ALGORITHM_DATA, minting each id into
    PRESENT.

    Returns:
        the samples of the measured channels, and the samples of the command channel

    Raises:
        RuntimeError: the chain has no joints, the runtime has no IRI, or a minted id collides
            with an existing D-block.
    """
    joints = [f"{solvers[0].runtime.prefix}{joint.name}" for joint in solvers[0].chain.joints]
    if not joints:
        raise RuntimeError(
            f"joint-space mirror: solver '{solvers[0].id}' has no chain joints; the shared "
            "ids are compile-time names, so a wrong joint count mislabels every channel"
        )
    saturations = {solver.torque_saturation.id for solver in solvers if solver.torque_saturation}
    available = tuple(
        channel
        for channel in JOINT_SPACE_CHANNELS
        if not channel.measured_torque
        or (
            bool(solvers[0].hardware.model)
            and "JointForce" in DEVICES[solvers[0].hardware.model].joint_state
        )
    )
    channels = available + ((JOINT_SPACE_COMMAND_CHANNEL,) if saturations else ())
    writer_id = {
        "port": runtime_id,
        "sensor": runtime_id,
        "solver": solvers[0].id if len(solvers) == 1 else None,
        "saturation": next(iter(saturations)) if len(saturations) == 1 else None,
    }
    parent = model.iri_of(runtime_id) or model.iri_of(solvers[0].id)
    if parent is None:
        raise RuntimeError(f"joint-space mirror: runtime '{runtime_id}' has no IRI to derive from")

    ids_by_channel: dict[str, list] = {channel.name: [] for channel in channels}
    for index, joint in enumerate(joints):
        for channel in channels:
            member_id = f"{runtime_id}_{channel.name}_{identifier(joint)}"
            if member_id in present:
                raise RuntimeError(
                    f"joint-space mirror: id '{member_id}' collides with an existing D-block"
                )
            present.add(member_id)
            algorithm_data.append(
                DataValue(
                    id=member_id,
                    type="Quantity",
                    role="joint_space",
                    writer={"kind": channel.writer, "id": writer_id[channel.writer]},
                    quantity_kind=QuantityKind(
                        identifier(local_name(channel.quantity_kind)), str(channel.quantity_kind)
                    ),
                    unit=Unit(identifier(local_name(channel.unit)), str(channel.unit)),
                    runtime=runtime_id,
                    channel=channel.name,
                    joint=joint,
                )
            )
            model.register_derived(
                member_id, parent, f"{channel.name}-{identifier(joint)}", PROV.wasDerivedFrom
            )
            ids_by_channel[channel.name].append({"id": member_id, "index": index})

    samples = [
        {"id": entry["id"], "channel": channel.name, "index": entry["index"]}
        for channel in available
        for entry in ids_by_channel[channel.name]
    ]
    return samples, ids_by_channel.get(JOINT_SPACE_COMMAND_CHANNEL.name, [])


def kinematic_reads(carrier) -> tuple[tuple[object, bool], ...]:
    """The kinematic reads of one carrier: each frame, point or body its generated code asks
    forward kinematics for, with whether the world model answers it (True) or the chain's own
    segment numbering does (False).

    Only these reads reach kinematics, so only these are resolved. A record may name frames it
    never looks up -- a twist states the point it is taken about -- and resolving those would
    reject a model over a frame nothing reads.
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


def resolve_kinematic_read(
    chain, item: Point | Frame | SimplicialComplex, owner: str, world_fk: bool, world_index: dict
) -> str | None:
    """Resolve one kinematic read of ITEM, a frame, point or body, to its segment while
    generating: the world tree segment for a world-model read, the chain's own segment index,
    set on ITEM, for a chain-local one.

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
        return chain.world_segments.get(item.uri) or quantities.world_segment(
            world_index, item.uri, f"solver '{owner}'"
        )
    placement = chain.placement(item.uri)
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


def resolve_solver_kinematic_reads(solver, world_index: dict, root_by_segment: dict) -> list[dict]:
    """Resolve every kinematic read the solver's generated code makes (see `kinematic_reads`).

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
    reads = [read for carrier in carriers for read in kinematic_reads(carrier)]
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
        segment = resolve_kinematic_read(solver.chain, item, solver.id, world_fk, world_index)
        if segment is None:
            continue
        if segment_by_frame.setdefault(item.uri, segment) != segment:
            raise ConstraintViolation(
                "geometry",
                f"'{item.uri}' resolves to two segments of the tree solver '{solver.id}' "
                f"runs on: '{segment_by_frame[item.uri]}' and '{segment}'.",
            )
        solver.world_index_names[item.uri] = get_valid_var_name(segment)
        if solver.chain.placement(item.uri) is None:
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
