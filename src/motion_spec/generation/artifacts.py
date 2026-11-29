# SPDX-License-Identifier: MPL-2.0
"""Static codegen contract artifacts generated from the enriched motion-spec IR."""

from __future__ import annotations

import hashlib
import itertools
import json
import re

from motion_spec.classes.geometry import SpatialCoordinate
from motion_spec.classes.handlers import EdgeMonitor, FeedForwardController
from motion_spec.rdf_parser.constraint_handler import CONTROLLER_GAIN_FIELDS
from motion_spec.rdf_parser.data_access import bound_id
from motion_spec.telemetry import frame_log_pb

# readers refuse any other version
FRAME_LAYOUT_VERSION = 5
FIELD_BYTES = 8
TRIGGER_POOL_SIZE = 32
IR_FILE = "ir.json"
HEADER = [
    ("seq", "Q"),
    ("t", "d"),
    ("step", "Q"),
    ("fsm_state", "q"),
    ("active_motion", "q"),
    ("last_event", "q"),
    ("state_since_t", "d"),
    ("state_since_wall_ns", "q"),
    ("event_t", "d"),
    ("event_wall_ns", "q"),
    ("wall_ns", "q"),
    ("period_ns", "q"),
    ("compute_ns", "q"),
]
CSLOT = [
    ("active", "q"),
    ("error", "d"),
    ("output", "d"),
    ("satisfied", "q"),
    ("sat_t", "d"),
    ("measured", "d"),
    ("setpoint", "d"),
]
MSLOT = [("active", "q"), ("value", "d"), ("satisfied", "q"), ("sat_t", "d")]
DSLOT = [("seq", "Q"), ("success", "q")]
TSLOT = [("kind", "q"), ("idx", "q"), ("fsm_state", "q"), ("t", "d"), ("wall_ns", "q")]
PSLOT = [("active", "q"), *((name, "d") for name in frame_log_pb.POSE_NAMES)]
VSLOT = [("active", "q"), *((name, "d") for name in frame_log_pb.TWIST_NAMES)]
KSLOT = [("active", "q"), *((name, "d") for name in frame_log_pb.WRENCH_NAMES)]


def field_names_and_format(pools: dict) -> tuple[str, list[str]]:
    """Struct format string and flat field names for a runtime frame, given the per-category pool sizes."""
    fields = list(HEADER)
    fields += [(f"c{i}.{name}", code) for i in range(pools["constraints"]) for name, code in CSLOT]
    fields += [(f"m{i}.{name}", code) for i in range(pools["monitors"]) for name, code in MSLOT]
    fields += [(f"q{i}", "d") for i in range(pools["quantities"])]
    fields += [(f"device{i}.{name}", code) for i in range(pools["devices"]) for name, code in DSLOT]
    fields += [(f"tr{i}.{name}", code) for i in range(pools["triggers"]) for name, code in TSLOT]
    fields.append(("trigger_count", "q"))
    fields += [(f"pose{i}.{name}", code) for i in range(pools["poses"]) for name, code in PSLOT]
    fields += [(f"twist{i}.{name}", code) for i in range(pools["twists"]) for name, code in VSLOT]
    fields += [
        (f"wrench{i}.{name}", code) for i in range(pools["wrenches"]) for name, code in KSLOT
    ]
    return "<" + "".join(code for _, code in fields), [name for name, _ in fields]


VECTOR_FIELDS = {
    "Position": "position",
    "Pose": "position",
    "Direction": "direction",
    "Vector": "vector",
}


# operand keys in read order; a numeric literal here is a value, not an id
EVALUATOR_OPERANDS = {
    "PoseDiffEvaluator": ("in1", "in2"),
    "ErrorEvaluator": (
        "quantity",
        "reference_value",
        "threshold",
        "lower_threshold",
        "upper_threshold",
    ),
}


def error_evaluators(functions: dict) -> dict:
    """The function that computes each error, by error id.

    Raises:
        ValueError: two functions compute one error.
    """
    evaluators: dict = {}
    for function in functions.values():
        for error in (function.get("error"), *(function.get("errors") or ())):
            error_id = bound_id(error)
            if error_id and evaluators.setdefault(error_id, function) != function:
                raise ValueError(
                    f"error '{error_id}' is computed by both '{evaluators[error_id].get('id')}' "
                    f"and '{function.get('id')}' -- one evaluator writes an error"
                )
    return evaluators


def fill_slot(
    slot, number: int, slot_id: str, iri: str | None, error_id, tolerance_id, evaluators: dict
) -> None:
    """The fields a controller and a monitor slot share: what it is, the error and band it is
    judged by, and the evaluator computing that error -- none when no function produces it, so a
    slot says what the run computes, never a guess."""
    slot.number, slot.id, slot.iri = number, slot_id, iri or ""
    slot.error_id = error_id or ""
    slot.tolerance_id = tolerance_id or ""
    function = evaluators.get(error_id)
    if function is None:
        return
    slot.evaluator_id = function["id"]
    slot.operand_ids.extend(
        value
        for key in EVALUATOR_OPERANDS.get(function.get("type"), ())
        if isinstance(value := function.get(key), str)
    )
    slot.difference_id = bound_id(function.get("out")) or ""


def telemetry_artifacts(
    *,
    telemetry: dict,
    functions: dict,
    motions: list,
    data_access: dict,
    algorithm_data: list,
    serial_chains: list,
    platform: dict,
    control_period_ns: int,
    iri_of,
    fsm_ir: dict,
):
    """The frame-log header, and the frame layout and sample model the IR carries for the
    templates; `iri_of` resolves an id to its IRI.

    The decode contract is not a separate artifact: it is the frame log's own header record, so a
    log needs no companion file to be read. Built here, once, rather than assembled by generated
    C++: every field is known at generation time, so the runtime only has to write these bytes
    out verbatim. The schema hash is the hash of that header with its hash field empty.

    Returns:
        `(artifacts, header, header_record)`: the IR's telemetry artifacts, the header message,
        and the serialized record codegen writes into the contract

    Raises:
        ValueError: a sampled signal names no shared field, or a header constant's source holds
            no number.
    """
    evaluators = error_evaluators(functions)
    # by IRI: until terms may share a short id
    watched_errors = {
        function["constraint_uri"]: function.get("error")
        for function in functions.values()
        if function.get("type") == "ErrorEvaluator" and function.get("constraint_uri")
    }
    data_by_id = {item.id: item for item in algorithm_data}
    descriptor_set = frame_log_pb.descriptor_set()
    rec = frame_log_pb.record_class_of(descriptor_set)()
    header = rec.header
    header.format_version = frame_log_pb.FORMAT_VERSION
    header.descriptor_set = descriptor_set
    header.platform_name = platform["name"] or ""
    header.simulated = bool(platform["simulated"])
    header.nominal_period_ns = control_period_ns

    state_index = {state: idx for idx, state in enumerate(fsm_ir["states"])}
    event_index = {event: idx for idx, event in enumerate(fsm_ir["events"])}
    # -1: 0 is a real state index
    header.end_state = state_index.get(fsm_ir["end_state"], -1)
    header.fsm_namespace = fsm_ir["namespace_uri"] or ""
    for target, index, uris in (
        (header.fsm_states, state_index, fsm_ir["state_uris"]),
        (header.fsm_events, event_index, fsm_ir["event_uris"]),
    ):
        for name, idx in index.items():
            named = target.add()
            named.number, named.id, named.iri = idx, str(name), uris.get(name) or ""
    # several events can drive one transition; `event_index` is set only when unambiguous
    transition_events: dict[str, list] = {}
    for reaction in fsm_ir["reactions_table"]:
        transition_events.setdefault(reaction["do_transition"], []).append(reaction["when_event"])
    for idx, row in enumerate(fsm_ir["transitions_table"]):
        events = transition_events.get(row["id"], [])
        transition = header.fsm_transitions.add()
        transition.index, transition.id, transition.iri = idx, str(row["id"]), row["uri"] or ""
        transition.from_state = state_index.get(row["from_state"], -1)
        transition.to_state = state_index.get(row["to_state"], -1)
        transition.event_index = event_index.get(events[0], -1) if len(events) == 1 else -1
        transition.event_indices.extend(
            event_index[event] for event in events if event in event_index
        )

    sampled = {"quantities": telemetry["quantity_samples"], **telemetry["spatial_samples"]}
    # keyed by motion, not coordinator state, so any coordinator decodes alike
    gated = {motion.id: {category: [] for category in sampled} for motion in motions}
    ungated = {category: [] for category in sampled}
    for category, rows in sampled.items():
        for idx, row in enumerate(rows):
            slot = getattr(header, category).add()
            slot.number, slot.id, slot.iri = idx, row["id"], row["uri"] or ""
            sample = (
                {"index": idx, "descriptor": row["sample_descriptor"]}
                if category == "quantities"
                else {"index": idx, "id": row["id"]}
            )
            # a motion-only value is stale under other motions: sample it in that motion's case
            cadence = row["cadence"]
            sampling_motions = cadence["motions"] if isinstance(cadence, dict) else ()
            for motion_id in sampling_motions:
                gated[motion_id][category].append(sample)
            if not sampling_motions:
                ungated[category].append(sample)

    for solver in serial_chains:
        if not solver.runtime.owner:
            continue
        for device in solver.devices:
            if device.health_index is not None:
                slot = header.devices.add()
                slot.number, slot.id = device.health_index, device.config_key

    motion_by_id = {motion.id: motion for motion in motions}
    cases = []
    for motion in motions:
        gate = header.motions.add()
        # owned by ir_gen; never re-derive
        gate.index, gate.id, gate.iri = motion.index, motion.id, iri_of(motion.id) or ""
        gate.fsm_state = state_index.get(motion.fsm_state, -1)
        for category, samples in gated[motion.id].items():
            getattr(gate, category).extend(sample["index"] for sample in samples)
        case = {"index": motion.index, "controllers": [], "monitors": [], **gated[motion.id]}

        for idx, controller in enumerate(motion.controllers):
            error_id = bound_id(controller.error_signal)
            output_id = bound_id(controller.control_signal)
            setpoint_id = (
                bound_id(controller.reference_signal)
                if isinstance(controller, FeedForwardController)
                else None
            ) or controller.setpoint_signal
            # error/output are data fields, never views; measured/setpoint may be views
            for role, signal_id in (
                ("error_signal", error_id),
                ("tolerance_signal", controller.tolerance_id),
                ("output_signal", output_id),
            ):
                if signal_id and signal_id not in data_by_id:
                    raise ValueError(f"telemetry {role} '{signal_id}' names no shared field")
            slot = gate.controllers.add()
            fill_slot(
                slot,
                idx,
                controller.id,
                iri_of(controller.id),
                error_id,
                controller.tolerance_id,
                evaluators,
            )
            if controller.constraint_uri:
                slot.constraint_iri = controller.constraint_uri
            if controller.constraint:
                slot.constraint_id = controller.constraint
            slot.output_id = output_id or ""
            slot.measured_id = controller.measured_signal or ""
            slot.setpoint_id = setpoint_id or ""
            for _name, role in CONTROLLER_GAIN_FIELDS.get(controller.type, ()):
                if (value := getattr(controller, role)) is not None:
                    gain = slot.gains.add()
                    gain.role, gain.value = role, float(value)
            case["controllers"].append(
                {
                    "index": idx,
                    # safe inside a C++ comment
                    "uri_comment": re.sub(r"[\r\n]|\*/", " ", slot.iri),
                    "error_signal": error_id or None,
                    "tolerance_signal": controller.tolerance_id or None,
                    "output_signal": output_id or None,
                    "measured_signal": controller.measured_signal,
                    "setpoint_signal": setpoint_id,
                }
            )

        # its while and until monitors, then the when monitors of the motions gating its state
        monitor_sources = itertools.chain(
            (("while", monitor) for monitor in motion.while_monitors),
            (("until", monitor) for monitor in motion.until_monitors),
            (
                ("when", monitor)
                for gate_id in motion.fsm_when_gate_motions
                if gate_id in motion_by_id
                for monitor in motion_by_id[gate_id].when_monitors
            ),
        )
        for idx, (phase, monitor) in enumerate(monitor_sources):
            error_id = bound_id(monitor.error)
            tolerance_id = bound_id(monitor.tolerance)
            slot = gate.monitors.add()
            fill_slot(slot, idx, monitor.id, iri_of(monitor.id), error_id, tolerance_id, evaluators)
            slot.phase = phase
            slot.constraint_iris.extend(monitor.constraint_uris)
            # the scalar only when unambiguous: an aggregate monitor watches several
            if len(monitor.constraint_uris) == 1:
                slot.constraint_iri = monitor.constraint_uris[0]
            if len(monitor.constraint_ids) == 1:
                slot.constraint_id = monitor.constraint_ids[0]
            if isinstance(monitor, EdgeMonitor):
                slot.event_iri = monitor.event_uri or iri_of(monitor.event) or ""
            for member, uri, band in zip(
                monitor.group_constraint_ids,
                monitor.group_constraint_uris,
                monitor.group_constraint_tolerances,
                strict=True,
            ):
                watched = slot.watched.add()
                watched.id, watched.iri = member, uri
                watched.error_id = watched_errors.get(uri) or ""
                watched.tolerance_id = band or ""
            sample = {
                "index": idx,
                "uri_comment": re.sub(r"[\r\n]|\*/", " ", slot.iri),
                "has_active": monitor.has_active,
            }
            if monitor.has_active:
                sample |= {"active_terms": monitor.active_terms, "active_any": monitor.active_any}
            else:
                for role, signal_id in (
                    ("error_signal", error_id),
                    ("tolerance_signal", tolerance_id),
                ):
                    if signal_id and signal_id not in data_by_id:
                        raise ValueError(f"telemetry {role} '{signal_id}' names no shared field")
                sample |= {
                    "value_signal": error_id or None,
                    "composite_error": monitor.error is not None
                    and monitor.error.type in {"Pose", "VelocityTwist"},
                    "tolerance_signal": tolerance_id or None,
                }
            case["monitors"].append(sample)
        cases.append(case)

    for row in telemetry["constants"]:
        item = data_by_id[row["source_id"]]
        descriptor = row["sample_descriptor"]
        kind = descriptor["kind"]
        if kind == "literal":
            value = float(descriptor["value"])
        elif kind in {"data", "access", "bool", "int"}:
            value = getattr(item, "value", None)
        elif kind == "vec":
            values = getattr(item, VECTOR_FIELDS.get(item.type, ""), None)
            value = values[descriptor["axis"]] if values is not None else None
        elif kind == "member":
            values = (
                item.members.get(descriptor["member"])
                if isinstance(item, SpatialCoordinate)
                else None
            )
            value = values[descriptor["axis"]] if values is not None else None
        else:
            value = None
        if value is None:
            raise ValueError(f"header slot '{row['id']}' records a value with no number to record")
        constant = header.constants.add()
        constant.id, constant.source_id, constant.value = row["id"], row["source_id"], float(value)
        constant.uri = row["uri"] or ""
        # empty means no reader found, e.g. scene geometry baked into poses
        for reader in data_access[row["source_id"]].get("read") or ():
            added = constant.readers.add()
            added.id, added.kind, added.port = reader["id"], reader["kind"], reader["port"]

    max_monitors = max((len(gate.monitors) for gate in header.motions), default=0)
    pools = {
        "constraints": max((len(gate.controllers) for gate in header.motions), default=0),
        "monitors": max_monitors,
        "quantities": len(header.quantities),
        "devices": len(header.devices),
        # events one tick can produce; the heartbeat is not recorded
        "triggers": max(TRIGGER_POOL_SIZE, len(header.fsm_events), max_monitors),
        "poses": len(header.poses),
        "twists": len(header.twists),
        "wrenches": len(header.wrenches),
    }
    header.trigger_pool = pools["triggers"]
    header.schema_hash = hashlib.sha256(header.SerializeToString()).hexdigest()[:16]
    header_record = rec.SerializeToString()

    fmt, names = field_names_and_format(pools)
    layout = {
        "frame_layout_version": FRAME_LAYOUT_VERSION,
        "pools": pools,
        "field_bytes": FIELD_BYTES,
        "frame_size_bytes": len(names) * FIELD_BYTES,
        "schema_hash": header.schema_hash,
        "fields": [
            {"name": name, "fmt": code, "offset": idx * FIELD_BYTES, "size": FIELD_BYTES}
            for idx, (name, code) in enumerate(zip(names, fmt[1:]))
        ],
    }
    header_bytes = [f"0x{byte:02x}" for byte in header_record]
    artifacts = {
        "frame_layout": {
            "pools": pools,
            "frame_size_bytes": layout["frame_size_bytes"],
            "schema_hash": header.schema_hash,
            "frame_layout_hash": hashlib.sha256(
                json.dumps(layout, sort_keys=True).encode()
            ).hexdigest()[:16],
            "end_state": header.end_state,
            "nominal_period_ns": control_period_ns,
            "header_record_rows": [
                header_bytes[i : i + 16] for i in range(0, len(header_bytes), 16)
            ],
        },
        "model": {"motions": cases, **ungated},
    }
    return artifacts, header, header_record
