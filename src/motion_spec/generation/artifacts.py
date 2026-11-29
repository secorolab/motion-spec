# SPDX-License-Identifier: MPL-2.0
"""Static codegen contract artifacts generated from the enriched motion-spec IR."""

from __future__ import annotations

import hashlib
import json
import re

from motion_spec.classes.base import DataclassJSONEncoder
from motion_spec.classes.geometry import SpatialCoordinate
from motion_spec.classes.handlers import EdgeMonitor, LevelMonitor
from motion_spec.classes.motion import MotionUnit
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


def evaluator_terms(evaluators: dict, error_id: str | None) -> dict:
    """The slot's evaluator, the quantities it compares and the difference it writes.

    Empty when no function produces this error: a slot says what the run computes, never a guess.
    """
    function = evaluators.get(error_id)
    if function is None:
        return {}
    operands = [
        value
        for key in EVALUATOR_OPERANDS.get(function.get("type"), ())
        if isinstance(value := function.get(key), str)
    ]
    difference_id = bound_id(function.get("out"))
    return {
        "evaluator_id": function.get("id"),
        **({"operand_ids": operands} if operands else {}),
        **({"difference_id": difference_id} if difference_id else {}),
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


def schema_fsm(fsm_ir: dict) -> dict:
    """The schema's FSM: coord-dsl's framed FSM FSM_IR indexed."""
    state_index = {state: idx for idx, state in enumerate(fsm_ir["states"])}
    event_index = {event: idx for idx, event in enumerate(fsm_ir["events"])}
    # several events can drive one transition; `event` is set only when unambiguous
    transition_events: dict[str, list] = {}
    for reaction in fsm_ir["reactions_table"]:
        transition_events.setdefault(reaction["do_transition"], []).append(reaction["when_event"])
    transitions = []
    for transition in fsm_ir["transitions_table"]:
        events = transition_events.get(transition["id"], [])
        sole_event = events[0] if len(events) == 1 else None
        transitions.append(
            {
                "id": transition["id"],
                "uri": transition["uri"],
                "from": state_index.get(transition["from_state"]),
                "to": state_index.get(transition["to_state"]),
                "event": sole_event,
                "event_index": event_index.get(sole_event),
                "events": events,
                "event_indices": [event_index[event] for event in events if event in event_index],
            }
        )
    return {
        "namespace": fsm_ir["namespace_uri"],
        "start": state_index.get(fsm_ir["start_state"]),
        "end": state_index.get(fsm_ir["end_state"]),
        "states": [
            {"index": idx, "id": state, "uri": fsm_ir["state_uris"].get(state), "motion": None}
            for state, idx in state_index.items()
        ],
        "events": [
            {"index": idx, "id": event, "uri": fsm_ir["event_uris"].get(event)}
            for event, idx in event_index.items()
        ],
        "transitions": transitions,
    }


def controller_slots(
    motion: MotionUnit, controller_rows: dict, iri_of, evaluators: dict
) -> list[dict]:
    """MOTION's controller slots: each controller's published row, its gains and signals."""
    slots = []
    for idx, controller in enumerate(motion.controllers):
        row = controller_rows[controller.id]
        error_id = row.get("error_signal")
        output_id = row.get("output_signal")
        reference_id = row.get("reference_signal")
        measured_id = row.get("measured_signal")
        setpoint_id = reference_id or row.get("setpoint_signal")
        measured_derivative_id = row.get("measured_derivative")
        tolerance_id = row.get("tolerance_signal")
        slots.append(
            {
                "index": idx,
                "id": row["id"],
                "uri": row.get("uri"),
                # the slot's motion: an aliased controller runs in several
                "motion": motion.id,
                "type": row.get("type"),
                "constraint": row.get("constraint"),
                "constraint_uri": row.get("constraint_uri"),
                "gains": {
                    key: row[key]
                    for key in (
                        "proportional_gain",
                        "integral_gain",
                        "derivative_gain",
                        "decay_rate",
                        "stiffness",
                        "damping",
                    )
                    if row.get(key) is not None
                },
                "error_signal": error_id,
                "error_signal_uri": iri_of(error_id),
                **({"tolerance_signal": tolerance_id} if tolerance_id else {}),
                "reference_signal": reference_id,
                "reference_signal_uri": iri_of(reference_id),
                "measured_signal": measured_id,
                "measured_signal_uri": iri_of(measured_id),
                "measured_derivative_signal": measured_derivative_id,
                "measured_derivative_signal_uri": iri_of(measured_derivative_id),
                "setpoint_signal": setpoint_id,
                "setpoint_signal_uri": iri_of(setpoint_id),
                "output_signal": output_id,
                "output_signal_uri": iri_of(output_id),
                **evaluator_terms(evaluators, error_id),
            }
        )
    return slots


def monitor_slots(
    motion: MotionUnit, motion_by_id: dict, monitor_rows: dict, iri_of, evaluators: dict
) -> list[dict]:
    """MOTION's monitor slots: its while and until monitors, then the when monitors of the
    motions gating its state."""
    gate_motions = [
        motion_by_id[gate_id]
        for gate_id in motion.fsm_when_gate_motions
        if gate_id in motion_by_id
    ]
    monitor_sources = [
        *(("while", monitor, motion) for monitor in motion.while_monitors),
        *(("until", monitor, motion) for monitor in motion.until_monitors),
        *(
            ("when", monitor, gate_motion)
            for gate_motion in gate_motions
            for monitor in gate_motion.when_monitors
        ),
    ]
    slots = []
    for idx, (phase, monitor, owner) in enumerate(monitor_sources):
        # watched constraints are only on the published row
        row = monitor_rows[monitor.id]
        error_id = bound_id(monitor.error)
        tolerance_id = bound_id(monitor.tolerance)
        edge = monitor if isinstance(monitor, EdgeMonitor) else None
        event_id = edge.event if edge else None
        slots.append(
            {
                "index": idx,
                "id": monitor.id,
                "uri": iri_of(monitor.id),
                "motion": owner.id,
                "phase": phase,
                "constraint_ids": row.get("constraint_ids") or [],
                "constraint_uris": row.get("constraint_uris") or [],
                "watched": row.get("watched") or [],
                "type": monitor.monitor_type,
                "trigger": "edge" if monitor.is_edge_triggered else "level",
                "event": event_id,
                "event_uri": (edge.event_uri if edge else None) or iri_of(event_id),
                "event_name": edge.event_name if edge else None,
                "flag": monitor.flag if isinstance(monitor, LevelMonitor) else None,
                "error_signal": error_id,
                "error_signal_uri": iri_of(error_id),
                # an always-present key would move every schema hash
                **({"tolerance_signal": tolerance_id} if tolerance_id else {}),
                "composite_error": monitor.error is not None
                and monitor.error.type in {"Pose", "VelocityTwist"},
                "has_active": monitor.has_active,
                "active_terms": monitor.active_terms,
                "active_any": monitor.active_any,
                "fallback_motion": edge.fallback_motion if edge else None,
                **evaluator_terms(evaluators, error_id),
            }
        )
    return slots


def schema_constants(rows: list[dict], data: list, data_access: dict) -> list[dict]:
    """The header constants ROWS name, each with the number its source in DATA holds and the
    readers DATA_ACCESS records.

    Raises:
        ValueError: a row's source holds no number.
    """
    data_by_id = {item.id: item for item in data}
    constants = []
    for row in rows:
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
        constants.append(
            {
                "id": row["id"],
                "source_id": row["source_id"],
                "value": value,
                **({"uri": row["uri"]} if row.get("uri") else {}),
                **(
                    {"readers": readers}
                    if (readers := data_access[row["source_id"]].get("read"))
                    else {}
                ),
            }
        )
    return constants


def add_cadenced_slots(by_motion: dict, rows_by_category: dict) -> None:
    """List under each motion in BY_MOTION the slots of every category it samples on a cadence."""
    for category, rows in rows_by_category.items():
        for row in rows:
            if not isinstance(row["cadence"], dict):
                continue
            for motion_id in row["cadence"]["motions"]:
                by_motion[motion_id].setdefault(category, []).append(row["index"])


def build_schema(
    *,
    telemetry: dict,
    functions: dict,
    motions: list,
    data_access: dict,
    algorithm_data: list,
    serial_chains: list,
    cameras: list,
    platform: dict,
    iri_of,
    fsm_ir: dict,
) -> dict:
    """Build the run's telemetry schema (pools, per-state slots, quantities, provenance) and its
    schema_hash, from the readers' records; `iri_of` resolves an id to its IRI."""
    evaluators = error_evaluators(functions)
    fsm = schema_fsm(fsm_ir)
    motion_by_id = {motion.id: motion for motion in motions}
    monitor_rows = {row["id"]: row for row in telemetry["monitors"]}
    controller_rows = {row["id"]: row for row in telemetry["controllers"]}
    states = fsm["states"]
    state_by_id = {state["id"]: state for state in states}
    # keyed by motion, not coordinator state, so any coordinator decodes alike
    by_motion = {}

    for motion in motions:
        state_id = motion.fsm_state
        if state_id in state_by_id:
            state_by_id[state_id]["motion"] = motion.id
        by_motion[motion.id] = {
            # owned by ir_gen; never re-derive
            "index": motion.index,
            "uri": iri_of(motion.id),
            "fsm_state": state_id if state_id in state_by_id else None,
            "controllers": controller_slots(motion, controller_rows, iri_of, evaluators),
            "monitors": monitor_slots(motion, motion_by_id, monitor_rows, iri_of, evaluators),
        }

    quantities = [
        {"index": idx, **quantity} for idx, quantity in enumerate(telemetry["quantity_samples"])
    ]
    spatial = telemetry["spatial_samples"]
    constants = schema_constants(telemetry["constants"], algorithm_data, data_access)
    devices = [
        {
            "index": device.health_index,
            "id": device.config_key,
            "required_by_motion": device.required_by_motion,
        }
        for solver in serial_chains
        if solver.runtime.owner
        for device in solver.devices
        if device.health_index is not None
    ]
    cameras = [
        {
            "id": camera.id,
            "width": camera.width,
            "height": camera.height,
            "rate_hz": camera.rate_hz,
            "uri": camera.uri,
            "topic": camera.topic,
            "message": camera.message,
        }
        for camera in cameras
    ]

    add_cadenced_slots(by_motion, {"quantities": quantities, **spatial})
    max_controllers = max((len(entry["controllers"]) for entry in by_motion.values()), default=0)
    max_monitors = max((len(entry["monitors"]) for entry in by_motion.values()), default=0)
    pools = {
        "constraints": max_controllers,
        "monitors": max_monitors,
        "quantities": len(quantities),
        "devices": len(devices),
        # events one tick can produce; the heartbeat is not recorded
        "triggers": max(TRIGGER_POOL_SIZE, len(fsm["events"]), max_monitors),
        "poses": len(spatial["poses"]),
        "twists": len(spatial["twists"]),
        "wrenches": len(spatial["wrenches"]),
    }
    schema = {
        "generated_by": "motion_spec.generation.codegen",
        "ir_path": IR_FILE,
        "platform": platform,
        "pools": pools,
        "timing": {"nominal_period_ns": telemetry["control_period_ns"]},
        "control_period_ns": telemetry["control_period_ns"],
        "fsm": fsm,
        "by_motion": by_motion,
        "motions": telemetry["motions"],
        "controllers": telemetry["controllers"],
        "monitors": telemetry["monitors"],
        "quantities": quantities,
        "devices": devices,
        "cameras": cameras,
        "constants": constants,
        "catalogue": [{"id": value_id, **entry} for value_id, entry in data_access.items()],
        "spatial": spatial,
    }
    schema["schema_hash"] = hashlib.sha256(
        json.dumps(schema, sort_keys=True, cls=DataclassJSONEncoder).encode()
    ).hexdigest()[:16]
    return schema


def build_frame_layout(schema: dict) -> dict:
    """Compute the binary frame layout (field offsets, frame size) and its frame_layout_hash from the schema."""
    fmt, names = field_names_and_format(schema["pools"])
    fields = [
        {"name": name, "fmt": code, "offset": idx * FIELD_BYTES, "size": FIELD_BYTES}
        for idx, (name, code) in enumerate(zip(names, fmt[1:]))
    ]
    layout = {
        "frame_layout_version": FRAME_LAYOUT_VERSION,
        "pools": schema["pools"],
        "field_bytes": FIELD_BYTES,
        "frame_size_bytes": len(fields) * FIELD_BYTES,
        "schema_hash": schema["schema_hash"],
        "fields": fields,
    }
    layout["frame_layout_hash"] = hashlib.sha256(
        json.dumps(layout, sort_keys=True).encode()
    ).hexdigest()[:16]
    return layout


def build_telemetry_model(schema: dict, algorithm_data: list) -> dict:
    """Per-FSM-state sample model (controller/monitor exprs, quantity/spatial ids) that the telemetry_model template renders."""
    data_ids = {item.id for item in algorithm_data}
    # a motion-only value is stale under other motions: sample it in that motion's case
    spatial = schema["spatial"]
    slots = {
        "quantities": {
            q["index"]: {"index": q["index"], "descriptor": q.get("sample_descriptor")}
            for q in schema["quantities"]
        },
        **{
            category: {row["index"]: {"index": row["index"], "id": row["id"]} for row in rows}
            for category, rows in spatial.items()
        },
    }
    gated = {
        category: {
            index for entry in schema["by_motion"].values() for index in entry.get(category, [])
        }
        for category in slots
    }
    ungated = {
        category: [slot for index, slot in by_index.items() if index not in gated[category]]
        for category, by_index in slots.items()
    }
    cases = [
        {
            "index": entry["index"],
            "controllers": controller_samples(entry["controllers"], data_ids),
            "monitors": monitor_samples(entry["monitors"], data_ids),
            **{
                category: [slots[category][index] for index in entry.get(category, [])]
                for category in slots
            },
        }
        for entry in schema["by_motion"].values()
    ]
    return {"motions": cases, **ungated}


def controller_samples(controllers: list[dict], data_ids: set[str]) -> list[dict]:
    """What the telemetry model samples of each controller slot.

    Raises:
        ValueError: an error, tolerance or output signal names no field in DATA_IDS.
    """
    samples = []
    for slot in controllers:
        # error/output are data fields, never views; measured/setpoint may be views
        for role in ("error_signal", "tolerance_signal", "output_signal"):
            if slot.get(role) and slot[role] not in data_ids:
                raise ValueError(f"telemetry {role} '{slot[role]}' names no shared field")
        samples.append(
            {
                "index": slot["index"],
                # safe inside a C++ comment
                "uri_comment": re.sub(r"[\r\n]|\*/", " ", slot["uri"] or ""),
                "error_signal": slot["error_signal"] or None,
                "tolerance_signal": slot.get("tolerance_signal") or None,
                "output_signal": slot["output_signal"] or None,
                "measured_signal": slot["measured_signal"],
                "setpoint_signal": slot["setpoint_signal"],
            }
        )
    return samples


def monitor_samples(monitors: list[dict], data_ids: set[str]) -> list[dict]:
    """What the telemetry model samples of each monitor slot: its active terms, else its value.

    Raises:
        ValueError: a value or tolerance signal names no field in DATA_IDS.
    """
    samples = []
    for slot in monitors:
        monitor = {
            "index": slot["index"],
            "uri_comment": re.sub(r"[\r\n]|\*/", " ", slot["uri"] or ""),
            "has_active": slot["has_active"],
        }
        if slot["has_active"]:
            monitor |= {"active_terms": slot["active_terms"], "active_any": slot["active_any"]}
        else:
            for role in ("error_signal", "tolerance_signal"):
                if slot.get(role) and slot[role] not in data_ids:
                    raise ValueError(f"telemetry {role} '{slot[role]}' names no shared field")
            monitor |= {
                "value_signal": slot["error_signal"] or None,
                "composite_error": slot["composite_error"],
                "tolerance_signal": slot.get("tolerance_signal") or None,
            }
        samples.append(monitor)
    return samples


def telemetry_artifacts(**records) -> tuple[dict, bytes]:
    """The frame-log header + sample model the IR carries for the templates, and the serialized
    frame-log header record codegen writes into the contract.

    The decode contract is not a separate artifact: it is serialized into the frame log's own
    header record, so a log needs no companion file to be read. RECORDS are `build_schema`'s.
    """
    schema = build_schema(**records)
    layout = build_frame_layout(schema)
    end_state = schema["fsm"]["end"]
    header_record = build_frame_log_header_record(schema)
    header_bytes = [f"0x{byte:02x}" for byte in header_record]
    artifacts = {
        "schema_hash": schema["schema_hash"],
        "frame_layout_hash": layout["frame_layout_hash"],
        "frame_layout": {
            "pools": schema["pools"],
            "frame_size_bytes": layout["frame_size_bytes"],
            "schema_hash": schema["schema_hash"],
            "frame_layout_hash": layout["frame_layout_hash"],
            "end_state": end_state if end_state is not None else -1,
            "nominal_period_ns": schema["control_period_ns"] or 0,
            "header_record_rows": [
                header_bytes[i : i + 16] for i in range(0, len(header_bytes), 16)
            ],
        },
        "model": build_telemetry_model(schema, records["algorithm_data"]),
    }
    return artifacts, header_record


SLOT_SIGNAL_FIELDS = (
    ("error_id", "error_signal"),
    ("output_id", "output_signal"),
    ("measured_id", "measured_signal"),
    ("setpoint_id", "setpoint_signal"),
    ("tolerance_id", "tolerance_signal"),
    ("difference_id", "difference_id"),
    ("evaluator_id", "evaluator_id"),
)


def fill_slot(slot, slot_entry: dict) -> None:
    """The fields a controller and a monitor share, and the signal ids this message carries."""
    slot.number, slot.id = slot_entry["index"], slot_entry["id"]
    slot.iri = slot_entry["uri"] or ""
    # the scalar only when unambiguous: an aggregate monitor watches several
    iris = slot_entry.get("constraint_uris") or (
        [uri] if (uri := slot_entry.get("constraint_uri")) else []
    )
    if len(iris) == 1:
        slot.constraint_iri = iris[0]
    ids = slot_entry.get("constraint_ids") or (
        [constraint] if (constraint := slot_entry.get("constraint")) else []
    )
    if len(ids) == 1:
        slot.constraint_id = ids[0]
    carried = slot.DESCRIPTOR.fields_by_name
    if "constraint_iris" in carried:
        slot.constraint_iris.extend(iris)
    for field, key in SLOT_SIGNAL_FIELDS:
        if field in carried:
            setattr(slot, field, slot_entry.get(key) or "")
    slot.operand_ids.extend(slot_entry.get("operand_ids") or ())


def fill_gate(gate, motion_id: str, entry: dict, state_index: dict) -> None:
    """One motion's gate of the header: its state, the samples it gates, and its controller and
    monitor slots."""
    gate.index, gate.id = entry["index"], motion_id
    gate.iri = entry["uri"] or ""
    gate.fsm_state = state_index.get(entry["fsm_state"], -1)
    for category in ("quantities", "poses", "twists", "wrenches"):
        getattr(gate, category).extend(entry.get(category, ()))
    for slot_entry in entry["controllers"]:
        slot = gate.controllers.add()
        fill_slot(slot, slot_entry)
        for role, value in slot_entry["gains"].items():
            gain = slot.gains.add()
            gain.role, gain.value = role, float(value)
    for slot_entry in entry["monitors"]:
        slot = gate.monitors.add()
        fill_slot(slot, slot_entry)
        slot.event_iri = slot_entry["event_uri"] or ""
        slot.phase = slot_entry["phase"]
        for member in slot_entry["watched"]:
            watched = slot.watched.add()
            watched.id = member["id"]
            watched.iri = member["uri"] or ""
            watched.error_id = member.get("error_signal") or ""
            watched.tolerance_id = member.get("tolerance_signal") or ""


def build_frame_log_header_record(schema: dict) -> bytes:
    """Serialize the run's FrameLogRecord header: everything a decoder needs and the wire cannot say.

    Built here, once, rather than assembled by generated C++: every field is known at generation
    time, so the runtime only has to write these bytes out verbatim.
    """
    rec = frame_log_pb.record_class_of(frame_log_pb.descriptor_set())()
    header = rec.header
    header.format_version = frame_log_pb.FORMAT_VERSION
    header.schema_hash = schema["schema_hash"]
    header.descriptor_set = frame_log_pb.descriptor_set()
    header.trigger_pool = schema["pools"]["triggers"]
    platform = schema["platform"]
    header.platform_name = platform["name"] or ""
    header.simulated = bool(platform["simulated"])
    fsm = schema["fsm"]
    end_state = fsm["end"]
    header.end_state = end_state if end_state is not None else -1
    header.nominal_period_ns = schema["control_period_ns"] or 0
    header.fsm_namespace = fsm["namespace"] or ""

    for category, entries in {
        "quantities": schema["quantities"],
        **schema["spatial"],
        "devices": schema["devices"],
    }.items():
        for entry in entries:
            slot = getattr(header, category).add()
            slot.number, slot.id = entry["index"], entry["id"]
            slot.iri = entry.get("uri") or ""

    state_index = {row["id"]: row["index"] for row in fsm["states"]}
    for motion_id, entry in schema["by_motion"].items():
        fill_gate(header.motions.add(), motion_id, entry, state_index)

    for key, target in (("states", header.fsm_states), ("events", header.fsm_events)):
        for row in fsm[key]:
            named = target.add()
            named.number = row["index"]
            named.id = str(row["id"])
            named.iri = row["uri"] or ""

    for index, row in enumerate(fsm["transitions"]):
        transition = header.fsm_transitions.add()
        transition.index, transition.id = index, str(row["id"])
        transition.iri = row["uri"] or ""
        # -1: 0 is a real state index
        transition.from_state = row["from"] if row["from"] is not None else -1
        transition.to_state = row["to"] if row["to"] is not None else -1
        event_index = row["event_index"]
        transition.event_index = event_index if event_index is not None else -1
        transition.event_indices.extend(row["event_indices"])

    for entry in schema["constants"]:
        constant = header.constants.add()
        constant.id = entry["id"]
        constant.source_id = entry["source_id"]
        constant.value = float(entry["value"])
        constant.uri = entry.get("uri") or ""
        # empty means no reader found, e.g. scene geometry baked into poses
        for reader in entry.get("readers") or ():
            added = constant.readers.add()
            added.id = reader["id"]
            added.kind = reader["kind"]
            added.port = reader["port"]

    return rec.SerializeToString()
