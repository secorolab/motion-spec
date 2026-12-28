# SPDX-License-Identifier: MPL-2.0
"""The data access constraints -- which block writes and which read each D-block -- and their
analysis: when each is written, and where it is therefore stored."""

from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest
from google.protobuf import proto
from motion_spec_dsl.vocab import SLV
from rdflib import Dataset

from motion_spec.classes.bindings import (
    ChainBinding,
    DeviceBinding,
    HardwareBinding,
    RuntimeBinding,
)
from motion_spec.classes.geometry import Direction, Pose, Position, Wrench, WrenchEstimator
from motion_spec.classes.motion import DataValue, MotionSolverSlice, MotionUnit
from motion_spec.classes.qudt import Quantity, QuantityKind, Unit
from motion_spec.classes.solvers import MotionDrivers, SolverWithInputAndOutput
from motion_spec.generation.artifacts import field_names_and_format, telemetry_artifacts
from motion_spec.rdf_parser.constraint_handler import SOLVER_FAMILIES
from motion_spec.rdf_parser.data_access import (
    STORAGE_BY_CADENCE,
    analyse_data_access,
    build_data_access,
    build_indexes,
    owners_by_value,
)
from motion_spec.rdf_parser.model import Model
from motion_spec.telemetry import frame_log_pb
from motion_spec.telemetry.frame_log_pb import RecordError


@pytest.fixture
def two_motions() -> tuple[dict, list, object, list, list]:
    """The data flow's inputs for two motions sharing one FK output, each with its own error.

    `arc_only_error` is written by a function only motion_arc schedules; `pose_ee` by a solver both
    motions instantiate; `stiffness` is authored; `pose_ee_position_rel` is a comp-rob2b relation
    that nothing ever writes.
    """
    pose_ee = Pose("pose_ee", None, None, [], None, [], None)
    algorithm_data = [
        pose_ee,
        Quantity("arc_only_error", QuantityKind("Distance"), Unit("M"), None),
        Quantity("home_only_error", QuantityKind("Distance"), Unit("M"), None),
        Quantity("stiffness", QuantityKind("Distance"), Unit("M"), 800.0),
        Direction("path_normal", [], None, [], [0.0, 0.0, 1.0]),
        Position("pose_ee_position_rel", None, None, QuantityKind("Length"), None, Unit("M"), None),
    ]
    functions = {
        "eval_arc": {"id": "eval_arc", "type": "ErrorEvaluator", "error": "arc_only_error"},
        "eval_home": {"id": "eval_home", "type": "ErrorEvaluator", "error": "home_only_error"},
    }
    accesses = {
        "eval_arc": {"read": {}, "write": {"error": ["arc_only_error"]}},
        "eval_home": {"read": {}, "write": {"error": ["home_only_error"]}},
    }
    computation = build_indexes(
        Model(graph=Dataset(default_union=True)), functions, accesses, algorithm_data, {}
    )
    solver = SolverWithInputAndOutput(
        id="arm_solver",
        motion_drivers=[
            MotionDrivers(
                id="arm_solver_drivers",
                acceleration_constraint=[],
                cartesian_force=[],
                handler="move",
            )
        ],
        output=[pose_ee],
        chain=ChainBinding(
            root="base", end="ee", tip="", tree="", namespace="", name="", joints=[]
        ),
        hardware=HardwareBinding(urdf="", model="arm", tool_body="", tcp_frame=""),
        runtime=RuntimeBinding(
            id="arm_solver", owner=True, prefix="", owned_trees=[], config_key=""
        ),
        algorithm=SOLVER_FAMILIES[SLV["AccelerationConstrainedHybridDynamicsAlgorithm"]],
    )
    motions = [
        MotionUnit(
            id=mid,
            motion_id="",
            name=mid,
            description=[],
            when_evaluators=[],
            while_evaluators=[],
            until_evaluators=[],
            controllers=[],
            when_monitors=[],
            while_monitors=[],
            until_monitors=[],
            when_schedule=[],
            while_schedule=[evaluator],
            until_schedule=[],
            index=index,
            fsm_state=state,
            serial_chain_solvers=[
                MotionSolverSlice(
                    id="arm_solver", solver_id="arm_solver", output=[pose_ee], motion_driver=None
                )
            ],
        )
        for mid, index, state, evaluator in (
            ("motion_home", 0, "S_HOME", "eval_home"),
            ("motion_arc", 1, "S_ARC", "eval_arc"),
        )
    ]
    telemetry = {
        "quantity_samples": [
            {"id": item.id, "uri": None, "source_id": item.id, "sample_descriptor": descriptor}
            for item, descriptor in zip(
                algorithm_data[1:],
                (
                    {"kind": "data", "id": "arc_only_error"},
                    {"kind": "data", "id": "home_only_error"},
                    {"kind": "data", "id": "stiffness"},
                    {"kind": "vec", "id": "path_normal", "axis": 2},
                    {"kind": "vec", "id": "pose_ee_position_rel", "axis": 0},
                ),
            )
        ],
        "spatial_samples": {"poses": [{"id": "pose_ee", "uri": None}], "twists": [], "wrenches": []},
        "constants": [],
    }
    return telemetry, algorithm_data, computation, motions, [solver]


@pytest.fixture
def devices() -> list:
    """The devices the arm's solver binds: none, unless a test states them."""
    return []


@pytest.fixture
def header(two_motions, devices: list) -> tuple[dict, object, object]:
    """The telemetry artifacts of the two motions, built from the data access they publish:
    `(artifacts, header, header_record)`."""
    telemetry, algorithm_data, computation, motions, solvers = two_motions
    owners, block_ids = owners_by_value(motions, computation.accesses, solvers)
    data_access = build_data_access(
        algorithm_data, computation, motions, solvers, {}, block_ids, [], [], [], [], [], None
    )
    analysis = analyse_data_access(data_access, algorithm_data, motions, computation, owners)
    # What the run records taps the analysis: a logged slot carries the motions that write it.
    telemetry["quantity_samples"] = [
        {**sample, "cadence": analysis[sample["source_id"]]["cadence"]}
        for sample in telemetry["quantity_samples"]
        if analysis.get(sample["source_id"], {}).get("storage") == "log"
    ]
    telemetry["spatial_samples"]["poses"] = [
        {**row, "cadence": analysis[row["id"]]["cadence"]}
        for row in telemetry["spatial_samples"]["poses"]
    ]
    fsm_ir = {
        "namespace_uri": "https://example.test/",
        "states": ["S_HOME", "S_ARC"],
        "events": [],
        "start_state": "S_HOME",
        "end_state": "S_ARC",
        "state_uris": {},
        "event_uris": {},
        "reactions_table": [],
        "transitions_table": [],
    }
    return telemetry_artifacts(
        telemetry=telemetry,
        functions=computation.functions,
        motions=motions,
        data_access=data_access,
        algorithm_data=algorithm_data,
        serial_chains=[dataclasses.replace(solver, devices=devices) for solver in solvers],
        platform={"name": "MuJoCo", "simulated": True},
        control_period_ns=1_000_000,
        iri_of=lambda _id: None,
        fsm_ir=fsm_ir,
    )


def test_every_member_has_a_writer_and_a_cadence_its_storage_follows(two_motions) -> None:
    _telemetry, algorithm_data, computation, motions, solvers = two_motions
    owners, block_ids = owners_by_value(motions, computation.accesses, solvers)
    data_access = build_data_access(
        algorithm_data, computation, motions, solvers, {}, block_ids, [], [], [], [], [], None
    )
    analysis = analyse_data_access(data_access, algorithm_data, motions, computation, owners)
    assert analysis.keys() == data_access.keys()
    for member_id, entry in data_access.items():
        assert entry["write"]["kind"] not in ("", "unknown"), member_id
        cadence = analysis[member_id]["cadence"]
        assert cadence is not None, member_id
        expected = "log" if isinstance(cadence, dict) else STORAGE_BY_CADENCE[cadence]
        assert analysis[member_id]["storage"] == expected, member_id
    # Never written, so no runtime value at all: it leaves the algorithm data and its data access.
    assert "pose_ee_position_rel" not in data_access
    assert "pose_ee_position_rel" not in {item.id for item in algorithm_data}


def test_read_but_never_written_members_are_reported_not_dropped(two_motions) -> None:
    _telemetry, algorithm_data, computation, motions, solvers = two_motions
    computation.functions["mon_hold"] = {
        "id": "mon_hold",
        "type": "ComposePose",
        "in1": "pose_ee_position_rel",
    }
    computation.accesses["mon_hold"] = {"read": {"in1": ["pose_ee_position_rel"]}, "write": {}}
    owners, block_ids = owners_by_value(motions, computation.accesses, solvers)
    data_access = build_data_access(
        algorithm_data, computation, motions, solvers, {}, block_ids, [], [], [], [], [], None
    )
    with pytest.raises(RuntimeError, match="pose_ee_position_rel.*mon_hold"):
        analyse_data_access(data_access, algorithm_data, motions, computation, owners)


def test_a_wrench_reading_is_written_only_by_the_solver_that_reads_or_estimates_it(
    two_motions,
) -> None:
    """The solver block reads the sensor, tares it and writes the reading, or runs the observer
    for an estimate: on every platform it is the one writer, so nothing may overwrite it."""
    _telemetry, _algorithm_data, _computation, motions, solvers = two_motions
    reading, estimate, command = (
        Wrench(
            id=id_,
            quantity_kind=[],
            reference_point=None,
            as_seen_by=None,
            unit=[],
            sensor_name=sensor_name,
            estimator=estimator,
        )
        for id_, sensor_name, estimator in (
            ("ext_force", "wrist_ft", None),
            ("ext_force_est", "", WrenchEstimator("arm", 30.0, 0.5)),
            ("cmd_wrench", "", None),
        )
    )
    algorithm_data = [
        reading,
        DataValue(id="ext_force_ft_bias", type="Wrench"),
        estimate,
        DataValue(id="ext_force_est_est_payload", type="Wrench"),
        command,
    ]
    computation = build_indexes(
        Model(graph=Dataset(default_union=True)),
        {
            "push": {
                "id": "push",
                "type": "WrenchFromPositionDirectionAndMagnitude",
                "wrench": "cmd_wrench",
            }
        },
        {"push": {"read": {}, "write": {"wrench": ["cmd_wrench"]}}},
        algorithm_data,
        {},
    )
    solver = dataclasses.replace(solvers[0], output=[reading, estimate])
    arc = dataclasses.replace(
        motions[1],
        index=0,
        while_schedule=["push"],
        serial_chain_solvers=[
            MotionSolverSlice(
                id="arm_solver",
                solver_id="arm_solver",
                output=[reading, estimate],
                motion_driver=None,
            )
        ],
    )
    tare_companions = {
        "ext_force": ["ext_force_ft_bias"],
        "ext_force_est": ["ext_force_est_est_payload"],
    }
    _owners, block_ids = owners_by_value([arc], computation.accesses, [solver])
    data_access = build_data_access(
        algorithm_data,
        computation,
        [arc],
        [solver],
        tare_companions,
        block_ids,
        [],
        [],
        [],
        [],
        [],
        None,
    )
    assert data_access["ext_force"]["write"] == {"kind": "sensor", "id": "arm_solver"}
    assert data_access["ext_force_ft_bias"]["write"]["kind"] == "sensor"
    assert data_access["ext_force_est"]["write"] == {"kind": "solver", "id": "arm_solver"}
    assert data_access["ext_force_est_est_payload"]["write"] == {
        "kind": "solver",
        "id": "arm_solver",
    }
    assert data_access["cmd_wrench"]["write"]["kind"] == "function"


def test_a_drawn_member_is_written_once_by_the_run_that_drew_it(two_motions) -> None:
    """The run draws it before the loop, so it is written once and recorded, not logged; its
    writer says the run drew it, which is why the generation's header holds no number for it."""
    _telemetry, algorithm_data, computation, motions, solvers = two_motions
    drawn = Quantity("place_near_y", QuantityKind("Distance"), Unit("M"), None)
    drawn.sampled = True
    algorithm_data.append(drawn)
    owners, block_ids = owners_by_value(motions, computation.accesses, solvers)
    data_access = build_data_access(
        algorithm_data, computation, motions, solvers, {}, block_ids, [], [], [], [], [], None
    )
    analysis = analyse_data_access(data_access, algorithm_data, motions, computation, owners)

    assert data_access["place_near_y"] == {"write": {"kind": "sampled", "id": "place_near_y"}}
    assert analysis["place_near_y"] == {"cadence": "init", "storage": "record"}
    assert drawn in algorithm_data


@pytest.mark.parametrize(
    ("devices", "values", "decoded"),
    [
        (
            [],
            {"fsm_state": 1, "active_motion": 1, "arc_only_error": 0.0, "home_only_error": 7.5},
            {"quantities": {"arc_only_error": 0.0}},
        ),
        (
            [
                DeviceBinding(
                    kind="RobotiqFT300s",
                    config_key="arm1.wrist_ft",
                    realizes="",
                    required_by_motion=[1],
                    health_index=0,
                )
            ],
            {"device0.seq": 42, "device0.success": 0},
            {"devices": {"arm1.wrist_ft": {"seq": 42, "success": False}}},
        ),
    ],
    ids=["gated-slot", "ft-communication-failure"],
)
def test_a_frame_survives_the_log_round_trip(
    tmp_path: Path, header: tuple, values: dict, decoded: dict
) -> None:
    """A genuine 0.0 in the writing motion survives while the other motion's gated slot is absent,
    not zero; an F/T read that failed stays a failure."""
    artifacts, header_message, header_record = header
    pools = artifacts["frame_layout"]["pools"]
    index_of = {slot.id: slot.number for slot in header_message.quantities}
    flat = {name: 0 for name in field_names_and_format(pools)[1]}
    flat.update({f"q{index_of[key]}" if key in index_of else key: v for key, v in values.items()})
    log = tmp_path / "frame_log.pb"
    with log.open("wb") as fh:
        proto.serialize_length_prefixed(header_record, fh)
        proto.serialize_length_prefixed(frame_log_pb.frame_record(flat, {"pools": pools}), fh)
    frame = next(iter(frame_log_pb.frame_records(log)))
    assert {key: frame[key] for key in decoded} == decoded


def test_a_gated_slot_belongs_to_its_own_motions_case(header: tuple) -> None:
    artifacts, header_message, _header_record = header
    index_of = {slot.id: slot.number for slot in header_message.quantities}
    assert {gate.id: list(gate.quantities) for gate in header_message.motions} == {
        "motion_home": [index_of["home_only_error"]],
        "motion_arc": [index_of["arc_only_error"]],
    }
    model = artifacts["model"]
    # Gated slots move out of the unconditional block into their motion's case.
    assert model["quantities"] == []
    by_index = {
        case["index"]: [slot["index"] for slot in case["quantities"]] for case in model["motions"]
    }
    assert by_index == {0: [index_of["home_only_error"]], 1: [index_of["arc_only_error"]]}


def test_a_log_without_an_embedded_descriptor_is_rejected(tmp_path: Path, header: tuple) -> None:
    _artifacts, header_message, _header_record = header
    stale = frame_log_pb.record_class_of(frame_log_pb.descriptor_set())()
    stale.header.schema_hash = header_message.schema_hash  # a header carrying identity only
    log = tmp_path / "frame_log.pb"
    with log.open("wb") as fh:
        proto.serialize_length_prefixed(stale, fh)
    with pytest.raises(RecordError, match="not a frame-log header carrying its schema"):
        frame_log_pb.read_contract(log)
