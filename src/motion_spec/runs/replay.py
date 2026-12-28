# SPDX-License-Identifier: MPL-2.0
"""Replay a run's frame log, and check the run from its record."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

from motion_spec.runs.provenance import generation_header, rec_run, run_frame_log
from motion_spec.runs.verify import verify_run
from motion_spec.telemetry import frame_log_pb
from motion_spec.telemetry.frame_log_pb import RecordError


def resolve_run(path: Path | str) -> tuple[Path, Path, frame_log_pb.LogContract]:
    """A run directory or frame log PATH as (run directory, frame log, the log's contract): a run
    directory's log is the one its record states the run generated.

    Raises:
        RecordError: the run directory has no record, its record states no frame log, or the
            log is not where the record locates it.
    """
    input_path = Path(path)
    if not input_path.exists():
        raise RecordError(input_path, "does not exist")
    if input_path.is_dir():
        run_dir = input_path
        run = rec_run(run_dir)
        record = run.store.load(run.id)
        if record is None:
            raise RecordError(run_dir, "the run has no record")
        record.default_union = True
        recorded_log = run_frame_log(record, run.node, run_dir.resolve().parents[1])
        if recorded_log is None:
            raise RecordError(run_dir, "the run recorded no frame log")
        _entity, log_path = recorded_log
        if not log_path.exists():
            raise RecordError(log_path, "missing frame log")
    else:
        run_dir = input_path.parent.parent if input_path.parent.name == "logs" else input_path.parent
        log_path = input_path
    return run_dir, log_path, frame_log_pb.read_contract(log_path)


def verify_recording(path: Path | str) -> int:
    """Check a recorded run end to end and return how many frames its log holds.

    Raises:
        RecordError: the run fails `verify_run`, the log was written against another contract
            than its generation's, or the log holds other than the frames the writer reported.
    """
    run_dir, log_path, contract = resolve_run(path)
    header_path = generation_header(verify_run(run_dir) / "generated")
    expected = frame_log_pb.read_contract(header_path).header.schema_hash
    if contract.header.schema_hash != expected:
        raise RecordError(
            log_path,
            f"written against schema {contract.header.schema_hash}, the generation's is {expected}",
        )
    frames = sum(1 for _ in frame_log_pb.frame_records(log_path, contract))
    health = frame_log_pb.read_health(log_path)
    if health is None:
        raise RecordError(log_path, "ends without the writer's health record: it never closed")
    if health["written_frames"] != frames:
        raise RecordError(
            log_path,
            f"the writer reported {health['written_frames']} frames, the log holds {frames}",
        )
    return frames


def decode_frames(log_path: Path | str) -> Iterator[dict]:
    _, log_path, contract = resolve_run(log_path)
    return frame_log_pb.frame_records(log_path, contract)


def summarize(log_path: Path | str) -> str:
    run_dir, log_path, contract = resolve_run(log_path)
    count = 0
    last = None
    periods = []
    computes = []
    for record in frame_log_pb.frame_records(log_path, contract):
        last = record
        count += 1
        if record["step"] > 0:
            periods.append(record["timing"]["period_ns"])
        computes.append(record["timing"]["compute_ns"])
    if last is None:
        return f"log         {log_path}\nframes      0"
    states = contract.header.fsm_states
    final_state = last["fsm_state"]
    final_name = states[final_state].id if 0 <= final_state < len(states) else str(final_state)
    lines = [
        f"log         {log_path}",
        f"run         {run_dir}",
        f"frames      {count}",
        f"schema      {contract.header.schema_hash}",
        f"final state {final_name}",
    ]
    if frame_log_pb.tail_is_partial(log_path):
        lines.append("log         truncated: the last record is short, the writer never closed")
    health = frame_log_pb.read_health(log_path)
    if health:
        lines.append(
            "log health  "
            f"attempted {health.get('attempted_frames')} "
            f"written {health.get('written_frames')} "
            f"dropped {health.get('dropped_frames')}"
        )
    if periods:
        lines.append(
            f"period[ms]  mean {sum(periods) / len(periods) / 1e6:.3f} max {max(periods) / 1e6:.3f}"
        )
    lines.append(
        f"compute[us] mean {sum(computes) / len(computes) / 1e3:.1f} max {max(computes) / 1e3:.1f}"
    )
    return "\n".join(lines)
