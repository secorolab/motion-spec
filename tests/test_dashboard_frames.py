# SPDX-License-Identifier: MPL-2.0
"""The shm reader must yield the frame the runtime published, and never a torn one."""

from __future__ import annotations

import pytest
from support import DASHBOARD_HEADER_INPUTS

from motion_spec.dashboard.frames import FrameLayout, ShmFrameReader
from motion_spec.generation.artifacts import field_names_and_format, telemetry_artifacts
from motion_spec.telemetry import frame_log_pb

FRAME = {
    "t": 2.5,
    "step": 12,
    "fsm_state": 0,
    "active_motion": 0,
    "last_event": -1,
    "state_since_t": 1.0,
    "state_since_wall_ns": 200,
    "event_t": 0.0,
    "event_wall_ns": 0,
    "wall_ns": 900,
    "period_ns": 1_000_000,
    "compute_ns": 25_000,
    "q0": 42.5,
    "trigger_count": 1,
    "tr0.kind": 1,
    "tr0.idx": 3,
    "tr0.fsm_state": 0,
    "tr0.t": 2.4,
    "tr0.wall_ns": 800,
    "pose0.active": 1,
    "pose0.px": 1.0,
    "pose0.py": 2.0,
    "pose0.pz": 3.0,
    "pose0.qw": 1.0,
}


ARTIFACTS, _HEADER, HEADER_RECORD = telemetry_artifacts(**DASHBOARD_HEADER_INPUTS)
ZERO_FRAME = {
    name: 0 for name in field_names_and_format(ARTIFACTS["frame_layout"]["pools"])[1]
}


@pytest.fixture
def layout(tmp_path) -> FrameLayout:
    path = tmp_path / frame_log_pb.HEADER_FILE
    with path.open("wb") as fh:
        frame_log_pb.write_delimited(fh, HEADER_RECORD)
    return FrameLayout(frame_log_pb.read_contract(path))


def test_a_reader_returns_the_published_frame(tmp_path, layout):
    # A shm block as the C++ publisher leaves it: the frame, bracketed by an even seq.
    published = layout.struct.pack(*((ZERO_FRAME | FRAME | {"seq": 2})[name] for name in layout.names))
    block = tmp_path / "shm_block"
    block.write_bytes(published)
    assert ShmFrameReader(str(block), layout).latest_raw() == published


# An odd seq is a block mid-write; an unpublished block (seq 0) is not a frame of zeros either.
@pytest.mark.parametrize(("flat", "seq"), [(ZERO_FRAME | FRAME, 3), (ZERO_FRAME, 0)])
def test_a_reader_never_returns_a_torn_frame(tmp_path, layout, flat, seq):
    block = tmp_path / "shm_block"
    block.write_bytes(layout.struct.pack(*((flat | {"seq": seq})[name] for name in layout.names)))
    assert ShmFrameReader(str(block), layout).latest_raw() is None
