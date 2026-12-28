# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What the one world model promises, checked against the code that ships.

The claims are numerical and about C++ lifetimes -- that a forest-wide tree pass reproduces KDL's
own chain FK, that a stale read cannot pass, and that the valid cycle allocates nothing -- so the
real `runtime_header` is rendered and compiled, and the fixture is run in several modes rather
than split into a C++ case per accessor.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from support import REQUIRES_KDL_PROGRAM, STST, run_kdl_fixture

from motion_spec.generation.codegen import render_template

pytestmark = REQUIRES_KDL_PROGRAM

FIXTURE = Path(__file__).parent / "world_model_fixture.cpp"

# The smallest payload that renders the shipped runtime header: the world model is rendered only
# for a program that declares a scene tree, and the solver runtime only for one that drives a
# chain with the algorithm it uses.
PAYLOAD = {
    "configuration": {"control_period_ns": 1000000, "backend": "mj_kdl"},
    "resources": {
        "device_kinds": {},
        "world_trees": [{"name": "tree", "cpp_name": "tree", "sampled_frames": []}],
        "by_kind": {"serial_chain": [{"id": "arm"}]},
    },
    "computation": {"uses": {"SolverRNE": True}},
}


# verify: two arms in one tree plus a second tree, read through one object. Every required pose
# is compared against `ChainFkSolverPos_recursive` on the chain sliced from the same tree, and
# every startup and freshness refusal is executed -- a safety path that cannot be triggered is
# not a safety path. alloc: counted only after every buffer has been sized, so what is measured
# is the cycle.
@pytest.mark.parametrize(
    ("mode", "flags"),
    [("verify", ()), ("alloc", ()), ("alloc", ("-DEIGEN_RUNTIME_NO_MALLOC",))],
    ids=["matches-chain-fk-and-refuses-a-stale-read", "allocates-nothing", "eigen-no-malloc"],
)
def test_the_world_model_fixture_passes(tmp_path: Path, mode: str, flags: tuple) -> None:
    payload = tmp_path / "ir.json"
    payload.write_text(json.dumps(PAYLOAD))
    render_template(
        STST, "backend/mj_kdl/main", "runtime_header", payload, tmp_path / "runtime.hpp"
    )
    done = run_kdl_fixture(FIXTURE, tmp_path, mode, flags=("-O3", "-DNDEBUG", *flags))
    assert done.returncode == 0, done.stdout + done.stderr
