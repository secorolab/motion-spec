# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The frame and sign an RNE solver reads an external wrench in.

The claim is numerical and about KDL's own conventions -- ACHD and RNEA disagree on both the
frame `f_ext[i]` is stated in and the sign it enters the joint torque with -- so the sequence
the shipped template emits is rendered and run against KDL rather than matched as text.
"""

from __future__ import annotations

import json
from pathlib import Path

from support import REQUIRES_KDL_PROGRAM, STST, run_kdl_fixture

from motion_spec.generation.codegen import render_template

pytestmark = REQUIRES_KDL_PROGRAM

FIXTURE = Path(__file__).parent / "rne_external_wrench_fixture.cpp"

# One wrench on the arm's second segment, seen by one frame and referred to a point in another:
# the steps the parser derives for it, then the solver's input.
STEPS = (
    (
        "emit-call-RotateWrenchToProximalWithPose",
        {
            "function": {"pose": "tool_in_contact", "from": "push", "to": "push_in_contact"},
            "views": {},
        },
    ),
    (
        "emit-call-TransformWrenchToProximal",
        {
            "function": {"pose": "contact_in_link", "from": "push_in_contact", "to": "push_on_link"},
            "views": {},
        },
    ),
    (
        "solver-assign-f-ext-modular",
        {
            "solver": {"id": "arm"},
            "chain_solver": {"algorithm_name": "RNE"},
            "force": {"force": {"id": "push_on_link"}, "attached_to": {"segment": 2}},
        },
    ),
)


def test_an_rne_solver_is_handed_the_wrench_the_model_generates(tmp_path: Path) -> None:
    payload, step = tmp_path / "payload.json", tmp_path / "step.inc"
    rendered = []
    for template, attributes in STEPS:
        payload.write_text(json.dumps(attributes))
        render_template(STST, "backend/mj_kdl/main", template, payload, step)
        rendered.append(step.read_text())
    (tmp_path / "assign_f_ext.inc").write_text("\n".join(rendered))
    done = run_kdl_fixture(FIXTURE, tmp_path, flags=("-O2",))
    assert done.returncode == 0, done.stdout + done.stderr
