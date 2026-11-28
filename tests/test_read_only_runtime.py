# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)

import contextlib

import pytest
from motion_spec_dsl.vocab import KC_OP, SLV
from rdf_utils.constraints import ConstraintViolation

from motion_spec.classes.bindings import ChainBinding, HardwareBinding, RuntimeBinding
from motion_spec.classes.motion import MotionSolverSlice, MotionUnit
from motion_spec.classes.solvers import MotionDrivers, SolverWithInputAndOutput
from motion_spec.rdf_parser.constraint_handler import SOLVER_FAMILIES
from motion_spec.rdf_parser.runtime import annotate_runtime


@pytest.mark.parametrize(
    ("read_agent", "rejection"),
    [("arm1", "drives it with torque"), ("arm2", None)],
    ids=["commanded-runtime", "own-runtime"],
)
def test_a_read_only_slice_on_a_torque_commanded_runtime_is_rejected(read_agent, rejection) -> None:
    """Solver `a` torque-drives arm1's chain; `b` only reads, on READ_AGENT: one robot is one
    runtime, so only another robot's slice runs on its own."""
    chain = [
        SolverWithInputAndOutput(
            id=sid,
            motion_drivers=[
                MotionDrivers(
                    id=f"{sid}_drivers",
                    acceleration_constraint=["c"] if driven else [],
                    cartesian_force=[],
                    handler="handler",
                )
            ],
            output=[],
            chain=ChainBinding(
                root="base", end=end, tip="", tree="", namespace="", name="", joints=[]
            ),
            hardware=HardwareBinding(urdf="arm.urdf", model="arm", tool_body="", tcp_frame=""),
            runtime=RuntimeBinding(id="", owner=False, prefix="", owned_trees=[], config_key=""),
            # A dynamics family is what torque-streams a runtime; forward kinematics only reads it.
            algorithm=SOLVER_FAMILIES[
                SLV["RecursiveNewtonEulerAlgorithm"] if driven else KC_OP.ForwardPositionKinematics
            ],
            agent_iri=agent,
        )
        for sid, end, driven, agent in (("a", "wrist", True, "arm1"), ("b", "wrist", False, read_agent))
    ]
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
            while_schedule=[],
            until_schedule=[],
            serial_chain_solvers=[
                MotionSolverSlice(
                    id=sid,
                    solver_id=sid,
                    output=[],
                    motion_driver=solver.motion_drivers[0],
                    read_only=read_only,
                )
            ],
        )
        for (mid, sid, read_only), solver in zip(
            (("m1", "a", False), ("m2", "b", True)), chain, strict=True
        )
    ]
    with (
        pytest.raises(ConstraintViolation, match=rejection)
        if rejection
        else contextlib.nullcontext()
    ):
        annotate_runtime(chain, motions, "mj_kdl")
