# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)

import pytest
from motion_spec_dsl.vocab import CSTR, CSTR_HDL, KC_STAT
from rdflib import Dataset, Graph, Namespace, URIRef
from scene_dsl.langs import scenex_metamodel
from scene_dsl.rdf.scenex import create_scenex_model_graph
from support import EXAMPLES

from motion_spec.rdf_parser.model import Model, local_name
from motion_spec.rdf_parser.operations import ErrorEvaluator, continuous_joints
from motion_spec.rdf_parser.scene import scene_kinematics

EX = Namespace("https://example.org/")

JOINT_EQUALITY = f"""
@prefix ex: <{EX}> .
@prefix cstr: <{CSTR}> .
ex:eval <{CSTR_HDL["constraint"]}> ex:cstr .
ex:cstr a cstr:EqualityConstraint ; cstr:quantity ex:q ; cstr:reference-value ex:ref .
"""


@pytest.fixture(scope="module")
def scene() -> Graph:
    """Example 01's scene, whose arm has joints with and without a position limit."""
    path = EXAMPLES["pick_and_place"] / "pick_and_place.scenex"
    return create_scenex_model_graph(scenex_metamodel().model_from_file(path))


@pytest.mark.parametrize(
    ("joint_name", "wraps"),
    [("joint_1", True), ("joint_2", None)],
    ids=["continuous", "position-limited"],
)
def test_only_a_continuous_joint_equality_error_wraps(scene, joint_name: str, wraps) -> None:
    graph = Dataset(default_union=True)
    document = graph.graph(URIRef("urn:test:scene"))
    document += scene
    model = Model(graph=graph)
    joint = next(
        joint
        for tree in scene_kinematics(model).trees
        for joint in tree.joints
        if local_name(joint) == joint_name
    )
    graph.default_graph.parse(data=JOINT_EQUALITY, format="turtle")
    graph.default_graph.add((EX.q, KC_STAT["of-joint"], joint))

    assert (joint in continuous_joints(model)) is (wraps is True)
    function, _access = ErrorEvaluator().function_step(model, EX.eval)
    assert function.get("angular_wrap") is wraps
