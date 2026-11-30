# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""A free body the platform has no provider for fails at generation, not at the first tick."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rdf_utils.constraints import ConstraintViolation
from rdflib import Dataset, URIRef
from scene_dsl.kdl_tree import build_kdl_trees
from scene_dsl.langs import scenex_metamodel
from scene_dsl.rdf.scenex import create_scenex_model_graph
from scene_dsl.rdf_parser.kinematics import kinematic_trees
from support import EXAMPLES

from motion_spec.classes.scene import Scene, SceneObject
from motion_spec.rdf_parser import quantities
from motion_spec.rdf_parser.runtime import world_ports


@pytest.fixture(scope="module")
def scene() -> tuple[SimpleNamespace, list[dict]]:
    """The example's scene as the one document of a model, and its trees. The scene declares no
    agents, so no agent model maps a tree onto an MJCF body."""
    path = EXAMPLES["pick_and_place"] / "pick_and_place.scenex"
    model = SimpleNamespace(graph=Dataset(default_union=True), cache={})
    document = model.graph.graph(URIRef(path.as_uri()))
    document += create_scenex_model_graph(scenex_metamodel().model_from_file(path))
    return model, build_kdl_trees(
        document, kinematic_trees(document), [quantities.scene_instance(model)]
    )


def test_a_free_body_nothing_places_fails_while_generating(scene) -> None:
    model, trees = scene
    with pytest.raises(ConstraintViolation, match="free body the scene does not place"):
        world_ports(model, trees, Scene(timestep_s=0.002, gravity=[0.0, 0.0, -9.81]), [], [], [], "mj_kdl")


def test_a_free_body_only_the_scene_places_has_no_provider_on_hardware(scene) -> None:
    model, trees = scene
    cube = next(
        tree["root_iri"]
        for tree in trees
        if not any(segment["joint"] for segment in tree["segments"])
    )
    spec = Scene(timestep_s=0.002, gravity=[0.0, 0.0, -9.81])
    spec.objects.append(SceneObject(id="cube", body_iri=cube, asset_iri="", fixed=False))
    with pytest.raises(ConstraintViolation, match="only the simulator places a free body"):
        world_ports(model, trees, spec, [], [], [], "robif2b")
