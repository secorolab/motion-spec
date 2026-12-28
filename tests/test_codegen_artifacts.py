# SPDX-License-Identifier: MPL-2.0

from __future__ import annotations

import pytest
from rdf_utils.constraints import ConstraintViolation
from rdflib import Dataset, URIRef
from rdflib.namespace import PROV, RDF

from motion_spec.classes.geometry import Axis, Subspace, View
from motion_spec.classes.motion import ComponentRef, PoseComponents
from motion_spec.classes.qudt import Quantity, QuantityKind, Unit
from motion_spec.rdf_parser.model import Model
from motion_spec.rdf_parser.views import views_for_access

COMPONENT = Quantity("home_pose_position_z", QuantityKind("Length"), Unit("M"), None)

# One pose's z read off itself, and the same quantity bound into another pose's z.
COMPONENT_VIEWS = {
    view_id: View(
        view_id,
        Quantity(pose_id, QuantityKind("Length"), Unit("M"), None),
        COMPONENT,
        Subspace.Linear,
        Axis.Z,
    )
    for view_id, pose_id in (("read", "home_pose"), ("bind", "target_pose"))
}


def test_component_bound_into_a_pose_is_not_a_reading_of_it() -> None:
    """The binding must not compete with the source pose's own view (both are axis z of a
    pose, so the ambiguity rule would otherwise drop the reading and leave a zero)."""
    components = {
        "target_pose": PoseComponents(
            "quaternion", position_z=ComponentRef(ref="home_pose_position_z")
        )
    }

    index = views_for_access(COMPONENT_VIEWS, [], [], {}, components)

    assert index["home_pose_position_z"].superobject.id == "home_pose"


def test_a_quantity_no_view_agrees_on_is_rejected() -> None:
    """Two readings that disagree and no direct write: nothing can compute it, and rendering
    it as its own shared field would compile to a zero."""
    with pytest.raises(ConstraintViolation, match="home_pose_position_z"):
        views_for_access(COMPONENT_VIEWS, [], [], {}, {})


def test_a_derived_id_has_one_iri_and_never_shadows_an_authored_one() -> None:
    authored = "https://example.org/m/authored/ctrl-x"
    graph = Dataset(default_union=True)
    graph.add((URIRef(authored), RDF.type, PROV.Entity))
    model = Model(
        graph=graph,
        namespaces=("https://example.org/m/authored/",),
        derived=graph.graph(URIRef("https://example.org/m/derived")),
    )

    assert (
        model.register_derived(
            "ctrl_x", "https://example.org/m/other", "ctrl-x", PROV.wasDerivedFrom
        )
        == authored
    )
    assert len(model.derived) == 0
    model.register_derived("err_x", "https://example.org/m/a", "err", PROV.wasDerivedFrom)
    with pytest.raises(ConstraintViolation, match="minted for two derived entities"):
        model.register_derived("err_x", "https://example.org/m/b", "err", PROV.wasDerivedFrom)
