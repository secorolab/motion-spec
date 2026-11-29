# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The scene is anchored on the frame its kgraph declares, never inferred from the graph."""

from __future__ import annotations

import pytest
import rdflib
from rdf_utils.constraints import ConstraintViolation

from motion_spec.rdf_parser.model import Model
from motion_spec.rdf_parser.scene import scene_kinematics


def test_a_scene_declaring_no_anchor_is_an_error() -> None:
    """Nothing to stand on is not a choice to make silently: any root would put the floor
    somewhere."""
    with pytest.raises(ConstraintViolation, match="exactly one anchor"):
        scene_kinematics(Model(graph=rdflib.Dataset()))
