# SPDX-License-Identifier: MPL-2.0
"""Shared test data: the shipped examples, the inputs of a minimal and of a dashboard frame-log
header, a stub PROV document, and the generation loader."""

from __future__ import annotations

import importlib.util
from importlib.resources import files
from pathlib import Path

import pytest
from motion_spec_dsl.vocab import EXEC
from rdf_utils.models.prov import get_py_pkg_info
from rdf_utils.namespace import URL_MM_PROV_EXT_JSON, URL_MM_PROV_JSON
from rdflib.namespace import SDO, SSN

# A model that publishes or subscribes to a ROS topic resolves its messages through rosidl.
REQUIRES_ROS = pytest.mark.skipif(
    importlib.util.find_spec("rosidl_runtime_py") is None,
    reason="no rosidl_runtime_py; source the ROS distribution",
)

# Where the installed DSL ships its example models, as `motion-spec examples` reads them.
DSL_MODELS = Path(str(files("motion_spec_dsl") / "models"))

# Each shipped example's directory by its name, whatever its order number.
EXAMPLES = {path.name[3:]: path for path in DSL_MODELS.glob("[0-9][0-9]_*")}


# The FSM of a one-state coordination, as coord-dsl frames it.
FSM_IR = {
    "namespace_uri": "https://example.test/",
    "states": ["S_START"],
    "events": [],
    "end_state": "S_START",
    "state_uris": {"S_START": "https://example.test/S_START"},
    "event_uris": {},
    "reactions_table": [],
    "transitions_table": [],
}

# A minimal generation's telemetry: one quantity logged every tick, as `telemetry_artifacts`
# takes it; the frame-log header is built from these.
HEADER_INPUTS = {
    "telemetry": {
        "quantity_samples": [
            {
                "id": "q0",
                "uri": None,
                "sample_descriptor": {"kind": "data", "id": "q0"},
                "cadence": "tick",
            }
        ],
        "spatial_samples": {"poses": [], "twists": [], "wrenches": []},
        "constants": [],
    },
    "functions": {},
    "motions": [],
    "data_access": {},
    "algorithm_data": [],
    "serial_chains": [],
    "platform": {"name": "MuJoCo", "simulated": True},
    "control_period_ns": 1_000_000,
    "iri_of": {}.get,
    "fsm_ir": FSM_IR,
}

# The one logged frame of a run of HEADER_INPUTS.
FRAME = {
    "t": 1.25,
    "step": 7,
    "fsm_state": 0,
    "active_motion": -1,
    "last_event": -1,
    "state_since_t": 1.0,
    "event_t": 0.0,
    "wall_ns": 100,
    "period_ns": 1_000_000,
    "compute_ns": 25_000,
    "q0": 42.0,
}

# A generation's telemetry with a quantity and a pose slot, for the dashboard.
DASHBOARD_HEADER_INPUTS = {
    **HEADER_INPUTS,
    "telemetry": {
        "quantity_samples": [
            {
                "id": "dist",
                "uri": "https://example.test/dist",
                "sample_descriptor": {"kind": "data", "id": "dist"},
                "cadence": "tick",
            }
        ],
        "spatial_samples": {
            "poses": [
                {"id": "tcp_pose", "uri": "https://example.test/tcp_pose", "cadence": "tick"}
            ],
            "twists": [],
            "wrenches": [],
        },
        "constants": [],
    },
}

# The DSL's model document in miniature, beside its bundle: a model deployed on MuJoCo.
MODEL_GRAPH = {
    "@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e10",
    "@graph": [
        {
            "@id": "https://example.test/exec",
            "@type": str(EXEC.Simulation),
            str(SSN.deployedOnPlatform): {"@id": "https://example.test/mujoco"},
        },
        {"@id": "https://example.test/mujoco", str(SDO.name): "MuJoCo"},
    ],
}

# The DSL's bundle in miniature: one named graph holding one transformation.
DSL_AGENT = get_py_pkg_info("motion_spec_dsl").purl
PROVENANCE = {
    "@context": [
        "https://secorolab.github.io/metamodels/acceptance-criteria/bdd/agent.json",
        URL_MM_PROV_JSON,
        URL_MM_PROV_EXT_JSON,
    ],
    "@graph": [
        {
            "@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e01",
            "@graph": [
                {
                    "@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e01",
                    "@type": "http://www.w3.org/ns/prov#Bundle",
                    "http://www.w3.org/ns/prov#wasAttributedTo": {
                        "@id": str(DSL_AGENT)
                    },
                },
                {"@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e02", "@type": "Entity"},
                {
                    "@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e03",
                    "@type": "Entity",
                    "wasGeneratedBy": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e04",
                },
                {
                    "@id": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e04",
                    "@type": ["Activity", "Transformation"],
                    "used": "urn:uuid:5b0f6a1e-6f36-4c43-9c1e-0d7f1f2a9e02",
                    "wasAssociatedWith": str(DSL_AGENT),
                },
                {
                    "@id": str(DSL_AGENT),
                    "@type": ["Agent", "SoftwareAgent"],
                    "name": "motion_spec_dsl",
                },
                {
                    "@id": "https://secorolab.github.io/models/agents/arm1",
                    "@type": ["Agent", "ModelledAgent"],
                    "name": "arm1",
                },
            ],
        }
    ],
}
