# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)

"""The on-disk generated tree a run is recorded and verified against."""

from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path

import pytest
from rdf_utils import DatasetFormat
from rdf_utils.models.prov import (
    add_directory_location,
    add_entity,
    capture_file_prov,
    create_bundle,
    get_py_pkg_info,
    load_transformation_prov,
)
from rdflib import Dataset, URIRef
from support import FRAME, HEADER_INPUTS, MODEL_GRAPH, PROVENANCE

from motion_spec.generation.artifacts import field_names_and_format, telemetry_artifacts
from motion_spec.runs.provenance import (
    GENERATION_DOCUMENT,
    add_package,
    record_build,
    record_code_generation,
)
from motion_spec.telemetry import frame_log_pb


@pytest.fixture
def source_tree(tmp_path: Path) -> Path:
    """A generated/ tree as generation lays it out, plus the log a run of it would write.

    TMP_PATH is the generation: a run of it goes in TMP_PATH/runs/<run-id>.
    """
    artifacts, _header, header_record = telemetry_artifacts(**HEADER_INPUTS)
    path = tmp_path / "generated"
    header = path / "contract" / frame_log_pb.HEADER_FILE
    header.parent.mkdir(parents=True)
    with header.open("wb") as fh:
        frame_log_pb.write_delimited(fh, header_record)
    (path / "model").mkdir()
    (path / "model" / "ir.json").write_text(
        json.dumps({"configuration": {"platform": {"simulated": True}}})
    )
    # A run runs what the generation's build generated.
    (tmp_path / "main").write_text("binary\n")
    (path / "code" / "headers").mkdir(parents=True)
    (path / "code" / "headers" / "runtime.hpp").write_text("// generated runtime\n")
    (path / "code" / "main.cpp").write_text("// generated main\n")
    # The generation's one document: the DSL's model graph and bundle, and motion-spec's bundle --
    # the IR derived from that graph, the header and controller sources from the IR and the
    # build's executable from them, which the runner and the verifier read back.
    model_document = {**PROVENANCE, "@graph": [*PROVENANCE["@graph"], MODEL_GRAPH]}
    dataset = Dataset().parse(data=json.dumps(model_document), format="json-ld")
    bundle = dataset.graph(create_bundle(dataset, get_py_pkg_info("motion_spec").purl))
    roots = {tmp_path.resolve(): add_directory_location(bundle, tmp_path)}
    now = datetime.now(UTC)
    motion_spec = add_package(bundle, "motion_spec")
    model_graph = add_entity(bundle, URIRef(MODEL_GRAPH["@id"]))
    ir = capture_file_prov(bundle, path / "model" / "ir.json", roots=roots)
    load_transformation_prov(bundle, [model_graph], [ir], motion_spec, started=now, ended=now)
    sources = [path / "code" / name for name in ("headers/runtime.hpp", "main.cpp")]
    record_code_generation(bundle, tmp_path, [ir], header, sources, started=now, ended=now)
    (path / GENERATION_DOCUMENT).parent.mkdir(parents=True)
    (path / GENERATION_DOCUMENT).write_text(dataset.serialize(format=DatasetFormat.JSON_LD))
    record_build(path, path / "code", tmp_path / "main", started=now, ended=now)
    pools = artifacts["frame_layout"]["pools"]
    flat = {name: 0 for name in field_names_and_format(pools)[1]} | FRAME
    # The writer closes its log with its own account of the frames it was handed.
    health = frame_log_pb.record_class_of(frame_log_pb.descriptor_set())()
    health.health.attempted_frames = health.health.accepted_frames = 1
    health.health.written_frames = 1
    health.health.complete = True
    with (path / "frame_log.pb").open("wb") as log:
        frame_log_pb.write_delimited(log, header_record)
        frame_log_pb.write_delimited(log, frame_log_pb.frame_record(flat, {"pools": pools}))
        frame_log_pb.write_delimited(log, health.SerializeToString())
    return path
