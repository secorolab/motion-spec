# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What a run's memory links of the acceptance test's coordinator (bdd_exec_ros2) record.

The coordinator writes its record to the run's `acceptance/` folder: a dataset holding the
acceptance model and its scenario executions, and per execution a journal at
`<execution uuid>/evidence.jsonl`. That record is the coordinator's own and may still be written
while the memory is built, so the memory restates none of it and hashes none of it: it states
only which executions the run informed.
"""

from __future__ import annotations

from pathlib import Path

from rdflib import Graph, URIRef
from rdflib.namespace import PROV, RDF

ACCEPTANCE_DIR = "acceptance"
ACCEPTANCE_DATASET = f"{ACCEPTANCE_DIR}/execution.ld.json"


def link_acceptance(bundle: Graph, run: URIRef, run_dir: Path) -> None:
    """State in BUNDLE, the memory of RUN, each scenario execution the coordinator ran against it.

    An execution whose setup failed never started, so the run informed nothing of it.
    """
    from bdd_dsl.prov import read_journal

    for journal in (run_dir / ACCEPTANCE_DIR).glob("*/evidence.jsonl"):
        records = list(read_journal(journal))
        if not records or records[-1].get("data", {}).get("termination") in (
            "setup_failed",
            "bag_start_failed",
        ):
            continue
        execution = records[0]["execution_id"]
        bundle.add((execution, RDF.type, PROV.Activity))
        bundle.add((run, PROV.wasInformedBy, execution))
