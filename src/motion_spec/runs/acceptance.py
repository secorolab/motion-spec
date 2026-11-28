# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""What a run's memory links of the acceptance test's coordinator (bdd_exec_ros2) record.

The coordinator writes its record to the run's `acceptance/` folder: a dataset holding the
acceptance model and its scenario executions, and per execution a journal of the events it
heard, the samples it took and each evaluation of a criterion. That record is the coordinator's
own and the memory restates none of it: it states only which executions the run informed, and
uses the dataset and the journals as files.
"""

from __future__ import annotations

from pathlib import Path

from rdflib import Dataset, Graph, URIRef
from rdflib.namespace import PROV, RDF, TIME

ACCEPTANCE_DIR = "acceptance"
ACCEPTANCE_DATASET = f"{ACCEPTANCE_DIR}/execution.ld.json"


def link_acceptance(bundle: Graph, run: URIRef, run_dir: Path, roots: dict) -> set[URIRef]:
    """Link in BUNDLE, the memory of RUN, the scenario executions the coordinator ran against it.

    Every execution that ran is read. An execution is complete when its journal records the
    scenario's end event. Its termination record is not used for this: the run stops on the end
    event, so the coordinator usually writes its termination after the run's clock has stopped.

    Returns:
        the coordinator's files, as entities; none when the run has no acceptance record

    Raises:
        ValueError: the coordinator ran on the wall clock, so its stamps are not the run's; an
            execution does not name exactly one scenario variant; or an execution that ran has no
            record of its scenario's end event
    """
    from bdd_dsl.models.time_constraint import get_duration, process_time_constraint_model
    from bdd_dsl.models.urirefs import URI_BDD_PRED_OF_TMPL
    from bdd_dsl.prov import read_journal
    from rdf_utils.models.common import ModelBase
    from rdf_utils.models.prov import capture_file_prov
    from rdf_utils.models.vocab import URI_TIME_PRED_BEFORE_EVT

    dataset_path = run_dir / ACCEPTANCE_DATASET
    if not dataset_path.is_file():
        return set()
    recorded = Dataset(default_union=True)
    recorded.parse(dataset_path, format="json-ld")
    used = {capture_file_prov(bundle, dataset_path, roots=roots)}

    for journal in sorted((run_dir / ACCEPTANCE_DIR).glob("*/evidence.jsonl")):
        records = list(read_journal(journal))
        # failed setups never started
        termination = records[-1].get("data", {}).get("termination") if records else None
        if not records or termination in ("setup_failed", "bag_start_failed"):
            continue
        execution = records[0]["execution_id"]
        if not any(
            (trs, RDF.type, TIME.TRS) in recorded for trs in recorded.objects(execution, PROV.used)
        ):
            raise ValueError(
                f"{journal}: the coordinator ran on the wall clock; its stamps are not the run's"
            )
        # the execution's metadata is derived from its scenario variant, which names the template
        variants = {
            source
            for entity in recorded.objects(execution, PROV.used)
            for source in recorded.objects(entity, PROV.wasDerivedFrom)
            if recorded.value(source, URI_BDD_PRED_OF_TMPL) is not None
        }
        if len(variants) != 1:
            raise ValueError(
                f"{journal}: execution '{execution}' names {len(variants)} scenario variants "
                "-- it runs one"
            )
        template = ModelBase(
            node_id=recorded.value(variants.pop(), URI_BDD_PRED_OF_TMPL), graph=recorded
        )
        process_time_constraint_model(constraint=template, graph=recorded)
        end_event = get_duration(template)[URI_TIME_PRED_BEFORE_EVT]
        if not any(
            record["model_uri"] == end_event and "data" not in record for record in records
        ):
            raise ValueError(
                f"{journal}: no record of the scenario's end event '{end_event}' -- the "
                "execution never completed"
            )
        used.add(capture_file_prov(bundle, journal, roots=roots))
        bundle.add((run, PROV.wasInformedBy, execution))
    return used
