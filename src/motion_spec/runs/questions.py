# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""The questions the memory answers (RQ2), as SPARQL over one graph: the specifications, what
generation derived from them, every run's record and memory, and the acceptance test's record.

The acceptance test's record is its own and the memory restates none of it, so the questions
join the two where they meet: the logged quantities a criterion's observations read (its
observation's channel and target against the model's publishers), the events that fired and the
criteria they delimit, the parameters a judged run drew, and, across executions, the same
identifiers making per-element questions lookups.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from rdflib import Dataset

PREFIXES = """
PREFIX dcterms: <http://purl.org/dc/terms/>
PREFIX prov: <http://www.w3.org/ns/prov#>
PREFIX time: <http://www.w3.org/2006/time#>
PREFIX coord: <https://comp-rob2b.github.io/metamodels/geometry/coordinates#>
PREFIX bdd: <https://secorolab.github.io/metamodels/acceptance-criteria/bdd#>
PREFIX obs: <https://secorolab.github.io/metamodels/observation#>
PREFIX tc: <https://secorolab.github.io/metamodels/time-constraint#>
PREFIX ros: <https://index.ros.org/p/>
PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
PREFIX sosa: <http://www.w3.org/ns/sosa/>
"""
# a node's interval, and an occurrence's instant, as seconds on its run's clock
BEGIN = "time:hasBeginning/time:inTimePosition/time:numericPosition"
END = "time:hasEnd/time:inTimePosition/time:numericPosition"


@dataclass(frozen=True)
class Question:
    """One question: a short id, its class, what it asks, and the query that answers it."""

    id: str
    kind: str
    text: str
    sparql: str


QUESTIONS = [
    Question(
        "TD1",
        "traceback top-down",
        "Which of a run's logged quantities does each criterion read as evidence?",
        """SELECT DISTINCT ?criterion ?quantity WHERE {
  ?policy bdd:of-clause ?criterion ; obs:has-observation ?observation .
  ?observation obs:has-provider/ros:channel-name ?channel ; obs:observes-target ?variable .
  ?assignment bdd:ref-variable ?variable ; rdf:value ?entity .
  ?topic ros:channel-name ?channel ; rdfs:member ?row .
  ?row sosa:hasFeatureOfInterest ?entity ; rdf:value ?quantity .
}""",
    ),
    Question(
        "TD6",
        "traceback top-down",
        "Which scenario parameters were drawn for a run the acceptance test executed?",
        """SELECT DISTINCT ?run ?parameter ?x ?y ?z WHERE {
  ?run prov:wasInformedBy ?execution .
  GRAPH ?record {
    ?parameter coord:x ?x ; coord:y ?y ; coord:z ?z .
    FILTER EXISTS { ?run ?anything ?other }
  }
}""",
    ),
    Question(
        "BU3",
        "traceback bottom-up",
        "For each event that fired, which criteria does it delimit?",
        """SELECT DISTINCT ?event ?criterion WHERE {
  ?firing prov:specializationOf ?event .
  ?policy bdd:of-clause ?criterion ; tc:after-event|tc:before-event ?event .
}""",
    ),
    Question(
        "PE1",
        "across executions",
        "Over all executions, how often was each constraint lost after it was reached?",
        """SELECT ?constraint (COUNT(DISTINCT ?goal) AS ?losses) WHERE {
  ?goal prov:specializationOf ?constraint ; prov:wasAttributedTo ?controller ; prov:value false .
} GROUP BY ?constraint""",
    ),
    Question(
        "PE2",
        "across executions",
        "Which gains did several executions run with, at which value?",
        """SELECT ?gain ?value (COUNT(DISTINCT ?run) AS ?runs) WHERE {
  ?run prov:used ?used . ?used prov:specializationOf ?gain ; prov:value ?value .
} GROUP BY ?gain ?value HAVING (COUNT(DISTINCT ?run) > 1)""",
    ),
]


def load_memory(run_dirs: list[Path]) -> Dataset:
    """The graph the questions are asked of: for every run, its generation's model, derivation
    and provenance, its record, its memory, and the acceptance test's record of it."""
    from rdf_utils.resolver import install_resolver

    from motion_spec.runs.acceptance import ACCEPTANCE_DATASET
    from motion_spec.runs.memory import MEMORY_DOCUMENT
    from motion_spec.runs.provenance import (
        DERIVED_DOCUMENT,
        GENERATION_DOCUMENT,
        kept_dsl_document,
        rec_run,
        run_generation,
    )

    install_resolver()
    dataset = Dataset(default_union=True)
    generations = set()
    for run_dir in map(Path, run_dirs):
        generation = run_generation(run_dir)
        if generation is None:
            raise ValueError(f"{run_dir}: its record names no generation")
        generated = generation / "generated"
        if generated not in generations:
            generations.add(generated)
            for document in (
                kept_dsl_document(generated),
                generated / DERIVED_DOCUMENT,
                generated / GENERATION_DOCUMENT,
            ):
                if document is not None and document.is_file():
                    dataset.parse(document, format="json-ld")
        recorded_run = rec_run(run_dir)
        for document in (
            recorded_run.store.path(recorded_run.id),
            run_dir / MEMORY_DOCUMENT,
            run_dir / ACCEPTANCE_DATASET,
        ):
            if document.is_file():
                dataset.parse(document, format="json-ld")
    return dataset


def answer(dataset: Dataset, question: Question) -> set[tuple]:
    """The rows QUESTION's query returns over DATASET, as a set: an answer, order aside."""
    return {tuple(row) for row in dataset.query(PREFIXES + question.sparql)}
