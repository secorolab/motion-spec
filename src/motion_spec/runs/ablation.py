# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""RQ1: remove one part of the memory at a time and report which questions it still answers.

The parts are what the memory adds to a log of the same execution:

- semantic identity: what each occurrence and value is an occurrence of. Without it,
  each run names the things it saw with identifiers of its own -- a log with configuration
  files, without the identifiers of the models;
- events: the event firings, and the state entries they started;
- values in effect: gains, constants, deployment poses and drawn scenario parameters;
- per-phase features: the stays in a state and motion that occurrences belong to.

A question is still answered when its query returns, non-empty, exactly what it returns over
the whole memory; anything else -- nothing, or a different answer -- is a question lost.
"""

from __future__ import annotations

from hashlib import sha1

from rdf_utils.models.vocab import URI_EL_PRED_HAS_EVT, URI_PROV_EXT_TYPE_EXECUTION
from rdflib import Dataset, URIRef
from rdflib.namespace import DCTERMS, PROV, RDF

from motion_spec.runs.questions import QUESTIONS, answer

IDENTITY_LINKS = {PROV.specializationOf, PROV.hadPlan, PROV.wasAttributedTo}
COORDINATES = {
    URIRef(f"https://comp-rob2b.github.io/metamodels/geometry/coordinates#{axis}") for axis in "xyz"
}
QUDT_VALUE = URIRef("http://qudt.org/schema/qudt/value")


def memory_parts(dataset: Dataset) -> dict:
    """Each memory node, with the part of the memory it is and the run it is part of: a phase is
    an activity, a value in effect is what the run used, a firing is an occurrence of an
    event-loop event, and every other node is another occurrence."""
    parts = {}
    for node, run in dataset.subject_objects(DCTERMS.isPartOf):
        if (node, RDF.type, PROV.Activity) in dataset:
            part = "phase"
        elif (run, PROV.used, node) in dataset:
            part = "value"
        elif any(
            (None, URI_EL_PRED_HAS_EVT, authored) in dataset
            for authored in dataset.objects(node, PROV.specializationOf)
        ):
            part = "firing"
        else:
            part = "occurrence"
        parts[node] = (part, run)
    return parts


def without_identity(parts: dict):
    """A transform replacing an occurrence's link to an authored element by one local to its run."""

    def local(quad) -> tuple | None:
        subject, predicate, obj, graph = quad
        if predicate in IDENTITY_LINKS and subject in parts:
            _part, run = parts[subject]
            obj = URIRef(f"{run}#local-{sha1(str(obj).encode()).hexdigest()[:12]}")
        return subject, predicate, obj, graph

    return local


def without(parts: dict, removed: set[str]):
    """A filter dropping every quad that names a memory node of one of the REMOVED parts."""

    def keep(quad) -> tuple | None:
        subject, _predicate, obj, _graph = quad
        if parts.get(subject, ("",))[0] in removed or parts.get(obj, ("",))[0] in removed:
            return None
        return quad

    return keep


def without_values(parts: dict, runs: set[str]):
    """A filter dropping values in effect and, in a run's own record, the parameters it drew."""
    drop_values = without(parts, {"value"})

    def keep(quad) -> tuple | None:
        _subject, predicate, _obj, graph = quad
        if (predicate in COORDINATES or predicate == QUDT_VALUE) and graph in runs:
            return None
        return drop_values(quad)

    return keep


def ablated(dataset: Dataset, transform) -> Dataset:
    """A copy of DATASET with TRANSFORM applied to every quad; None drops the quad."""
    copy = Dataset(default_union=True)
    for quad in dataset.quads((None, None, None, None)):
        changed = transform(quad)
        if changed is not None:
            copy.add(changed)
    return copy


def ablation_table(dataset: Dataset) -> dict[str, dict[str, str]]:
    """Per question, per removed part: `answered`, `wrong` (a different answer) or `lost` (none)."""
    # a run's record bundles are the graphs that mention the run itself
    records = {
        context.identifier
        for run in dataset.subjects(RDF.type, URI_PROV_EXT_TYPE_EXECUTION)
        for context in dataset.contexts((run, None, None))
    }
    parts = memory_parts(dataset)
    variants = {
        "semantic identity": without_identity(parts),
        "events": without(parts, {"firing"}),
        "values in effect": without_values(parts, records),
        "per-phase features": without(parts, {"phase"}),
    }
    full = {question.id: answer(dataset, question) for question in QUESTIONS}
    table = {question.id: {} for question in QUESTIONS}
    for part, transform in variants.items():
        reduced = ablated(dataset, transform)
        for question in QUESTIONS:
            rows = answer(reduced, question)
            table[question.id][part] = (
                "answered" if rows and rows == full[question.id] else "wrong" if rows else "lost"
            )
    return table
