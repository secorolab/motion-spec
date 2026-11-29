# SPDX-License-Identifier: MPL-2.0
"""SPARQL over a run's model dataset.

The generation's document: the motion model, scene and FSM graphs and every tool's bundle, each
a named graph.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

from motion_spec_dsl.vocab import EXEC
from rdf_utils import MediaType
from rdflib.namespace import DCTERMS, PROV, RDF, SDO

from motion_spec.runs.provenance import GENERATION_DOCUMENT, read_generation_dataset

# a graph is named for the source it was made from; the model graph also derives from the scene
# and FSM files it imports, so the model's type is looked for first
MODEL_GRAPHS = {MediaType.ROBMOT: "motion model", MediaType.SCENEX: "scene", MediaType.FSM: "FSM"}


@lru_cache(maxsize=64)
def deployed_devices(generation_dir: Path | str) -> tuple[str, ...]:
    """The device models the execution context realizes, as the model names them."""
    dataset = read_generation_dataset(Path(generation_dir) / "generated" / GENERATION_DOCUMENT)
    return tuple(
        {
            str(dataset.value(device, SDO.model))
            for device in dataset.subjects(EXEC["realizes"], None)
            if dataset.value(device, SDO.model)
        }
    )


class GraphService:
    """One run's queryable model dataset, and a readable name for each of its graphs."""

    def __init__(self, generation_dir: Path):
        self.dataset = read_generation_dataset(generation_dir / "generated" / GENERATION_DOCUMENT)
        self.labels = {}
        for graph in self.dataset.graphs():
            graph_id = graph.identifier
            if (graph_id, RDF.type, PROV.Bundle) in graph:
                tool = graph.value(graph.value(graph_id, PROV.wasAttributedTo), SDO.name)
                self.labels[str(graph_id)] = f"{tool or 'tool'} provenance"
                continue
            formats = {
                media
                for source in self.dataset.objects(graph_id, PROV.wasDerivedFrom)
                for media in self.dataset.objects(source, DCTERMS.format)
            }
            label = next(
                (name for media, name in MODEL_GRAPHS.items() if media.iri in formats), None
            )
            if label is not None:
                self.labels[str(graph_id)] = label

    def query(self, sparql: str) -> tuple[str, list[str], list[tuple]]:
        """(result type, column names, rows) for a SPARQL query over the current dataset.

        SELECT and ASK answer with their variables' bindings. CONSTRUCT and DESCRIBE answer with
        the graph they build, one (subject, predicate, object) row per triple.
        """
        result = self.dataset.query(sparql)
        if result.graph is not None:
            return result.type, ["subject", "predicate", "object"], list(result.graph)
        if result.type == "ASK":
            return result.type, ["answer"], [(result.askAnswer,)]
        variables = result.vars or []
        return (
            result.type,
            [str(var) for var in variables],
            [tuple(binding.get(var) for var in variables) for binding in result.bindings],
        )
