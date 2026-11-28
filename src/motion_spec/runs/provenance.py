# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# SPDX-FileContributor: Vamsi Kalagaturu <vamsikalagaturu@gmail.com>
"""Provenance for generated artifacts and recorded executions."""

from __future__ import annotations

import re
import subprocess
from collections.abc import Iterator
from contextlib import contextmanager
from datetime import UTC, datetime
from functools import lru_cache
from pathlib import Path
from uuid import uuid4

from packageurl import PackageURL
from rdf_utils import DatasetFormat, MediaType
from rdf_utils.models.prov import (
    PackageInfo,
    add_agent,
    add_directory_location,
    add_entity,
    add_file_entity,
    capture_file_prov,
    create_bundle,
    get_file_path,
    get_py_pkg_info,
    load_pkg_prov,
    load_sampling_prov,
    load_transformation_prov,
)
from rdf_utils.models.vocab import URI_AGN_TYPE_MOD_AGN, URI_PROV_EXT_TYPE_EXECUTION
from rdf_utils.namespace import NS_MM_QUDT
from rdflib import Dataset, Graph, Literal, URIRef
from rdflib.namespace import PROV, RDF, SDO, TIME
from rdflib.term import Node

PROVENANCE_DIR = "provenance"
GENERATION_DOCUMENT = f"{PROVENANCE_DIR}/generation.ld.json"
DERIVED_DOCUMENT = f"{PROVENANCE_DIR}/derived.ld.json"
FRAME_LOG_PACKED = "frame_log.pb.zst"


def rec_run(run_dir: Path):
    """rec's handle on the run in RUN_DIR, its record kept in the run's `provenance/`: a run is
    named by its directory, the one rule every reader of it follows."""
    from rec.run import Run
    from rec.stores.file_store import FileStore

    return Run(FileStore(Path(run_dir) / PROVENANCE_DIR), Path(run_dir).name)


def generation_file(graph: Graph, node: Node, generation: Path) -> Path | None:
    """The file NODE is at, found in GENERATION wherever it is now.

    A record states where a generation was when it was written. A generation is named by its
    directory, as a run is, so a recorded path through a directory of GENERATION's name is inside
    it and is followed from GENERATION; any other path, a workspace source, is where it says.
    """
    path = get_file_path(graph, node)
    generation = generation.resolve()
    if path is None or generation.name not in path.parts:
        return path
    return generation.joinpath(*path.parts[path.parts.index(generation.name) + 1 :])


@contextmanager
def run_bundle(run_dir: Path, bundle_id: URIRef) -> Iterator[Graph]:
    """motion-spec's bundle in the run's document, beside rec's: what rec does not record of the
    run, edited under rec's store lock so neither tool overwrites the other.

    BUNDLE_ID is the bundle the run's start created (`runner.start_rec_run`).
    """
    run = rec_run(run_dir)
    with run.store.edit(run.id) as dataset:
        yield dataset.graph(bundle_id)


def kept_dsl_document(generated: Path) -> Path | None:
    """The DSL's document of the generation: the model document attributed to the DSL."""
    graph = read_generation_dataset(generated / GENERATION_DOCUMENT)
    dsl = next(graph.subjects(SDO.name, Literal("motion_spec_dsl")), None)
    document = graph.value(predicate=PROV.wasAttributedTo, object=dsl) if dsl else None
    return generation_file(graph, document, generated.parent) if document is not None else None


def built_entity(graph: Graph) -> URIRef | None:
    """The controller executable's entity in a generation's GRAPH: what the latest build, a
    transformation cmake is associated with, generated. None when no build is recorded."""
    cmake = next(graph.subjects(SDO.name, Literal("cmake")), None)
    builds = list(graph.subjects(PROV.wasAssociatedWith, cmake)) if cmake else []
    if not builds:
        return None
    build = max(
        builds,
        key=lambda activity: graph.value(
            graph.value(activity, TIME.hasEnd), TIME.inXSDDateTimeStamp
        ).toPython(),
    )
    return graph.value(predicate=PROV.wasGeneratedBy, object=build)


def built_executable(generated: Path) -> Path | None:
    """The controller executable of the generation, where `built_entity` locates it."""
    graph = read_generation_dataset(generated / GENERATION_DOCUMENT)
    executable = built_entity(graph)
    return generation_file(graph, executable, generated.parent) if executable is not None else None


@lru_cache(maxsize=64)
def generation_model(generated: Path):
    """The model a generation was made from, as the RDF its tools wrote: the documents its
    provenance attributes, each graph a named graph, read as a `Model` for the `rdf_parser`
    readers. Kept per generation, which no step changes once written.

    Raises:
        ValueError: the generation's provenance records no model document.
    """
    from motion_spec.rdf_parser.model import Model

    graph = read_generation_dataset(generated / GENERATION_DOCUMENT)
    paths = (
        generation_file(graph, entity, generated.parent)
        for entity in set(graph.subjects(PROV.wasAttributedTo))
        if (entity, PROV.atLocation, None) in graph
    )
    documents = [path for path in paths if path is not None]
    if not documents:
        raise ValueError(f"{generated}: its provenance records no model document")
    dataset = Dataset(default_union=True)
    for path in documents:
        dataset.parse(path, format="json-ld")
    return Model(graph=dataset)


def kept_sources(provenance: Graph, generation: Path) -> dict[Path, Node]:
    """The sources GENERATION archived, each copy's file with the copy entity.

    Raises:
        ValueError: a kept copy has no location in PROVENANCE.
    """
    kept = {}
    for copy in provenance.subjects(PROV.alternateOf):
        # a cached download is an alternate too, but no step wrote it
        if (copy, PROV.wasGeneratedBy, None) not in provenance:
            continue
        path = generation_file(provenance, copy, generation)
        if path is None:
            raise ValueError(f"kept source '{copy}' has no location -- provenance is incomplete")
        kept[path] = copy
    return kept


def add_package(graph: Graph, key: str) -> URIRef:
    """One package as the agent an activity is associated with, named by its purl, the version
    and revision that ran stated on it in this graph. stst and cmake are not Python packages."""
    if key == "stst":
        from motion_spec.setup import STST_REPOSITORY, shipped_pin

        pin = shipped_pin(STST_REPOSITORY)
        info = PackageInfo(
            name="stst",
            purl=URIRef(PackageURL(type="generic", name="stst", version=pin.version).to_string()),
            version=pin.version,
            repository=pin.url.removesuffix(".git"),
        )
    elif key == "cmake":
        try:
            output = subprocess.check_output(
                ("cmake", "--version"), text=True, stderr=subprocess.DEVNULL
            )
        except (OSError, subprocess.CalledProcessError):
            output = None
        match = re.search(r"cmake version (\S+)", output or "")
        version = match.group(1) if match else None
        info = PackageInfo(
            name="cmake",
            purl=URIRef(PackageURL(type="generic", name="cmake", version=version).to_string()),
            version=version,
        )
    else:
        info = get_py_pkg_info(key)
    load_pkg_prov(graph, info)
    return info.purl


def add_delegation(graph: Graph, delegate: URIRef, responsible: URIRef, activity: URIRef) -> None:
    """DELEGATE acted on behalf of RESPONSIBLE in ACTIVITY: a qualified `prov:Delegation`."""
    # not blank: rdflib's JSON-LD compaction drops blank nodes behind `@id` terms
    delegation = URIRef(uuid4().urn)
    graph.add((delegate, PROV.qualifiedDelegation, delegation))
    graph.add((delegation, RDF.type, PROV.Delegation))
    graph.add((delegation, PROV.agent, responsible))
    graph.add((delegation, PROV.hadActivity, activity))


def run_process(graph: Graph, run: URIRef) -> URIRef | None:
    """The process RUN was delegated to: the delegate of a delegation in that very activity."""
    return next(
        (
            delegate
            for delegate, delegation in graph.subject_objects(PROV.qualifiedDelegation)
            if (delegation, PROV.hadActivity, run) in graph
        ),
        None,
    )


def parse_generation_dataset(document: Path) -> Dataset:
    """The generation document as a fresh dataset to edit; empty when it has not been written yet."""
    dataset = Dataset(default_union=True)
    if Path(document).is_file():
        dataset.parse(document, format="json-ld")
    return dataset


@lru_cache(maxsize=64)
def cached_generation_dataset(document: str, mtime_ns: int | None) -> Dataset:
    """`parse_generation_dataset`, once per version of the file: MTIME_NS keys the version."""
    return parse_generation_dataset(Path(document))


def read_generation_dataset(document: Path) -> Dataset:
    """The generation document as a dataset to read, never to edit: parsed once per version of
    the file and shared by every reader; empty when it has not been written yet."""
    path = Path(document).resolve()
    return cached_generation_dataset(str(path), path.stat().st_mtime_ns if path.is_file() else None)


def record_ir_generation(
    bundle: Graph,
    generation: Path,
    inputs: dict[URIRef, URIRef],
    activity: URIRef,
    ir: dict,
    ir_path: Path,
    derived_path: Path,
    *,
    started: datetime,
    ended: datetime,
) -> URIRef:
    """The IR's transformation from the files INPUTS maps to the agents that wrote them.

    Returns:
        URI of the IR
    """
    # relative to the generation directory, so the record moves with it
    roots = {generation.resolve(): add_directory_location(bundle, generation)}
    targets = [capture_file_prov(bundle, path, roots=roots) for path in (ir_path, derived_path)]
    load_transformation_prov(
        bundle,
        set(inputs),
        targets,
        add_package(bundle, "motion_spec"),
        activity_id=activity,
        started=started,
        ended=ended,
    )
    for source, agent in inputs.items():
        bundle.add((source, PROV.wasAttributedTo, agent))

    for robot in (ir["composition"]["scene"] or {}).get("robots") or ():
        add_agent(bundle, URIRef(robot["agent"]), (URI_AGN_TYPE_MOD_AGN,), robot["id"])
    return targets[0]


def record_code_generation(
    bundle: Graph,
    generation: Path,
    inputs: list[URIRef],
    written: list[Path],
    *,
    started: datetime,
    ended: datetime,
) -> None:
    """The transformation that turned INPUTS, the IR and the FSM graph, into the controller
    sources and the contract."""
    roots = {generation.resolve(): add_directory_location(bundle, generation)}
    targets = [capture_file_prov(bundle, path, roots=roots) for path in written]
    activity = load_transformation_prov(
        bundle, inputs, targets, add_package(bundle, "motion_spec"), started=started, ended=ended
    )
    bundle.add((activity, PROV.wasAssociatedWith, add_package(bundle, "stst")))


def record_build(
    generated: Path, controller: Path, executable: Path, *, started: datetime, ended: datetime
) -> None:
    """The transformation that compiled the generated sources into the controller executable,
    in a bundle of its own in the generation's document."""
    document = generated / GENERATION_DOCUMENT
    dataset = parse_generation_dataset(document)
    # sources from any tool, as long as they are in the controller tree
    sources = {
        entity
        for entity in dataset.subjects(PROV.wasGeneratedBy)
        if (path := generation_file(dataset, entity, generated.parent)) is not None
        and path.is_relative_to(controller.resolve())
    }
    bundle = dataset.graph(create_bundle(dataset, get_py_pkg_info("motion_spec").purl))
    roots = {generated.parent.resolve(): add_directory_location(bundle, generated.parent)}
    target = capture_file_prov(bundle, executable, roots=roots, fmt=MediaType.EXECUTABLE)
    activity = load_transformation_prov(
        bundle, sources, [target], add_package(bundle, "cmake"), started=started, ended=ended
    )
    bundle.add((activity, PROV.wasAssociatedWith, add_package(bundle, "motion_spec")))
    document.write_text(
        dataset.serialize(format=DatasetFormat.JSON_LD, indent=2, auto_compact=True)
    )


def build_derivation_document(
    ir: dict, derived: Graph, authored: list[Graph], activity: URIRef
) -> Graph:
    """Declare what IR generation added: every derived entity the IR uses, with what it is and
    what it is computed from, and every node it materialized in DERIVED.

    A frame-log slot names its value by IRI, and most of those values have no node in the
    authored model; without this graph a run graph could make no statement about them. ACTIVITY
    is the IR's generation, as the generation document names it.
    """
    used = ir_strings(ir)
    graph = Graph()
    for entry in ir["provenance"]["derivations"]:
        if entry["id"] in used:
            add_derivation(graph, entry, activity)
    graph += derived
    for subject in set(derived.subjects()):
        if isinstance(subject, URIRef) and not any(
            (subject, None, None) in document for document in authored
        ):
            add_entity(graph, subject)
            graph.add((subject, PROV.wasGeneratedBy, activity))
    return graph


def ir_strings(ir: dict) -> set[str]:
    """Every string IR holds outside its provenance section, which itself is not a use."""
    provenance = ir["provenance"]
    used: set[str] = set()
    pending = [ir]
    while pending:
        value = pending.pop()
        if value is provenance:
            continue
        if isinstance(value, dict):
            pending.extend(value.values())
        elif isinstance(value, list):
            pending.extend(value)
        elif isinstance(value, str):
            used.add(value)
    return used


def add_derivation(graph: Graph, entry: dict, activity: URIRef) -> None:
    """Declare in GRAPH the derived entity ENTRY of the IR's provenance describes: generated by
    ACTIVITY, its types, what it specializes or is derived from, and its quantity kind and unit."""
    node = URIRef(entry["uri"])
    add_entity(graph, node)
    graph.add((node, PROV.wasGeneratedBy, activity))
    for type_ in entry["types"]:
        graph.add((node, RDF.type, URIRef(type_)))
    if entry["relation"] == "specializationOf":
        add_entity(graph, URIRef(entry["parent"]))
        graph.add((node, PROV.specializationOf, URIRef(entry["parent"])))
    sources = entry.get("sources") or (
        [entry["parent"]] if entry["relation"] == "wasDerivedFrom" else []
    )
    for source in sources:
        add_entity(graph, URIRef(source))
        graph.add((node, PROV.wasDerivedFrom, URIRef(source)))
    if entry.get("kind"):
        graph.add((node, RDF.type, NS_MM_QUDT["Quantity"]))
        graph.add((node, NS_MM_QUDT["hasQuantityKind"], URIRef(entry["kind"])))
    if entry.get("unit"):
        graph.add((node, NS_MM_QUDT["unit"], URIRef(entry["unit"])))


def record_run_file(
    bundle: Graph, run: URIRef, generation: Path, path: Path, *, generated: bool
) -> URIRef:
    """Add to BUNDLE the file at PATH, with its hash, as an entity RUN used, or GENERATED, located
    under the GENERATION directory when it is in it, and return the entity. A qualified usage is
    at the time it is recorded, when the run uses the file; a qualified generation at the file's
    modification time, when its writing completed."""
    roots = {generation.resolve(): add_directory_location(bundle, generation)}
    entity = capture_file_prov(bundle, path, roots=roots)
    # not blank, see add_delegation
    qualified = URIRef(uuid4().urn)
    if generated:
        bundle.add((entity, PROV.wasGeneratedBy, run))
        bundle.add((entity, PROV.qualifiedGeneration, qualified))
        bundle.add((qualified, RDF.type, PROV.Generation))
        bundle.add((qualified, PROV.activity, run))
        at = datetime.fromtimestamp(Path(path).stat().st_mtime, UTC)
    else:
        bundle.add((run, PROV.used, entity))
        bundle.add((run, PROV.qualifiedUsage, qualified))
        bundle.add((qualified, RDF.type, PROV.Usage))
        bundle.add((qualified, PROV.entity, entity))
        at = datetime.now(UTC)
    bundle.add((qualified, PROV.atTime, Literal(at)))
    return entity


def record_execution(
    bundle: Graph,
    run: URIRef,
    generated: Path,
    executable: Path,
    platform_facts: dict,
) -> None:
    """Add to motion-spec's BUNDLE in the run's document what rec does not record of RUN.

    The run, on the node rec's record describes, is an execution by motion-spec that used
    the executable the generation's build generated -- which has its provenance in GENERATED's
    generation document -- and the platform IRI PLATFORM_FACTS names. It is associated with the
    process EXECUTABLE ran as and with every robot that document models. The process acted, in this run, on behalf of motion-spec, which launched it, and of
    the runtime it drove (mj_kdl_wrapper in simulation, else the named backend): a qualified
    `prov:Delegation` each, as the generation's tools acted for motion-spec in the generation.
    """
    generation_document = generated / GENERATION_DOCUMENT
    generation = read_generation_dataset(generation_document)
    motion_spec = add_package(bundle, "motion_spec")
    if platform_facts.get("simulated"):
        runtime = add_package(bundle, "mj_kdl_wrapper")
    else:
        backend = platform_facts.get("backend") or "runtime"
        runtime = URIRef(PackageURL(type="generic", name=backend).to_string())
        load_pkg_prov(bundle, PackageInfo(name=backend, purl=runtime))
    process = URIRef(uuid4().urn)
    add_agent(bundle, process, (PROV.SoftwareAgent,), executable.name)
    add_delegation(bundle, process, motion_spec, run)
    add_delegation(bundle, process, runtime, run)
    bundle.add((run, RDF.type, PROV.Activity))
    bundle.add((run, RDF.type, URI_PROV_EXT_TYPE_EXECUTION))
    bundle.add((run, PROV.wasAssociatedWith, motion_spec))
    bundle.add((run, PROV.wasAssociatedWith, process))
    for agent in set(generation.subjects(RDF.type, URI_AGN_TYPE_MOD_AGN)):
        add_agent(bundle, agent, (URI_AGN_TYPE_MOD_AGN,), str(generation.value(agent, SDO.name)))
        bundle.add((run, PROV.wasAssociatedWith, agent))
    # rdf-utils names one file entity per location
    built = built_entity(generation)
    if (
        built is not None
        and generation_file(generation, built, generated.parent) != executable.resolve()
    ):
        built = None
    # located, not hashed: later generation steps add to the record
    generation_dir = generated.resolve().parent
    record = add_file_entity(
        bundle,
        add_directory_location(bundle, generation_dir),
        generation_document.resolve().relative_to(generation_dir),
    )
    if built is not None:
        bundle.add((built, PROV.has_provenance, record))
        bundle.add((run, PROV.used, built))
    if platform_facts.get("uri"):
        platform = URIRef(platform_facts["uri"])
        add_entity(bundle, platform)
        bundle.add((run, PROV.used, platform))


def record_draw(
    bundle: Graph, model: Graph, agent: URIRef, quantity: str, values, drawn_at
) -> None:
    """One draw of the quantity the generation declared, recorded as rdf-utils records a sample:
    the drawn values on the quantity, in this run's bundle, and a sampling by AGENT that
    generated an entity specializing it.

    The run's bundle is its own sample graph, so every run of a generation keeps its own values.
    The program drew them at run time: a quantity the MODEL types a VectorXYZ as its three
    components, any other as one number.

    Raises:
        ValueError: the draw holds a number of values its quantity's type does not take.
    """
    from motion_spec_dsl.vocab import QUDT_SCHEMA
    from rdf_utils.models.common import ModelBase, get_node_types
    from rdf_utils.models.geom_coord import set_coord_vectorxyz
    from rdf_utils.models.vocab import URI_GEOM_TYPE_VECTOR_XYZ

    quantity_id = URIRef(quantity)
    is_vector = URI_GEOM_TYPE_VECTOR_XYZ in get_node_types(model, quantity_id)
    if len(values) != (3 if is_vector else 1):
        raise ValueError(
            f"'{quantity}' was drawn as {len(values)} values, but the model types it "
            f"{'a VectorXYZ' if is_vector else 'a scalar'}"
        )
    if is_vector:
        coordinate = ModelBase(quantity_id, types={URI_GEOM_TYPE_VECTOR_XYZ})
        x, y, z = values
        set_coord_vectorxyz(coordinate, (float(x), float(y), float(z)), bundle)
    else:
        bundle.set((quantity_id, URIRef(QUDT_SCHEMA["value"]), Literal(float(values[0]))))
    load_sampling_prov(
        bundle, None, [], [URIRef(uuid4().urn)], quantity_id, agent, drawn_at, drawn_at
    )


def record_files(bundle: Graph, run: URIRef, run_dir: Path, generation: Path) -> None:
    """Add to BUNDLE, as entities RUN generated, each output found in RUN_DIR: the console log,
    camera videos, and every file of the ROS bag once rosbag2 closed it. The packed frame log is
    the runner's, recorded where it packs it.
    """
    logs = run_dir / "logs"
    generated = [logs / "console.log", *logs.glob("*.mp4")]
    # rosbag2 writes metadata.yaml on close
    if (run_dir / "bag" / "metadata.yaml").is_file():
        generated.extend(path for path in (run_dir / "bag").rglob("*") if path.is_file())
    for path in generated:
        if path.exists():
            record_run_file(bundle, run, generation, path, generated=True)


def run_outputs(run_dir: Path) -> list[Path]:
    """The local paths of the files the run's document in RUN_DIR records the run as having
    generated, or derived from one, like the packed frame log; empty before its outputs are recorded
    or when the document does not exist."""
    run = rec_run(run_dir)
    graph = run.store.load(run.id)
    if graph is None:
        return []
    graph.default_union = True
    generated = set(graph.subjects(PROV.wasGeneratedBy, run.node))
    entities = generated | {
        entity for source in generated for entity in graph.subjects(PROV.wasDerivedFrom, source)
    }
    paths = [
        generation_file(graph, entity, Path(run_dir).resolve().parents[1]) for entity in entities
    ]
    return [path for path in paths if path is not None]


def run_generation(run_dir: Path) -> Path | None:
    """The generation directory of the run in RUN_DIR: the one whose provenance the run's
    document names for the executable the run used, found as `generation_file` finds it from
    the generation the run is in; None before motion-spec has recorded the run.

    Raises:
        ValueError: the run's document names the generation's record but not where it is.
    """
    run = rec_run(run_dir)
    graph = run.store.load(run.id)
    if graph is None:
        return None
    graph.default_union = True
    for used in graph.objects(run.node, PROV.used):
        for record in graph.objects(used, PROV.has_provenance):
            location = graph.value(record, PROV.atLocation)
            if location is None:
                raise ValueError(f"{run_dir}: the generation record '{record}' has no location")
            return generation_file(graph, location, Path(run_dir).resolve().parents[1])
    return None


def artifact_size(path: Path) -> int:
    if path.is_file():
        return path.stat().st_size
    return sum(item.stat().st_size for item in path.rglob("*") if item.is_file())
