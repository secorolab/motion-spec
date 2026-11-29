# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu

"""High-level generation and build pipeline for motion models."""

from __future__ import annotations

import logging
import os
import shutil
from dataclasses import dataclass
from datetime import UTC, datetime
from itertools import chain
from pathlib import Path
from typing import TYPE_CHECKING, Any
from uuid import uuid4

import rdflib
from rdflib import URIRef
from rdflib.namespace import PROV, RDF, SDO

from motion_spec.setup import BUILD_TYPE, BUILD_TYPE_VARIABLE, build_jobs
from motion_spec.utils import LOG_DIRECTORY, tee

if TYPE_CHECKING:
    from urllib.request import OpenerDirector

    from rdf_utils.models.prov import PackageInfo

    from motion_spec.rdf_parser.model import Model


# by the textX language a document is: recorded as its own graph, or covered by another's
IMPORT_PACKAGES = {"scenex": "scene_dsl", "coord_dsl_fsm": "coord_dsl"}
COVERED_LANGUAGES = {"scene", "motion_spec_dsl"}
log = logging.getLogger(__name__)
# the CLI prints a record with this extra as a step; details are DEBUG, shown with --verbose
STEP = {"level": "step"}


@dataclass
class LoadedModel:
    """A model as generation loads it, in memory: the DSL's dataset joined with the scene and
    FSM graphs and the bundles scene-dsl and coord-dsl recorded them in, read as a `Model`, and
    coord-dsl's framed FSM."""

    dataset: rdflib.Dataset
    model: Model
    fsm: dict | None
    # (source file, document, graph IRI) per imported scene or FSM
    imports: list[tuple[Path, Any, URIRef]]
    # package -> (bundle, package)
    bundles: dict[str, tuple[URIRef, PackageInfo]]


def new_id(name: str) -> str:
    """Return a time-ordered identifier unique to one generation or run."""
    return f"{name}-{datetime.now(UTC).strftime('%Y%m%dT%H%M%S%fZ')}"


def create_generation_dir(
    model: Path, output_dir: Path | None = None, name: str | None = None
) -> Path:
    """Create <base>/<name>/<timestamp> for MODEL, where base is OUTPUT_DIR or ./generation.

    NAME defaults to the model's own stem; one model generated several ways names each tree
    for what tells them apart.
    """
    base = output_dir or Path.cwd() / "generation"
    generation = base / (name or model.stem) / datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
    generation.mkdir(parents=True, exist_ok=False)
    generation = generation.resolve()
    from motion_spec.config import CONFIG_FILE, find_config

    # the generation's workspace config first; the cwd may be elsewhere
    path = find_config(generation) or find_config()
    if path is not None:
        shutil.copy2(path, generation / CONFIG_FILE)
    return generation


def load_model(model: Path) -> LoadedModel:
    """MODEL parsed, built by the DSL into a dataset, and joined with its scene and FSM graphs,
    each a named graph that scene-dsl or coord-dsl built and recorded in its own bundle."""
    from coord_dsl.generators.fsm import gen_json
    from coord_dsl.rdf.fsm import get_fsm_graph
    from motion_spec_dsl.gens import model_dataset, model_root
    from rdf_utils.models.prov import add_directory_location, create_pkg_bundle
    from rdf_utils.models.textx import record_model_to_graph
    from rdf_utils.naming import get_valid_var_name
    from scene_dsl.rdf.scenex import create_scenex_model_graph
    from textx import metamodel_for_file, metamodel_for_language
    from textx.exceptions import TextXError

    from motion_spec.rdf_parser.model import Model

    try:
        authored = metamodel_for_file(str(model)).model_from_file(str(model))
        dataset = model_dataset(authored)
    except TextXError as problem:
        raise RuntimeError(f"the DSL rejected {model.name}: {problem}") from problem
    language_of = {
        id(metamodel_for_language(name)): name
        for name in (*IMPORT_PACKAGES, *COVERED_LANGUAGES)
    }
    imports, fsms, scene_headers, bundles = [], [], {}, {}
    # the DSL's root for the sources, stated again in each package's own bundle
    shared = model_root(authored)
    roots = {}
    for loaded_document in chain.from_iterable(
        imported._tx_loaded_models for imported in authored.imports
    ):
        source = Path(loaded_document._tx_filename).resolve()
        language = language_of.get(id(loaded_document._tx_metamodel))
        if language is None:
            raise RuntimeError(
                f"{model.name} imports {source.name}, a document of no language motion-spec "
                f"reads ({', '.join(language_of.values())})"
            )
        if language in COVERED_LANGUAGES:
            continue
        package = IMPORT_PACKAGES[language]
        if package not in bundles:
            bundles[package] = create_pkg_bundle(dataset, package)
            bundle_id = bundles[package][0]
            roots[package] = {shared: add_directory_location(dataset.graph(bundle_id), shared)}
        bundle_id, info = bundles[package]
        if package == "scene_dsl":
            graph_id = record_model_to_graph(
                loaded_document,
                dataset,
                bundle_id,
                info.purl,
                create_scenex_model_graph,
                roots=roots[package],
            )
            # named as scene-dsl's generator names them
            namespace = get_valid_var_name(source.stem or "scene")
            namespace = f"scene_{namespace}" if namespace[0].isdigit() else namespace
            scene_headers[graph_id] = (f"{source.stem}.kdl.hpp", namespace)
        else:
            graph_id = record_model_to_graph(
                loaded_document, dataset, bundle_id, info.purl, get_fsm_graph, roots=roots[package]
            )
            fsms.append((loaded_document, graph_id))
        imports.append((source, loaded_document, graph_id))
    if len(fsms) > 1:
        raise RuntimeError(f"{model.name} imports {len(fsms)} FSMs; the program runs one")
    fsm = None
    if fsms:
        fsm_document, graph_id = fsms[0]
        fsm = {
            **gen_json(dataset.graph(graph_id), fsm_document.fsm.uri),
            "namespace_uri": fsm_document.fsm.ns.uri,
        }
    loaded = Model(
        graph=dataset,
        namespaces=tuple(namespace.uri for namespace in authored.namespaces),
        scene_headers=scene_headers,
    )
    return LoadedModel(dataset, loaded, fsm, imports, bundles)


def generate_model(
    model: Path,
    generation: Path,
    *,
    stage: str = "code",
    env: dict[str, str] | None = None,
    resolver: OpenerDirector | None = None,
) -> Path:
    """Generate MODEL through IR or C++ code and return its generated-artifact directory.

    ENV is the environment the caller resolved; codegen looks for `stst` along its PATH, so a
    workspace tool is found rather than whatever this process happens to have first. RESOLVER is
    the installed opener; the sources it recorded opening are what the generation used remotely.
    """
    import coord_dsl
    from coord_dsl.generators.fsm import RENDERERS, gen_json
    from motion_spec_dsl.vocab import APP
    from rdf_utils import DatasetFormat
    from rdf_utils.constraints import SHACLViolation, check_shacl_constraints
    from rdf_utils.models.prov import (
        add_activity,
        add_agent,
        add_directory_location,
        add_resolver_prov,
        copy_file_prov,
        create_bundle,
        get_file_path,
        get_py_pkg_info,
        record_graph_to_text,
    )
    from rdf_utils.models.time import add_wall_instant
    from rdf_utils.models.vocab import (
        URI_PROV_EXT_PRED_REL_PATH,
        URI_ROS_TYPE_PACKAGE,
        URI_SPDX_SW_TYPE_PACKAGE,
    )
    from scene_dsl import gens as scene_gens

    from motion_spec.backends import BACKENDS
    from motion_spec.classes.base import published
    from motion_spec.generation.artifacts import IR_FILE
    from motion_spec.generation.codegen import (
        computation_uses,
        generate_code,
        monitor_uses,
        write_payload,
    )
    from motion_spec.rdf_parser.deployment import AGENT_HOME_KEY, CONFIG_POSE_FIELDS
    from motion_spec.rdf_parser.ir import generate_ir
    from motion_spec.runs.provenance import (
        GENERATION_DOCUMENT,
        add_delegation,
        record_code_generation,
        record_derivations,
        record_ir_generation,
    )

    generated = generation / "generated"
    model_dir = generated / "model"
    generation_activity = URIRef(uuid4().urn)
    generation_started = datetime.now(UTC)
    log.info("loading %s", model, extra=STEP)
    loaded = load_model(model)
    dataset, fsm = loaded.dataset, loaded.fsm
    for source, _, graph_id in loaded.imports:
        log.debug("joined %s as %s (%d triples)", source, graph_id, len(dataset.graph(graph_id)))
    motion_spec = get_py_pkg_info("motion_spec").purl
    record = dataset.graph(create_bundle(dataset, motion_spec))
    roots = {generation.resolve(): add_directory_location(record, generation)}
    dsl = get_py_pkg_info("motion_spec_dsl").purl
    source_dir = generated / "source"
    source_dir.mkdir(parents=True)
    log.info("keeping sources in %s", source_dir, extra=STEP)
    # the files each joined graph -- the DSL's and each import's -- was derived from, as the
    # bundle that generated it states; a package file is kept under `<package>/<path in it>`,
    # every other file at its path from the directory all of them share
    _, _, _, dsl_bundle = next(dataset.quads((None, PROV.wasAttributedTo, dsl, None)))
    dsl_graph = next(dataset.graph(dsl_bundle).subjects(PROV.wasDerivedFrom))
    sources = {}
    for graph_id in {dsl_graph, *(graph_id for _, _, graph_id in loaded.imports)}:
        for _, _, original, bundle_id in dataset.quads((graph_id, PROV.wasDerivedFrom, None, None)):
            bundle = dataset.graph(bundle_id)
            location = bundle.value(original, PROV.atLocation)
            root = bundle.value(location, PROV.atLocation)
            package = None
            if {URI_SPDX_SW_TYPE_PACKAGE, URI_ROS_TYPE_PACKAGE} & set(
                bundle.objects(root, RDF.type)
            ):
                rel_path = bundle.value(location, URI_PROV_EXT_PRED_REL_PATH)
                package = Path(str(bundle.value(root, SDO.name)), str(rel_path))
            sources[original] = (get_file_path(bundle, original), package)
    shared = Path(
        os.path.commonpath([path.parent for path, package in sources.values() if not package])
    )
    for original, (path, package) in sources.items():
        kept = source_dir / (package or path.relative_to(shared))
        copy_file_prov(
            dataset, record.identifier, original, kept, roots=roots, activity=generation_activity
        )
        log.debug("kept %s as %s", path, kept.relative_to(source_dir))
    originals = set(sources)
    model_graphs = {dsl_graph, *(graph_id for _, _, graph_id in loaded.imports)}
    shapes = {str(o) for _, _, o, _ in dataset.quads((None, APP["constraints"], None, None))}
    log.info("checking %d SHACL shape files", len(shapes), extra=STEP)
    for shape in sorted(shapes):
        log.debug("shapes %s", shape)
    try:
        check_shacl_constraints(dataset, dict.fromkeys(shapes, "turtle"))
    except SHACLViolation as exc:
        raise RuntimeError(f"generated RDF failed SHACL validation:\n{exc}") from exc
    ir_path = model_dir / IR_FILE
    log.info("writing the IR", extra=STEP)
    started = datetime.now(UTC)
    ir, header_record, derivations = generate_ir(loaded.model, fsm)
    # runtime.hpp carries only these
    ir["computation"]["uses"] = dict.fromkeys(computation_uses(ir) | monitor_uses(ir), True)
    ir["configuration"]["name"] = generation.parent.name
    ir["configuration"]["config_check"] = {
        "home_key": AGENT_HOME_KEY,
        "pose_fields": list(CONFIG_POSE_FIELDS),
    }
    payload = published(ir)
    model_dir.mkdir()
    write_payload(ir_path, payload)
    activity = URIRef(uuid4().urn)
    record_derivations(
        derivations,
        loaded.model.derived,
        [dataset.graph(graph_id) for graph_id in model_graphs],
        activity,
    )
    log.debug("wrote %s", ir_path)
    ir_entity = record_ir_generation(
        record,
        generation,
        model_graphs,
        activity,
        loaded.model,
        ir_path,
        started=started,
        ended=datetime.now(UTC),
    )
    if stage == "code":
        from motion_spec.setup import find_stst

        code_dir = generated / "code"
        code_dir.mkdir()
        log.info("generating code in %s", code_dir, extra=STEP)
        started = datetime.now(UTC)
        stst = find_stst((env or {}).get("PATH")) or "stst"
        backend = ir["configuration"]["backend"]
        headers = code_dir / "headers"
        renders = [
            ("telemetry_header", None, code_dir / "telemetry.hpp"),
            ("telemetry_model_header", None, code_dir / "telemetry_model.hpp"),
            ("frame_layout_header", None, code_dir / "frame_layout.h"),
            ("runtime_header", None, headers / "runtime.hpp"),
            ("controller_runtime_header", None, headers / "controllers.hpp"),
            ("algorithm_data_header", None, headers / "algorithm_data.hpp"),
        ]
        if ir["resources"]["by_kind"].get("mobile_base"):
            renders.append(("mobile_base_cycle_header", None, headers / "mobile_base_cycle.hpp"))
        renders += [
            (
                "motion_header",
                {
                    "motion": motion,
                    "functions": payload["computation"]["functions"],
                    "views": payload["computation"]["views"],
                    "solvers": payload["resources"]["by_id"],
                },
                headers / f"{motion['id']}.hpp",
            )
            for motion in payload["coordination"]["motions"]
        ]
        renders += [
            ("main_source", None, code_dir / "main.cpp"),
            ("cmake_project", None, code_dir / "CMakeLists.txt"),
            ("robot_config_header", None, code_dir / "robot_config.hpp"),
        ]
        renders += [
            (template, None, code_dir / file) for template, file in BACKENDS[backend].extra_renders
        ]
        written_code = generate_code(
            ir_path,
            code_dir,
            generated / "contract",
            stst,
            fsm,
            f"backend/{backend}/main",
            renders,
            header_record,
        )
        for path in written_code:
            log.debug("wrote %s", path)
        record_code_generation(
            record,
            generation,
            [
                ir_entity,
                *(
                    graph_id
                    for _, _, graph_id in loaded.imports
                    if graph_id not in loaded.model.scene_headers
                ),
            ],
            written_code,
            started=started,
            ended=datetime.now(UTC),
        )
        for source, loaded_document, graph_id in loaded.imports:
            if graph_id in loaded.model.scene_headers:
                bundle_id, info = loaded.bundles["scene_dsl"]
                header, namespace = loaded.model.scene_headers[graph_id]
                in_generation = {
                    generation.resolve(): add_directory_location(
                        dataset.graph(bundle_id), generation
                    )
                }
                record_graph_to_text(
                    dataset,
                    graph_id,
                    bundle_id,
                    info,
                    lambda graph, namespace=namespace, name=source.name: scene_gens.kdl_header(
                        graph, namespace, name
                    ),
                    code_dir / "headers" / header,
                    source_files=[Path(scene_gens.__file__).parent / scene_gens.KDL_TEMPLATE],
                    roots=in_generation,
                )
            else:
                bundle_id, info = loaded.bundles["coord_dsl"]
                renderer, template = RENDERERS["cpp"]
                in_generation = {
                    generation.resolve(): add_directory_location(
                        dataset.graph(bundle_id), generation
                    )
                }
                record_graph_to_text(
                    dataset,
                    graph_id,
                    bundle_id,
                    info,
                    lambda graph, fsm=loaded_document.fsm.uri, render=renderer: render(
                        gen_json(graph, fsm)
                    ),
                    code_dir / f"{loaded_document.fsm.name}.hpp",
                    source_files=[Path(coord_dsl.__file__).parent / template],
                    roots=in_generation,
                )
    log.info("recording provenance", extra=STEP)
    add_activity(
        record,
        generation_activity,
        (),
        originals,
        motion_spec,
        add_wall_instant(record, generation_started),
        add_wall_instant(record, datetime.now(UTC)),
    )
    add_resolver_prov(record, resolver, generation_activity, roots=roots)
    for key in ("motion_spec_dsl", *loaded.bundles):
        tool = get_py_pkg_info(key).purl
        add_agent(record, tool, (PROV.SoftwareAgent,), key)
        add_delegation(record, tool, motion_spec, generation_activity)
    document = generated / GENERATION_DOCUMENT
    document.parent.mkdir()
    document.write_text(dataset.serialize(format=DatasetFormat.JSON_LD, indent=2, auto_compact=True))
    return generated


def build_generation(
    generation: Path,
    *,
    prefixes: tuple[Path, ...] = (),
    jobs: int | None = None,
    env: dict[str, str] | None = None,
) -> Path:
    """Configure and build GENERATION, returning the controller executable.

    ENV is what both cmake invocations run under; None inherits this process's.
    """
    code = generation / "generated" / "code"
    if not (code / "CMakeLists.txt").is_file():
        raise RuntimeError(f"generated CMake project not found: {code}")
    build = generation / "build"
    configure = [
        "cmake",
        "-S",
        str(code),
        "-B",
        str(build),
        # CMake's default is no build type, i.e. unoptimized
        f"-DCMAKE_BUILD_TYPE={(env or os.environ).get(BUILD_TYPE_VARIABLE, BUILD_TYPE)}",
    ]
    if prefixes:
        configure.append(
            f"-DCMAKE_PREFIX_PATH={';'.join(str(path.resolve()) for path in prefixes)}"
        )
    from motion_spec.runs.provenance import record_build

    console = generation / LOG_DIRECTORY / "console.log"
    compile_command = ["cmake", "--build", str(build), "--parallel", str(build_jobs(jobs))]
    started = datetime.now(UTC)
    log.info("configuring %s", code, extra=STEP)
    log.debug("%s", " ".join(configure))
    tee(configure, log=console, env=env)
    log.info("compiling into %s", build, extra=STEP)
    log.debug("%s", " ".join(compile_command))
    tee(compile_command, log=console, env=env)
    executable = build / generation.parent.name
    if not executable.is_file():
        raise RuntimeError(f"controller executable not found after build: {executable}")
    log.info("recording the build", extra=STEP)
    record_build(
        generation / "generated", code, executable, started=started, ended=datetime.now(UTC)
    )
    return executable
