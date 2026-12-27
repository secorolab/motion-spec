# SPDX-License-Identifier: MPL-2.0
"""C++ code generation for motion specification models via StringTemplate."""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from motion_spec.telemetry import frame_log_pb

CONFIG_CHECK = "check_config.py"

PACKAGE_ROOT = Path(__file__).resolve().parents[3]
TEMPLATES = Path(__file__).resolve().parents[1] / "templates"

# stderr prefix of what a render that still exits 0 could not resolve
ST_RUNTIME_ERROR = "Runtime Error:"
# absent optional property: templates test sections this way, harmless
ST_OPTIONAL_READ = "no such property or can't access"


def for_templates(o):
    """Every empty list as null: StringTemplate's `<if()>` holds a JSON list true even when empty."""
    if isinstance(o, dict):
        return {key: for_templates(value) for key, value in o.items()}
    if isinstance(o, list):
        return [for_templates(value) for value in o] or None
    return o


def write_payload(path: Path, payload) -> None:
    """Write a template payload, already `published`, with empty lists read as absent."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(for_templates(payload), indent=4) + "\n")


def render_template(
    stst_bin: str, group: Path, template_name: str, payload_path: Path, output_path: Path
) -> Path:
    """Render GROUP's template over a JSON payload to output_path via the STSTv4 runner.

    GROUP is a path under the templates, without `.stg`: a backend's root, `backend/<name>/main`,
    for everything the program is generated from.
    """
    output_path.parent.mkdir(parents=True, exist_ok=True)
    stst_path = Path(stst_bin)
    run_cwd = stst_path.resolve().parent if stst_path.parent != Path(".") else PACKAGE_ROOT
    command = [
        stst_bin,
        "-s",
        "<>",
        "-t",
        str(TEMPLATES),
        f"{group}.{template_name}",
        str(payload_path),
    ]
    env = os.environ.copy()
    java_tool_options = env.get("JAVA_TOOL_OPTIONS", "").strip()
    perfdata_opt = "-XX:-UsePerfData"
    if perfdata_opt not in java_tool_options.split():
        env["JAVA_TOOL_OPTIONS"] = f"{java_tool_options} {perfdata_opt}".strip()

    try:
        result = subprocess.run(
            command, cwd=run_cwd, env=env, check=True, capture_output=True, text=True
        )
    except FileNotFoundError as exc:
        raise RuntimeError(
            f"StringTemplate runner '{stst_bin}' was not found. Install STSTv4 or pass --stst-bin."
        ) from exc
    except subprocess.CalledProcessError as exc:
        error_text = exc.stderr.strip() or exc.stdout.strip()
        if "NoClassDefFoundError: org/antlr/runtime/Token" in error_text:
            raise RuntimeError(
                "StringTemplate runner is missing the ANTLR runtime "
                "(NoClassDefFoundError: org/antlr/runtime/Token). "
                "Install/fix STSTv4 so its launcher includes the required ANTLR jars, "
                "or pass a working --stst-bin."
            ) from exc
        raise RuntimeError(error_text) from exc

    # ST4 renders an unresolved fragment as nothing and still exits 0
    dropped = [
        line.strip()
        for line in result.stderr.splitlines()
        if line.startswith(ST_RUNTIME_ERROR) and ST_OPTIONAL_READ not in line
    ]
    if dropped:
        raise RuntimeError(
            f"{template_name}: StringTemplate emitted nothing where it meant to emit code, so "
            f"{output_path.name} would be written incomplete:\n  " + "\n  ".join(dropped)
        )
    output_path.write_text(result.stdout)
    return output_path


def generate_code(
    ir_path: Path,
    output_dir: Path,
    contract_dir: Path,
    stst_bin: str,
    fsm: dict | None,
    root: Path,
    renders: list[tuple[str, dict | None, Path]],
    header_record: bytes | None,
) -> tuple[Path, list[Path]]:
    """Render RENDERS through the backend's ROOT group, compile the frame-log proto into
    OUTPUT_DIR, write the frame-log contract HEADER_RECORD into CONTRACT_DIR, and return the
    header's file and the other files written.

    Each render is a template, its payload and the file it writes; a payload of None is the IR
    at IR_PATH, which is the complete template payload and is handed to StringTemplate as it
    is. The FSM's own tables come from coord-dsl's framed FSM `fsm`.

    Raises:
        RuntimeError: the model declares no FSM. The generated program is an FSM dispatcher.
    """
    if not fsm:
        raise RuntimeError(
            f"{ir_path}: the model declares no FSM; FSM-less execution is not supported. "
            "Coordinate the model with an FSM to generate C++."
        )
    contract_dir.mkdir(parents=True, exist_ok=True)
    header = contract_dir / frame_log_pb.HEADER_FILE
    with header.open("wb") as fh:
        frame_log_pb.write_delimited(fh, header_record)

    frame_log_pb.run_protoc(f"--cpp_out={output_dir}")
    written = [output_dir / "frame_log.pb.h", output_dir / "frame_log.pb.cc"]
    with tempfile.TemporaryDirectory(prefix="motion-spec-stst-") as scratch:
        jobs = []
        for index, (template_name, payload, output_path) in enumerate(renders):
            payload_path = ir_path
            if payload is not None:
                payload_path = Path(scratch) / f"{index}-{output_path.stem}.json"
                write_payload(payload_path, payload)
            jobs.append((stst_bin, root, template_name, payload_path, output_path))
        # each render is its own JVM, start-up bound
        with ThreadPoolExecutor(max_workers=os.cpu_count()) as pool:
            written += pool.map(lambda job: render_template(*job), jobs)
    return header, written
