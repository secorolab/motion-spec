# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""One run's traceback, for the run page: its phases, and the top-down questions answered over
that run's memory. The verdicts are the acceptance test's own; the memory states none."""

from __future__ import annotations

from pathlib import Path

from motion_spec.runs.questions import BEGIN, END, PREFIXES, QUESTIONS, load_memory

PHASES = f"""SELECT ?phase ?plan ?begin ?end ?firing WHERE {{
  ?phase prov:qualifiedAssociation/prov:hadPlan ?plan ; {BEGIN} ?begin ; {END} ?end .
  OPTIONAL {{ ?phase prov:qualifiedStart/prov:entity/prov:specializationOf ?firing }}
}}"""
# the top-down questions the run page answers, by id
TOP_DOWN = ("TD1", "TD6")


def cell(term) -> dict:
    """A JSON cell: the value to show, and the IRI it names, if it names one."""
    if term is None:
        return {"text": ""}
    value = getattr(term, "toPython", lambda: term)()
    if isinstance(value, bool | int | float):
        return {"text": value}
    text = str(term)
    if text.startswith(("http", "urn:")):
        return {"text": text.rstrip("/").rsplit("/", 1)[-1].rsplit("#", 1)[-1], "iri": text}
    return {"text": text}


def run_traceback(run_dir: Path) -> dict:
    """RUN_DIR's phases, and the top-down questions over its memory.

    A run whose memory was never written answers with what it has.
    """
    from motion_spec.telemetry import frame_log_pb

    dataset = load_memory([Path(run_dir)])
    log = frame_log_pb.log_path(Path(run_dir) / "logs" / "frame_log.pb")
    period = frame_log_pb.read_contract(log).header.nominal_period_ns / 1e9 if log.exists() else 0.0

    phases = {}
    for row in dataset.query(PREFIXES + PHASES):
        phase = phases.setdefault(
            str(row.phase),
            {"begin": float(row.begin), "end": float(row.end), "plans": [], "entered_by": ""},
        )
        phase["plans"].append(cell(row.plan))
        if row.firing is not None:
            phase["entered_by"] = cell(row.firing)["text"]
    questions = []
    for question in QUESTIONS:
        if question.id not in TOP_DOWN:
            continue
        result = dataset.query(PREFIXES + question.sparql)
        columns = [str(variable) for variable in result.vars]
        rows = sorted(([cell(term) for term in row] for row in result), key=lambda row: str(row))
        questions.append(
            {"id": question.id, "text": question.text, "columns": columns, "rows": rows}
        )
    return {
        "period_s": period,
        "phases": sorted(phases.values(), key=lambda phase: phase["begin"]),
        "questions": questions,
    }
