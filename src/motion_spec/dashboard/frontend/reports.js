// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)

/** A run's traceback: the top-down questions over the run's memory, and its stays in a state.
 * The verdicts are the acceptance test's own, so none are shown here. */

import { table } from "./components.js";
import { $, api, seconds } from "./core.js";
import { jumpToFinding } from "./run.js";

function section(title, note, body) {
  const box = document.createElement("details");
  box.className = "report";
  const head = document.createElement("summary");
  const name = document.createElement("b");
  name.textContent = title;
  const detail = document.createElement("span");
  detail.textContent = note;
  head.append(name, detail);
  box.append(head);
  if (body) box.append(body);
  return box;
}

// a time on the run's clock, opening the replay there (and zooming to an interval's end)
function jumpLink(t, period, until = null) {
  const button = document.createElement("button");
  button.className = "report-jump";
  button.textContent = until == null ? seconds(t) : `${seconds(t)} – ${seconds(until)}`;
  const frame = Math.round(t / period);
  button.title = `Open the replay at frame ${frame}`;
  button.onclick = () =>
    jumpToFinding(frame, null, null, until == null ? null : Math.round(until / period));
  return button;
}

// an answer cell: a time links into the replay, an IRI shows its name with the IRI as a tooltip
function cellNode(column, cell, period) {
  if (["t", "from", "to", "begin", "end"].includes(column) && typeof cell.text === "number")
    return jumpLink(cell.text, period);
  const span = document.createElement("span");
  span.textContent = typeof cell.text === "number" ? String(+cell.text.toFixed(4)) : cell.text;
  if (cell.iri) span.title = cell.iri;
  return span;
}

function renderQuestions(data) {
  return data.questions.map((question) =>
    section(
      question.id,
      `${question.text} · ${question.rows.length}`,
      question.rows.length
        ? table(
            question.columns,
            question.rows.map((row) =>
              row.map((cell, i) => cellNode(question.columns[i], cell, data.period_s)),
            ),
          )
        : null,
    ),
  );
}

function renderPhases(data) {
  const rows = data.phases.map((phase) => [
    phase.plans.map((plan) => plan.text).join(" · "),
    jumpLink(phase.begin, data.period_s, phase.end),
    seconds(phase.end - phase.begin),
    phase.entered_by || "—",
  ]);
  return section(
    "phases",
    `${rows.length} stays in a state`,
    rows.length ? table(["state · motion", "from – to", "for", "entered by"], rows) : null,
  );
}

export async function showReports(runPath) {
  const panel = $("#panel-reports");
  if (!panel || panel.dataset.run === runPath) return;
  panel.dataset.run = runPath;
  panel.replaceChildren();
  try {
    const data = await api(`/api/run/traceback?path=${encodeURIComponent(runPath)}`);
    panel.append(...renderQuestions(data), renderPhases(data));
  } catch (error) {
    panel.dataset.run = "";
    panel.append(
      Object.assign(document.createElement("p"), {
        className: "path",
        textContent: `traceback unavailable: ${error.message}`,
      }),
    );
  }
}
