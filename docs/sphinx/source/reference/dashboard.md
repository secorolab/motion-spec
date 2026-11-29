# Dashboard

A browser view of a generation root: its generations, their runs while they
execute, and their records afterwards. It reads the files the commands write;
it has no database of its own.

```bash
motion-spec dashboard                 # serve on port 8080, browse $MOTION_SPEC_GEN
motion-spec dashboard --port 8090 --logs path/to/generations
motion-spec dashboard -b              # serve detached; -k stops it, -r restarts it
```

The options are in the [command reference](cli.md#dashboard).

## Pages

Generations
: Every generation under the root: its model, whether its sources have changed
  since, whether it is built, and its runs. A built generation can be run from
  here.

Run
: One run, live or finished. Plots of constraints and quantities, the run's
  console, the files it wrote, its camera recordings, and queries over the model
  graph. A live run is read from the latest frame the program publishes in
  shared memory, sampled 200 times a second; a finished one from its
  [frame log](../concepts/telemetry.md).

Health
: The report of `motion-spec health`, with a choice of environment file to
  check under.

## Driving a simulated run

On a simulated run the page offers pause, step and speed, the same controls as
[`motion-spec control`](cli.md#control). On hardware they are not offered.

## Notes, labels and protection

Generations and runs can carry a label, pins, tags and dated notes. A run can be
marked as the baseline for its model.

These annotations are kept apart from the generated files, under
`.dashboard/` in the generation root: `dashboard.json` and `notes.json` per
generation or run, `dashboard-model.json` per model.

## Deleting

Deleting moves a generation or run to the desktop trash; the **Trash** page
lists what was removed from this root and restores it without overwriting.

A deletion is refused for anything that is protected, pinned, a model's
baseline, or a run in progress. Lifting a protection asks for the folder's
name.
