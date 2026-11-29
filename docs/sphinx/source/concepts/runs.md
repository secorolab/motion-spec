# Generations and runs

A **generation** is one model turned into one program. A **run** is one
execution of that program. One generation can have many runs.

```{graphviz}
:alt: One generation holds the model copy, the generated code and the build, and owns several runs.

digraph reuse {
  rankdir=LR;
  graph [bgcolor="white", pad=0.2, nodesep=0.25, ranksep=0.6];
  node [shape=box, style=rounded, fontname="sans-serif", fontsize=11, margin="0.18,0.10"];
  generation [label="Generation\nmodel copy, code, build"];
  run1 [label="runs/first"];
  run2 [label="runs/second"];
  run3 [label="runs/third"];
  generation -> run1;
  generation -> run2;
  generation -> run3;
}
```

## When to make which

- **New run**: to repeat the same program. `motion-spec rerun`, or
  `motion-spec run GENERATION`. Nothing is generated or compiled. A change to
  the [robot configuration](../reference/robot-config.md) that is read at
  program start needs only this.
- **New generation**: when the `.robmot`, the scene, the state machine or the
  `home` of an agent changes. `motion-spec gen MODEL`, or
  `motion-spec run MODEL`.

A generation keeps its model copy and its generated code unchanged; builds and
runs are added to it. The directory contents are listed in
[Output files](../reference/output.md).

## What happens during `run`

1. The run directory is checked. A run id that already holds a record or a
   frame log is refused, so no run is ever overwritten.
2. The run is recorded as in progress, with the host and the start time. The
   robot configuration and the environment file are copied into `files/`.
3. The program starts. Its output goes to the terminal and to
   `logs/console.log`.
4. The program runs until the state machine reaches its end state, the
   simulation is closed, or the run is stopped with Ctrl-C or
   `motion-spec cancel`. A stop request terminates the program and, after five
   seconds, kills it.
5. The frame log is compressed and every file the run wrote is recorded with its
   hash.
6. A run that exited normally is [verified](../tutorials/inspect.md#verify-the-record).
7. The run is recorded as ended, with a verdict.

So a run that is recorded as ended is one whose files were catalogued and
checked.

## State and verdict

The run record carries a state and, once ended, a verdict:

- exit status 0: verdict `passed`;
- stopped with Ctrl-C: verdict `error`;
- any other exit status: verdict `failed`;
- stopped with `motion-spec cancel`: state `canceled`.

A `passed` verdict means the program ran to its end and its record verified. It
does not mean the task succeeded: whether the cube ended up where it should is
a question for the [frame log](telemetry.md) or an
[acceptance test](coordination.md#the-acceptance-test).

## Provenance

Every generation and run records where it came from, as RDF in the
[PROV](https://www.w3.org/TR/prov-o/) vocabulary.

`generated/provenance/generation.ld.json`
: The generation's one dataset. Its model graphs are the motion model, scene
  and FSM, plus every value the generator derived and what it was derived
  from, with its quantity kind and unit. Its bundles record the generation as
  an activity: the tools that took part with their versions and revisions, the
  input files with their hashes, the copies kept in `generated/source/`, and
  each build.

`runs/<run-id>/provenance/<run-id>.ld.json`
: The run: state, verdict, start, end and host; the program it executed and the
  generation that built it; the files it used and wrote, each with a hash; the
  positions a scene drew at start.

`runs/<run-id>/provenance/memory.ld.json`
: What the run did, read from the frame log: the stays in each state, the events
  that fired, the monitors that became satisfied, and the values in effect.

## Compare two generations

```bash
motion-spec compare "$GEN_A" "$GEN_B"
```

Two generations are the same when their model graphs are equal, their input
files have the same hashes, and the recorded tool versions and revisions match.
The command prints one line per difference and exits with status 1 if it finds
any.
