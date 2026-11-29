# Command reference

```text
motion-spec [--version] [--help] COMMAND [ARGS]...
```

Every command accepts `--help`. A `GENERATION` is a generation directory; a
`RUN` is a directory under its `runs/`. See [Output files](output.md).

## Model to program

### `gen`

```text
motion-spec gen [--name TEXT] [-v] [ir|code] MODEL
```

Generates from a `.robmot` model. `code`, the default stage, writes the RDF
graph, the intermediate representation and the C++ project. `ir` stops after the
intermediate representation; such a generation cannot be built.

`--name TEXT`
: Directory name under the generation root. Default: the model's file stem.

`-v`, `--verbose`
: Also show each file written, shape file checked and command run.

### `build`

```text
motion-spec build [--prefix DIR]... [-j N] [--env FILE | --no-env] [-v] GENERATION
```

Configures and compiles `GENERATION/generated/code` into `GENERATION/build`.

`--prefix DIR`
: Additional CMake package prefix. Repeatable.

`-j`, `--jobs N`
: Parallel compile jobs.

### `run`

```text
motion-spec run [OPTIONS] INPUT
```

`INPUT` is a `.robmot` model, which is generated and built first, or a built
generation. Each call creates a new run directory.

`--run-id TEXT`
: Name of the run directory. Default: `run-<timestamp>`.

`--name TEXT`, `--prefix DIR`, `-j N`
: As for `gen` and `build`. `--name` needs a `.robmot` input.

`--cwd DIR`
: Working directory of the program. Scene assets with relative paths resolve
  against it.

`--record CAMERA`
: Record this camera to MP4 beside the log. Repeatable.

`--no-log`
: Write no frame log. The run cannot be replayed.

`--env FILE`, `--no-env`, `-v`
: As for `build`.

How a simulation runs (viewer or headless, how many cycles, how fast) is set in
the `[run]` section of the [robot configuration](robot-config.md), not on the
command line.

### `rerun`

```text
motion-spec rerun [--run-id TEXT] [--cwd DIR] [--record CAMERA]... [--no-log] [--env FILE | --no-env] [GENERATION]
```

`run` for the generation `latest` points at, or for the one named. Generates and
builds nothing.

## A run in progress

### `control`

```text
motion-spec control RUN {pause|resume|step|speed|status} [VALUE]
```

Simulated runs only.

- `pause`, `resume`: stop and continue the loop.
- `step [N]`: advance a paused run by N cycles, 1 by default.
- `speed X`: pace the simulation at X times real time, 0.1 to 10.
- `status`: report whether the run is paused and at what speed.

### `cancel`

```text
motion-spec cancel RUN
```

Asks the run to stop. The `run` process that owns it terminates the program and
records the run as canceled.

## Recorded results

### `replay`

```text
motion-spec replay [--jsonl | --verify] LOG
```

`LOG` is a run directory or its frame log. Without options, prints a summary.

`--jsonl`
: Print every frame as one JSON object per line.

`--verify`
: Check the run: every file its provenance records, the log against the
  generation's contract, and the number of frames against what the writer
  reported. Exit status 1 on any problem.

[Inspect a run](../tutorials/inspect.md) shows all three.

### `compare`

```text
motion-spec compare GEN_A GEN_B
```

Tells whether two generations came from the same input with the same tools: the
same model graph, the same input files by hash, and the same package versions
and revisions. Prints one line per difference and exits with status 1 if there
is any.

### `check`

```text
motion-spec check DOCUMENT
```

Validates a generation's document (`generated/provenance/generation.ld.json`) against the SHACL
shapes it names. `gen` runs the same check on every generation.

### `dashboard`

```text
motion-spec dashboard [OPTIONS]
```

Serves the [dashboard](dashboard.md).

`--port INTEGER`
: Port to serve on. Default 8080.

`--logs DIR`
: Generation root to browse. Default `$MOTION_SPEC_GEN`.

`--sources DIR`
: Model source root. Default: the parent of the generation root.

`-b`, `--background`
: Serve detached and return.

`-k`, `--kill`
: Stop a dashboard already serving, on `--port` if given.

`-r`, `--restart`
: Stop whatever is serving, then serve again.

`--log-file FILE`
: Where `--background` writes output. Default `dashboard.log` in the generation
  root.

`--env FILE`, `--no-env`
: As for `build`.

## Workspace

### `setup`

```text
motion-spec setup [OPTIONS] [REPOSITORIES]...
```

Installs what the manifests list. `REPOSITORIES` narrows the run to those
entries, by manifest path or by name.

`--workspace DIR`
: Workspace to install into. Default `$MOTION_SPEC_WS`.

`--dev`
: Install the Python packages editable.

`--real`
: Also install `motion_spec.real.repos`.

`--ros`, `--no-ros`
: Build the CMake packages with colcon, or not. Overrides `[ros] workspace`.

`--force`
: Rebuild even when a package is already installed, from a cleared CMake cache.

`--clean`
: Move the workspace's build, install and log trees and its environment files
  to the trash, then exit.

`--build-type TEXT`
: `CMAKE_BUILD_TYPE`. Default `RelWithDebInfo`.

`-j`, `--jobs N`
: Compilers to run at once.

### `health`

```text
motion-spec health [--profile PROFILE] [--target TARGET] [--env FILE | --no-env]
```

`--profile`
: One of `base`, `telemetry`, `dsl`, `codegen`, `ros`, `build`, `runtime`,
  `all`. Default `all`.

`--target`
: `mujoco` or `robif2b`. Default: both.

### `config`

```text
motion-spec config [--init] [--workspace DIR]
```

Prints the workspace settings and where each came from. `--init` writes a
commented sample file instead.

### `install`

```text
motion-spec install {all|dashboard|dev|docs|replay|test}...
```

Installs [optional Python features](workspace.md#optional-python-features).

### `examples`

```text
motion-spec examples [--into DIR]
```

Copies the example models into `WORKSPACE/src/ms-examples`, or `DIR`. Existing
files are kept.

### `view`

```text
motion-spec view [--target TARGET] [--headless] MODEL
```

Composes the scene of a `.robmot` `MODEL` in a simulator and opens the viewer,
without generating anything. The model states what composing needs: the
timestep, the gravity field and the robot configuration, whose `home` puts each
driven chain at its start pose.

`--target TARGET`
: The simulator to compose in; default `mujoco`.

`--headless`
: Compose and describe the scene; open no viewer.

## `--env` and `--no-env`

`build`, `run`, `rerun`, `dashboard` and `health` source an
[environment file](workspace.md#environment-file) before they work.

`--env FILE`
: The file to source.

`--no-env`
: Source nothing; inherit the current shell.
