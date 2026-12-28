# Architecture

How a model becomes a C++ program: the stages, the code behind each, and the
two interfaces between them. Paths are relative to `src/motion_spec/` in the
motion-spec repository.

## The pipeline

```{graphviz}
:alt: Stages in order: parse, check, lower to the IR, render templates, record provenance; then build and run.

digraph pipeline {
  rankdir=TB;
  graph [bgcolor="white", pad=0.2, nodesep=0.3, ranksep=0.3];
  node [shape=box, style=rounded, fontname="sans-serif", fontsize=11, margin="0.18,0.08"];
  edge [fontname="sans-serif", fontsize=10];
  parse  [label="Parse the model\nmotion-spec-dsl, scene-dsl, coord-dsl"];
  check  [label="Check the RDF graph\nSHACL shapes"];
  lower  [label="Lower to the IR\nrdf_parser/"];
  render [label="Render the code\ntemplates/ with StringTemplate"];
  prov   [label="Record provenance"];
  build  [label="Build\nCMake"];
  run    [label="Run and record\nruns/"];
  parse -> check [label=" RDF dataset"];
  check -> lower;
  lower -> render [label=" ir.json"];
  render -> prov [label=" generated/code"];
  prov -> build -> run;
}
```

1. **Command.** `cli.py`, `gen`, creates the generation directory and calls
   `generation/pipeline.py:generate_model`.
2. **Parse.** `load_model` parses the `.robmot` with textX and calls
   `motion_spec_dsl.gens.model_dataset`, which returns an RDF dataset without
   writing it. The imported `.scenex` and `.fsm` files become named graphs in
   it, each recorded in its tool's bundle.
3. **Keep the sources** in `generated/source/`. The dataset, with every graph
   and bundle the later steps add, is written once at the end as
   `generated/provenance/generation.ld.json`.
4. **Check** the dataset against every SHACL shape file it names. This always
   runs.
5. **Lower.** `rdf_parser/ir.py:generate_ir` turns the graph into the IR.
   `generation/artifacts.py` adds the frame layout and the frame log header.
   The result is `generated/model/ir.json`.
6. **Render**, for stage `code`. `generation/codegen.py` writes the frame log
   contract, runs `protoc`, and renders each output file with one `stst` call.
   scene-dsl writes the kinematic chains and coord-dsl the state machine.
7. **Record provenance** in `generated/provenance/`.
8. **Build.** `build_generation` configures and compiles `generated/code` with
   CMake.

motion-spec does not define or parse the modelling language. That is
motion-spec-dsl; the RDF dataset is the boundary between the two.

## Lowering: `rdf_parser/`

`ir.py` is one forward pass and holds no logic of its own. Reading it from top
to bottom is reading the data flow. Each other module owns one concern:

`model.py`
: The loaded graph, identifiers, and a cache for readers.

`operations.py`
: The operations a model implies, the function blocks, and the order they run
  in.

`quantities.py`, `views.py`
: What every quantity, pose and frame is, and what each motion reads.

`data_access.py`
: Which function writes and reads each value, and when.

`constraint_handler.py`
: Controllers: from an authored controller to one control law per axis.

`agents.py`, `devices.py`, `runtime.py`, `mobile_base.py`
: Agents, devices, sensors, kinematic chains, solver records, and what running
  them needs. `devices.py` holds what only a device's vendor knows of it.

`scene.py`, `deployment.py`
: The scene as stated; the platform, backend, robot configuration and start
  poses.

`coordination.py`, `fsm.py`
: Handlers, motions, their schedules and monitors; the wiring of monitors to
  the state machine.

`perturbations.py`, `sampling.py`
: Simulated disturbances; values drawn at start.

`communication.py`, `ros_messages.py`
: The frame log's content; the ROS interface and the shape of its messages.

Each module checks what it reads at the moment it reads it. There is no
separate validation pass over the IR.

## Interface 1: the IR

`ir.json` describes the program without any C++ in it. It is sectioned:

`configuration`
: Fixed for the run: control period, backend, platform, start poses.

`resources`
: What the program commands: robots by kind, the world model and its ports.

`composition`
: The scene, and what is sampled.

`computation`
: Values (`data`), function blocks (`functions`), who reads and writes what
  (`data_access`), views.

`coordination`
: The motions with their schedules, the state machine, disturbances.

`communication`
: The frame log layout and the ROS interface.

A key that does not apply is absent, not empty. Templates can only test whether
a value is present, so absence is what they branch on.

## Rendering: `templates/`

The templates are [StringTemplate 4](https://www.stringtemplate.org/) groups.
All C++ text lives in them and nowhere else. A template may test presence,
iterate and dispatch; it may not compute. Anything that needs a computation is
resolved in `rdf_parser/` first and handed over as data.

The folders follow the IR sections: `entry/`, `resources/`, `computation/`,
`coordination/`, `communication/`, `backend/`. Every file is rendered through
its backend's root, `backend/<name>/main.stg`, which imports the backend's
groups before the shared ones. A shared template calls a rule by its plain name
and gets the backend's definition.

Which entry template writes which file:

`entry/program.stg`
: `main.cpp`, `headers/algorithm_data.hpp`

`entry/robot.stg`
: `headers/robot.hpp`, every robot input and output; `backend/<name>/robot.stg`
  (and for robif2b `devices.stg`) and `resources/mobile_base.stg`
  fill its parts

`coordination/fsm.stg`
: `headers/coordination.hpp`

`communication/ros.stg`
: `headers/ros.hpp`

`entry/motion.stg`
: `headers/<handler>.hpp`, one per handler

`entry/runtime.stg`
: `headers/runtime.hpp`

`computation/controllers.stg`
: `headers/controllers.hpp`

`entry/telemetry.stg`
: `telemetry.hpp`, `telemetry_model.hpp`, `frame_layout.h`

`entry/build.stg`
: `CMakeLists.txt`, `robot_config.hpp`

`entry/config_check.stg`
: `check_config.py`, on hardware

Two files come from the other tools' own templates: `headers/<scene>.kdl.hpp`,
the kinematic chains, from scene-dsl, and `<fsm>.hpp`, the state machine, from
coord-dsl.

`templates/README.md` states the template rules in full.

## Interface 2: the frame log contract

`generated/contract/frame_log_header.pb` is what every reader of a run needs:
the names behind every index in a frame. The generated program embeds it at the
start of each log, and `telemetry/frame_log_pb.py` decodes logs with it. The
message definitions are in `telemetry/frame_log.proto`.

## The generated program

`main.cpp` sets up the platform, the solvers and the state machine, then runs
the [control cycle](../concepts/coordination.md#one-control-cycle). Each
handler's header has four functions the cycle calls in order: `update_`,
`monitor_until_`, `control_` and `apply_`.

Every value the program computes is a member of one struct, `algorithm_data`,
and corresponds to one entry of `computation.data` in the IR.

## After generation

`runs/runner.py`
: Runs a program and records the run.

`runs/provenance.py`, `runs/memory.py`
: Write the run's provenance.

`runs/replay.py`, `runs/verify.py`
: Summarize and verify a recorded run.

`runs/control.py`
: The shared-memory block for pause, step and speed.

`cli.py`
: The commands. An installed package adds one with an entry point in the group
  `motion_spec.commands` that names a click command, as the
  [dashboard](https://github.com/secorolab/motion-spec-dashboard) does.

`setup.py`, `health.py`, `config.py`
: Workspace installation, checks and settings.

Next: [Adding a backend](backend.md).
