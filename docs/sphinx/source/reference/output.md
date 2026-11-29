# Output files

Every file `gen`, `build` and `run` write. For what the files mean, see
[Generations and runs](../concepts/runs.md).

## Generation root

```text
$MOTION_SPEC_GEN/
  <name>/<timestamp>/       one generation
  latest -> <name>/<timestamp>
```

`<name>` is the model's file stem, or `--name`. `<timestamp>` is UTC, such as
`20261128T233830185232Z`. `latest` is a symlink that `gen` and `run MODEL` point
at the generation they create.

## Generation

This is [example 01](examples.md#01-pick-and-place) after `motion-spec gen` and `motion-spec build`:

```text
pick_and_place/20261128T233830185232Z/
  motion-spec.config.toml           copy of the workspace settings
  generated/
    source/                         the model files as they were read
      01_pick_and_place/pick_and_place.robmot
      01_pick_and_place/pick_and_place.fsm
      01_pick_and_place/pick_and_place.scene
      01_pick_and_place/pick_and_place.scenex
      common/kinova_ft_2f85.scenex
      common/wrist_ft.scenex
      scene_dsl/robots/kinova_gen3_7dof.ktree
      scene_dsl/robots/robotiq_2f85.ktree
    model/
      pick_and_place.ld.json        the model as one RDF dataset (JSON-LD)
      ir.json                       intermediate representation
    code/
      main.cpp                      the control loop
      CMakeLists.txt
      pick_and_place_fsm.hpp        state machine, from coord-dsl
      robot_config.hpp              reader for the robot configuration
      telemetry.hpp                 frame log writer
      telemetry_model.hpp           what each frame samples
      frame_layout.h                frame layout
      frame_log.pb.h, frame_log.pb.cc
      headers/
        runtime.hpp                 pacing, path and monitor helpers
        controllers.hpp             controller types
        algorithm_data.hpp          every value the program computes
        handler_<name>.hpp          one per constraint handler
        pick_and_place.kdl.hpp      kinematic chains, from scene-dsl
    contract/
      frame_log_header.pb           how to decode this generation's frame logs
    provenance/
      generation.ld.json            who generated what, from which inputs
      derived.ld.json               what the generator derived, and from what
  build/                            CMake build tree and the program
  logs/console.log                  what gen and build printed
  runs/<run-id>/                    one directory per run
```

`gen ir` writes `source/`, `model/`, `provenance/` and `logs/` only.

On hardware, `code/` also holds `device_io.hpp` and `check_config.py`, which
checks the robot configuration before the program starts.

## Run

```text
runs/<run-id>/
  logs/
    frame_log.pb.zst                frame log, compressed when the program exits
    console.log                     what the program printed
    <camera>.mp4                    with --record
  files/
    robot.toml                      the robot configuration this run used
    environment.<shell>             the environment file this run used
  provenance/
    <run-id>.ld.json                state, verdict, host, files used and written
    memory.ld.json                  states visited, events, values in effect
  bag/                              with [rosbag] in the robot configuration
  acceptance/                       written by an acceptance test coordinator
```

While a run is in progress the frame log is `logs/frame_log.pb`. A run made with
`--no-log` has no frame log and no `memory.ld.json`.

Files ending in `.ld.json` are JSON-LD: load them as RDF, not as plain JSON.
