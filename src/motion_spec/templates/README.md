# templates

StringTemplate v4 (`.stg`) groups that motion-spec codegen renders into the generated C++
controller, its telemetry, and CMake.

Architecture, measurements and citations: `docs/sphinx/source/contributors/architecture.md`.

## Rules

**All target-language text is rendered here, and only here.** The IR is the interface:
`ir.json` is the complete template payload, written once by the generation pipeline, and codegen
hands it to StringTemplate without reading it — it never reshapes the payload, and no C++
fragment is assembled in Python.

**The view performs no operations.** StringTemplate is logic-less by design (Parr, WWW '04):
a template may test the *presence or absence* of a value, iterate, and dispatch. It may not
compute over data, compare data values, or assume types. A predicate over a collection is a
**query**, and a query is solved in `rdf_parser` — if a template wants `&&`, the IR is missing a
resolved collection.

**Imports are acyclic.** A shared group imports only shared groups; a cyclic import makes `stst`
recurse until it stack-overflows. Imports are relative to the importing file and precede the
rules.

**The backend is chosen by the root, not by dispatch.** Codegen renders every artifact through
`backend/<backend>/main.stg`. A root imports its backend's groups first and the entry groups
after; ST4 resolves a name against the root's imports in order, so the first definition wins.
A shared group calls a rule such as `solver-run-finalize` or `world-port-address` by its plain
name and gets the backend's definition; a shared default in a later import applies only where
the backend defines none.

**Dictionaries are not polymorphic.** ST4 binds a dictionary to the group that defines it, so a
table that differs per backend lives in the backend group, beside the rules it names.

**Multi-variant hooks dispatch through a dictionary with a `default`**, so only variants that
emit something need a rule.

**Sections the spec does not use are not rendered.** Runtime classes and overloads are gated on
`computation.uses` (controller kinds, operators, `CompositeError`), which `generate_ir` states.

## Layout

Folders follow the IR sections.

| folder | group | holds |
|---|---|---|
| `entry/` | `program.stg` | `main_source` (orchestration only), `algorithm_data_header` |
| | `robot.stg` | `robot_header`: `robot_io`, every resource's state and config reads, the world model's setup and wiring, and the setup, configure, read, write, step and shutdown functions; shared hook defaults |
| | `motion.stg` | `motion_header`, with the motion's FSM step function |
| | `telemetry.stg` | `frame_layout.h`, the frame-log and shared-memory writer, model samples |
| | `build.stg` | `cmake_project`, `robot_config.hpp` |
| | `runtime.stg` | `runtime_header`: the loop core, then each section's runtime the spec uses, and the run's sampling draws |
| `resources/` | `serial_chain.stg` | Vereshchagin/RNE solver state, init, run stages, outputs |
| | `world.stg` | the world model every chain reads its poses from |
| | `mobile_base.stg` | the hddc2b platform state and cycle (rendered into `robot.hpp`) and its runtime constants |
| `computation/` | `values.stg` | access expressions, data members, saturation, lookups |
| | `functions.stg` | function library: trajectories, geometry, expression operators |
| | `controllers.stg` | controller classes, state, tuning, per-tick call |
| | `monitors.stg` | conditions, edges, flags |
| | `poses.stg` | pose composition: rotation, position, deltas |
| `coordination/` | `fsm.stg` | `coordination_header`: FSM dispatch, state tracking, event recording; per-state step functions |
| | `motion.stg` | schedules, motion cycle, chain and device members |
| `communication/` | `ros.stg` | `ros_header`: the ROS node, executor, publishers, per-cycle tick, shutdown |
| `backend/mj_kdl/` | `main.stg` | root: imports `robot.stg`, then the entry groups |
| | `robot.stg` | MuJoCo+KDL robot, camera, simulated mobile base |
| `backend/robif2b/` | `main.stg` | root: imports `robot.stg`, `kelo.stg`, then the entry groups |
| | `robot.stg` | robif2b robot; imports `devices.stg` |
| | `devices.stg` | a chain's devices: their names and calls |
| | `kelo.stg` | the KELO drives of a mobile base: their name and calls |
| | `*.hpp` | what each device does; copied beside the generated code |
