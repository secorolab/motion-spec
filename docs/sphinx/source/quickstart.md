# Quickstart

Generate, build, run and inspect [example 01](reference/examples.md#01-pick-and-place): an arm picks a cube off a table and
places it beside itself, in MuJoCo.

## Before you start

- The workspace is [installed](setup.md) and its environment file is sourced.
- `motion-spec health --target mujoco` reports nothing `MISSING`.
- ROS 2 is sourced, with the `vision_msgs` and
  [`bdd_ros2_interfaces`](https://github.com/minhnh/bdd_ros2_interfaces)
  packages. Every simulated example publishes and serves ROS interfaces from
  them.

## 1. Pick the model

```bash
motion-spec examples
MODEL="$MOTION_SPEC_WS/src/ms-examples/01_pick_and_place/pick_and_place.robmot"
```

The directory holds the motion model (`.robmot`), the state machine (`.fsm`),
the scene (`.scene`, `.scenex`) and the robot configuration (`robot.toml`).

## 2. Generate

```bash
motion-spec gen "$MODEL"
GENERATION="$MOTION_SPEC_GEN/latest"
```

`gen` writes a new **generation**: a timestamped directory under
`$MOTION_SPEC_GEN` with a copy of the model files, the RDF graph, the
intermediate representation and the C++ project. Its last line of output is the
directory, and `$MOTION_SPEC_GEN/latest` points at it.

## 3. Build

```bash
motion-spec build "$GENERATION"
```

This compiles `generated/code/` into `build/`. A generation is built once and
can then be run any number of times.

## 4. Run

```bash
motion-spec run "$GENERATION" --run-id first
```

The MuJoCo viewer opens and the arm holds its home pose. [Example 01](reference/examples.md#01-pick-and-place) waits for a
goal on its ROS action server before it moves. Send one from a second terminal:

```bash
ros2 action send_goal /bdd/pickplace_bhv_server bdd_ros2_interfaces/action/Behaviour "{}"
```

The arm moves above the cube, lowers, grasps, lifts, carries, places and
retreats. About five seconds after the retreat the state machine reaches its
end state and the program exits. [Tutorial 1](tutorials/pick.md) explains why.

## 5. Inspect

```bash
motion-spec replay "$GENERATION/runs/first"
```

It prints the log and run paths, then a summary. This one is from a recorded
run of [example 01](reference/examples.md#01-pick-and-place); your numbers will differ:

```text
frames      24202
schema      2769ab183a4ad0ff
final state S_DONE
log health  attempted 24202 written 24202 dropped 0
period[ms]  mean 1.001 max 4.978
compute[us] mean 0.6 max 24.4
```

`final state S_DONE` says the state machine finished. `period` is the measured
control period against the 1 ms the model asks for. `compute` is the time a
cycle spends computing; this recording is older and measured only part of it,
so expect a larger number. [Inspect a
run](tutorials/inspect.md) goes further.

## The short form

`run` accepts the model directly. It then generates, builds and runs in one
step:

```bash
motion-spec run "$MODEL" --run-id first
```

To run the newest generation again without naming it:

```bash
motion-spec rerun --run-id second
```

Next: [Single-arm pick and place](tutorials/pick.md).
