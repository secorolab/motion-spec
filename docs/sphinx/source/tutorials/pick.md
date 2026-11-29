# 1. Single-arm pick and place

**Goal:** take [example 01](../reference/examples.md#01-pick-and-place) from its
files to a verified run: read the model, look at its scene, generate, build,
run it under its acceptance test, and inspect the record.

The [quickstart](../quickstart.md) is the five-minute version of steps 5 to 8.
This page explains each step.

## Before you start

- The workspace is [installed](../setup.md) and its environment file sourced.
- ROS 2 is sourced, with `vision_msgs`,
  [`bdd_ros2_interfaces`](https://github.com/minhnh/bdd_ros2_interfaces) and,
  for step 7, [`bdd_exec_ros2`](https://github.com/minhnh/bdd_exec_ros2).

Copy the examples and name the model:

```bash
motion-spec examples
cd "$MOTION_SPEC_WS/src/ms-examples/01_pick_and_place"
MODEL="$PWD/pick_and_place.robmot"
```

## 1. The files

`pick_and_place.scene`, `pick_and_place.scenex`
: The world: a table, a cube, an arm with a gripper.

`pick_and_place.fsm`
: The states of the task and the events that move between them.

`pick_and_place.robmot`
: The motions, their constraints, controllers and monitors, and the deployment.
  It imports the two above; it is the file every command takes.

`robot.toml`
: Values of one deployment: the home pose, how the simulation runs.

`pick_and_place.bdd`, `pick_and_place.bddx`
: The acceptance test: what must be true of the cube afterwards.

[Anatomy of a model](../concepts/model.md) has the diagram of how they refer to
each other.

## 2. The model

### The scene

The `.scene` file names what exists:

```scene
agn set (ns=pps_agn) agents {
    agent arm1,
    agent gripper1
}
```

The `.scenex` file places it. The cube rests on the table, half a metre in
front of the arm:

```scenex
        body cube {
            frame cube_origin {
                pose cube_in_world {
                    wrt: <world_tree.world_body.world>
                    xyz: (0.50, 0.0, 0.76) m
```

and binds each agent to a simulation model:

```scenex
    agn <agents.arm1> {
        model kinova-mjc as mjcf {
            sys path = '~/.cache/mj_kdl_wrapper/assets/kinova_gen3/gen3.xml'
            map tree <kinova> to "base_link"
        }
```

The motion model uses the scene's names only: `<kinova.joint_3>`,
`<gripper.base.pinch>`, `<agents.arm1>`. More in [Scene](../concepts/scene.md).

### The skeleton of the motion model

Every `.robmot` file has the same blocks in the same order. This is example 01
with the contents left out:

```robmot
import "pick_and_place.fsm"                  // the state machine
import "pick_and_place.scenex"               // the scene
ns app = "https://secorolab.github.io/models/pick-and-place/"

exec-context (ns=app) pick-and-place-exec { ... }   // which scene, which platform, how fast

context (ns=app) shared {                    // quantities every motion uses
    world { ... }                            //   measured: poses, joint values
    spec  { ... }                            //   stated: constants, limits
}

ros (ns=app) { ... }                         // topics and actions it talks to
tolerances { ... }                           // how close counts as reached

guarded-motion (ns=app) pick {               // one per step of the task
    context { ... }                          //   quantities of this step
    when  { }                                //   what must hold before it starts
    while { ... }                            //   what is held while it runs
    until { ... }                            //   what ends it
}

constraint-handler (ns=app) handler-pick {   // one per motion
    handles: <pick>                          //   the motion it implements
    runs-in: <fsm.S_PICK>                    //   the state it is active in
    monitors    { ... }                      //   "done" becomes an event
    controllers { ... }                      //   an error becomes a command
    solvers     { ... }                      //   commands become joint torques
}
```

Example 01 has eleven motions and eleven handlers of this shape.

### One motion, end to end

Follow `pick`, which lowers the gripper onto the cube.

A measured quantity, from the shared context: the gripper's pinch frame relative
to the arm's base.

```robmot
        pose pose-ee-base {
            of:         <gripper.base.pinch>,
            wrt:        <kinova.base_link.base_link_origin>,
            as-seen-by: <kinova.base_link.base_link_origin>
        },
```

A constraint on it, in the motion's `while`: the height goes to the grasp
height.

```robmot
        lower-z:    keeping <shared.world.pose-ee-base>.position.z  equal to <spec.grasp-z> within <shared.spec.satisfied-band>,
```

A controller for that constraint, in the handler: it turns the height error into
a commanded acceleration.

```robmot
        pid ctrl-pick-lower-z    { constraint: <pick.lower-z>,    Kp: 12,  Ki: 5,  Kd: 15, decay: 0 },
```

The arm's solver, which turns the commands of all the motion's controllers into
joint torques. `handler-pick` reuses the one `handler-home` declares:

```robmot
        arm-solver: serial-chain {
            agent:     <agents.arm1>,
            algorithm: achd,
            limits {   torque: saturation { max: <shared.spec.arm-torque-limit> } }
        },
```

A stop condition, in the motion's `until`: the gripper is within 15 mm of the
cube.

```robmot
    until all {
        near-cube: distance between <shared.world.pose-ee-base> and <shared.world.pose-cube-base> less than <spec.grasp-reach>
    }
```

A monitor, in the handler: when the stop condition holds, it fires an event.

```robmot
        mon-pick-done: monitor <pick.until> {
            satisfied { trigger: event <fsm.E_GRASP_READY> }
        }
```

And in the `.fsm` file, the reaction to that event: go to the next state.

```fsm
        R_GRASP_READY {
            when: <pick_and_place_fsm_events.E_GRASP_READY>,
            do:   <T_PICK_GRASP>,
            fires { <pick_and_place_fsm_events.E_GRASP_ENTERED> }
        },
```

`S_GRASP` runs the next handler and motion. That is the whole mechanism; the
concept pages on [constraints](../concepts/constraints.md),
[control](../concepts/control.md) and
[coordination](../concepts/coordination.md) go deeper.

### The whole task

Each state runs one motion. In order:

1. `S_WAIT`, motion `wait`: hold the home pose until a goal arrives on the ROS
   action `/bdd/pickplace_bhv_server`.
2. `S_HOME`, `home`: hold the home pose until the gripper is open.
3. `S_PICK_ABOVE`, `pick-above`: follow a straight path to 0.26 m above the
   cube.
4. `S_PICK`, `pick`: lower onto the cube.
5. `S_GRASP`, `grasp-hold`: hold still while the gripper closes.
6. `S_LIFT`, `lift`: raise the cube.
7. `S_PLACE_ABOVE`, `place-above`: carry it to above the place spot.
8. `S_PLACE`, `place`: lower it.
9. `S_OPEN`, `open-grasp-hold`: hold still while the gripper opens, then answer
   the goal as succeeded.
10. `S_RETREAT`, `retreat`: move up and wait for the end of the scenario.
11. `S_DONE`: the end state. The program exits.

Two paths leave this line:

- **Recovery.** In `S_LIFT`, `S_PLACE_ABOVE` and `S_PLACE` a second monitor
  watches the distance between gripper and cube. Beyond 0.12 m the cube counts
  as lost and the state machine goes to `S_RECOVER`, which holds the arm where
  it is, answers the goal with `FALSE`, and ends.
- **Scenario end.** `S_RETREAT` ends when the acceptance test announces the end
  of its scenario, or after five seconds if nobody does.

The [state diagram](../concepts/coordination.md#the-state-machine-of-example-01)
shows all of it.

### The deployment

The first block of the `.robmot` file says where the model runs:

```robmot
exec-context (ns=app) pick-and-place-exec {
    runs-scene: <pick_and_place_scene_mjc>
    platform:   simulation { name: MuJoCo }
    config:     "robot.toml"
    timestep:   1.0 ms
}
```

`robot.toml` has the arm's start configuration and the home pose the model
reads:

```toml
[agents.arm1]
# Joint configuration a reset returns to [rad].
home = [0.0, 0.2618, 3.1416, -2.2689, 0.0, 0.9599, 1.5708]
```

## 3. Look at the scene

Before generating anything, compose the scene and check it is the world you
mean:

```bash
motion-spec view "$MODEL" --headless
```

After the simulator's own messages it lists every model instance with where it
is attached, then the cameras. Shortened:

```text
timestep: 0.001 s, floor at the anchor (z = 0.0 m)
instance: table /home/you/.cache/mj_kdl_wrapper/assets/table.xml @ world
       pos [0.0, 0.0, 0.72] quat [0.0, 0.0, 0.0, 1.0]
instance: cube /home/you/.cache/mj_kdl_wrapper/assets/cube.xml @ world
       pos [0.5, 0.0, 0.76] quat [0.0, 0.0, 0.0, 1.0]
instance: kinova /home/you/.cache/mj_kdl_wrapper/assets/kinova_gen3/gen3.xml @ table ElementKind.Site 'table_top'
       pos [0.0, 0.0, 0.0] quat [0.0, 0.0, 0.0, 1.0]
```

The cube is where the `.scenex` put it, and the arm stands on the table top.
Without `--headless` the same command opens the viewer, with the arm at its
`home`.

## 4. Generate

```bash
motion-spec gen "$MODEL"
GENERATION="$MOTION_SPEC_GEN/latest"
```

```text
info   generation .../generations/pick_and_place/20261129T001427065999Z
step   loading .../01_pick_and_place/pick_and_place.robmot
info   wrote .../generated/model/pick_and_place.ld.json
step   keeping sources in .../generated/source
step   checking 13 SHACL shape files
step   writing the IR
step   generating code in .../generated/code
step   recording provenance
done   generated .../generations/pick_and_place/20261129T001427065999Z
```

Each line is a stage: the model is parsed into an RDF graph, its files are
copied, the graph is checked, lowered to the intermediate representation, and
rendered as C++. A model with a mistake stops at `loading` or `checking`, with
the file and line. [Output files](../reference/output.md) lists what is written
where.

## 5. Build

```bash
motion-spec build "$GENERATION"
```

It configures and compiles `generated/code` with CMake and ends with:

```text
done   built .../generations/pick_and_place/<timestamp>/build/pick_and_place
```

The same lines are kept in `logs/console.log` of the generation.

## 6. Run

How a simulation runs is set in `robot.toml`, not on the command line. For a run
without a viewer, paced at real time, add to your copy:

```toml
[run]
headless = true
rtf = 1.0
```

The program reads this section when it starts, so no new generation is needed.
Then:

```bash
motion-spec run "$GENERATION" --run-id first
```

```text
step   running 20261129T001427065999Z
info   run directory .../runs/first
[fsm] state   https://secorolab.github.io/models/pick-and-place/fsm/S_START
[fsm] state   https://secorolab.github.io/models/pick-and-place/fsm/S_WAIT
```

The arm now holds its home pose in `S_WAIT`. It needs a goal.

## 7. The acceptance run

The goal comes from the test coordinator, which also judges the outcome. In a
second terminal, in the example's directory, list the test's two files for it:

```yaml
- path: "pick_and_place.bdd"
  format: "robbdd"
- path: "pick_and_place.bddx"
  format: "robbdd"
```

Save that as `models.yaml`, start the coordinator, and trigger it:

```bash
RUN="$MOTION_SPEC_GEN/latest/runs/first"
ros2 run bdd_exec_ros2 bdd_coordination_node --ros-args \
  -r __ns:=/bdd -r __node:=test_coordinator \
  -p event_topic:=/bdd/events -p graph_models:=models.yaml \
  -p use_sim_time:=true -p bhv_server_name:=/bdd/pickplace_bhv_server \
  -p prov_output_dir:="$RUN/acceptance" &
ros2 topic pub --once /bdd/start std_msgs/msg/Empty
```

What happens, seen in the run's terminal:

```text
[fsm] state   https://secorolab.github.io/models/pick-and-place/fsm/S_HOME
[fsm] event   https://secorolab.github.io/models/pick-and-place/fsm/E_PICK_ABOVE_READY
[fsm] state   https://secorolab.github.io/models/pick-and-place/fsm/S_PICK_ABOVE
[fsm] event   https://secorolab.github.io/models/pick-and-place/fsm/E_PICK_READY
[fsm] state   https://secorolab.github.io/models/pick-and-place/fsm/S_PICK
```

1. The coordinator sends the goal. `S_WAIT` ends and the arm starts.
2. The controller publishes the cube's and the gripper's pose, and the events
   the test names. The coordinator checks that the cube starts at the pick spot,
   is not dropped while carried, and ends at the place spot.
3. After the gripper opens, the goal is answered and the arm retreats. The
   coordinator watches the cube for two more seconds, then publishes
   `scenario-end`.
4. The controller's monitor on that message fires `E_SCENARIO_END`. The state
   machine reaches `S_DONE`, the program exits, and `run` prints
   `done   run .../runs/first`.

The coordinator's verdicts are in `acceptance/` of the run directory. Stop the
coordinator when the run has ended (`kill %1`).
[The acceptance test](../concepts/coordination.md#the-acceptance-test) explains
the test file and each message.

Without the coordinator, send the goal by hand. The run then ends through the
five-second timeout instead:

```bash
ros2 action send_goal /bdd/pickplace_bhv_server bdd_ros2_interfaces/action/Behaviour "{}"
```

## 8. Inspect the run

```bash
motion-spec replay "$RUN"
motion-spec replay --verify "$RUN"
motion-spec replay --jsonl "$RUN" > frames.jsonl
```

- The summary must say `final state S_DONE` and `dropped 0`.
- `--verify` must end with `run OK` and the number of frames.
- `frames.jsonl` has one line per control cycle.

Reaching `S_DONE` is not yet success: the recovery path ends there too.
[Inspect a run](inspect.md) shows how to read the states, events, errors and
limits out of the frames.

## 9. What to change next

- Halve `max-velocity` of `approach-profile` in the motion `pick-above`, run
  again, and compare the time spent in `S_PICK_ABOVE`. A changed model needs a
  new generation; `motion-spec run "$MODEL"` generates, builds and runs in one
  step.
- Give a state a second way out: [Connect a monitor to an event](monitor.md).
- React to a force: [Force and compliance](compliance.md).
- Drive two arms or a mobile base: [Two arms](dual.md),
  [Mobile base](mobile.md).
- Move to hardware: [Moving to a real robot](real.md).

Next: [Connect a monitor to an event](monitor.md).
