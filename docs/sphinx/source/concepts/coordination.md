# Coordination

Coordination decides which motion runs when. Three parts do it together:

- the **state machine** has one current state, and each state runs one motion;
- **monitors** watch constraints and produce **events**;
- an event makes the state machine take a transition to the next state.

## The state machine of example 01

This is the state machine of
[example 01](../reference/examples.md#01-pick-and-place). Each box is a state
with the motion that runs in it. Each arrow is a transition
with the event that triggers it.

```{graphviz}
:alt: States from S_START through S_WAIT, S_HOME, S_PICK_ABOVE, S_PICK, S_GRASP, S_LIFT, S_PLACE_ABOVE, S_PLACE, S_OPEN and S_RETREAT to S_DONE, with a branch from the three transport states to S_RECOVER.

digraph fsm {
  rankdir=TB;
  graph [bgcolor="white", pad=0.2, nodesep=0.5, ranksep=0.32];
  node [shape=box, style=rounded, fontname="sans-serif", fontsize=11, margin="0.16,0.07"];
  edge [fontname="sans-serif", fontsize=10];

  S_START       [label="S_START"];
  S_WAIT        [label="S_WAIT\nwait"];
  S_HOME        [label="S_HOME\nhome"];
  S_PICK_ABOVE  [label="S_PICK_ABOVE\npick-above"];
  S_PICK        [label="S_PICK\npick"];
  S_GRASP       [label="S_GRASP\ngrasp-hold"];
  S_LIFT        [label="S_LIFT\nlift"];
  S_PLACE_ABOVE [label="S_PLACE_ABOVE\nplace-above"];
  S_PLACE       [label="S_PLACE\nplace"];
  S_OPEN        [label="S_OPEN\nopen-grasp-hold"];
  S_RETREAT     [label="S_RETREAT\nretreat"];
  S_DONE        [label="S_DONE", peripheries=2];
  S_RECOVER     [label="S_RECOVER\nrecover"];

  S_START -> S_WAIT [label=" E_STEP", weight=20];
  S_WAIT -> S_HOME [label=" E_GOAL", weight=20];
  S_HOME -> S_PICK_ABOVE [label=" E_PICK_ABOVE_READY", weight=20];
  S_PICK_ABOVE -> S_PICK [label=" E_PICK_READY", weight=20];
  S_PICK -> S_GRASP [label=" E_GRASP_READY", weight=20];
  S_GRASP -> S_LIFT [label=" E_LIFT_READY", weight=20];
  S_LIFT -> S_PLACE_ABOVE [label=" E_PLACE_ABOVE_READY", weight=20];
  S_PLACE_ABOVE -> S_PLACE [label=" E_PLACE_READY", weight=20];
  S_PLACE -> S_OPEN [label=" E_OPEN_READY", weight=20];
  S_OPEN -> S_RETREAT [label=" E_RETREAT_READY", weight=20];
  S_RETREAT -> S_DONE [label=" E_SCENARIO_END\n E_SCENARIO_END_TIMEOUT", weight=20];

  S_LIFT -> S_RECOVER [label="E_GRASP_LOST_LIFT", weight=0];
  S_PLACE_ABOVE -> S_RECOVER [label="E_GRASP_LOST_PLACE_ABOVE", weight=0];
  S_PLACE -> S_RECOVER [label="E_GRASP_LOST_PLACE", weight=0];
  S_RECOVER -> S_DONE [label="E_RECOVER", weight=0];
  { rank=same; S_OPEN; S_RECOVER; }
}
```

The left column is the task. The branch to `S_RECOVER` is taken when the cube is
lost while it is carried.

## The state machine file

The `.fsm` file is written in
[coord-dsl](https://github.com/secorolab/coord-dsl). It declares the events:

```fsm
evt loop (ns=fsm) pick_and_place_fsm_events {
    evt E_STEP,
    evt E_GOAL,
    evt E_PICK_ABOVE_READY,
```

the states, with where to start and where to end:

```fsm
    start: <S_START>
    end:   <S_DONE>
```

the transitions:

```fsm
        T_PICK_ABOVE_PICK     { from: <S_PICK_ABOVE>,  to: <S_PICK> },
```

and the reactions, which say which event takes which transition:

```fsm
        R_PICK_READY {
            when: <pick_and_place_fsm_events.E_PICK_READY>,
            do:   <T_PICK_ABOVE_PICK>,
            fires { <pick_and_place_fsm_events.E_PICK_ENTERED> }
        },
```

A reaction can fire further events as it takes its transition. Here it
announces that `S_PICK` was entered.

## A state runs a motion

The state machine knows nothing about motions. A
[constraint handler](control.md) makes the link:

```robmot
constraint-handler (ns=app) handler-pick-above {
    handles: <pick-above>
    runs-in: <fsm.S_PICK_ABOVE>
```

While the state machine is in `S_PICK_ABOVE`, the handler's controllers, solvers
and monitors run every cycle. In any other state they do not run at all.

## Monitors produce events

A monitor watches a condition and acts when it holds:

```robmot
        mon-pick-above-done: monitor <pick-above.until> {
            satisfied {
                trigger: event <fsm.E_PICK_READY>,
                publish: events { <fsm.E_PICK_READY> } to <ros.publishers.bdd-events>
            }
        },
```

### What a monitor can watch

`<motion.until>`, `<motion.when>`
: The whole section, combined by its `any` or `all`.

`<motion.constraint>`
: One constraint or one named group. `lift` uses this to tell success from
  failure:

```robmot
        mon-lift-done: monitor <lift.lifted> {
            satisfied { trigger: event <fsm.E_PLACE_ABOVE_READY> }
        },
        mon-lift-grasp-lost: monitor <lift.grasp-lost> {
            satisfied { trigger: event <fsm.E_GRASP_LOST_LIFT> }
        }
```

A ROS action goal or a ROS message
: See [ROS](communication.md#monitors-on-ros).

### What a monitor can do

Each cycle a monitor is either `satisfied` or `violated`. The actions go in the
block of the state they belong to.

`trigger: event <E>`
: Fire the event once, in the cycle the monitor becomes satisfied. It fires
  again only after the monitor was violated in between.

`satisfied for 0.2 s { ... }`
: Fire only after the condition has held without interruption for that long.
  `grasp-hold` uses it: the gripper must stay in the grasp range for 0.2 s, not
  just pass through it.

`flag: NAME`
: Record the verdict every cycle and fire nothing. `pick-above` uses it to
  record whether the arm is advancing along its path.

`hold: <motion>`
: In `violated`: the fallback motion of a [`when` gate](motions.md#preconditions).

`publish`, `result`
: Send a ROS message or answer a ROS action. See
  [ROS](communication.md).

## Events on entry

A motion often needs values from the moment it starts: where the gripper is,
where the cube is. Those are [snapshots](quantities.md#snapshots) on the event
its state's reaction fires:

```robmot
            length grasp-x = snapshot of <shared.world.pose-cube-base>.position.x on event <fsm.E_PICK_ENTERED>,
```

The chain for one hand-over, from `pick-above` to `pick`:

1. In `S_PICK_ABOVE`, the TCP comes within 0.01 m of the goal. The `until` of
   `pick-above` is satisfied and `mon-pick-above-done` fires `E_PICK_READY`.
2. The state machine reacts with `R_PICK_READY`: it takes `T_PICK_ABOVE_PICK`
   and fires `E_PICK_ENTERED`.
3. In `S_PICK`, the first cycle of `pick` sees `E_PICK_ENTERED` and takes the
   snapshots `grasp-x` and `grasp-y`.

The hand-over takes two control cycles. These are the events of two successive
frames of a recorded run, printed with the query in
[Inspect a run](../tutorials/inspect.md#which-events-fired):

```text
{"t":10.847,"fsm_state":3,"events":[3]}
{"t":10.848,"fsm_state":4,"events":[16]}
```

Event 3 is `E_PICK_READY` and state 4 is `S_PICK`. Event 16 is `E_PICK_ENTERED`
in that recording, which was made with an earlier version of the model; in the
shipped model it has index 17.

## One control cycle

Every cycle does the same things in the same order:

1. Read the clock and measure how long the last cycle took.
2. Stop if the state machine is in its end state.
3. Read every sensor, update the world model, and compute every measured
   quantity.
4. Run the motion of the current state: snapshots, `until` monitors,
   controllers, solver.
5. Publish ROS messages.
6. Hand the commands to the platform: the simulator advances one step, or the
   devices are written.
7. Step the state machine: it reacts to the events of the previous cycle and
   may change state. The events produced in this cycle become visible to the
   next one.
8. Record the [frame](telemetry.md).
9. Wait for the next period; see [Control loop timing](loop-timing.md).

All sensors are read once, in step 3, before any motion runs. Two arms in one
model therefore see the same instant.

## Start and end

Start
: The state machine starts in `S_START`. The program produces the event the
  exec-context names as its `tick`, here `E_STEP`, every cycle, and the first
  one moves it to `S_WAIT`. There the arm holds its home
  pose until a goal arrives on the ROS action server; a monitor turns the goal
  into `E_GOAL`.

End
: When the state machine reaches the state named by `end:`, the control loop
  stops and the program exits. In simulation, closing the viewer ends it too.

## The acceptance test

[Example 01](../reference/examples.md#01-pick-and-place) ships a test of its own outcome, written in
[bdd-dsl](https://github.com/minhnh/bdd-dsl). It states what must be true of the
world, not how the robot moves:

```bdd
    Then:
        (
            object-held: holds(
                pred(
                    '"{rob}" does not drop "{obj}"',
                    rob=<robot>, obj=<target-object>
                ),
                from <E_LIFT_READY> until <E_PLACE_READY>
            )
            and
            object-at-place: holds(
                <target-object> is located at <place-workspace>,
                after <E_RETREAT_READY>
            )
        )
```

The time windows are bounded by events of the state machine. A separate program,
the test coordinator of
[bdd_exec_ros2](https://github.com/minhnh/bdd_exec_ros2), runs the test against
the controller over ROS:

1. The coordinator sends a goal to `/bdd/pickplace_bhv_server`. In the
   controller, `mon-goal` fires `E_GOAL` and the task starts.
2. The controller publishes the poses of the cube, the two workspaces and the
   gripper at 50 Hz. The coordinator evaluates the test's clauses from them.
3. Monitors publish the events the test names (`E_PICK_READY`, `E_LIFT_READY`,
   `E_PLACE_READY`, `E_RETREAT_READY`) on `/bdd/events` as they fire. They open
   and close the time windows.
4. When the gripper has let go, `mon-open-done` answers the goal as succeeded.
   The arm retreats, and the controller keeps running in `S_RETREAT` so the
   coordinator can watch the cube for two more seconds.
5. The coordinator publishes the event `scenario-end` on `/bdd/events`.
   `mon-scenario-end` turns it into `E_SCENARIO_END` and the state machine
   reaches `S_DONE`.

The last step in the model:

```robmot
        mon-scenario-end: monitor <ros.subscribers.bdd-scenario-events> where uri = <acc.scenario-end> {
            satisfied { trigger: event <fsm.E_SCENARIO_END> }
        },
```

If no coordinator is listening, the state would never end. A timeout guards it:

```robmot
        scenario-end-timed-out: elapsed greater than <spec.scenario-end-timeout>
```

After five seconds in `S_RETREAT`, `mon-scenario-end-timeout` fires
`E_SCENARIO_END_TIMEOUT`, which also leads to `S_DONE`. This is why the
[quickstart](../quickstart.md) run ends by itself.

### Run it

With the controller running (`motion-spec run`), start the coordinator on the
example's `.bdd` and `.bddx` files and trigger it. `models.yaml` lists the two
files, each as `- path: "<file>"` with `format: "robbdd"`:

```bash
ros2 run bdd_exec_ros2 bdd_coordination_node --ros-args \
  -r __ns:=/bdd -r __node:=test_coordinator \
  -p event_topic:=/bdd/events -p graph_models:=models.yaml \
  -p use_sim_time:=true -p bhv_server_name:=/bdd/pickplace_bhv_server \
  -p prov_output_dir:="$RUN/acceptance"
ros2 topic pub --once /bdd/start std_msgs/msg/Empty
```

The coordinator writes its verdicts to `acceptance/` in the run directory, and
the run's provenance links to them. These two commands are the ones this
workspace uses for its acceptance runs; they were not run again for this page.

Next: [ROS topics and actions](communication.md).
