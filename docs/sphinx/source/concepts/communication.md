# ROS topics and actions

A model talks to other programs over ROS 2: it can publish values and events,
serve an action, react to messages, and call an action. Everything it talks to
is declared once, in a `ros` block.

## The `ros` block

[Example 01](../reference/examples.md#01-pick-and-place) declares two publishers, one subscriber, one action server and one
standing publication:

```robmot
ros (ns=app) {
    publishers {
        bdd-events: topic "/bdd/events" message "bdd_ros2_interfaces/msg/Event",
        scene-poses: topic "/sim/ground_truth/recognized_objects" message "vision_msgs/msg/Detection3DArray",
    },
    subscribers {
        bdd-scenario-events: topic "/bdd/events" message "bdd_ros2_interfaces/msg/Event",
    },
    action-servers {
        pick-place-bhv: action "/bdd/pickplace_bhv_server" type "bdd_ros2_interfaces/action/Behaviour",
    },
    always {
        publish at 50.0 Hz to <ros.publishers.scene-poses> with {
            <objects.cube>: <shared.world.pose-cube-base>,
            <workspaces.pick_ws>: <shared.world.pose-pick-spot-base>,
            <workspaces.place_ws>: <shared.world.pose-place-spot-base>,
            <agents.arm1>: <shared.world.pose-ee-base>,
        },
    }
}
```

The groups are `publishers`, `subscribers`, `action-clients`, `action-servers`
and `always`. All are optional. An entry is referred to by its group:
`<ros.publishers.bdd-events>`.

The message and action types must be installed in the ROS environment when the
model is generated: the generator reads their fields.

## Publish all the time

An entry in `always` publishes measured quantities at a fixed rate for as long
as the program runs, whatever the state:

- `with <quantity>` publishes one quantity;
- `with { <subject>: <quantity>, ... }` publishes several in one message, each
  tagged with the scene element it describes.

## Publish from a monitor

A monitor can publish when its condition holds. Example 01 announces events:

```robmot
                publish: events { <fsm.E_PICK_READY> } to <ros.publishers.bdd-events>
```

One message goes out per occurrence of the event, carrying the event's
identifier.

Two more forms state message fields. They publish every cycle while the monitor
is in that state:

```robmot
satisfied { publish: to <ros.publishers.approach-done> { trinary.value: TRUE } },
violated  { publish: to <ros.publishers.approach-done> { trinary.value: FALSE } }
```

```robmot
satisfied { publish: TRUE to <ros.publishers.approach-done> }
```

- A field is named by its dotted path in the message. A value is a number, a
  quoted string, or a constant the message type defines.
- The short form names the value alone, for a message with one field left to
  fill.
- `at 10.0 Hz` after either form lowers the rate.
- Time stamps and a `scenario_context_id` field are filled in by the program.
- A monitor publishes on one topic, once per state block. A `violated` publish
  needs a `satisfied` one beside it.
- While its motion is not active, a monitor publishes nothing.

## Monitors on ROS

Two kinds of monitor watch ROS instead of a constraint.

A goal on a served action:

```robmot
        mon-goal: monitor <ros.action-servers.pick-place-bhv> on goal {
            satisfied { trigger: event <fsm.E_GOAL> }
        }
```

A message on a subscribed topic whose field has a given value:

```robmot
        mon-scenario-end: monitor <ros.subscribers.bdd-scenario-events> where uri = <acc.scenario-end> {
            satisfied { trigger: event <fsm.E_SCENARIO_END> }
        },
```

The value is a number, a string, a message constant, or a name in a namespace,
which is compared as its full identifier. Once a message has matched, the
monitor stays satisfied for the rest of the run.

## Serve an action

An action server lets another program start the task and learn how it ended.

- The goal arrives through a monitor `on goal`, as above. One goal is accepted
  per run; a second is rejected.
- A monitor answers it with `result`:

```robmot
        mon-open-done: monitor <open-grasp-hold.until> {
            satisfied {
                trigger: event <fsm.E_RETREAT_READY>,
                publish: events { <fsm.E_RETREAT_READY> } to <ros.publishers.bdd-events>,
                result: succeeded <ros.action-servers.pick-place-bhv> { result.trinary.value: TRUE }
            }
        }
```

The outcome is `succeeded` or `aborted`, with the fields of the result message.
Example 01 answers `TRUE` after the place and, from the recovery state,
`succeeded` with `FALSE`: the action completed, and its payload says the grasp
was lost.

A goal the client cancels is reported as canceled, whatever the model says. The
state machine is not told; the run plays out to its end state.

## Call an action

An `action-clients` entry declares an action the model calls. A motion sends
the goal when it becomes active, with `detect`, and can end on its outcome:

```robmot
guarded-motion (ns=app) locate-table {
    context { }
    locate: detect <table.anchor_frame> using <ros.action-clients.find-table>
    when {}
    while { ... }
    until all {
        found: <locate>.status equal to succeeded
    }
}
```

The status is `succeeded`, `aborted` or `canceled`. A goal still in flight when
the motion is left is canceled. No shipped example calls an action; this form
is read from the grammar and the generator's templates, with the `while`
constraints left out.

## Publishers switched on by the deployment

The simulation clock, joint states and frame transforms are published when the
[robot configuration](../reference/robot-config.md#ros-publishers) has a
`[ros.clock]`, `[ros.joint_states]` or `[ros.tf]` section. They need no entry in
the model.

Next: [Backends](backends.md).
