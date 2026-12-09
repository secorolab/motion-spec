# 2. Connect a monitor to an event

**Goal:** give the `pick` state of [example 01](../reference/examples.md#01-pick-and-place) a second way out: if the gripper
has not reached the cube after ten seconds, go to the recovery state.

This takes one new event, one transition, one reaction, one constraint and one
monitor. Work in your copy of the example.

## 1. Declare the event and the transition

In `pick_and_place.fsm`, add the event to the event loop:

```fsm
    evt E_RECOVER_ENTERED,
    evt E_PICK_TIMEOUT
```

Add a transition from `S_PICK` to `S_RECOVER`:

```fsm
        T_RECOVER_DONE        { from: <S_RECOVER>,     to: <S_DONE> },
        T_PICK_RECOVER        { from: <S_PICK>,        to: <S_RECOVER> }
```

And a reaction that takes it. It fires `E_RECOVER_ENTERED`, as the other ways
into `S_RECOVER` do, because the `recover` motion takes its snapshot on that
event:

```fsm
        R_RECOVER { when: <pick_and_place_fsm_events.E_RECOVER>, do: <T_RECOVER_DONE> },
        R_PICK_TIMEOUT {
            when: <pick_and_place_fsm_events.E_PICK_TIMEOUT>,
            do:   <T_PICK_RECOVER>,
            fires { <pick_and_place_fsm_events.E_RECOVER_ENTERED> }
        }
```

## 2. State the condition

In `pick_and_place.robmot`, the `until` of `pick` gets a second constraint. It
becomes `any`, since either one ends the motion:

```robmot
    until any {
        near-cube: distance between <shared.world.pose-ee-base> and <shared.world.pose-cube-base> less than <spec.grasp-reach>,
        timed-out: elapsed greater than 10.0 s
    }
```

## 3. Separate the two outcomes

`handler-pick` still monitors the whole section, `monitor <pick.until>`. With
`until any` that monitor would now fire `E_GRASP_READY` on the timeout as well,
and the arm would go on to grasp. Point it at the success constraint only:

```robmot
        mon-pick-done: monitor <pick.near-cube> {
```

Check the model:

```bash
motion-spec gen --ir "$MODEL"
```

`gen --ir` stops after the intermediate representation, which is enough to check a
model. It fails:

```text
handler 'handler-pick' leaves until constraints unmonitored: timed-out
```

A stop condition nobody watches would never have an effect, so the model is
rejected.

## 4. Monitor the timeout

Add a second monitor with its own event:

```robmot
    monitors {
        mon-pick-done: monitor <pick.near-cube> {
            satisfied { trigger: event <fsm.E_GRASP_READY> }
        },
        mon-pick-timeout: monitor <pick.timed-out> {
            satisfied { trigger: event <fsm.E_PICK_TIMEOUT> }
        }
    }
```

Generate again:

```bash
motion-spec gen --ir "$MODEL"
```

It now ends with `done   generated` and the generation directory.

## What you built

The same pattern as `lift` in the shipped model: an `until any` with one
constraint for success and one for failure, a monitor on each, and a different
event and transition for each. [Coordination](../concepts/coordination.md)
explains every part.

Next: [Force and compliance](compliance.md).
