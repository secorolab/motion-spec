# Guarded motions

A guarded motion groups [constraints](constraints.md) into three sections: what
must hold before it starts, what is held while it runs, and what ends it.

## One motion

This is `lift` from [example 01](../reference/examples.md#01-pick-and-place): raise the cube straight up.

```robmot
guarded-motion (ns=app) lift {
    description: "Raise TCP straight up while holding the cube"

    context {
        spec {
            length lift-z          = 0.32 m,
            length lifted-z        = 0.30 m,
            length lift-start-x    = snapshot of <shared.world.pose-ee-base>.position.x on event <fsm.E_LIFT_ENTERED>,
            length lift-start-y    = snapshot of <shared.world.pose-ee-base>.position.y on event <fsm.E_LIFT_ENTERED>
        }
    }

    when {}

    while {
        hold-x:           keeping <shared.world.pose-ee-base>.position.x  equal to <spec.lift-start-x> within <shared.spec.satisfied-band>,
        hold-y:           keeping <shared.world.pose-ee-base>.position.y  equal to <spec.lift-start-y> within <shared.spec.satisfied-band>,
        lift-z:           keeping <shared.world.pose-ee-base>.position.z  equal to <spec.lift-z> within <shared.spec.satisfied-band>,
        follow-ori:       keeping <shared.world.pose-ee-base>.orientation equal to <shared.spec.grasp-ori-pose>.orientation within <shared.spec.satisfied-band-rot>,
        hold-elbow-angle: keeping <shared.world.elbow-angle> equal to <shared.spec.elbow-angle-target>,
        close-gripper:    keeping <shared.world.gripper-pos> equal to <shared.spec.gripper-closed> within <shared.spec.satisfied-band-rot>
    }

    until any {
        lifted:     <shared.world.pose-ee-base>.position.z greater than <spec.lifted-z>,
        grasp-lost: distance between <shared.world.pose-ee-base> and <shared.world.pose-cube-base> greater than <shared.spec.lost-dist>
    }
}
```

`context`
: The motion's own [quantities](quantities.md). Here: where the TCP was when
  the motion started, taken as snapshots.

`while`
: What the robot holds while the motion is active: x and y stay where they
  were, z goes to 0.32 m, the orientation and the elbow are held, the gripper
  stays closed.

`until`
: What ends it: the TCP is above 0.30 m, or the cube is more than 0.12 m from
  the gripper.

The motion aims at 0.32 m and is done at 0.30 m. The stop condition is reached
before the goal, so the arm is still moving when the next motion takes over.

## The three sections

`when`
: Preconditions. May be empty, as in every shipped example. Takes `any` or
  `all`.

`while`
: At least one constraint. All of them apply together; there is no `any` or
  `all`.

`until`
: Stop conditions. May be empty for a motion that something else ends, such as
  `wait` in example 01, which is left when a goal arrives. Takes `any` or
  `all`; without either, all must hold.

A section only states constraints. Nothing happens until a
[constraint handler](control.md) gives the `while` constraints controllers and
a [monitor](coordination.md) turns the `until` into an event. A handler must
monitor every `until` constraint, as a section or one by one.

## Groups in `until`

Stop conditions with different meanings can be grouped and named. This is from
[example 08](../reference/examples.md#08-mobile-base-table-alignment):

```robmot
    until {
        aligned all {
            squared:      angle between <shared.spec.shoulder-line> and <shared.spec.table-edge> equal to <shared.spec.square-target> within <shared.spec.square-band>,
            centred-done: projection of <shared.world.pose-left-shoulder-table> on <shared.spec.left-hand-edge> equal to ( <shared.spec.right-along> ) within <shared.spec.centred-band>
        },
        contact-lost any {
            left-contact-lost:  distance between <shared.world.pose-left-ee-table> and <shared.spec.left-ee-hold> greater than <shared.spec.contact-band>,
            right-contact-lost: distance between <shared.world.pose-right-ee-table> and <shared.spec.right-ee-hold> greater than <shared.spec.contact-band>
        }
    }
```

A monitor can then watch `<motion.aligned>` and `<motion.contact-lost>`
separately and fire a different event for each: one for success, one for
failure.

## What happens when a motion becomes active

On the first cycle in its state:

- its controllers forget their previous error, so the derivative does not jump;
  the integral is kept;
- its monitors are re-armed;
- the parameter of every [path](paths.md) it follows starts at 0;
- snapshots on the entry event are taken.

Then, every cycle:

1. snapshots and motion-local values are updated;
2. the `until` constraints are evaluated and their monitors fire events;
3. the `while` constraints are evaluated, their controllers and the solver run;
4. the commands are handed to the devices.

[Coordination](coordination.md#one-control-cycle) places these steps in the
whole control cycle.

## Preconditions

A `when` section with a monitor gates the motion inside its state. Until the
`when` holds, a fallback motion named by the monitor runs instead:

```robmot
ready: monitor <approach.when> {
    satisfied { trigger: event <task.E_READY> },
    violated  { hold: <home> }
}
```

When the `when` becomes satisfied, the event fires and the gated motion starts
on the next cycle. No shipped example uses a non-empty `when`; this behaviour is
read from the generator's templates.

Next: [Paths](paths.md).
