# 3. Force and compliance

**Goal:** follow one measured force through [example 06](../reference/examples.md#06-arc-tracing-with-admittance), from the sensor to the
motion it causes and back to the task.

In `06_arc_tracing_with_admittance` the arm traces an arc. When someone pushes
the gripper it stops tracing, yields to the push, and traces a new arc from
where the push left it.

## 1. Measure the force

The shared context declares the wrench at the wrist sensor, expressed in the
arm's base frame:

```robmot
        wrench ext-force {
            measured,
            ref-point:  <ft_tree.wrist_ft_body.wrist_ft_site>,
            as-seen-by: <kinova.base_link.base_link_origin>,
            ft-sensor:  <wrist_ft>,
            re-tare-on: { <fsm.E_RUN_STARTED> }
        }
```

`re-tare-on` takes the sensor's zero when the run starts.

## 2. Detect a push

While it traces the arc, the motion `arc-motion` carries two constraints that
nothing controls. They are only watched:

```robmot
        force-x:            <shared.world.ext-force>.force.x outside (-<shared.spec.force-threshold>) and <shared.spec.force-threshold>,
```

The handler's monitor fires when the force has been outside ±10 N for a tenth
of a second:

```robmot
        mon-arc-motion-force-x: monitor <arc-motion.force-x> {
            satisfied for 0.1 s { trigger: event <fsm.E_FORCE_DETECTED> }
        },
```

The state machine moves from `S_ARC` to `S_ADMITTANCE`, which runs the motion
`compliance`.

## 3. Yield

`compliance` turns each force axis into a velocity with an admittance:

```robmot
            admittance velocity-x = {
                force: <shared.world.ext-force>.force.x,
                mass: 2.0,
                damping: 30.0,
                stiffness: 0.0,
                max-velocity: 0.30 m/s,
                deadband: 1.0 N
            },
```

and asks the gripper to move at that velocity:

```robmot
        comply-x:         keeping <shared.world.twist-ee-base>.linvel.x equal to <spec.velocity-x> within <shared.spec.satisfied-band-vel>,
```

A `pid` controller drives each of these constraints. With zero stiffness the
arm does not spring back: it stays where the push left it. The
[admittance law](../concepts/quantities.md#admittance) has the details.

## 4. Return to the task

The motion ends when the force has gone on all three axes:

```robmot
        released all {
            released-x: <shared.world.ext-force>.force.x between (-<shared.spec.release-threshold>) and <shared.spec.release-threshold>,
```

```robmot
        mon-compliance-released: monitor <compliance.released> {
            satisfied for 0.3 s { trigger: event <fsm.E_FORCE_GONE> }
        },
```

`E_FORCE_GONE` takes the state machine back to `S_ARC`. The detection threshold
is 10 N and the release threshold 3 N, so a force near one value does not
switch the model back and forth.

## Generate it

```bash
motion-spec gen "$MOTION_SPEC_WS/src/ms-examples/06_arc_tracing_with_admittance/arc_tracing_with_admittance.robmot"
```

Build and run it as in the [quickstart](../quickstart.md). Its action server is
`/bdd/arctracing_bhv_server`.

Next: [Two arms](dual.md).
