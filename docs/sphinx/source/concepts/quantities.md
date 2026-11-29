# Quantities and views

A **quantity** is a named value with a type and a unit: a measured pose, a goal
height, a gain limit. Motions and handlers are written entirely in terms of
quantities.

## Contexts and scopes

Quantities live in a `context`, sorted into scopes:

`world`
: What is measured at run time: poses, twists, wrenches, joint values.

`spec`
: What the model states or derives: constants, goals, snapshots, paths.

`pre`, `post`
: Accepted in a motion for values that belong before or after it. They behave
  like `spec`.

[Example 01](../reference/examples.md#01-pick-and-place) has one shared context for the whole model:

```robmot
context (ns=app) shared {
    world {
```

Each motion also has its own context. It can declare quantities of its own, pull
in a shared scope by reference, or both:

```robmot
    context {
        <shared.spec>
    }
```

A quantity is referred to by context, scope and name, `<shared.world.pose-ee-base>`,
or by scope and name inside its own motion, `<spec.goal-pose>`. A handler may
add `world` and `spec` quantities too.

## Measured quantities

A `world` quantity is bound to the scene:

```robmot
        pose pose-ee-base {
            of:         <gripper.base.pinch>,
            wrt:        <kinova.base_link.base_link_origin>,
            as-seen-by: <kinova.base_link.base_link_origin>
        },
```

This is the pose **of** the gripper's pinch frame, **with respect to** the arm's
base, with its components expressed in (**as seen by**) the base frame.

The types are `pose`, `velocity-twist`, `wrench`, `joint-position`,
`joint-velocity` and `joint-force`.

`of`, `wrt`, `as-seen-by`
: Scene frames, as above.

`ref-point`
: The frame at whose origin a twist or wrench is taken. For a twist it defaults
  to `of`.

`joint`
: A revolute joint, for the joint types.

```robmot
        joint-position elbow-angle {
            joint: <kinova.joint_3>,
            normalization: (-pi, pi) rad
        }
```

`normalization` states the interval a joint position is reported on, so that a
joint that can turn more than once is read on the same turn everywhere.

### Wrenches

A wrench says whether it is `measured` or `commanded`. A measured wrench names
its source; this one is from [example 06](../reference/examples.md#06-arc-tracing-with-admittance):

```robmot
        wrench ext-force {
            measured,
            ref-point:  <ft_tree.wrist_ft_body.wrist_ft_site>,
            as-seen-by: <kinova.base_link.base_link_origin>,
            ft-sensor:  <wrist_ft>,
            re-tare-on: { <fsm.E_RUN_STARTED> }
        }
```

`ft-sensor`
: A force-torque sensor of the scene. `ref-point` and `as-seen-by` default to
  the sensor's frame.

`estimated-from: <agent> { gain: 10.0 Hz, filter: 0.5 }`
: Instead of a sensor: a wrench estimated by a momentum observer on that agent.

`re-tare-on`
: Events on which the zero of the measurement is taken again. Required for a
  measured wrench; name a start event to tare once.

### Gravity

Gravity is stated once, in a shared `world` scope:

```robmot
        gravity gravity-field {
            as-seen-by: <world_tree.world_body.world>
        } = (0.0, 0.0, -9.81) m/s^2,
```

## Constants

A scalar is a number with a unit:

```robmot
        length satisfied-band      = 0.01 m,
        angle satisfied-band-rot   = 0.01 rad,
```

A vector is three numbers and a unit, as for gravity above.

A `direction` has no unit but needs the frame its components are seen by. This
one is from [example 06](../reference/examples.md#06-arc-tracing-with-admittance):

```robmot
        direction forearm-up { as-seen-by: <kinova.forearm_link.forearm_link_origin> } = (0, 1, 0),
```

A literal pose states its frames, a position and an orientation. Each component
may be a number or a reference:

```robmot
            pose goal-pose {
                of:         <gripper.base.pinch>,
                wrt:        <kinova.base_link.base_link_origin>,
                as-seen-by: <kinova.base_link.base_link_origin>
            } = {
                position: (<spec.start-cube-x>, <spec.start-cube-y>, <spec.above-z>) m,
                orientation: euler { axes: xyz extrinsic, angles: (<shared.spec.grasp-rot-x>, <shared.spec.grasp-rot-y>, <shared.spec.grasp-rot-z>) }
            },
```

An orientation is one of:

- `euler { axes: xyz extrinsic, angles: (...) rad }`, with any of the six axis
  orders and `extrinsic` or `intrinsic`;
- `quat { xyzw: (...) }`;
- `direction-cosine { x: (...), y: (...), z: (...) }`;
- a reference, `<spec.initial-pose>.orientation`;
- a reference turned further, `<ref> rotated by euler { ... }` or
  `<ref> rotated in <frame> by ...`.

The scalar and vector types are listed in the
[language reference](../reference/dsl.md#quantity-types).

## Snapshots

A snapshot copies a measured value at the moment an event occurs and keeps it:

```robmot
            pose start-pose     = snapshot of <shared.world.pose-ee-base> on event <fsm.E_PICK_ABOVE_ENTERED>,
            length start-cube-x = snapshot of <shared.world.pose-cube-base>.position.x on event <fsm.E_PICK_ABOVE_ENTERED>,
```

The event is required. It is usually the event the state machine fires when it
enters the motion's state; see [Coordination](coordination.md#events-on-entry).
A snapshot is taken again every time its event occurs.

An offset may be added or subtracted before `on event`. The form is:

```robmot
length support-z = snapshot of <shared.world.pose-ee-base>.position.z - <spec.lift> on event <fsm.E_LIFT_ENTERED>
```

## Values from the robot configuration

A pose can come from the [robot configuration](../reference/robot-config.md):

```robmot
        pose home-pose             = [config.poses.home] for <shared.world.pose-ee-base>,
```

`[config.poses.home]` is the TOML table `[poses.home]`. `for` names the measured
pose whose frames the value takes.

## Derived quantities

A quantity may be computed from others.

An [expression](expressions.md), from [example 06](../reference/examples.md#06-arc-tracing-with-admittance):

```robmot
            length end-z    = <spec.initial-pose>.position.z + <spec.chord-z>,
```

A geometric relation, from [example 08](../reference/examples.md#08-mobile-base-table-alignment):

```robmot
        length right-along = projection of <shared.world.pose-right-shoulder-table> on <shared.spec.right-hand-edge>,
```

The relations are:

- `distance between <pose> and <pose>`;
- `angle between <a> and <b>`, for two directions, a direction and a plane, or
  two planes;
- `distance of <a> from <b>`, for a point and a plane, a point and a line, or two
  lines;
- `projection of <a> on <b>`, for a point on a line, or a line on a line.

A point is a pose. Lines and planes are quantities of their own, of the form:

```robmot
line  edge  { of: <frame>, along:  <spec.edge-direction> }
plane floor { of: <frame>, normal: <spec.up> }
```

A direction can also be defined by two frames, `= from <frame> to <frame>`. It
is recomputed every cycle.

## Generators

Two quantity types produce a reference that changes over time.

### `velocity-profile`

```robmot
            velocity-profile approach-profile = profile {
                max-velocity: 0.08 m/s,
                max-acceleration: 0.05 m/s^2,
                shape: trapezoidal
            },
```

The fields, in this order: `max-velocity`, `max-acceleration`, optional
`measured-velocity`, `max-jerk`, and `shape`. An `s-curve` profile needs
`max-jerk`; a `trapezoidal` one must not have it. A profile limits how fast a
controller's reference moves: along a [path](paths.md#speed-along-the-path), or
towards a [scalar target](control.md#profiles).

### `admittance`

An admittance turns a measured force into a velocity reference. This one is from
[example 06](../reference/examples.md#06-arc-tracing-with-admittance):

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

With force {math}`F`, mass {math}`M`, damping {math}`D`, stiffness {math}`K` and
deadband {math}`d`, each cycle of length {math}`\Delta t` computes:

```{math}
:label: admittance

\begin{aligned}
F' &= F - \operatorname{sgn}(F)\,d, \\
a &= \frac{F' - D\,v - K\,x}{M}, \\
v &\leftarrow \operatorname{clip}(v + a\,\Delta t,\ -v_{\max},\ v_{\max}), \qquad x \leftarrow x + v\,\Delta t.
\end{aligned}
```

{math}`F'` is zero while {math}`|F| \le d`. The output is the velocity
{math}`v`; {math}`x` is the distance yielded so far.

- The filter starts yielding when {math}`|F|` exceeds `deadband` and stops when
  it falls to `release-threshold`, which defaults to the deadband.
- When it is not yielding, the velocity decays to zero by the damping instead of
  stopping at once.
- With `max-excursion`, the filter stops moving further out once {math}`|x|`
  reaches it, but still moves back.

`force`, `mass`, `damping`, `stiffness` and `max-velocity` are required;
`max-excursion`, `deadband` and `release-threshold` are optional, in that order.

## Views

A **view** is what a constraint reads. It is a quantity, a part of one, or a
measurement derived on the spot.

A quantity, whole or in part:

```robmot
<shared.world.pose-ee-base>
<shared.world.pose-ee-base>.position
<shared.world.pose-ee-base>.position.z
<shared.world.twist-ee-base>.linvel.x
<shared.world.ext-force>.force
```

The parts are `position` and `orientation` of a pose, `linvel` and `angvel` of a
twist, `force` and `torque` of a wrench, each with an optional axis `x`, `y` or
`z`. A part has its own type: `.position.x` is a distance, `.orientation.x` an
angle.

A derived measurement:

```robmot
distance between <shared.world.pose-ee-base> and <shared.world.pose-cube-base>
norm of <shared.world.ext-force>.force
norm of <shared.world.ext-force>.force across <spec.up>
elapsed
elapsed since <shared.world.pose-object> observed
```

`norm of`
: The length of a three-component part. `across <direction>` takes only the
  component perpendicular to that direction.

`elapsed`
: Seconds since the motion became active. In a `when` section: since the motion
  started waiting.

`elapsed since <q> observed`
: Seconds since the last reading of `q` arrived. Infinite until the first one.

A path view; see [Paths](paths.md#follow-a-path):

```robmot
moving <shared.world.pose-ee-base> along <spec.approach-path> with <spec.approach-profile>
<shared.world.pose-ee-base>.position on <spec.approach-path>
progress of <shared.world.pose-ee-base> along <spec.approach-path>
```

An inline expression in parentheses; see [Expressions](expressions.md).

Next: [Expressions](expressions.md).
