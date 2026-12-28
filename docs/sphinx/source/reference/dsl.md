# Language reference

Every keyword of the `.robmot` language, by block, with a link to the page that
explains it. The grammar files are the last word on syntax.

## Grammar files

In [motion-spec-dsl](https://github.com/secorolab/motion-spec-dsl), under
`src/motion_spec_dsl/grammars/`:

- `model.tx`: file structure, `exec-context`, `ros`, `tolerances`.
- `context.tx`: quantities, values, views, expressions, units.
- `path.tx`: path kinds.
- `motion_spec.tx`: `context`, `guarded-motion`, constraints, relations.
- `constraint_handler.tx`: handlers, monitors, controllers, solvers.
- `base.tx`: names, imports, namespaces, comments.

Scene files follow the grammars of
[scene-dsl](https://github.com/secorolab/scene-dsl); state machines those of
[coord-dsl](https://github.com/secorolab/coord-dsl).

Comments start with `//` and run to the end of the line.

## Blocks

`exec-context (ns=N) NAME { runs-scene: platform: config: timestep: tick: }`
: [Anatomy of a model](../concepts/model.md#the-execution-context)

`context (ns=N) NAME { world { } spec { } }`
: [Quantities](../concepts/quantities.md)

`tolerances { KIND: BAND, ... }`
: [Constraints](../concepts/constraints.md#tolerance)

`ros (ns=N) { publishers { } subscribers { } action-clients { } action-servers { } always { } }`
: [ROS](../concepts/communication.md)

`guarded-motion (ns=N) NAME { description: context { } when { } while { } until { } }`
: [Guarded motions](../concepts/motions.md)

`constraint-handler (ns=N) NAME { context { } handles: runs-in: monitors { } controllers { } solvers { } perturbations { } }`
: [Controllers and solvers](../concepts/control.md),
  [Coordination](../concepts/coordination.md)

## Quantity types

Measured, in `world`
: `pose`, `velocity-twist`, `wrench`, `joint-position`, `joint-velocity`,
  `joint-force`, and `gravity`.

Geometry
: `pose`, `position`, `orientation`, `direction`, `line`, `plane`, `path`.

Motion
: `velocity-twist`, `acceleration-twist`, `linear-velocity`,
  `angular-velocity`, `linear-acceleration`, `angular-acceleration`,
  `linear-jerk`.

Force
: `wrench`, `force`, `torque`.

Scalars
: `length`, `distance`, `angle`, `mass`, `duration`, `dimensionless`,
  `path-parameter`.

Other
: `vector`, `velocity-profile`, `admittance`.

`length` is a signed scalar length: a coordinate or an offset. `distance` is the
length between two points.

## Properties of a quantity

`of`, `wrt`, `as-seen-by`, `ref-point`
: Scene frames.

`joint`
: A revolute joint.

`ft-sensor`
: A force-torque sensor.

`estimated-from: <agent> { gain: F Hz, filter: F }`
: A wrench estimated on an agent.

`measured`, `commanded`
: One of the two, on a wrench.

`re-tare-on: { <event>, ... }`
: Events on which a measured wrench is zeroed.

`normalization: (LOWER, UPPER) rad`
: The interval of a joint position.

## Values

`= NUMBER UNIT`, `= (X, Y, Z) UNIT`
: A constant.

`= { position: ..., orientation: ... }`
: A pose. Orientation: `euler { axes: xyz extrinsic, angles: (...) rad }`,
  `quat { xyzw: (...) }`, `direction-cosine { x: y: z: }`, a reference, or
  `<ref> rotated by ...`.

`= snapshot of VIEW on event <E>`
: [Snapshots](../concepts/quantities.md#snapshots)

`= [config.KEY] for VIEW`
: [Values from the robot configuration](../concepts/quantities.md#values-from-the-robot-configuration)

`= EXPRESSION`
: [Expressions](../concepts/expressions.md)

`= distance between`, `angle between`, `distance of ... from`, `projection of ... on`
: [Derived quantities](../concepts/quantities.md#derived-quantities)

`= from <frame> to <frame>`
: A direction between two frames.

`= sample <distribution> UNIT`
: A value drawn from a distribution of the scene.

`= profile { ... }`, `= { force: mass: damping: stiffness: max-velocity: ... }`
: [Generators](../concepts/quantities.md#generators)

`= lerp { }`, `circle { }`, `arc { }`, `helix { }`, `figure8 { }`
: [Paths](../concepts/paths.md#path-kinds)

## Units

Length
: `mm`, `cm`, `m`

Angle
: `rad`, `deg`

Time, frequency
: `s`, `ms`, `Hz`

Linear velocity, acceleration, jerk
: `m/s`, `cm/s`, `m/s^2`, `m/s^3`

Angular velocity, acceleration
: `rad/s`, `deg/s`, `rad/s^2`, `deg/s^2`

Force, torque, mass
: `N`, `Nm`, `kg`

Dimensionless
: `1`

A number may be a constant expression with `pi`, `+`, `-`, `*`, `/` and
parentheses: `pi / 2 rad`.

## Views

`<q>`, `<q>.PART`, `<q>.PART.AXIS`
: Parts: `position`, `orientation`, `linvel`, `angvel`, `linacc`, `angacc`,
  `force`, `torque`. Axes: `x`, `y`, `z`.

`distance between <a> and <b>`, `angle between`, `distance of <a> from <b>`, `projection of <a> on <b>`
: Geometric relations.

`norm of <q>.PART [across <direction>]`
: Length of a three-component part.

`elapsed`, `elapsed since <q> observed`
: Time.

`moving <q> along <path> with <profile>`, `<q>.PART on <path>`, `progress of <q> along <path>`
: [Paths](../concepts/paths.md#follow-a-path)

`( EXPRESSION )`
: [Expressions](../concepts/expressions.md)

All explained in [Views](../concepts/quantities.md#views).

## Constraints

`[@disable] NAME: [keeping] VIEW RELATION [within BAND]`

`equal to R`
: Equality.

`greater than T`, `more than T`, `is larger than T`, `away from T`
: Lower threshold.

`less than T`, `is smaller than T`, `up to T`
: Upper threshold.

`between L and U`, `outside L and U`
: Interval.

`NAME: <detect>.status equal to succeeded|aborted|canceled`
: In `until`: the outcome of a called action.

Explained in [Constraints](../concepts/constraints.md).

## Monitors

`NAME: monitor TARGET { satisfied [for DURATION] { ACTIONS }, violated { ACTIONS } }`

Targets
: `<motion.until>`, `<motion.when>`, `<motion.constraint>`,
  `<ros.action-servers.S> on goal`, `<ros.subscribers.T> where FIELD = VALUE`.

`trigger: event <E>`
: In `satisfied`.

`flag: NAME`
: In `satisfied`.

`hold: <motion>`
: In `violated`.

`publish: events { <E>, ... } to <topic>`, `publish: to <topic> { FIELD: VALUE }`, `publish: VALUE to <topic>`
: In either.

`result: succeeded|aborted <server> { FIELD: VALUE }`
: In either.

Explained in [Coordination](../concepts/coordination.md#monitors-produce-events)
and [ROS](../concepts/communication.md).

## Controllers

`pid NAME { constraint: profile: measured-derivative: output-saturation: integral-saturation: Kp: Ki: Kd: decay: error-normalization: }`
: `constraint`, `Kp`, `Ki`, `Kd` required.

`impedance NAME { constraint: output-saturation: Ki: stiffness: damping: }`
: At least one of `stiffness` and `damping`.

`feed-forward NAME { constraint: output-saturation: }`
: No feedback.

After the braces, in this order
: `as TYPE`, `along <direction>`, `apply at <body>`, `via <solver>`.

`saturation { max: REF }`, `saturation { lower: REF, upper: REF }`, `saturation { max: { AXIS: REF, ... } }`
: Bounds. Axes: `x`, `y`, `z`, `tangent`, `normal-a`, `normal-b`; or grouped
  under `linear` and `angular`; or one per `<joint>`.

Explained in [Controllers](../concepts/control.md#controllers).

## Solvers

`NAME: serial-chain { agent: algorithm: [limits { torque: saturation { } } | log-only] }`
: Algorithms: `achd`, `rne`, `ipk`, `ivk [pinv|nso|wdls { ... }]`, `fpk`,
  `fvk`. `log-only`, on `achd`, `rne` and `ivk`: computed and logged beside the
  solver commanding the arm. `achd`, `rne` and `ivk` need a controller in every
  handler that lists them; `ipk`, `fpk` and `fvk` run without one.

`NAME: mobile-platform { agent: algorithm: configuration: quantity: }`
: Algorithms: `velocity-composition`, `velocity-distribution`,
  `force-composition`, `force-distribution`. `force-distribution` needs a
  controller in every handler that lists it.

`NAME: command-forwarding { agent: }`
: Forwards a controller's command to a device, so it needs one in every handler
  that lists it.

Settings of the `ivk` methods
: `pinv`: `singular-value-threshold`, `max-iterations`. `nso`: also `target`,
  `weights`, `gain`. `wdls`: `singular-value-threshold`, `max-iterations`,
  `damping-factor`, `task-space-weights`, `joint-space-weights`.

Explained in [Solvers](../concepts/control.md#solvers).

## Platforms and devices

`simulation { name: MuJoCo }`
: `MuJoCo` is the only simulator.

`real-world { <agent> realized by KIND, ... }`
: Kinds: `KinovaGen3`, `KinovaGen3-2F85`, `Robotiq2F85`, `RobotiqFT300s`,
  `KeloDrive`.

The language takes any name here. `motion-spec gen` rejects one it does not know
and lists the known ones.

Explained in [Backends](../concepts/backends.md).
