# Controllers and solvers

A motion states constraints. A **constraint handler** says how they are met: a
controller per constraint turns its error into a command, and a solver turns
the commands into what the robot's joints receive.

## One handler

This is the handler for `lift` in [example 01](../reference/examples.md#01-pick-and-place):

```robmot
constraint-handler (ns=app) handler-lift {
    handles: <lift>
    runs-in: <fsm.S_LIFT>
    monitors {
        mon-lift-done: monitor <lift.lifted> {
            satisfied { trigger: event <fsm.E_PLACE_ABOVE_READY> }
        },
        mon-lift-grasp-lost: monitor <lift.grasp-lost> {
            satisfied { trigger: event <fsm.E_GRASP_LOST_LIFT> }
        }
    }

    controllers {
        pid ctrl-lift-hold-x     { constraint: <lift.hold-x>,     Kp: 200, Ki: 100, Kd: 40, decay: 0 },
        pid ctrl-lift-hold-y     { constraint: <lift.hold-y>,     Kp: 200, Ki: 100, Kd: 40, decay: 0 },
        pid ctrl-lift-lift-z     { constraint: <lift.lift-z>,     Kp: 15,  Ki: 5,   Kd: 20, decay: 0 },
        pid ctrl-lift-follow-ori { constraint: <lift.follow-ori>, Kp: 120, Ki: 50,  Kd: 80, decay: 0 },
        pid ctrl-lift-hold-elbow-angle {
            constraint: <lift.hold-elbow-angle>, output-saturation: saturation { max: <shared.spec.elbow-torque-limit> },
            Kp: 70, Ki: 0, Kd: 15, decay: 0, error-normalization: (-pi, pi) rad
        } as torque,
        feed-forward ctrl-lift-close-gripper { constraint: <lift.close-gripper> }
    }

    solvers {
        <handler-home.arm-solver>,
        <handler-home.gripper-solver>
    }
}
```

`handles`
: The motion this handler implements.

`runs-in`
: The state in which it is active. See [Coordination](coordination.md).

`monitors`
: What turns constraints into events. Also in [Coordination](coordination.md).

`controllers`
: One per `while` constraint that is to be driven.

`solvers`
: Declared here or, as in this handler, reused from another by reference.

## The control loop

```{figure} /_static/control-loop.svg
:name: fig-control-loop
:alt: Reference and measured value meet in a summing junction; the error goes through controller, solver and torque limit to the joint drives; the arm moves; joint sensors and the world model close the loop.
:width: 100%

The loop for one constraint on one arm. It runs once per control cycle.
```

Reference
: The value the constraint compares against: a constant, a snapshot, a point on
  a path, the output of a profile.

Summing junction
: Forms the constraint's [error](constraints.md#satisfaction) from reference and
  measured view.

Controller
: Turns the error into a command for one direction: a desired acceleration
  along one axis, or a torque for one joint.

Solver
: Combines the commands of all controllers of the motion with the arm's current
  joint state and its dynamic model, and computes one torque per joint.

Torque limit
: Clips each joint torque to the limit the solver declares.

Joint drives
: The actuators with their own electronics, which apply the commanded torque.
  In simulation, the simulated joints.

Arm
: The mechanism. It moves under the applied torques, gravity and contact.

Joint sensors
: Measure each joint's position and velocity.

World model
: Computes poses and twists of every frame from the joint state, so that a
  constraint can read "the gripper relative to the base".

The lift motion closes this loop six times at once: x, y, z, three rotations.
The elbow constraint adds a seventh command as a joint torque. The gripper has a
loop of its own, further down.

## Controllers

### `pid`

```robmot
        pid ctrl-lift-lift-z     { constraint: <lift.lift-z>,     Kp: 15,  Ki: 5,   Kd: 20, decay: 0 },
```

With error {math}`e_k` and measured cycle time {math}`\Delta t`:

```{math}
:label: pid

\begin{aligned}
I_k &= \lambda\, I_{k-1} + e_k\,\Delta t, \\
u_k &= K_p\, e_k + K_i\, I_k + K_d\, \dot e_k .
\end{aligned}
```

- {math}`\lambda` is `decay`; `decay: 0` or no `decay` means no decay,
  {math}`\lambda = 1`.
- {math}`\dot e_k` is the difference of successive errors divided by
  {math}`\Delta t`, zero on the first cycle. With `measured-derivative` it is
  the negated measured velocity instead, which does not jump when the reference
  does.
- `integral-saturation` clips {math}`I_k`; `output-saturation` clips
  {math}`u_k`.
- `error-normalization: (-pi, pi) rad` wraps an angle error onto that interval,
  for a joint that can turn more than once.

`Kp`, `Ki` and `Kd` are all required. The fields come in a fixed order:
`constraint`, `profile`, `measured-derivative`, `output-saturation`,
`integral-saturation`, `Kp`, `Ki`, `Kd`, `decay`, `error-normalization`.

A constraint on a whole position or orientation gets one such controller per
axis, all with the same gains.

### `impedance`

A spring and damper on the error, {math}`u = k\,e + d\,\dot e`, with an optional
integral term `Ki`. `stiffness` and `damping` are one number, or one per joint.
This is from [example 09](../reference/examples.md#09-pick-and-place-control-modes):

```robmot
            stiffness: { <kinova.joint_1>: 200.0, <kinova.joint_2>: 200.0, <kinova.joint_3>: 200.0, <kinova.joint_4>: 200.0,
                         <kinova.joint_5>: 100.0, <kinova.joint_6>: 60.0, <kinova.joint_7>: 20.0 },
```

### `feed-forward`

Passes the constraint's reference on as the command, without feedback:

```robmot
        feed-forward ctrl-lift-close-gripper { constraint: <lift.close-gripper> }
```

The reference `gripper-closed` goes straight to the gripper, whose own
electronics close the position loop.

The reference of a `pid` or `feed-forward` controller may be an
[admittance](quantities.md#admittance); see
[tutorial 3](../tutorials/compliance.md).

### What a controller commands

What a controller commands follows from its constraint and its solver: through
`achd`, a controller on a Cartesian constraint commands an acceleration. A
clause after the braces states or routes the command:

`as torque`, `as force`
: The kind of command, where it does not follow. `as torque` on the elbow
  constraint makes its output a torque on that joint.

`apply at <body>`
: The body a force or torque acts on. From [example 07](../reference/examples.md#07-mobile-base-driving):
  `as force apply at <eddie.base_link>`.

`along <direction>`
: The direction of a force, or of a speed given by its `norm of`.

`via <solver>`
: The solver that receives the command. Needed when the handler has more than
  one that fits.

### Saturation

```robmot
output-saturation: saturation { max: <shared.spec.elbow-torque-limit> }
```

`max: REF`
: Symmetric bound. For several axes of one constraint, a bound on the norm.

`lower: REF, upper: REF`
: Asymmetric bound.

`max: { x: REF, y: REF }`
: One bound per axis. On a path the axes are `tangent`, `normal-a`,
  `normal-b`.

`max: { linear: { ... }, angular: { ... } }`
: Per axis, for a constraint on a whole pose.

`max: { <joint>: REF, ... }`
: One bound per joint.

### Profiles

With `profile`, a `pid` does not track its reference directly. The profile
produces a setpoint that moves towards the reference within its limits, and the
controller tracks the setpoint. This is from
[example 02](../reference/examples.md#02-dual-arm-pick-and-place):

```robmot
        pid ctrl-pick-lower1-z    { constraint: <pick.lower1-z>, profile: <pick.spec.lower1-profile>, measured-derivative: <shared.world.twist-ee1-base>.linvel.z, Kp: 12, Ki: 5, Kd: 15, decay: 0 } via <handler-home.arm1-solver>,
```

With setpoint {math}`x`, reference {math}`r` and the profile's own velocity
{math}`v`:

```{math}
:label: target-profile

v^{*} = \operatorname{sgn}(r - x)\,\min\bigl(v_{\max},\ \sqrt{2\,a_{\max}\,|r - x|}\bigr),
\qquad x \leftarrow x + v\,\Delta t .
```

{math}`v` approaches {math}`v^{*}` as the speed of a
[path profile](paths.md#speed-along-the-path) does, trapezoidal or S-curve. The
setpoint starts at the measured value and stops on the reference without
overshoot.

## Solvers

A solver belongs to one agent of the scene.

### `serial-chain`

```robmot
        arm-solver: serial-chain {
            agent:     <agents.arm1>,
            algorithm: achd,
            limits {   torque: saturation { max: <shared.spec.arm-torque-limit> } }
        },
```

`achd`
: Constrained hybrid dynamics. Takes desired accelerations along up to six
  directions, joint torques and external forces together, and computes joint
  torques. The algorithm of the arm in examples 01 to 06, 08 and 10.

`rne`
: Inverse dynamics by recursive Newton-Euler. Takes joint torques, as in the
  joint-space motion of [example 03](../reference/examples.md#03-base-rotation), or a full Cartesian acceleration: the
  three rotations, and either linear x, y and z or a path's tangent and both
  normals, each once.

`ivk`
: Velocity inverse kinematics. Takes velocities from `pid`, `feed-forward` or
  admittance, not forces, torques or impedance. Methods: `pinv`, `nso`,
  `wdls`, with optional settings in braces. Used in [example 09](../reference/examples.md#09-pick-and-place-control-modes).

`ipk`
: Position inverse kinematics. Takes one `impedance` controller with both
  `stiffness` and `damping`, or none. Used in [example 09](../reference/examples.md#09-pick-and-place-control-modes).

`fpk`, `fvk`
: Forward kinematics only. The arm is observed, not driven; [example 11](../reference/examples.md#11-real-gripper-cycle-ft-monitoring) monitors
  an arm this way.

`limits { torque: saturation { max: REF } }` is accepted by `achd` and `rne`.

One solver commands an arm per motion. To compare another with it, add a
`log-only` one on the same agent:

```robmot
        arm-rne: serial-chain {
            agent:     <agents.arm1>,
            algorithm: rne,
            log-only
        }
```

It is computed in every cycle from the inputs of the solver commanding the arm,
and only its result is logged. No controller is routed to it. `achd` and `rne`
can be compared, with the joint accelerations and torques logged (`_qdd_`,
`_tau_ctrl_`), and so can the `ivk` methods, with the joint velocities logged
(`_qd_des_`). An `rne` one still needs all six directions driven.

### `mobile-platform`

From [example 07](../reference/examples.md#07-mobile-base-driving):

```robmot
        platform-force-solver: mobile-platform {
            agent:         <agents.eddie>,
            algorithm:     force-distribution,
            configuration: "aligned",
            quantity:      <shared.spec.platform-force>
        }
```

`velocity-composition`, `force-composition`
: Reconstruct the platform's twist or wrench from its wheel drives.

`velocity-distribution`, `force-distribution`
: Distribute a desired platform twist or wrench to the wheel drives.

`quantity` is the twist or wrench the solver reads or writes. `configuration`
names the platform configuration the backend looks up.

### `command-forwarding`

```robmot
        gripper-solver: command-forwarding {
            agent: <agents.gripper1>
        }
```

Hands a feed-forward command to a device unchanged. This is the gripper's loop:
reference, command forwarding, gripper drive, fingers, position sensor.

## Disturbances in simulation

A handler can push a body while its state is active, to test a controller. From
[example 09](../reference/examples.md#09-pick-and-place-control-modes):

```robmot
    perturbations {
        push: on <gripper.base> apply force <shared.spec.push> along <shared.spec.push-dir> for <shared.spec.push-time>
    }
```

The force starts when the state is entered, or when an optional `when { ... }`
condition first holds, and lasts for the `for` duration.

Next: [Coordination](coordination.md).
