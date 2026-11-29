# 5. Mobile base

**Goal:** see how a wheeled platform is driven, in [example 07](../reference/examples.md#07-mobile-base-driving).

`07_mobile_base_driving` holds a commanded platform velocity in turn: forward,
backward, clockwise, counter-clockwise.

## Platform quantities belong to solvers

An arm's state comes from its joints through the world model. A platform's
velocity and the force on it are computed and consumed by solvers, so they are
declared in `spec`:

```robmot
        velocity-twist platform-velocity {
            of:         <eddie.base_link.base_link_origin>,
            wrt:        <eddie.base_footprint.base_footprint_origin>,
            ref-point:  <eddie.base_link.base_link_origin>,
            as-seen-by: <eddie.base_link.base_link_origin>
        },
        wrench platform-force {
            commanded,
            of:         <eddie.base_link.base_link_origin>,
            ref-point:  <eddie.base_link.base_link_origin>,
            as-seen-by: <eddie.base_link.base_link_origin>
        },
```

## Two solvers close the loop

```robmot
        platform-velocity-solver: mobile-platform {
            agent:         <agents.eddie>,
            algorithm:     velocity-composition,
            configuration: "hddc2b_platform",
            quantity:      <shared.spec.platform-velocity>
        },
        platform-force-solver: mobile-platform {
            agent:         <agents.eddie>,
            algorithm:     force-distribution,
            configuration: "aligned",
            quantity:      <shared.spec.platform-force>
        }
```

`velocity-composition`
: Reads the wheel drives and writes `platform-velocity`: how the platform moves.

`force-distribution`
: Reads `platform-force` and commands the wheel drives: how the platform is
  pushed.

Between them sits an ordinary constraint and controller.

## Constrain the velocity, command a force

The motion `drive-forward` asks for a forward speed and no sideways or turning
motion:

```robmot
        speed-x:  keeping <shared.spec.platform-velocity>.linvel.x equal to <shared.spec.drive-speed> within <shared.spec.speed-band>,
        hold-y:   keeping <shared.spec.platform-velocity>.linvel.y equal to <shared.spec.zero-linear> within <shared.spec.speed-band>,
        hold-yaw: keeping <shared.spec.platform-velocity>.angvel.z equal to <shared.spec.zero-angular> within <shared.spec.rate-band>
```

Each controller turns a velocity error into a force or torque on the platform's
body, and sends it to the force solver:

```robmot
        pid ctrl-drive-forward-hold-y   { constraint: <drive-forward.hold-y>, output-saturation: saturation { max: <shared.spec.platform-force-limit> }, Kp: 220, Ki: 400, Kd: 0, decay: 0 } as force apply at <eddie.base_link> via <handler-drive-forward.platform-force-solver>,
```

The three clauses after the braces say what the command is (`as force`), where
it acts (`apply at`), and which solver receives it (`via`).

## Generate it

```bash
motion-spec gen "$MOTION_SPEC_WS/src/ms-examples/07_mobile_base_driving/mobile_base_driving.robmot"
```

The robot configuration's `[platform]` section holds wheel data the scene cannot
state; see [Robot configuration](../reference/robot-config.md#mobile-platform).
The scene refers to model files by paths relative to the workspace, so run this
example from the workspace root. Its action server is `/bdd/drive_bhv_server`.

[Example 08](../reference/examples.md#08-mobile-base-table-alignment) combines a platform with two arms.

Next: [Moving to a real robot](real.md).
