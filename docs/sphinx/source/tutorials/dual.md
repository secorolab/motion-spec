# 4. Two arms

**Goal:** see what changes when one model drives two arms, in [example 02](../reference/examples.md#02-dual-arm-pick-and-place).

`02_dual_arm_pick_and_place` has two arms facing each other. Each picks and
places its own cube, in step: one state machine, one motion per state, both
arms in every motion.

## Two of everything in the scene

The scene instantiates the same robot trees twice, under different names:

```scenex
ktree inst (ns=ppd_mjc) kinova1 of <kinova_tree>
ktree inst (ns=ppd_mjc) gripper1 of <gripper_tree>
ktree inst (ns=ppd_mjc) kinova2 of <kinova_tree>
ktree inst (ns=ppd_mjc) gripper2 of <gripper_tree>
```

Every frame and joint is reached through its instance: `<kinova1.joint_3>`,
`<gripper2.base.pinch>`.

## One solver per arm

```robmot
        arm1-solver: serial-chain {
            agent:     <agents.arm1>,
            algorithm: achd,
            limits {   torque: saturation { max: <shared.spec.arm-torque-limit> } }
        },
        arm2-solver: serial-chain {
            agent:     <agents.arm2>,
            algorithm: achd,
            limits {   torque: saturation { max: <shared.spec.arm-torque-limit> } }
        },
```

Each solver computes the joint torques of its own arm. The two grippers get a
`command-forwarding` solver each.

## One motion, constraints for both arms

A motion states the constraints of both arms side by side. This is the `while`
of `pick-above`:

```robmot
        follow1-tan: moving <shared.world.pose-ee1-base> along <spec.approach1-path> with <spec.approach-profile>,
        follow1-lat: keeping <shared.world.pose-ee1-base>.position    on <spec.approach1-path> within <shared.spec.satisfied-band>,
        follow1-ori: keeping <shared.world.pose-ee1-base>.orientation on <spec.approach1-path> within <shared.spec.satisfied-band-rot>,
        advance1:    progress of <shared.world.pose-ee1-base> along <spec.approach1-path> more than <spec.min-approach-speed>,
        follow2-tan: moving <shared.world.pose-ee2-base> along <spec.approach2-path> with <spec.approach-profile>,
```

The motion is done when both arms are:

```robmot
    until all {
        aligned1-above: <shared.world.pose-ee1-base>.position equal to <spec.goal1-pose>.position within <shared.spec.satisfied-band>,
        aligned2-above: <shared.world.pose-ee2-base>.position equal to <spec.goal2-pose>.position within <shared.spec.satisfied-band>
    }
```

## Route each controller to its arm

With two arm solvers in one handler, every controller says which one it uses,
with `via`:

```robmot
        pid ctrl-pick-above-follow1-tan { constraint: <pick-above.follow1-tan>, Kp: 20,  Ki: 4,   Kd: 0,  decay: 0 } via <handler-home.arm1-solver>,
```

Leaving `via` out is an error when more than one solver fits.

## Generate it

```bash
motion-spec gen "$MOTION_SPEC_WS/src/ms-examples/02_dual_arm_pick_and_place/dual_arm_pick_and_place.robmot"
```

The robot configuration has a `home` for each arm, `[agents.arm1]` and
`[agents.arm2]`. The action server is `/bdd/pickplace_bhv_server`, as in
[example 01](../reference/examples.md#01-pick-and-place).

Next: [Mobile base](mobile.md).
