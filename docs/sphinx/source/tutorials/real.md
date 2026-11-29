# 6. Moving to a real robot

**Goal:** see what a model needs to run on hardware, in [example 11](../reference/examples.md#11-real-gripper-cycle-ft-monitoring), and prepare
a first run that cannot move the arm.

`11_real_gripper_cycle_ft_monitoring` closes and opens a real gripper. The arm
is not driven: its pose and the wrist force are only monitored. That makes it a
safe first model for a new installation. [Example 10](../reference/examples.md#10-real-arm-pose-hold) goes one step further and
holds the arm's pose with torque control.

## Bind agents to devices

The execution context names the device behind each agent and sensor:

```robmot
    platform:   real-world {
                    <agents.arm1> realized by KinovaGen3,
                    <agents.gripper1> realized by Robotiq2F85,
                    <wrist_ft> realized by RobotiqFT300s
                }
```

Everything else in the model reads like a simulated one: the same quantities,
constraints, handlers and monitors.

## Observe without driving

The arm's solver is forward kinematics only. It gives the model the gripper's
pose and commands nothing:

```robmot
        arm-solver: serial-chain {
            agent:     <agents.arm1>,
            algorithm: fpk
        },
```

The motion then watches that pose and the force sensor. A monitor fires an
event if the gripper's pose moves:

```robmot
        mon-close-cycle-pinch-moved: monitor <close-cycle.pinch-moved> {
            satisfied for 0.3 s { trigger: event <fsm.E_PINCH_MOVED> }
        },
```

## Give the device addresses

The model's `robot.toml` holds one section per device:

```toml
[agents.gripper1]
port              = "/dev/ttyUSB1"
baudrate          = 115200
slave_address     = 0x09
```

Change the addresses to those of your installation. The keys of each device
kind are listed in
[Robot configuration](../reference/robot-config.md#hardware-devices). A real
arm starts where it is, so there is no `home`.

## Prepare and check

```bash
vcs import "$MOTION_SPEC_WS/src" < "$MOTION_SPEC_WS/src/motion-spec/motion_spec.real.repos"
motion-spec setup --dev --real
motion-spec health --target robif2b
```

The device wrappers of robif2b are compiled only when their CMake flags are set
in the workspace's [`colcon.meta`](../reference/workspace.md#cmake-arguments).
`health` reports a wrapper that is missing and names its flag.

## Generate

```bash
motion-spec gen "$MOTION_SPEC_WS/src/ms-examples/11_real_gripper_cycle_ft_monitoring/real_gripper_cycle_ft_monitoring.robmot"
```

For hardware, `generated/code/` also contains `check_config.py`. `motion-spec
run` runs it before the program starts and refuses to launch if a device section
or a required key is missing.

## Before you run

- Read the model's limits and thresholds with the person responsible for the
  robot.
- Keep the emergency stop in reach.
- Start with a model that does not drive the arm, as this one.

This page was written from the model, the generator and the configuration
check; the commands were not run on a robot.

[Backends](../concepts/backends.md) lists what differs between simulation and
hardware.

Next: [Inspect a run](inspect.md).
