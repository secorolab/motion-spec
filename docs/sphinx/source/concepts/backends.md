# Backends: simulation and hardware

The same model can run in simulation or on a real robot. The **backend** is the
part of the generated program that talks to one or the other. The `platform`
line of the [execution context](model.md#the-execution-context) selects it.

## Simulation

```robmot
    platform:   simulation { name: MuJoCo }
```

The program runs the scene in [MuJoCo](https://mujoco.org/), through
[mj_kdl_wrapper](https://github.com/vamsikalagaturu/mj_kdl_wrapper). The scene
instance's `mjcf` models are composed into one simulated world. This backend is
called `mj_kdl`; its health target is `mujoco`.

## Hardware

This is from
[example 11](../reference/examples.md#11-real-gripper-cycle-ft-monitoring):

```robmot
    platform:   real-world {
                    <agents.arm1> realized by KinovaGen3,
                    <agents.gripper1> realized by Robotiq2F85,
                    <wrist_ft> realized by RobotiqFT300s
                }
```

Each agent or sensor of the scene is bound to a device kind. The kinds below
come with motion-spec and are driven through
[robif2b](https://github.com/secorolab/robif2b); an installed package can
[add more](../contributors/backend.md#5-new-devices).

- `KinovaGen3`: a Kinova Gen3 arm;
- `KinovaGen3-2F85`: the arm with a Robotiq 2F-85 gripper attached, as one
  device;
- `Robotiq2F85`: a Robotiq 2F-85 gripper on a serial port;
- `RobotiqFT300s`: a Robotiq FT 300-S force-torque sensor on a serial port;
- `KeloDrive`: a mobile base on KELO drives, all on one EtherCAT bus, as one
  device.

A mobile base with no device bound is rejected when the program is generated.

On hardware, a base's pose is added up from the speed of its wheels. A run
starts with the base at the world's origin, facing x. The pose drifts over time,
and a slipping wheel counts as motion. Other free bodies have no pose on
hardware, so a model with one is rejected.

Their addresses are in the [robot configuration](../reference/robot-config.md#hardware-devices).

## What is the same

Everything the model states is generated identically for both:

- the [control cycle](coordination.md#one-control-cycle) and its
  [pacing](loop-timing.md);
- constraints, controllers, solvers and monitors;
- the processing of a force-torque reading: transformed to its reference point
  and frame, with the weight of what hangs on the sensor removed and a tare
  taken on the events the model names;
- the [frame log](telemetry.md).

## What differs

Clock
: Simulation time in simulation; a monotonic wall clock on hardware. In
  simulation every cycle therefore measures exactly the nominal period.

Joint torques
: In simulation, the solver's joint accelerations are turned into complete
  joint torques by inverse dynamics and applied to the simulated joints. On
  hardware, the solver's torques are sent to the arm.

Start posture
: A simulation starts with every arm at the `home` of its configuration. A real
  arm starts where it is; a `home` key in a device section is rejected.

End of a run
: Both stop when the state machine reaches its end state or the program is
  interrupted. A simulation also stops when the viewer is closed or after
  `[run] steps` cycles.

Pause, step and speed
: `motion-spec control` and the dashboard's controls exist in simulation only.

Scene objects
: In simulation the pose of a free object such as the cube is known. On
  hardware, a constraint on a scene object that nothing observes is rejected.

Configuration check
: Before a hardware run, the device sections of the robot configuration are
  checked for their required keys.

A run in simulation does not establish how the same model behaves on hardware.
Review limits, device addresses and the scene with the robot's operator before
a hardware run.

How to add a backend is in
[Adding a backend](../contributors/backend.md).

Next: [Control loop timing](loop-timing.md).
