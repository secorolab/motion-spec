# Robot configuration

The execution context of a model names one TOML file:

```robmot
    config:     "robot.toml"
```

It holds what belongs to a deployment rather than to the task: start poses,
device addresses, how a simulation runs. [Example 01](examples.md#01-pick-and-place) ships this one:

```toml
[agents.arm1]
# Joint configuration a reset returns to [rad].
home = [0.0, 0.2618, 3.1416, -2.2689, 0.0, 0.9599, 1.5708]

# TCP home pose in the arm's base frame [m, extrinsic XYZ rad].
[poses.home]
position = [0.677466, 0.001346, 0.433638]
orientation = [0.0, 1.570796, 0.0]

# The simulation clock on /clock, every step [Hz]: the acceptance test's coordinator runs on it,
# so its stamps are the run's own.
[ros.clock]
rate = 1000.0
```

## When each key is read

- **At generation**: the file must exist; `home` and the shape of every pose
  the model names are checked. `home` is compiled into the program, so changing
  it needs a new generation.
- **Before a hardware run**: the device sections and their required keys are
  checked.
- **At program start**: everything else. Changing these keys needs no new
  generation.

## Section names

An agent's section is `[<agent set>.<agent>]`, with the names the
[scene](../concepts/scene.md) declares: `[agents.arm1]`. A sensor mounted on an
agent is `[<agent>.<sensor>]`: `[arm1.wrist_ft]`.

## Simulation

`[run]`, all keys optional:

```toml
[run]
headless = true       # no viewer; default false
steps = 20000         # stop after this many control cycles; needs headless = true
rtf = 1.0             # real-time factor; default 0, which means as fast as possible when headless
start_paused = false  # wait for `motion-spec control <run> resume` before the first cycle
```

`[<agent set>.<agent>]`

: `home`: joint positions in radians, one per joint of the chain. Required for
  every agent a solver drives. The simulation starts and resets there.

`[sampling]`

: `seed`: non-negative integer for the positions a scene
  [draws at start](../concepts/scene.md#sampled-positions). Default: a random
  seed, which the run records.

## Poses

`[poses.<name>]`

: `position` (three numbers, metres) and `orientation` (three numbers, radians,
  extrinsic XYZ). A model reads it with
  `= [config.poses.<name>] for <view>`; see
  [Quantities](../concepts/quantities.md#values-from-the-robot-configuration).

## ROS publishers

A section's presence switches the publisher on. Both keys are optional
everywhere.

`[ros.clock]`

: Simulation only. The simulation time on `topic` (default `/clock`).

`[ros.joint_states]`

: One `sensor_msgs/msg/JointState` for every driven chain joint, on `topic`
  (default `/joint_states`).

`[ros.tf]`

: The frames of the world model, on `topic` (default `/tf`).

`rate` is in Hz; without it, or at or above the control rate, a message goes
out every control cycle.

`[rosbag]`

: `topics`: a list of topic names that `motion-spec run` records into the run's
  `bag/` directory.

## Mobile platform

`[platform]`, required for a model with a mobile base:

- `wheel_diameter`: required, two values per drive in metres. The effective
  rolling diameter: a loaded tyre rolls on slightly less than its size.
- `w_align`: optional, two values per drive, default 1.0.
- `w_drive`: optional, four values per drive.
- `w_platform`: optional, nine values for the platform.

## Hardware devices

[Example 11](examples.md#11-real-gripper-cycle-ft-monitoring):

```toml
[agents.arm1]
ip                    = "192.168.1.10"
user                  = "admin"
password              = "admin"
port                  = 10000
port_real_time        = 10001
session_timeout_ms    = 60000
connection_timeout_ms = 2000

[agents.gripper1]
port              = "/dev/ttyUSB1"
baudrate          = 115200
slave_address     = 0x09
# At the 50 % default the gripper latches contact short of the commanded stroke.
gripper_force_pct = 100
gripper_speed_pct = 50
```

`KinovaGen3`, `KinovaGen3-2F85`

: Required: `ip`, `user`, `password`, `port`, `port_real_time`,
  `session_timeout_ms`, `connection_timeout_ms`. The `-2F85` kind also reads
  `gripper_speed_pct` and `gripper_force_pct` (0 to 100, default 50), and
  `gripper_velocity_window_ms` (100), the time its velocity is measured over.

`Robotiq2F85`

: Required: `port`, `baudrate`, `slave_address`. Optional: `timeout_ms` (1000),
  `gripper_speed_pct` and `gripper_force_pct` (50), `stale_after_ms` (100).

`RobotiqFT300s`

: Required: `port`, `baudrate`, `slave_address`. Optional: `timeout_ms` (1000),
  `bias_samples` (200), `bias_max_drift` (1.0 N), `stale_after_ms` (100),
  `invalid_after_ms` (0), `poll_interval_ms` (10).

`KeloDrive`

: Required: `interface`, the network interface of the EtherCAT bus, and
  `slave_index`, each drive's place on that bus, counted from 1. Optional:
  `stop_timeout_ms` (1000): at the end of a run the wheels are commanded to
  stand still, and the bus is stopped once they do, or after this time.

A run connects to every device first, then starts the sensor, the gripper, the
base and last the arm. A device that does not connect, or gives no valid
reading in time, ends the start.

A device section on hardware must not contain `home`: a real arm starts where
it is.

A device's keys, defaults and limits are its config dataclass, for the shipped
devices in `plugins/`; `bias_samples` and `bias_max_drift` are read by
`templates/entry/build.stg`, in simulation too. The other keys are read by
`rdf_parser/deployment.py`, `templates/entry/build.stg` and
`templates/entry/config_check.stg`.
