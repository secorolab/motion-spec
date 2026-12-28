# Adding a backend

A backend is the part of the generated program that talks to a simulator or to
hardware. Two exist: `mj_kdl` for MuJoCo and `robif2b` for real devices. This
page lists what a third one has to provide. Paths are relative to
`src/motion_spec/`.

## 1. Register it

`backends/world.py` holds `World`, what the generated program runs in. Subclass
it (`MujocoWorld` in `backends/mj_kdl.py`, `HardwareWorld`) with:

`name`
: What a model selects it by, and its health target (`mujoco`).

`simulated`
: Whether it is a simulation.

`template`
: The root template group of its program (see step 3).

`compose`
: Turns the common scene into what the templates build. Without one they get the
  common scene as is.

`backends/__init__.py` holds the registry. An entry is a `Backend` with these
fields:

`name`
: The backend's name (`mj_kdl`).

`world`
: An instance of its `World`.

`extra_renders`
: Output files only this backend renders (`check_config.py` for `robif2b`).

`runtime_package`
: The package the generated program links.

`build_packages`, `optional_build_packages`, `build_checks`, `runtime_targets`
: What `motion-spec health` checks for this target.

## 2. How a model selects it

`rdf_parser/deployment.py` reads the platform of the execution context:

- `simulation { name: X }` selects the simulated world whose `name` is `X` in
  lower case;
- `real-world` selects the first backend that is not simulated.

A second hardware backend therefore also needs a way to be selected; today
there is none.

## 3. Write its templates

`templates/backend/<name>/main.stg` is the root every file is rendered through.
It imports the backend's own groups first, then the shared entry groups. Start
from an existing backend's `main.stg` and `robot.stg`.

The backend's `robot.stg` defines the rules the shared templates call by name.
Among them:

- `world-configure`: builds the simulation, or prepares the devices without
  connecting to them;
- `world-activate`: connects to the devices and starts them;
- `world-poll`: whether this tick runs, waits in a pause or ends the run;
- `world-time`: where the run's time comes from;
- `world-advance`: one physics step, or one exchange with the devices;
- `world-wait`: the wait for the next tick, at the chosen speed;
- `world-deactivate`: stops the devices when the loop ends. The log is closed
  next;
- `world-cleanup`: releases the simulation, or the connections to the devices;
- the rules that read sensors and write commands.

Those rules fill `headers/robot.hpp` (`entry/robot.stg`): the robot I/O struct,
every resource's state and config reads, and the setup, configure, poll, read,
write, advance, wait, deactivate and cleanup functions `main.cpp` calls.

Compare `backend/mj_kdl/robot.stg` and `backend/robif2b/robot.stg` rule by rule:
a rule both define is one a new backend must define too.

## 4. Make health and setup aware of it

- New source repositories go into a `.repos` manifest.
- `health.py` needs an entry in its `SOURCES` and `APT_PACKAGES` tables for each
  new package that comes from apt.

The health targets and the dashboard's target list are derived from the
registry.

## 5. New devices

A device comes from any installed Python package, without a change in
motion-spec. It is one Python class and one C++ header. The devices motion-spec
ships are added the same way.

Name the class in the package's `pyproject.toml`. The key is what a model binds
it by, `realized by AcmeArm`:

```toml
[project.entry-points."motion_spec.devices"]
AcmeArm = "acme_motion_spec:AcmeArm"
```

The class subclasses `Device` of `backends/device.py`, which describes each
attribute:

```python
class AcmeArm(Device):
    cpp_class = "acme::Arm"
    header = Path(__file__).parent / "acme_arm.hpp"
    cmake_package = "acme_driver"
    cmake = "acme_driver::acme_driver"
    config = AcmeArmConfig
    state = frozenset({KC_STAT.JointPositionCoordinate, KC_STAT.JointVelocityCoordinate})
    command = frozenset({KC_STAT.JointPositionCoordinate})
```

`config` is a dataclass of `str`, `int`, `float` and `list[int]` fields, the keys
of the device's section in the robot configuration. The header finds it as
`motion_spec::config::AcmeArmConfig` in `robot_config.hpp`.

The C++ class is built with the control period in seconds. Every one has:

- `name`, a `std::string`, and `config`;
- `configure`, `activate` and `exchange`, which return whether they succeeded;
- `deactivate` and `cleanup`.

What else it has depends on what it is:

An arm
: `pos_msr`, `vel_msr`, `eff_msr`, `pos_cmd` and `eff_cmd`, one value per joint,
  and `ctrl_mode` of its type `Mode`, with the constants `kTorque` and
  `kPosition`. All of them exist even where `state` or `command` leaves one out.
  The measured torque has the sign of the command. A model is refused when it
  reads or commands what `state` or `command` leaves out. Every program reads
  position. Velocity is read by `achd`, `rne`, a damped joint impedance, a
  velocity twist and an estimated wrench.

A gripper, `gripper = True`
: `gripper_pos_rad`, `gripper_vel_rads` and `gripper_cmd_rad`.

A force/torque sensor, `wrench = True`
: `force`, `moment`, `seq` and `valid`.

A mobile base, `mobile_base = True`
: A template on the number of drives with `pvt_pos`, `whl_vel`, `trq` and
  `brake`.

`plugins/` holds the devices motion-spec ships, one folder each with its class
and its header: `kinova_gen3`, `robotiq_2f85`, `robotiq_ft300s` and
`kelo_drive` are one example of each. After changing the entry points of a
package, install it again.

## Check your work

A registry entry is not a working backend. Generate, build and run the shipped
examples on the new target and [inspect the runs](../tutorials/inspect.md).

Next: [Developing motion-spec](develop.md).
